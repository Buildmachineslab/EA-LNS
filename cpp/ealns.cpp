// ealns.cpp Ã¢â‚¬â€ EA-LNS: the IN-PROCESS anytime execution-aware LNS loop (scale machinery).
//
// Replaces the M2 prototype's Python-loop-calling-osipp_repair-per-iteration architecture
// with a
// single C++ process that:
//   * loads the Instance + map heuristics ONCE,
//   * caches one OrientationSIPP per agent (its per-agent heuristic computed ONCE, reused
//     across every iteration Ã¢â‚¬â€ the big win beyond just loading the Instance once),
//   * runs the exact same algorithm as the prototype, in-process:
//       select coupling-aware neighborhood (turn- or AET-delay-weighted seed + cell-sharing
//       agents, PP order) -> re-plan jointly with OrientationSIPP vs the frozen fleet ->
//       evaluate global AET via the adg_cost objective (adg_cost_core.h, single source of
//       truth) -> ACCEPT iff AET strictly improves AND the plan stays valid (collision-free
//       + acyclic) -> anytime: iterate to a wall-clock budget, keep the best.
//
// Single source of truth: the re-plan mirrors osipp_repair.cpp (frozen-fleet PathTable + PP)
// and the objective is adg_cost_core.h (identical to the standalone adg_cost tool). The
// neighborhood + accept logic mirror m5_lns.run_m2 (the validated prototype).
//
// CLI: ealns <map> <scen> <N> <incumbent.txt> <out.txt> <budget_s>
//                [k=8] [seed=0] [select=turn|delay] [iters_cap=200000]
// stdout: a TRACE line per accept + a final SUMMARY line (inc_aet, rep_aet, accepts, ...).
// writes the best plan to <out.txt> in the "Agent i:(a,b)->..." format (a=row,b=col).
#include "Instance.h"
#include "OrientationSIPP.h"
#include "PathTable.h"
#include "ConstraintTable.h"
#include "adg_cost_core.h"
#include "adg_incremental.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>
#include <string>
#include <set>
#include <map>
#include <algorithm>
#include <random>
#include <chrono>
#include <cstdio>
#include <cstdlib>

using std::vector;
using std::string;

// ---- plan IO (cell = row*cols + col), identical to osipp_repair.cpp ----
static vector<Path> parsePlan(const string& fname, int N, int cols) {
    vector<Path> paths(N);
    std::ifstream fin(fname);
    string line;
    while (std::getline(fin, line)) {
        if (line.rfind("Agent", 0) != 0) continue;
        size_t colon = line.find(':');
        if (colon == string::npos) continue;
        int id = atoi(line.substr(5, colon - 5).c_str());
        if (id < 0 || id >= N) continue;
        Path p;
        size_t i = colon;
        while ((i = line.find('(', i)) != string::npos) {
            size_t j = line.find(')', i);
            if (j == string::npos) break;
            string tok = line.substr(i + 1, j - i - 1);
            size_t comma = tok.find(',');
            int a = atoi(tok.substr(0, comma).c_str());
            int b = atoi(tok.substr(comma + 1).c_str());
            p.push_back(PathEntry(a * cols + b));
            i = j + 1;
        }
        paths[id] = p;
    }
    return paths;
}

static void writePlan(const vector<Path>& paths, int cols, const string& fname) {
    std::ofstream f(fname);
    for (size_t a = 0; a < paths.size(); a++) {
        if (paths[a].empty()) continue;
        f << "Agent " << a << ":";
        for (size_t i = 0; i < paths[a].size(); i++) {
            int loc = paths[a][i].location;
            f << "(" << (loc / cols) << "," << (loc % cols) << ")";
            if (i + 1 < paths[a].size()) f << "->";
        }
        f << "\n";
    }
}

// ---- objective bridge: in-memory Paths -> adg::Cell plans (swap (row,col)->(x=col,y=row)) ----
static std::map<int, vector<adg::Cell>> toCells(const vector<Path>& paths, int cols) {
    std::map<int, vector<adg::Cell>> m;
    for (int i = 0; i < (int)paths.size(); i++) {
        if (paths[i].empty()) continue;
        vector<adg::Cell> cs;
        cs.reserve(paths[i].size());
        for (auto& pe : paths[i]) {
            int loc = pe.location;
            cs.push_back({(double)(loc % cols), (double)(loc / cols)});
        }
        m[i] = std::move(cs);
    }
    return m;
}

// one agent's Path -> adg::Cell list (same swap as toCells) Ã¢â‚¬â€ for the incremental objective
static std::vector<adg::Cell> pathToCells(const Path& p, int cols) {
    std::vector<adg::Cell> cs;
    cs.reserve(p.size());
    for (auto& pe : p) { int loc = pe.location; cs.push_back({(double)(loc % cols), (double)(loc / cols)}); }
    return cs;
}

// ---- per-agent turn count (mirror m5_lns.turns_of: start heading N; count heading changes) ----
static int turnCountPath(const Path& p, int cols) {
    char h = 'N';
    int t = 0, pa = -1, pb = -1;
    for (int i = 0; i < (int)p.size(); i++) {
        int a = p[i].location / cols, b = p[i].location % cols;
        if (i > 0) {
            char x = 0;
            if (a < pa) x = 'N'; else if (a > pa) x = 'S';
            else if (b > pb) x = 'E'; else if (b < pb) x = 'W';
            if (x) { if (x != h) t++; h = x; }
        }
        pa = a; pb = b;
    }
    return t;
}

// ---- coupling-aware neighborhood (mirror m5_lns.neighborhood) ----
static vector<int> selectNeighborhood(const vector<Path>& paths, const vector<double>& weight,
                                      std::mt19937& rng, int k) {
    int N = (int)paths.size();
    vector<int> agents;
    for (int a = 0; a < N; a++) if (!paths[a].empty()) agents.push_back(a);
    if (agents.empty()) return {};
    auto w = [&](int a) { return std::max(weight[a], 0.0); };

    vector<double> wts;
    for (int a : agents) wts.push_back(w(a) + 1.0);
    std::discrete_distribution<int> dd(wts.begin(), wts.end());
    int seed = agents[dd(rng)];

    std::set<int> seedcells;
    for (auto& pe : paths[seed]) seedcells.insert(pe.location);
    vector<int> sharing;
    for (int a : agents) {
        if (a == seed) continue;
        for (auto& pe : paths[a]) if (seedcells.count(pe.location)) { sharing.push_back(a); break; }
    }
    std::shuffle(sharing.begin(), sharing.end(), rng);

    vector<int> nb;
    nb.push_back(seed);
    for (int i = 0; i < (int)sharing.size() && (int)nb.size() < k; i++) nb.push_back(sharing[i]);
    if ((int)nb.size() < k) {                               // fill by descending weight
        vector<int> rest;
        for (int a : agents)
            if (std::find(nb.begin(), nb.end(), a) == nb.end()) rest.push_back(a);
        std::sort(rest.begin(), rest.end(), [&](int x, int y) { return w(x) > w(y); });
        for (int i = 0; i < (int)rest.size() && (int)nb.size() < k; i++) nb.push_back(rest[i]);
    }
    std::sort(nb.begin(), nb.end(), [&](int x, int y) { return w(x) > w(y); });  // PP order
    if ((int)nb.size() > k) nb.resize(k);
    return nb;
}

// ---- joint re-plan of a neighborhood vs the frozen fleet (mirror osipp_repair.cpp) ----
// uses CACHED solvers; returns false (reject) if any agent cannot be re-planned collision-free.
static bool repairNeighborhood(const Instance& inst, vector<OrientationSIPP*>& solvers,
                               const vector<Path>& cur, const vector<int>& nb,
                               std::map<int, Path>& out,
                               uint64_t& max_exp, long& ll_calls, long& ll_gt100k) {
    int N = (int)cur.size();
    std::set<int> nbset(nb.begin(), nb.end());
    PathTable pt(inst.map_size);
    for (int k = 0; k < N; k++)
        if (!nbset.count(k) && !cur[k].empty()) pt.insertPath(k, cur[k]);
    for (int a : nb) {
        ConstraintTable ct(inst.num_of_cols, inst.map_size, &pt);
        Path np = solvers[a]->findPath(ct);
        uint64_t ex = solvers[a]->getNumExpanded();        // per-call low-level expansions (sets the node-cap)
        ll_calls++; if (ex > max_exp) max_exp = ex; if (ex > 100000) ll_gt100k++;
        if (np.empty()) return false;
        out[a] = np;
        pt.insertPath(a, np);                              // later PP agents avoid it
    }
    return true;
}

static double now_s(const std::chrono::steady_clock::time_point& t0) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

int main(int argc, char** argv) {
    if (argc < 7) {
        std::fprintf(stderr, "usage: ealns <map> <scen> <N> <inc.txt> <out.txt> <budget_s> "
                             "[k=8] [seed=0] [select=turn|delay] [iters_cap=200000]\n");
        return 2;
    }
    const string map_f = argv[1], scen_f = argv[2];
    const int N = atoi(argv[3]);
    const string inc_f = argv[4], out_f = argv[5];
    const double budget = atof(argv[6]);
    const int k = (argc > 7) ? atoi(argv[7]) : 8;
    const unsigned seed = (argc > 8) ? (unsigned)atoi(argv[8]) : 0u;
    const string select = (argc > 9) ? argv[9] : "turn";
    const long iters_cap = (argc > 10) ? atol(argv[10]) : 200000L;

    Instance inst(map_f, scen_f, N);                       // loaded ONCE
    const int cols = inst.num_of_cols;
    vector<Path> cur = parsePlan(inc_f, N, cols);

    // cache one solver per agent (per-agent heuristic computed ONCE, reused every iteration)
    const char* envcap = std::getenv("EALNS_NODECAP");                 // budget-fairness node-expansion cap
    const uint64_t node_cap = envcap ? (uint64_t)strtoull(envcap, nullptr, 10) : 3000000ULL;
    vector<OrientationSIPP*> solvers(N, nullptr);
    for (int a = 0; a < N; a++) { solvers[a] = new OrientationSIPP(inst, a); solvers[a]->node_cap = node_cap; }

    adg::AdgEval e0 = adg::adg_evaluate(toCells(cur, cols));
    if (!e0.valid) { std::printf("INCUMBENT_INVALID coll=%d acyclic=%d\n", e0.n_coll, e0.acyclic); return 1; }
    double cur_aet = e0.aet;
    vector<Path> best = cur;
    double best_aet = cur_aet;

    // Incremental AET objective: incremental AET objective. ON unless EALNS_INCREMENTAL=0 (the A/B flag).
    // Parity-verified vs the full rebuild (test_adg_incremental) -> identical accept decisions,
    // O(N^2 L^2) -> ~O(k N L^2) per iteration.
    const char* envinc = std::getenv("EALNS_INCREMENTAL");
    const bool use_inc = !(envinc && std::string(envinc) == "0");
    adg::IncrementalAET inc;
    if (use_inc) inc.set_base(toCells(cur, cols));

    // weights: "turn" = per-agent turn count (no objective); "delay" = per-agent AET-delay map.
    auto computeWeights = [&](const vector<Path>& paths, const std::map<int, double>& delayMap) {
        vector<double> wv(N, 0.0);
        if (select == "delay") {                            // delay-weighted selection: C_i - freeflow_i
            for (auto& kv : delayMap) if (kv.first >= 0 && kv.first < N) wv[kv.first] = kv.second;
        } else {                                            // default: turn count (turn-dominated gain)
            for (int a = 0; a < N; a++) if (!paths[a].empty()) wv[a] = turnCountPath(paths[a], cols);
        }
        return wv;
    };
    auto delayFromEval = [&](const adg::AdgEval& ev) {
        std::map<int, double> d;
        for (int i = 0; i < ev.n_robots; i++) d[ev.rids[i]] = ev.per_c[i] - ev.freeflow[i];
        return d;
    };
    std::map<int, double> dmap;
    if (select == "delay") { if (use_inc) inc.base_per_agent_delay(dmap); else dmap = delayFromEval(e0); }
    vector<double> weight = computeWeights(cur, dmap);

    std::mt19937 rng(seed);
    long accepted = 0, attempts = 0, fails = 0, invalid = 0;
    double t_repair_total = 0.0, t_obj_total = 0.0;   // per-component scaling profile
    uint64_t max_exp = 0; long ll_calls = 0, ll_gt100k = 0;   // low-level expansion distribution (sets node-cap)
    auto t0 = std::chrono::steady_clock::now();
    std::printf("START inc_aet=%.6f n_robots=%d k=%d select=%s budget=%.1f turns0=%ld\n",
                cur_aet, e0.n_robots, k, select.c_str(), budget, e0.n_rot);

    while (now_s(t0) < budget && attempts < iters_cap) {
        attempts++;
        vector<int> nb = selectNeighborhood(cur, weight, rng, k);
        if (nb.empty()) break;
        std::map<int, Path> rep;
        auto _tr = std::chrono::steady_clock::now();                    // time: low-level re-plan
        bool repaired = repairNeighborhood(inst, solvers, cur, nb, rep, max_exp, ll_calls, ll_gt100k);
        t_repair_total += std::chrono::duration<double>(std::chrono::steady_clock::now() - _tr).count();
        if (!repaired) { fails++; continue; }
        vector<Path> trial = cur;
        for (auto& kv : rep) trial[kv.first] = kv.second;
        // changed set (re-routed agents) + their new cells Ã¢â‚¬â€ for the incremental objective
        std::vector<int> changed;
        std::map<int, std::vector<adg::Cell>> cc;
        if (use_inc)
            for (auto& kv : rep) { changed.push_back(kv.first); cc[kv.first] = pathToCells(kv.second, cols); }

        auto _to = std::chrono::steady_clock::now();                    // time: objective eval
        double trial_aet; bool trial_ac;
        if (use_inc) {                                                  // O(k N L^2)
            trial_aet = inc.eval_trial(changed, cc, trial_ac);
        } else {                                                        // O(N^2 L^2) full rebuild (A/B baseline)
            adg::AdgEval e = adg::adg_evaluate(toCells(trial, cols));
            trial_aet = e.aet; trial_ac = e.acyclic;
        }
        t_obj_total += std::chrono::duration<double>(std::chrono::steady_clock::now() - _to).count();
        if (!trial_ac) { invalid++; continue; }             // collision-free by PP -> valid == acyclic
        if (trial_aet < cur_aet - 1e-6) {
            cur = std::move(trial);
            cur_aet = trial_aet;
            accepted++;
            if (use_inc) inc.commit(changed, cc);                       // make the trial the new base
            if (select == "delay") {                                   // refresh delay weights from the new plan
                dmap.clear();
                if (use_inc) inc.base_per_agent_delay(dmap);
                else dmap = delayFromEval(adg::adg_evaluate(toCells(cur, cols)));
            }
            weight = computeWeights(cur, dmap);
            if (cur_aet < best_aet) { best = cur; best_aet = cur_aet; }
            long tturns = 0;
            for (int a = 0; a < N; a++) if (!cur[a].empty()) tturns += turnCountPath(cur[a], cols);
            std::printf("TRACE t=%.3f acc=%ld att=%ld aet=%.6f turns=%ld\n",
                        now_s(t0), accepted, attempts, cur_aet, tturns);
        }
    }

    writePlan(best, cols, out_f);
    double wall = now_s(t0);
    std::printf("SUMMARY inc_aet=%.6f rep_aet=%.6f delta_pct=%.4f accepted=%ld attempts=%ld "
                "fails=%ld invalid=%ld wall=%.3f iters_per_s=%.1f "
                "t_repair=%.3f t_obj=%.3f repair_frac=%.3f obj_frac=%.3f "
                "ms_per_repair=%.3f ms_per_obj=%.3f n_robots=%d mode_inc=%d "
                "max_exp=%llu ll_calls=%ld ll_gt100k=%ld\n",
                e0.aet, best_aet, (e0.aet > 0 ? (e0.aet - best_aet) / e0.aet * 100.0 : 0.0),
                accepted, attempts, fails, invalid, wall,
                (wall > 0 ? attempts / wall : 0.0),
                t_repair_total, t_obj_total,
                (wall > 0 ? t_repair_total / wall : 0.0), (wall > 0 ? t_obj_total / wall : 0.0),
                (attempts > 0 ? 1000.0 * t_repair_total / attempts : 0.0),
                (attempts > 0 ? 1000.0 * t_obj_total / attempts : 0.0),
                e0.n_robots, (int)use_inc,
                (unsigned long long)max_exp, ll_calls, ll_gt100k);
    for (int a = 0; a < N; a++) delete solvers[a];
    return 0;
}
