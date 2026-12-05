// adg_cost.cpp ÃƒÂ¢Ã¢â€šÂ¬Ã¢â‚¬Â C++ port of the AET objective (exec_repair/b2_surrogate/adg_surrogate.py,
// default settings: charge_interruptions=False, mid_turn_settle=0.0).
//
// In-process analytical ADG completion-time objective for EA-LNS.
// bottleneck is the per-iteration AET evaluation (surrogate+validator ~93% of wall, each
// O(N^2*L^2)); a fast C++ AET replaces the Python surrogate. This is standalone + EXACT:
// Matches adg_estimator.py #Move / #Rotate / #type2 / AET.
// (verified by adg_cost_test against the Python on real plans) BEFORE it is wired into LNS.
//
// Replicates SMART's parser (server/src/parser.cpp) + ADG (server/src/ADG.cpp) exactly,
// then the longest-path completion-time DP. Input = MAPF-LNS2 plan format
// "Agent i:(a,b)->(a,b)->..." with (a,b)=(row,col); cells are SWAPPED to (b,a) to match
// lns2smart + the surrogate's flip_coord=False convention.
//
// Build: g++ -std=c++17 -O2 -I<dir-with-kinodynamics.h> adg_cost.cpp -o adg_cost
// Run:   adg_cost <plan.lns>          (prints "AET=.. makespan=.. move=.. rot=.. type2=..")
#include "kinodynamics.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <string>
#include <vector>
#include <map>
#include <unordered_map>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <functional>
#include <utility>

using kino::move_time;
using kino::turn_time;
using kino::dist_time;
using kino::angle_between;

// cell coordinate (half-cells appear as .5) ÃƒÂ¢Ã¢â€šÂ¬Ã¢â‚¬Â exact in double (sums of ints / 2).
struct Cell { double x, y; bool operator==(const Cell& o) const { return x == o.x && y == o.y; } };

struct Step { double x, y; int orient; double time; };
struct Action {
    char type;            // 'M' or 'T'
    Cell start, goal;
    double time;          // == integer step index of the source point
    int prev_o, cur_o;    // for 'T'
};

// --- parser.cpp::getOrientation (enum 0=W,1=N,2=E,3=S; -1 = wait/same cell) ---
static int get_orientation(double x1, double y1, double x2, double y2) {
    if (x1 == x2 && y1 == y2) return -1;
    if (x2 == x1) return (y2 > y1) ? 1 : 3;   // North / South
    if (y2 == y1) return (x2 > x1) ? 2 : 0;   // East / West
    return -2;                                 // non-adjacent (invalid)
}

// --- parser.cpp::processAgentActions (flip_coord=False, our convention) ---
static std::vector<Step> process_agent_actions(const std::vector<Cell>& pts) {
    std::vector<Step> steps;
    int current = 0;
    double t = 0.0;
    for (size_t i = 0; i < pts.size(); i++) {
        if (i == 0) {
            steps.push_back({pts[i].x, pts[i].y, current, t});
        } else {
            double px = pts[i - 1].x, py = pts[i - 1].y;
            int needed = get_orientation(px, py, pts[i].x, pts[i].y);
            needed = 3 - needed;                       // not flip_coord -> 3 - needed
            if (needed == -1 || needed == 4) needed = current;   // wait: keep heading
            if (needed != current) {
                steps.push_back({px, py, needed, t});
                current = needed;
            }
            t += 1.0;
            steps.push_back({pts[i].x, pts[i].y, current, t});
        }
    }
    return steps;
}

// --- parser.cpp::processActions: split moves into 2 half-cell nodes; drop a trailing turn ---
static std::vector<Action> process_actions(const std::vector<Step>& steps) {
    std::vector<Action> acts;
    int n = (int)steps.size();
    for (int j = 1; j < n; j++) {
        double px = steps[j - 1].x, py = steps[j - 1].y;
        double cx = steps[j].x, cy = steps[j].y;
        int prev_o = steps[j - 1].orient, cur_o = steps[j].orient;
        double time = steps[j - 1].time;
        bool same_pos = (px == cx && py == cy);
        if (same_pos && prev_o != cur_o) {
            if (j == n - 1) continue;                  // drop trailing turn (parser behaviour)
            acts.push_back({'T', {px, py}, {cx, cy}, time, prev_o, cur_o});
        } else if (!same_pos && prev_o == cur_o) {
            double mx = (px + cx) / 2.0, my = (py + cy) / 2.0;
            acts.push_back({'M', {px, py}, {mx, my}, time, cur_o, cur_o});
            acts.push_back({'M', {mx, my}, {cx, cy}, time, cur_o, cur_o});
        } else if (same_pos && prev_o == cur_o) {
            continue;
        } else {
            std::fprintf(stderr, "invalid action case (diagonal?)\n");
            std::exit(2);
        }
    }
    return acts;
}

// --- ADG.cpp Type-2 construction: i<k pairwise, start==goal && time<=time precedence ---
// edges as (from_rid, from_idx, to_rid, to_idx)
struct Edge { int fr, fi, tr, ti; };
static std::vector<Edge> build_type2_edges(const std::vector<std::vector<Action>>& A) {
    std::vector<Edge> edges;
    int R = (int)A.size();
    for (int i = 0; i < R; i++) {
        for (int j = 0; j < (int)A[i].size(); j++) {
            const Action& aj = A[i][j];
            for (int k = i + 1; k < R; k++) {
                for (int l = 0; l < (int)A[k].size(); l++) {
                    const Action& al = A[k][l];
                    if (aj.start == al.goal && aj.time <= al.time)
                        edges.push_back({i, j, k, l});           // i finishes before k starts
                    else if (al.start == aj.goal && al.time <= aj.time)
                        edges.push_back({k, l, i, j});
                }
            }
        }
    }
    return edges;
}

// --- assign_durations (charge_interruptions=False, mid_turn_settle=0): merge M-runs ---
static std::vector<double> assign_durations(const std::vector<Action>& acts) {
    int n = (int)acts.size();
    std::vector<double> durs(n, 0.0);
    int i = 0;
    while (i < n) {
        if (acts[i].type == 'T') {
            durs[i] = turn_time(angle_between(acts[i].prev_o, acts[i].cur_o));
            i++;
        } else {
            int j = i;
            while (j < n && acts[j].type == 'M') j++;
            int h = j - i;                 // half-cell count
            double L = 0.5 * h;
            double prev_tau = 0.0;
            for (int idx = 1; idx <= h; idx++) {
                double tau = dist_time(0.5 * idx, L);
                durs[i + idx - 1] = tau - prev_tau;
                prev_tau = tau;
            }
            i = j;
        }
    }
    return durs;
}

// --- validator.py::check_collisions: vertex + edge(swap), agents vanish at goal ---
static int count_collisions(const std::vector<std::vector<Cell>>& paths) {
    int T = 0;
    for (auto& p : paths) T = std::max(T, (int)p.size());
    auto pos = [&](int r, int t, Cell& c) -> bool {
        if (t < (int)paths[r].size()) { c = paths[r][t]; return true; }
        return false;                              // absent after finishing
    };
    int conflicts = 0;
    int R = (int)paths.size();
    for (int t = 0; t < T; t++) {                  // vertex
        std::map<std::pair<double, double>, int> seen;
        for (int r = 0; r < R; r++) {
            Cell c; if (!pos(r, t, c)) continue;
            auto key = std::make_pair(c.x, c.y);
            if (seen.count(key)) conflicts++; else seen[key] = r;
        }
    }
    for (int t = 0; t < T - 1; t++) {              // edge / swap
        std::map<std::pair<std::pair<double, double>, std::pair<double, double>>, int> nxt;
        for (int r = 0; r < R; r++) {
            Cell a, b; if (!pos(r, t, a) || !pos(r, t + 1, b)) continue;
            if (a == b) continue;
            auto ab = std::make_pair(std::make_pair(a.x, a.y), std::make_pair(b.x, b.y));
            auto ba = std::make_pair(std::make_pair(b.x, b.y), std::make_pair(a.x, a.y));
            if (nxt.count(ba)) conflicts++;
            nxt[ab] = r;
        }
    }
    return conflicts;
}

// --- validator.py::check_acyclic: Kahn over Type-1 chain + Type-2 edges ---
static bool is_acyclic(const std::vector<std::vector<Action>>& A, const std::vector<Edge>& edges, int& n_cycle) {
    std::map<std::pair<int, int>, int> indeg;
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> adj;
    int total = 0;
    for (int a = 0; a < (int)A.size(); a++)
        for (int i = 0; i < (int)A[a].size(); i++) { indeg[{a, i}] = 0; total++; }
    for (int a = 0; a < (int)A.size(); a++)
        for (int i = 1; i < (int)A[a].size(); i++) { adj[{a, i - 1}].push_back({a, i}); indeg[{a, i}]++; }
    for (auto& e : edges) { adj[{e.fr, e.fi}].push_back({e.tr, e.ti}); indeg[{e.tr, e.ti}]++; }
    std::vector<std::pair<int, int>> q;
    for (auto& kv : indeg) if (kv.second == 0) q.push_back(kv.first);
    int removed = 0;
    for (size_t h = 0; h < q.size(); h++) {
        auto u = q[h]; removed++;
        for (auto& v : adj[u]) if (--indeg[v] == 0) q.push_back(v);
    }
    n_cycle = total - removed;
    return n_cycle == 0;
}

int main(int argc, char** argv) {
    if (argc < 2) { std::fprintf(stderr, "usage: adg_cost <plan.lns> [cols]\n"); return 2; }
    std::ifstream fin(argv[1]);
    if (!fin) { std::fprintf(stderr, "cannot open %s\n", argv[1]); return 2; }

    // parse "Agent i:(a,b)->..."; cell = SWAPPED (b,a) to match lns2smart + surrogate.
    std::map<int, std::vector<Cell>> plans;
    std::string line;
    while (std::getline(fin, line)) {
        if (line.rfind("Agent", 0) != 0) continue;
        size_t colon = line.find(':');
        if (colon == std::string::npos) continue;
        int rid = std::atoi(line.substr(5, colon - 5).c_str());
        std::vector<Cell> cells;
        size_t i = colon;
        while ((i = line.find('(', i)) != std::string::npos) {
            size_t j = line.find(')', i);
            if (j == std::string::npos) break;
            std::string tok = line.substr(i + 1, j - i - 1);
            size_t comma = tok.find(',');
            int a = std::atoi(tok.substr(0, comma).c_str());
            int b = std::atoi(tok.substr(comma + 1).c_str());
            cells.push_back({(double)b, (double)a});      // SWAP (a,b)->(b,a)
            i = j + 1;
        }
        plans[rid] = cells;
    }

    // build actions + durations per agent (rid order = ascending, matches sorted())
    std::vector<int> rids;
    for (auto& kv : plans) rids.push_back(kv.first);
    std::sort(rids.begin(), rids.end());
    int R = (int)rids.size();
    std::vector<std::vector<Action>> A(R);
    std::vector<std::vector<double>> D(R);
    long n_move = 0, n_rot = 0;
    for (int a = 0; a < R; a++) {
        auto steps = process_agent_actions(plans[rids[a]]);
        A[a] = process_actions(steps);
        D[a] = assign_durations(A[a]);
        for (auto& ac : A[a]) { if (ac.type == 'M') n_move++; else n_rot++; }
    }

    auto edges = build_type2_edges(A);
    // incoming Type-2 edges per (agent_pos, idx)
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> incoming;
    for (auto& e : edges)
        incoming[{e.tr, e.ti}].push_back({e.fr, e.fi});

    // longest-path completion-time DP (memoized recursion), AET = mean per-robot finish
    std::vector<std::unordered_map<int, double>> memo(R);
    std::function<double(int, int)> nf = [&](int a, int idx) -> double {
        auto it = memo[a].find(idx);
        if (it != memo[a].end()) return it->second;
        memo[a][idx] = 0.0;                          // acyclic-ADG guard
        double t1 = (idx > 0) ? nf(a, idx - 1) : 0.0;
        double t2 = 0.0;
        auto ic = incoming.find({a, idx});
        if (ic != incoming.end())
            for (auto& fr : ic->second) t2 = std::max(t2, nf(fr.first, fr.second));
        double f = std::max(t1, t2) + D[a][idx];
        memo[a][idx] = f;
        return f;
    };
    bool per_agent = (argc >= 3 && std::string(argv[2]) == "--per-agent");
    double sum_c = 0.0, makespan = 0.0;
    std::vector<double> per_c(R, 0.0), freeflow(R, 0.0);
    for (int a = 0; a < R; a++) {
        double c = 0.0;
        for (int idx = 0; idx < (int)A[a].size(); idx++) c = std::max(c, nf(a, idx));
        per_c[a] = c;
        for (double d : D[a]) freeflow[a] += d;     // Type-1-chain-only completion (no Type-2)
        sum_c += c;
        makespan = std::max(makespan, c);
    }
    double aet = R ? sum_c / R : 0.0;

    // validity (collision-free + acyclic ADG) ÃƒÂ¢Ã¢â€šÂ¬Ã¢â‚¬Â replaces validator.py
    std::vector<std::vector<Cell>> paths;
    for (int a = 0; a < R; a++) paths.push_back(plans[rids[a]]);
    int n_coll = count_collisions(paths);
    int n_cycle = 0;
    bool acyclic = is_acyclic(A, edges, n_cycle);
    int valid = (n_coll == 0 && acyclic) ? 1 : 0;

    // 9 decimals: well below the loop's 1e-6 accept threshold, so accept decisions
    // match the Python objective's to within float last-bit (sqrt) differences.
    std::printf("AET=%.9f makespan=%.9f n_move=%ld n_rotate=%ld n_type2=%zu n_robots=%d "
                "valid=%d n_collisions=%d acyclic=%d\n",
                aet, makespan, n_move, n_rot, edges.size(), R, valid, n_coll, acyclic ? 1 : 0);
    if (per_agent)                                   // C2 AET-delay signal: delay = CÃƒÂ¡Ã‚ÂµÃ‚Â¢ ÃƒÂ¢Ã‹â€ Ã¢â‚¬â„¢ freeflowÃƒÂ¡Ã‚ÂµÃ‚Â¢
        for (int a = 0; a < R; a++)
            std::printf("AGENT %d C=%.6f freeflow=%.6f delay=%.6f\n",
                        rids[a], per_c[a], freeflow[a], per_c[a] - freeflow[a]);
    return 0;
}
