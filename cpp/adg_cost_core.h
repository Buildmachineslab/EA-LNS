// adg_cost_core.h Ã¢â‚¬â€ the AET objective as a reusable header (single source of truth).
//
// Shared analytical ADG objective header (charge_interruptions=False,
// mid_turn_settle=0.0) so the in-process LNS loop (ealns.cpp) and the standalone
// adg_cost tool compute the IDENTICAL objective. Replicates SMART's parser + ADG Type-2
// + the run-merged longest-path completion-time DP, then AET = mean per-robot finish.
//
// Input convention: plan cells are already in SMART (x,y) = (col,row) order, i.e. the
// caller must SWAP MAPF-LNS2's (a,b)=(row,col) into Cell{x=b, y=a} (matches lns2smart +
// the surrogate's flip_coord=False). ealns builds cells as {loc%cols, loc/cols}.
//
// Functions are `inline` so the header can be included in multiple translation units.
#pragma once
#include "kinodynamics.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <string>
#include <vector>
#include <map>
#include <unordered_map>
#include <algorithm>
#include <functional>
#include <utility>

namespace adg {

using kino::move_time;
using kino::turn_time;
using kino::dist_time;
using kino::angle_between;

struct Cell { double x, y; bool operator==(const Cell& o) const { return x == o.x && y == o.y; } };
struct Step { double x, y; int orient; double time; };
struct Action { char type; Cell start, goal; double time; int prev_o, cur_o; };
struct Edge  { int fr, fi, tr, ti; };

// --- parser.cpp::getOrientation (enum 0=W,1=N,2=E,3=S; -1 = wait/same cell) ---
inline int get_orientation(double x1, double y1, double x2, double y2) {
    if (x1 == x2 && y1 == y2) return -1;
    if (x2 == x1) return (y2 > y1) ? 1 : 3;   // North / South
    if (y2 == y1) return (x2 > x1) ? 2 : 0;   // East / West
    return -2;                                 // non-adjacent (invalid)
}

// --- parser.cpp::processAgentActions (flip_coord=False) ---
inline std::vector<Step> process_agent_actions(const std::vector<Cell>& pts) {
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
inline std::vector<Action> process_actions(const std::vector<Step>& steps) {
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
// pairwise builder (i<k) factored out so the incremental evaluator recomputes ONLY the
// pairs touching changed agents using the IDENTICAL logic (-> bit-for-bit parity).
inline void pairwise_type2_edges(int i, int k, const std::vector<std::vector<Action>>& A,
                                 std::vector<Edge>& edges) {
    for (int j = 0; j < (int)A[i].size(); j++) {
        const Action& aj = A[i][j];
        for (int l = 0; l < (int)A[k].size(); l++) {
            const Action& al = A[k][l];
            if (aj.start == al.goal && aj.time <= al.time)
                edges.push_back({i, j, k, l});
            else if (al.start == aj.goal && al.time <= aj.time)
                edges.push_back({k, l, i, j});
        }
    }
}

inline std::vector<Edge> build_type2_edges(const std::vector<std::vector<Action>>& A) {
    std::vector<Edge> edges;
    int R = (int)A.size();
    for (int i = 0; i < R; i++)
        for (int k = i + 1; k < R; k++)
            pairwise_type2_edges(i, k, A, edges);
    return edges;
}

// --- assign_durations (charge_interruptions=False, mid_turn_settle=0): merge M-runs ---
inline std::vector<double> assign_durations(const std::vector<Action>& acts) {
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
            int h = j - i;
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
inline int count_collisions(const std::vector<std::vector<Cell>>& paths) {
    int T = 0;
    for (auto& p : paths) T = std::max(T, (int)p.size());
    auto pos = [&](int r, int t, Cell& c) -> bool {
        if (t < (int)paths[r].size()) { c = paths[r][t]; return true; }
        return false;
    };
    int conflicts = 0;
    int R = (int)paths.size();
    for (int t = 0; t < T; t++) {
        std::map<std::pair<double, double>, int> seen;
        for (int r = 0; r < R; r++) {
            Cell c; if (!pos(r, t, c)) continue;
            auto key = std::make_pair(c.x, c.y);
            if (seen.count(key)) conflicts++; else seen[key] = r;
        }
    }
    for (int t = 0; t < T - 1; t++) {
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
inline bool is_acyclic(const std::vector<std::vector<Action>>& A, const std::vector<Edge>& edges, int& n_cycle) {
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

// ---------------------------------------------------------------------------
// the full evaluation: AET (mean per-robot completion) + validity + per-agent split
// ---------------------------------------------------------------------------
struct AdgEval {
    double aet = 0, makespan = 0;
    long n_move = 0, n_rot = 0;
    size_t n_type2 = 0;
    int n_robots = 0, n_coll = 0;
    bool acyclic = true, valid = false;
    std::vector<int> rids;
    std::vector<double> per_c, freeflow;     // index i aligns with rids[i]
};

// completion-time DP from (actions, durations, edges) -> per-robot C_i, AET, makespan,
// acyclicity. Factored out so the full and INCREMENTAL evaluators run the SAME DP. Mirrors
// adg_evaluate's DP exactly (parity guarded by test_adg_incremental). Collisions are NOT
// computed here (the in-loop trial is collision-free by construction via prioritized re-plan).
inline void completion_from(const std::vector<std::vector<Action>>& A,
                            const std::vector<std::vector<double>>& D,
                            const std::vector<Edge>& edges,
                            std::vector<double>& per_c, std::vector<double>& freeflow,
                            double& aet, double& makespan, bool& acyclic) {
    int R = (int)A.size();
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> incoming;
    for (auto& e : edges) incoming[{e.tr, e.ti}].push_back({e.fr, e.fi});
    std::vector<std::unordered_map<int, double>> memo(R);
    std::function<double(int, int)> nf = [&](int a, int idx) -> double {
        auto it = memo[a].find(idx);
        if (it != memo[a].end()) return it->second;
        memo[a][idx] = 0.0;
        double t1 = (idx > 0) ? nf(a, idx - 1) : 0.0;
        double t2 = 0.0;
        auto ic = incoming.find({a, idx});
        if (ic != incoming.end())
            for (auto& fr : ic->second) t2 = std::max(t2, nf(fr.first, fr.second));
        double f = std::max(t1, t2) + D[a][idx];
        memo[a][idx] = f;
        return f;
    };
    per_c.assign(R, 0.0);
    freeflow.assign(R, 0.0);
    double sum_c = 0.0;
    makespan = 0.0;
    for (int a = 0; a < R; a++) {
        double c = 0.0;
        for (int idx = 0; idx < (int)A[a].size(); idx++) c = std::max(c, nf(a, idx));
        per_c[a] = c;
        for (double d : D[a]) freeflow[a] += d;
        sum_c += c;
        makespan = std::max(makespan, c);
    }
    aet = R ? sum_c / R : 0.0;
    int n_cycle = 0;
    acyclic = is_acyclic(A, edges, n_cycle);
}

inline AdgEval adg_evaluate(const std::map<int, std::vector<Cell>>& plans) {
    AdgEval R;
    for (auto& kv : plans) R.rids.push_back(kv.first);
    std::sort(R.rids.begin(), R.rids.end());
    int Rn = (int)R.rids.size();
    std::vector<std::vector<Action>> A(Rn);
    std::vector<std::vector<double>> D(Rn);
    for (int a = 0; a < Rn; a++) {
        auto steps = process_agent_actions(plans.at(R.rids[a]));
        A[a] = process_actions(steps);
        D[a] = assign_durations(A[a]);
        for (auto& ac : A[a]) { if (ac.type == 'M') R.n_move++; else R.n_rot++; }
    }
    auto edges = build_type2_edges(A);
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> incoming;
    for (auto& e : edges) incoming[{e.tr, e.ti}].push_back({e.fr, e.fi});

    std::vector<std::unordered_map<int, double>> memo(Rn);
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

    double sum_c = 0.0;
    R.per_c.assign(Rn, 0.0);
    R.freeflow.assign(Rn, 0.0);
    for (int a = 0; a < Rn; a++) {
        double c = 0.0;
        for (int idx = 0; idx < (int)A[a].size(); idx++) c = std::max(c, nf(a, idx));
        R.per_c[a] = c;
        for (double d : D[a]) R.freeflow[a] += d;
        sum_c += c;
        R.makespan = std::max(R.makespan, c);
    }
    R.aet = Rn ? sum_c / Rn : 0.0;

    std::vector<std::vector<Cell>> paths;
    for (int a = 0; a < Rn; a++) paths.push_back(plans.at(R.rids[a]));
    R.n_coll = count_collisions(paths);
    int n_cycle = 0;
    R.acyclic = is_acyclic(A, edges, n_cycle);
    R.valid = (R.n_coll == 0 && R.acyclic);
    R.n_type2 = edges.size();
    R.n_robots = Rn;
    return R;
}

}  // namespace adg
