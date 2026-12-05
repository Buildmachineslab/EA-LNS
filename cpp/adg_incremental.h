// adg_incremental.h â€” INCREMENTAL AET objective (the C3 scale lever, lever #1).
//
// The profile (PROFILE_RESULTS.md) showed the per-iteration objective is the scaling wall:
// build_type2_edges is O(N^2 * L^2), rebuilt EVERY iteration (~1 s/eval at warehouse N=200).
// But an LNS iteration changes only k (=8) agents. This evaluator keeps the base plan's
// Type-2 edges and, for a trial that re-routes a set `changed`, recomputes ONLY the edges
// touching `changed` (every pair with >=1 changed endpoint), keeping all unchanged-unchanged
// edges -> O(N^2*L^2) -> ~O(k*N*L^2).
//
// CORRECTNESS: it reuses adg_cost_core's pairwise_type2_edges + completion_from, so the trial
// AET is computed by the SAME code as the full rebuild. The ONLY incremental-specific logic is
// "keep unchanged-unchanged edges, recompute touched pairs" -> verified bit-for-bit against
// adg_evaluate by test_adg_incremental.cpp (the load-bearing parity gate).
#pragma once
#include "adg_cost_core.h"
#include <map>
#include <vector>
#include <unordered_map>
#include <algorithm>

namespace adg {

class IncrementalAET {
public:
    int R = 0;
    std::vector<int> rids;                       // index a -> agent id (sorted)
    std::unordered_map<int, int> rid2idx;
    std::vector<std::vector<Action>> A;          // base actions per index
    std::vector<std::vector<double>> D;          // base durations per index
    std::vector<Edge> base_edges;                // base Type-2 edge set

    // Full O(N^2 L^2) init from the current accepted plan.
    void set_base(const std::map<int, std::vector<Cell>>& plans) {
        rids.clear();
        for (auto& kv : plans) rids.push_back(kv.first);
        std::sort(rids.begin(), rids.end());
        R = (int)rids.size();
        rid2idx.clear();
        for (int a = 0; a < R; a++) rid2idx[rids[a]] = a;
        A.assign(R, {});
        D.assign(R, {});
        for (int a = 0; a < R; a++) {
            auto steps = process_agent_actions(plans.at(rids[a]));
            A[a] = process_actions(steps);
            D[a] = assign_durations(A[a]);
        }
        base_edges = build_type2_edges(A);
    }

    double base_aet() const {
        std::vector<double> pc, ff; double aet, mk; bool ac;
        completion_from(A, D, base_edges, pc, ff, aet, mk, ac);
        return aet;
    }

    // per-agent AET-delay (C_i - freeflow_i) of the CURRENT base -> the C2 "delay" selection
    // signal. O(V+E) (one DP on the base), called only on accepts. {rid -> delay}.
    void base_per_agent_delay(std::map<int, double>& delay) const {
        std::vector<double> pc, ff; double aet, mk; bool ac;
        completion_from(A, D, base_edges, pc, ff, aet, mk, ac);
        delay.clear();
        for (int a = 0; a < R; a++) delay[rids[a]] = pc[a] - ff[a];
    }

    // Build the trial edge set (kept unchanged-unchanged + recomputed touched) into `edges`,
    // and the trial actions/durations into tA/tD. `changed` = rids being re-routed.
    void build_trial(const std::vector<int>& changed,
                     const std::map<int, std::vector<Cell>>& changed_cells,
                     std::vector<std::vector<Action>>& tA, std::vector<std::vector<double>>& tD,
                     std::vector<Edge>& edges) const {
        std::vector<char> isChanged(R, 0);
        std::vector<int> cidx;
        for (int rid : changed) {
            auto it = rid2idx.find(rid);
            if (it == rid2idx.end()) continue;
            isChanged[it->second] = 1;
            cidx.push_back(it->second);
        }
        tA = A;                                   // O(N*L) copy; negligible vs the edge work
        tD = D;
        for (int rid : changed) {
            int a = rid2idx.at(rid);
            auto steps = process_agent_actions(changed_cells.at(rid));
            tA[a] = process_actions(steps);
            tD[a] = assign_durations(tA[a]);
        }
        edges.clear();
        edges.reserve(base_edges.size());
        for (auto& e : base_edges)                // keep edges with NO changed endpoint
            if (!isChanged[e.fr] && !isChanged[e.tr]) edges.push_back(e);
        for (int ci : cidx)                        // recompute every pair touching a changed agent
            for (int b = 0; b < R; b++) {
                if (b == ci) continue;
                if (isChanged[b] && b < ci) continue;     // dedup both-changed pairs (handle once at min idx)
                int i = std::min(ci, b), k = std::max(ci, b);
                pairwise_type2_edges(i, k, tA, edges);
            }
    }

    // Evaluate a trial WITHOUT mutating the base. Returns AET; sets `acyclic`. O(k*N*L^2).
    double eval_trial(const std::vector<int>& changed,
                      const std::map<int, std::vector<Cell>>& changed_cells, bool& acyclic) {
        std::vector<std::vector<Action>> tA;
        std::vector<std::vector<double>> tD;
        std::vector<Edge> edges;
        build_trial(changed, changed_cells, tA, tD, edges);
        std::vector<double> pc, ff; double aet, mk;
        completion_from(tA, tD, edges, pc, ff, aet, mk, acyclic);
        return aet;
    }

    // Accept a trial: make it the new base (so the next iteration is incremental from here).
    void commit(const std::vector<int>& changed,
                const std::map<int, std::vector<Cell>>& changed_cells) {
        std::vector<std::vector<Action>> tA;
        std::vector<std::vector<double>> tD;
        std::vector<Edge> edges;
        build_trial(changed, changed_cells, tA, tD, edges);
        A = std::move(tA);
        D = std::move(tD);
        base_edges = std::move(edges);
    }
};

}  // namespace adg
