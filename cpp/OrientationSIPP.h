// OrientationSIPP.h -- Turn-aware Safe Interval Path Planning for EA-LNS.
//
// Time-expanded A* on (cell, timestep, heading) minimizing kinodynamic EXECUTION time
//   g_exec = SUM turn_time(angle)  [EXACT]
//          + SUM 0.5 per move-cell  [constant cruise CELL/V_MAX]
//          + SUM 0.5 per wait-step
// Turns (2.0 each) dominate moves/waits (0.5) => a TURN-MINIMIZING proposer. v1 does NOT
// replicate the surrogate's concave run-merging or the interruption penalty (ruling #2);
// those live in the global ADG objective.
// search-cost <-> surrogate divergence; escalate to run_len-in-state (v1.1) only if it mis-ranks.
//
// Plans ONE agent against the FROZEN fleet via HARD constraints (ConstraintTable). The state
// is Markovian under the constant-cruise cost => a standard A* closed set on (cell,timestep,
// heading) is exact (no Pareto / no run_len). Exact-but-slow per ruling #4: correct first, scale later.
#pragma once
#include "SingleAgentSolver.h"
#include "ConstraintTable.h"
#include "kinodynamics.h"
#include <boost/heap/pairing_heap.hpp>
#include <boost/unordered_map.hpp>

// Heading encoding by cell-delta: 0=E(+1), 1=S(+cols), 2=W(-1), 3=N(-cols).
// kino::angle_between works directly (adjacent enums = 90 deg, opposite = 180 deg).

class OSIPPNode : public LLNode {
public:
    int heading;       // 0..3 direction of the last move (see encoding above)
    double g_exec;     // execution time so far (the objective)
    double h_exec;     // admissible execution-time-to-go
    inline double getFExec() const { return g_exec + h_exec; }

    // min-heap on f_exec; tie-break toward larger g_exec (closer to goal)
    struct compare_node {
        bool operator()(const OSIPPNode* a, const OSIPPNode* b) const {  // true if a > b (min-heap)
            const double fa = a->g_exec + a->h_exec, fb = b->g_exec + b->h_exec;
            if (std::fabs(fa - fb) > 1e-9) return fa > fb;
            return a->g_exec < b->g_exec;
        }
    };
    typedef boost::heap::pairing_heap<OSIPPNode*, boost::heap::compare<compare_node> >::handle_type open_handle_t;
    open_handle_t open_handle;
    bool in_openlist = false;

    OSIPPNode() : LLNode(), heading(-1), g_exec(0.0), h_exec(0.0) {}
    OSIPPNode(int loc, int timestep, int heading_, double g_exec_, double h_exec_, OSIPPNode* parent_)
        : LLNode(loc, 0, 0, parent_, timestep, 0), heading(heading_), g_exec(g_exec_), h_exec(h_exec_) {}
    ~OSIPPNode() = default;
};

class OrientationSIPP : public SingleAgentSolver {
public:
    // Spawn convention: robot faces -y (South), matching SMART.
    // Verified against the Python ADG estimator.
    // Spawn faces -y. Convention chain: lns emits (a,b)=(row,col); lns2smart swaps to
    // SMART (x,y)=(col,row) => y=row => -y = row-decreasing = North = heading 3 (-cols).
    // Confirmed by the reproduction test (turnCount == adg_surrogate n_rotate).
    int start_heading = 3;            // N (-cols) = the -y spawn direction
    double move_cell_cost = kino::CELL / kino::V_MAX;   // 0.5 cruise
    double wait_step_cost = kino::CELL / kino::V_MAX;   // 0.5 per held timestep
    // budget-fairness: abort a search after this many node expansions (deterministic ->
    // reproducible). Bounds the rare pathological search so the loop respects its wall-clock
    // budget (equal-budget comparison, D2 survey section 2). Default = no cap.
    uint64_t node_cap = (uint64_t)-1;

    OrientationSIPP(const Instance& instance, int agent) : SingleAgentSolver(instance, agent) {}

    // SingleAgentSolver interface
    Path findPath(const ConstraintTable& constraint_table) override;
    Path findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
                         const vector<Path*>& paths, int agent, int lowerbound) override;
    pair<Path, int> findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
                         const vector<Path*>& paths, int agent, int lowerbound, double w) override;
    int getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound) override;
    string getName() const override { return "OrientationSIPP"; }

    // Path scoring helpers (scoring only, no search): execution cost and turn count
    // of an explicit path, used to confirm consistency with adg_surrogate (ruling #2).
    double costPath(const Path& path) const;
    int    turnCount(const Path& path) const;

private:
    Path runExecAStar(const ConstraintTable& ct);
    int  moveDir(int from, int to) const;                 // cell-delta -> heading 0..3 (-1 if not adjacent)
    inline double hManhattan(int loc) const { return my_heuristic[loc] * move_cell_cost; }
};
