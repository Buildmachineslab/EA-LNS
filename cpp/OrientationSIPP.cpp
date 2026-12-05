// OrientationSIPP.cpp -- Turn-aware Safe Interval Path Planning for EA-LNS.
#include "OrientationSIPP.h"
#include <queue>

// cell-delta -> heading 0=E(+1) 1=S(+cols) 2=W(-1) 3=N(-cols); -1 if not 4-adjacent.
int OrientationSIPP::moveDir(int from, int to) const {
    const int cols = instance.num_of_cols;
    const int d = to - from;
    if (d == 1)     return 0;
    if (d == cols)  return 1;
    if (d == -1)    return 2;
    if (d == -cols) return 3;
    return -1;
}

// --- Path scoring helpers (scoring only, no search) ---
int OrientationSIPP::turnCount(const Path& path) const {
    int turns = 0, heading = start_heading;
    for (size_t i = 1; i < path.size(); i++) {
        const int from = path[i - 1].location, to = path[i].location;
        if (from == to) continue;                 // wait: heading unchanged
        const int d = moveDir(from, to);
        if (d < 0) continue;
        if (d != heading) turns++;
        heading = d;
    }
    return turns;
}

double OrientationSIPP::costPath(const Path& path) const {
    double g = 0.0;
    int heading = start_heading;
    for (size_t i = 1; i < path.size(); i++) {
        const int from = path[i - 1].location, to = path[i].location;
        if (from == to) { g += wait_step_cost; continue; }
        const int d = moveDir(from, to);
        g += kino::turn_time(kino::angle_between(heading, d)) + move_cell_cost;
        heading = d;
    }
    return g;
}

// --- the search: time-expanded A* on (cell, timestep, heading) minimizing g_exec ---
Path OrientationSIPP::runExecAStar(const ConstraintTable& ct) {
    reset();
    Path path;
    const int goal = goal_location, startL = start_location;
    const int holding = ct.getHoldingTime(goal, ct.length_min);
    long long horizon = ct.length_max;
    const long long practical = (long long)ct.getMaxTimestep() + instance.map_size + 1;
    if (horizon > practical) horizon = practical;

    if (ct.constrained((size_t)startL, 0)) return path;   // start blocked

    boost::heap::pairing_heap<OSIPPNode*, boost::heap::compare<OSIPPNode::compare_node> > open;
    boost::unordered_map<long long, double> best_g;
    vector<OSIPPNode*> garbage;
    auto makeKey = [&](int t, int loc, int h) -> long long {
        return ((long long)t * instance.map_size + loc) * 4 + h;
    };

    auto* start = new OSIPPNode(startL, 0, start_heading, 0.0, hManhattan(startL), nullptr);
    garbage.push_back(start);
    start->open_handle = open.push(start);
    start->in_openlist = true;
    best_g[makeKey(0, startL, start_heading)] = 0.0;

    OSIPPNode* goalNode = nullptr;
    while (!open.empty()) {
        OSIPPNode* curr = open.top();
        open.pop();
        curr->in_openlist = false;
        const long long ck = makeKey(curr->timestep, curr->location, curr->heading);
        auto cit = best_g.find(ck);
        if (cit != best_g.end() && curr->g_exec > cit->second + 1e-9) continue;  // stale
        num_expanded++;
        if (num_expanded > node_cap) break;     // budget-fairness cap -> abort (returns empty = re-plan fail)

        if (curr->location == goal && curr->timestep >= holding &&
            ct.getFutureNumOfCollisions(goal, curr->timestep) == 0) {
            goalNode = curr;
            break;
        }
        const int nt = curr->timestep + 1;
        if (nt > horizon) continue;

        for (int nb : instance.getNeighbors(curr->location)) {      // moves
            if (ct.constrained((size_t)nb, nt)) continue;
            if (ct.constrained((size_t)curr->location, (size_t)nb, nt)) continue;
            const int d = moveDir(curr->location, nb);
            const double g2 = curr->g_exec +
                              kino::turn_time(kino::angle_between(curr->heading, d)) + move_cell_cost;
            const long long k = makeKey(nt, nb, d);
            auto it = best_g.find(k);
            if (it != best_g.end() && it->second <= g2 + 1e-9) continue;
            best_g[k] = g2;
            auto* nn = new OSIPPNode(nb, nt, d, g2, hManhattan(nb), curr);
            garbage.push_back(nn);
            nn->open_handle = open.push(nn);
            nn->in_openlist = true;
        }
        if (!ct.constrained((size_t)curr->location, nt)) {          // wait
            const double g2 = curr->g_exec + wait_step_cost;
            const long long k = makeKey(nt, curr->location, curr->heading);
            auto it = best_g.find(k);
            if (it == best_g.end() || it->second > g2 + 1e-9) {
                best_g[k] = g2;
                auto* nn = new OSIPPNode(curr->location, nt, curr->heading, g2,
                                         hManhattan(curr->location), curr);
                garbage.push_back(nn);
                nn->open_handle = open.push(nn);
                nn->in_openlist = true;
            }
        }
    }

    if (goalNode != nullptr) {
        path.resize(goalNode->timestep + 1);
        for (const OSIPPNode* c = goalNode; c != nullptr; c = static_cast<const OSIPPNode*>(c->parent))
            path[c->timestep].location = c->location;
    }
    for (auto* n : garbage) delete n;
    return path;
}

Path OrientationSIPP::findPath(const ConstraintTable& constraint_table) {
    return runExecAStar(constraint_table);
}

pair<Path, int> OrientationSIPP::findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
        const vector<Path*>& paths, int agent, int lowerbound, double w) {
    this->w = w;
    ConstraintTable ct(initial_constraints);
    ct.insert2CT(node, agent);
    // v1: frozen fleet as HARD constraints (collision-free repair of a collision-free incumbent).
    // NOTE: this is hard-constraint (not LNS2 soft-CAT) semantics; reconciled at M2 integration.
    for (size_t k = 0; k < paths.size(); k++) {
        if ((int)k == agent || paths[k] == nullptr || paths[k]->empty()) continue;
        ct.insert2CT(*paths[k]);
    }
    Path path = runExecAStar(ct);
    return {path, lowerbound};
}

Path OrientationSIPP::findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
        const vector<Path*>& paths, int agent, int lowerbound) {
    return findSuboptimalPath(node, initial_constraints, paths, agent, lowerbound, 1.0).first;
}

// Plain time-expanded A* on cells (ignores heading) -> earliest collision-free arrival
// timestep. For LNS travel-time heuristics; mirrors SIPP::getTravelTime semantics.
int OrientationSIPP::getTravelTime(int start, int end, const ConstraintTable& ct, int upper_bound) {
    reset();
    const int static_t = ct.getMaxTimestep();
    struct PQItem {
        int f, g, loc, t;
        bool operator<(const PQItem& o) const { return f > o.f; }   // std::priority_queue -> min-f on top
    };
    std::priority_queue<PQItem> pq;
    boost::unordered_map<long long, int> visited;
    const int h0 = compute_heuristic(start, end);
    pq.push({h0, 0, start, 0});
    while (!pq.empty()) {
        const PQItem cur = pq.top();
        pq.pop();
        if (cur.loc == end) return cur.g;
        const long long key = (long long)cur.loc * (static_t + 2) + std::min(cur.t, static_t + 1);
        auto it = visited.find(key);
        if (it != visited.end() && it->second <= cur.g) continue;
        visited[key] = cur.g;
        list<int> nbs = instance.getNeighbors(cur.loc);
        nbs.push_back(cur.loc);                         // wait in place
        for (int nb : nbs) {
            int nt = cur.t + 1;
            if (static_t <= cur.t) {                    // everything static after static_t
                if (nb == cur.loc) continue;
                nt = cur.t;
            }
            if (ct.constrained((size_t)nb, nt)) continue;
            if (ct.constrained((size_t)cur.loc, (size_t)nb, nt)) continue;
            const int ng = cur.g + 1;
            const int nh = compute_heuristic(nb, end);
            if (ng + nh >= upper_bound) continue;
            pq.push({ng + nh, ng, nb, nt});
        }
    }
    return MAX_TIMESTEP;
}
