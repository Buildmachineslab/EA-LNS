#!/usr/bin/env python3
"""Discrete-MAPF collision check and ADG acyclicity (deadlock) validator.

A plan must be (a) collision-free on the timestep-synchronous discrete grid
(vertex + edge/swap, classic MAPF conflicts, no target conflicts) AND (b) yield an
ACYCLIC ADG before its analytical AET is meaningful. A cyclic ADG = deadlock =
hard error (Hoenig 2019), never a case to time. Reuses adg_surrogate's parser +
ADG (Type-1 chain + Type-2 precedence) construction. Run alongside adg_surrogate.py.

Usage: python3 validator.py <smart_plan.txt> [flip]   (flip=1 -> flip_coord)
"""
from __future__ import annotations
import sys
from collections import deque
try:
    from .adg_estimator import parse_path_file, process_agent_actions, process_actions, build_type2_edges
except ImportError:
    from adg_estimator import parse_path_file, process_agent_actions, process_actions, build_type2_edges


def check_collisions(plans_cells):
    """Classic MAPF vertex + edge(swap) conflicts over each agent's own path span."""
    rids = sorted(plans_cells)
    if not rids:
        return []
    T = max(len(plans_cells[r]) for r in rids)

    def pos(r, t):
        p = plans_cells[r]
        return p[t] if t < len(p) else None      # agent absent after it finishes

    conflicts = []
    for t in range(T):                            # vertex
        seen = {}
        for r in rids:
            c = pos(r, t)
            if c is None:
                continue
            if c in seen:
                conflicts.append(("vertex", t, seen[c], r, c))
            else:
                seen[c] = r
    for t in range(T - 1):                         # edge / swap
        nxt = {}
        for r in rids:
            a, b = pos(r, t), pos(r, t + 1)
            if a is None or b is None or a == b:
                continue
            if (b, a) in nxt:                      # someone went b->a while r went a->b
                conflicts.append(("swap", t, nxt[(b, a)], r, (a, b)))
            nxt[(a, b)] = r
    return conflicts


def check_acyclic(plans_cells, flip_coord=False):
    """Kahn topological sort over the directed ADG. Returns (acyclic, n_nodes_in_cycle)."""
    plans_actions = {}
    for rid, cells in plans_cells.items():
        steps = process_agent_actions(cells, flip_coord)
        plans_actions[rid] = process_actions(steps, flip_coord)
    edges = build_type2_edges(plans_actions)

    indeg, adj, nodes = {}, {}, set()

    def add(n):
        if n not in indeg:
            indeg[n] = 0
            nodes.add(n)

    for rid, acts in plans_actions.items():
        for i in range(len(acts)):
            add((rid, i))
        for i in range(1, len(acts)):              # Type-1 chain
            u, v = (rid, i - 1), (rid, i)
            adj.setdefault(u, []).append(v)
            indeg[v] += 1
    for (fr, fi, tr, ti) in edges:                 # Type-2 precedence
        u, v = (fr, fi), (tr, ti)
        add(u); add(v)
        adj.setdefault(u, []).append(v)
        indeg[v] += 1

    q = deque(n for n in nodes if indeg[n] == 0)
    removed = 0
    while q:
        u = q.popleft()
        removed += 1
        for v in adj.get(u, []):
            indeg[v] -= 1
            if indeg[v] == 0:
                q.append(v)
    n_cycle = len(nodes) - removed
    return (n_cycle == 0), n_cycle


def validate(path, flip_coord=False):
    plans = parse_path_file(path)
    conflicts = check_collisions(plans)
    acyclic, n_cycle = check_acyclic(plans, flip_coord)
    return {"n_agents": len(plans),
            "n_collisions": len(conflicts),
            "collisions_sample": conflicts[:5],
            "acyclic": acyclic,
            "n_cycle_nodes": n_cycle,
            "valid": (len(conflicts) == 0 and acyclic)}


if __name__ == "__main__":
    pf = sys.argv[1] if len(sys.argv) > 1 else "b3_test_plan.txt"
    flip = (len(sys.argv) > 2 and sys.argv[2] == "1")
    print(validate(pf, flip))
