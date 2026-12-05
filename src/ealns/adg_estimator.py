"""Analytical ADG completion-time estimator from a SMART MAPF plan.

Replicates SMART's path->action parsing (server/src/parser.cpp) and ADG
construction (server/src/ADG.cpp), then weights actions with the matched
kinodynamic durations (kinodynamics.py) and computes per-robot completion times
by a longest-path DP over (Type-1 chain + Type-2 precedence) edges.

OBJECTIVE (corrected): AET = mean per-robot completion time = (1/N) * sum_i C_i,
NOT the global makespan (= max_i C_i). Both are returned; AET is the primary.

Single-robot: no Type-2 edges -> C = sum of chain durations (validated exact vs SMART).
Multi-robot: Type-2 adds cross-robot waits (longest path). The merged-run timing is
split per half-cell node via dist_time(); when a Type-2 wait interrupts a run mid-motion
this is a documented analytical approximation.
"""
from __future__ import annotations
import sys, math
try:
    from .kinodynamics import move_time, turn_time, dist_time, angle_between
except ImportError:
    from kinodynamics import move_time, turn_time, dist_time, angle_between


def get_orientation(x1, y1, x2, y2):
    if x1 == x2 and y1 == y2:
        return -1
    if x2 == x1:
        return 1 if y2 > y1 else 3      # North / South
    if y2 == y1:
        return 2 if x2 > x1 else 0      # East / West
    raise ValueError("non-adjacent move (invalid orient)")


def parse_path_file(path):
    plans = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line.startswith("Agent"):
                continue
            head, rest = line.split(":", 1)
            rid = int(head.split()[1])
            cells = []
            for tok in rest.split("->"):
                tok = tok.strip()
                if not tok:
                    continue
                tok = tok.strip("()")
                parts = tok.split(",")
                cells.append((int(parts[0]), int(parts[1])))
            plans[rid] = cells
    return plans


def process_agent_actions(points, flip_coord=False):
    """Replicates parser.cpp::processAgentActions -> list of steps (x,y,orient,time)."""
    steps = []
    current = 0
    t = 0.0
    for i, (x, y) in enumerate(points):
        if i == 0:
            steps.append((x, y, current, t))
        else:
            px, py = points[i - 1]
            needed = get_orientation(px, py, x, y)
            if not flip_coord:
                needed = 3 - needed
            if needed == -1 or needed == 4:
                needed = current
            if needed != current:
                steps.append((px, py, needed, t))
                current = needed
            t += 1
            steps.append((x, y, current, t))
    return steps


def process_actions(steps, flip_coord=False):
    """Replicates parser.cpp::processActions -> list of action dicts.

    Move actions are split into two half-cell nodes (safe-stop). A trailing Turn
    on the final transition is dropped (as SMART does).
    """
    actions = []
    nid = 0
    n = len(steps)
    for j in range(1, n):
        if flip_coord:
            px, py = steps[j - 1][1], steps[j - 1][0]
            cx, cy = steps[j][1], steps[j][0]
        else:
            px, py = steps[j - 1][0], steps[j - 1][1]
            cx, cy = steps[j][0], steps[j][1]
        prev_o, cur_o = steps[j - 1][2], steps[j][2]
        time = steps[j - 1][3]
        same_pos = (px == cx and py == cy)
        if same_pos and prev_o != cur_o:
            if j == n - 1:                 # drop trailing turn (parser behaviour)
                continue
            actions.append({"type": "T", "start": (px, py), "goal": (cx, cy),
                            "time": time, "prev_o": prev_o, "cur_o": cur_o, "nodeID": nid})
            nid += 1
        elif (not same_pos) and prev_o == cur_o:
            mx, my = (px + cx) / 2.0, (py + cy) / 2.0
            actions.append({"type": "M", "start": (px, py), "goal": (mx, my),
                            "time": time, "orient": cur_o, "nodeID": nid})
            actions.append({"type": "M", "start": (mx, my), "goal": (cx, cy),
                            "time": time, "orient": cur_o, "nodeID": nid + 1})
            nid += 2
        elif same_pos and prev_o == cur_o:
            continue
        else:
            raise ValueError("invalid action case (diagonal?)")
    return actions


def _turn_dur(actions, idx, mid_turn_settle):
    """Turn-action duration. A MID-PATH turn (a 'M' immediately before AND after)
    overlaps its angular-PID settle with the decel of the incoming run and the
    accel of the outgoing run, so it executes ~`mid_turn_settle` s cheaper than an
    isolated turn (optional mid-path turn overlap discount;
    ... decel/settle overlap'). mid_turn_settle=0.0 reproduces the isolated turn_time."""
    a = actions[idx]
    base = turn_time(angle_between(a["prev_o"], a["cur_o"]))
    if (mid_turn_settle and 0 < idx < len(actions) - 1
            and actions[idx - 1]["type"] == "M" and actions[idx + 1]["type"] == "M"):
        return max(base - mid_turn_settle, 0.1)
    return base


def assign_durations(actions, mid_turn_settle=0.0):
    """Assign each action a duration. Merge maximal consecutive 'M' runs and split
    each run's move_time across its half-cell nodes via dist_time(). mid_turn_settle=0.0
    (default) uses the standard analytical ADG timing model."""
    durs = [0.0] * len(actions)
    i = 0
    while i < len(actions):
        if actions[i]["type"] == "T":
            durs[i] = _turn_dur(actions, i, mid_turn_settle)
            i += 1
        else:
            # maximal run of consecutive M nodes
            j = i
            while j < len(actions) and actions[j]["type"] == "M":
                j += 1
            run = list(range(i, j))
            h = len(run)                       # half-cell count
            L = 0.5 * h                         # metres
            prev_tau = 0.0
            for idx, a in enumerate(run, start=1):
                tau = dist_time(0.5 * idx, L)
                durs[a] = tau - prev_tau
                prev_tau = tau
            i = j
    return durs


def build_type2_edges(plans_actions):
    """Replicates ADG.cpp Type-2 construction. plans_actions: dict rid -> actions.
    Returns list of (from_rid, from_idx, to_rid, to_idx)."""
    rids = sorted(plans_actions)
    edges = []
    for a_pos in range(len(rids)):
        i = rids[a_pos]
        Ai = plans_actions[i]
        for j_idx, aj in enumerate(Ai):
            for b_pos in range(a_pos + 1, len(rids)):
                k = rids[b_pos]
                Ak = plans_actions[k]
                for l_idx, al in enumerate(Ak):
                    if aj["start"] == al["goal"] and aj["time"] <= al["time"]:
                        edges.append((i, j_idx, k, l_idx))      # i finishes before k starts
                    elif al["start"] == aj["goal"] and al["time"] <= aj["time"]:
                        edges.append((k, l_idx, i, j_idx))
    return edges


_STOP_EPS = 1e-9


def run_durations(h, stop_set):
    """Durations for the h half-cell nodes of a straight run, given `stop_set`
    (positions k in 1..h-1 after which the robot comes to a full rest before
    continuing). Each maximal sub-run between stops is timed as its own rest-to-rest
    accel-cruise-decel motion (via dist_time), so a forced mid-run stop is charged
    its decel-to-rest + accel-from-rest. An EMPTY stop_set reproduces the single
    smooth run exactly (== assign_durations's M-run timing)."""
    L = 0.5 * h
    bps = sorted({0.0, L} | {0.5 * k for k in stop_set})   # sub-run breakpoints (m)
    durs = [0.0] * h
    for k in range(1, h + 1):
        d = 0.5 * k                                        # cumulative distance at node k
        b_lo = max(b for b in bps if b < d)                # start of this node's sub-run
        b_hi = min(b for b in bps if b >= d)               # end of this node's sub-run
        ell = b_hi - b_lo                                  # sub-run length (rest-to-rest)
        local_prev = max(0.5 * (k - 1), b_lo)              # previous node within this sub-run
        durs[k - 1] = dist_time(d - b_lo, ell) - dist_time(local_prev - b_lo, ell)
    return durs


def _run_layout(acts):
    """Per-action run metadata. meta[idx] = None for a 'T', else (run_key, k, h) with
    run_key = the run's first action index, k = 1..h position, h = run length.
    run_nodes: run_key -> ordered list of action indices in the run."""
    meta = [None] * len(acts)
    run_nodes = {}
    i = 0
    while i < len(acts):
        if acts[i]["type"] == "T":
            i += 1
            continue
        j = i
        while j < len(acts) and acts[j]["type"] == "M":
            j += 1
        run_nodes[i] = list(range(i, j))
        for k, idx in enumerate(range(i, j), start=1):
            meta[idx] = (i, k, j - i)
        i = j
    return meta, run_nodes


def _longest_path(plans_actions, durs, incoming, meta):
    """Longest-path DP over Type-1 chain + Type-2 precedence. Returns
    (per_robot, new_stops). If `meta` is given, also flags forced mid-run waits:
    a moving node (k>=2) whose imposed start exceeds its Type-1 predecessor's finish
    must first decelerate to rest -> a stop after node k-1. new_stops:
    rid -> {run_key: set(k_stop)}."""
    finish = {}
    new_stops = {}

    def nf(rid, idx):
        key = (rid, idx)
        if key in finish:
            return finish[key]
        finish[key] = 0.0                              # acyclic-ADG cycle guard
        t1 = nf(rid, idx - 1) if idx > 0 else 0.0      # Type-1 (in-agent) predecessor
        t2 = 0.0
        for (fr, fi) in incoming.get(key, ()):         # Type-2 (cross-agent) predecessors
            f = nf(fr, fi)
            if f > t2:
                t2 = f
        start = t1 if t1 >= t2 else t2
        if meta is not None:
            m = meta[rid][idx]
            if m is not None and m[1] >= 2 and start > t1 + _STOP_EPS:
                new_stops.setdefault(rid, {}).setdefault(m[0], set()).add(m[1] - 1)
        f = start + durs[rid][idx]
        finish[key] = f
        return f

    per_robot = {}
    for rid, acts in plans_actions.items():
        per_robot[rid] = max((nf(rid, i) for i in range(len(acts))), default=0.0)
    return per_robot, new_stops


def compute_completion_times(plans_cells, flip_coord=False, charge_interruptions=False,
                             mid_turn_settle=0.0, max_iter=200):
    """Returns (per_robot_completion: dict, aet, makespan, stats).

    DEFAULT (charge_interruptions=False, mid_turn_settle=0.0) uses the standard
    surrogate (Spearman 0.9995, within-instance decision concordance 100%).

    charge_interruptions=True: re-segments straight runs at forced mid-run stops
    (decel+accel charged), iterating the longest-path DP to a fixpoint -- the
    optional interruption penalty (disabled by default;
    2026-06-17): it OVERSHOOTS badly (charges a full stop-and-go at every Type-2 wait;
    abs bias +5% -> +8.5% on the bank, +0.2% -> +17% on coupled plans, concordance
    100% -> 95.7%). SMART does not fully stop-and-go at every interaction. Kept OFF as a
    documented negative result. ** Do not enable as the objective.

    mid_turn_settle (s): optional discount on mid-path turns.
    Bank-validated as the ONLY real residual fix -- cuts abs bias +5.06% -> +0.62% with
    concordance UNCHANGED at 100% (it doesn't alter any ranking decision -> it's absolute
    calibration). Default is 0.0."""
    plans_actions = {}
    for rid, cells in plans_cells.items():
        steps = process_agent_actions(cells, flip_coord)
        plans_actions[rid] = process_actions(steps, flip_coord)

    edges = build_type2_edges(plans_actions)
    incoming = {}
    for (fr, fi, tr, ti) in edges:
        incoming.setdefault((tr, ti), []).append((fr, fi))

    if not charge_interruptions:
        durs = {rid: assign_durations(acts, mid_turn_settle)
                for rid, acts in plans_actions.items()}
        per_robot, _ = _longest_path(plans_actions, durs, incoming, None)
        n_stops, n_iter = 0, 1
    else:
        layout = {rid: _run_layout(acts) for rid, acts in plans_actions.items()}
        meta = {rid: layout[rid][0] for rid in plans_actions}
        run_nodes = {rid: layout[rid][1] for rid in plans_actions}
        stops = {rid: {} for rid in plans_actions}        # rid -> {run_key: set(k)}
        n_iter = 0
        while True:
            n_iter += 1
            durs = {}
            for rid, acts in plans_actions.items():
                d = [0.0] * len(acts)
                for idx, a in enumerate(acts):
                    if a["type"] == "T":
                        d[idx] = _turn_dur(acts, idx, mid_turn_settle)
                for run_key, nodes in run_nodes[rid].items():
                    rd = run_durations(len(nodes), stops[rid].get(run_key, set()))
                    for pos, idx in enumerate(nodes):
                        d[idx] = rd[pos]
                durs[rid] = d
            per_robot, new_stops = _longest_path(plans_actions, durs, incoming, meta)
            changed = False
            for rid, rk_ks in new_stops.items():
                for run_key, ks in rk_ks.items():
                    cur = stops[rid].setdefault(run_key, set())
                    before = len(cur)
                    cur.update(ks)
                    if len(cur) != before:
                        changed = True
            if not changed or n_iter >= max_iter:
                break
        n_stops = sum(len(s) for rid in stops for s in stops[rid].values())

    N = len(per_robot)
    cs = list(per_robot.values())
    aet = sum(cs) / N if N else 0.0
    makespan = max(cs) if cs else 0.0
    stats = {"n_robots": N, "n_type2_edges": len(edges),
             "n_move": sum(sum(1 for a in acts if a["type"] == "M") for acts in plans_actions.values()),
             "n_rotate": sum(sum(1 for a in acts if a["type"] == "T") for acts in plans_actions.values()),
             "n_forced_stops": n_stops, "n_iter": n_iter}
    return per_robot, aet, makespan, stats


def aet_from_path_file(path, flip_coord=False, charge_interruptions=False, mid_turn_settle=0.0):
    plans = parse_path_file(path)
    return compute_completion_times(plans, flip_coord, charge_interruptions, mid_turn_settle)


if __name__ == "__main__":
    pf = sys.argv[1] if len(sys.argv) > 1 else "example_paths_xy.txt"
    flip = (len(sys.argv) > 2 and sys.argv[2] == "1")
    per_robot, aet, makespan, stats = aet_from_path_file(pf, flip)
    print(f"file={pf} flip={flip}")
    print(f"stats={stats}")
    print(f"analytical AET (mean per-robot completion) = {aet:.3f} s")
    print(f"analytical makespan (max per-robot)        = {makespan:.3f} s")
