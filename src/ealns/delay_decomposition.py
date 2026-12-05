#!/usr/bin/env python3
"""Additive mechanism decomposition of analytical ADG execution time.

Splits each robot's completion time additively using the analytical
`adg_surrogate` internals (so the split is provably consistent with the optimisation
objective, not a re-derivation):

    C_i  =  travel_i  +  turn_i  +  coupling_i
    freeflow_i = travel_i + turn_i = sum of robot i's OWN action durations (its Type-1
                 chain, no Type-2 edges) = its completion time if it never waited for anyone
    coupling_i = C_i - freeflow_i  >= 0  = ALL Type-2-induced inter-robot delay

In this ADG surrogate a discrete "wait" is NOT an action with its own duration -- it
manifests entirely as a Type-2 precedence that pushes a node's start later. So there is
NO separate freeflow-wait term; all waiting is `coupling`. Hence:

    AET = mean(travel) + mean(turn) + mean(coupling)
    dAET = d(travel) + d(turn) + d(coupling)      (exact, sums to the total)

`d(turn)` (+ d(travel)) = the SINGLE-AGENT lever a cheap rotation planner could also get;
`d(coupling)` = the AT-SCALE lever only re-routing that changes the Type-2 structure
reduces -- the novel, scalable-LNS contribution. The negative control (sparse map) must
show d(coupling) ~ 0; treatment/positive-control must show d(coupling) > 0. 

NOTE: coupling_i is exactly the C2 "AET-delay" selection signal (C_i - freeflow_i) ->
internal consistency between the decomposition and the planner's neighborhood selection.


Usage: mechanism_decompose.py <smart_plan.txt> [<smart_plan2.txt>] [flip]
       one file  -> print the decomposition + verify the identities
       two files -> print the dAET decomposition (inc -> rep) + per-agent dC_i
"""
from __future__ import annotations
import os, sys

try:
    from . import adg_estimator as S
except ImportError:
    import adg_estimator as S

_EPS = 1e-6


def decompose(plans_cells, flip_coord=False):
    """Exact per-robot {C, freeflow, travel, turn, coupling} + fleet aggregates.
    Uses default durations (mid_turn_settle=0.0, no interruption charge)."""
    plans_actions = {}
    durs = {}
    travel = {}
    turn = {}
    for rid, cells in plans_cells.items():
        steps = S.process_agent_actions(cells, flip_coord)
        acts = S.process_actions(steps, flip_coord)
        d = S.assign_durations(acts, 0.0)
        plans_actions[rid] = acts
        durs[rid] = d
        travel[rid] = sum(d[i] for i, a in enumerate(acts) if a["type"] == "M")
        turn[rid] = sum(d[i] for i, a in enumerate(acts) if a["type"] == "T")

    edges = S.build_type2_edges(plans_actions)
    incoming = {}
    for (fr, fi, tr, ti) in edges:
        incoming.setdefault((tr, ti), []).append((fr, fi))
    per_robot, _ = S._longest_path(plans_actions, durs, incoming, None)  # coupled C_i

    rob = {}
    for rid in plans_cells:
        C = per_robot.get(rid, 0.0)
        ff = travel[rid] + turn[rid]
        coup = C - ff
        # --- exact-identity guards (the whole point of this module) ---
        assert abs((travel[rid] + turn[rid]) - ff) < _EPS, f"freeflow split rid={rid}"
        assert abs((ff + coup) - C) < _EPS, f"C split rid={rid}"
        assert coup >= -_EPS, f"negative coupling rid={rid}: {coup}"
        rob[rid] = dict(C=C, freeflow=ff, travel=travel[rid], turn=turn[rid],
                        coupling=max(coup, 0.0))

    n = len(rob) or 1
    agg = dict(
        n=len(rob),
        aet=sum(r["C"] for r in rob.values()) / n,
        mean_freeflow=sum(r["freeflow"] for r in rob.values()) / n,
        mean_travel=sum(r["travel"] for r in rob.values()) / n,
        mean_turn=sum(r["turn"] for r in rob.values()) / n,
        mean_coupling=sum(r["coupling"] for r in rob.values()) / n,
        per_robot=rob,
    )
    # aggregate identity + cross-check vs the validated objective
    assert abs(agg["mean_travel"] + agg["mean_turn"] + agg["mean_coupling"] - agg["aet"]) < _EPS
    return agg


def decompose_file(smart_plan_path, flip_coord=False):
    agg = decompose(S.parse_path_file(smart_plan_path), flip_coord)
    # cross-check against adg_estimator AET
    _, aet_ref, _, _ = S.aet_from_path_file(smart_plan_path, flip_coord)
    assert abs(agg["aet"] - aet_ref) < 1e-4, f"AET mismatch {agg['aet']} vs {aet_ref}"
    return agg


def delta(inc_smart_path, rep_smart_path, flip_coord=False):
    """dAET decomposition of (incumbent -> repaired). Positive d = improvement (time saved).
    Asserts d_travel + d_turn + d_coupling == d_aet exactly."""
    a = decompose_file(inc_smart_path, flip_coord)
    b = decompose_file(rep_smart_path, flip_coord)
    d_aet = a["aet"] - b["aet"]
    d_travel = a["mean_travel"] - b["mean_travel"]
    d_turn = a["mean_turn"] - b["mean_turn"]
    d_coupling = a["mean_coupling"] - b["mean_coupling"]
    assert abs((d_travel + d_turn + d_coupling) - d_aet) < _EPS, "delta split"

    ra, rb = a["per_robot"], b["per_robot"]
    ids = sorted(set(ra) | set(rb))
    per_agent_dC = {i: ra.get(i, {}).get("C", 0.0) - rb.get(i, {}).get("C", 0.0) for i in ids}
    dvals = list(per_agent_dC.values())
    frac_coupling = (d_coupling / d_aet) if abs(d_aet) > _EPS else 0.0
    return dict(
        d_aet=d_aet, d_travel=d_travel, d_turn=d_turn, d_coupling=d_coupling,
        frac_coupling=frac_coupling,
        n_better=sum(1 for v in dvals if v > _EPS),
        n_worse=sum(1 for v in dvals if v < -_EPS),
        n_same=sum(1 for v in dvals if abs(v) <= _EPS),
        per_agent_dC=per_agent_dC,
        inc=dict(aet=a["aet"], travel=a["mean_travel"], turn=a["mean_turn"], coupling=a["mean_coupling"]),
        rep=dict(aet=b["aet"], travel=b["mean_travel"], turn=b["mean_turn"], coupling=b["mean_coupling"]),
    )


def _fmt(agg):
    return (f"AET={agg['aet']:.3f}  travel={agg['mean_travel']:.3f}  turn={agg['mean_turn']:.3f}  "
            f"coupling={agg['mean_coupling']:.3f}  (freeflow={agg['mean_freeflow']:.3f}, N={agg['n']})")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "1"]
    flip = "1" in sys.argv[1:]
    if not args:
        sys.exit("usage: mechanism_decompose.py <smart_plan.txt> [<smart_plan2.txt>] [flip]")
    if len(args) == 1:
        agg = decompose_file(args[0], flip)
        print(f"file={args[0]} flip={flip}")
        print(_fmt(agg))
        print("identities OK (travel+turn+coupling == AET == validated objective)")
    else:
        d = delta(args[0], args[1], flip)
        print(f"INC {args[0]}\n  {_fmt(decompose_file(args[0], flip))}")
        print(f"REP {args[1]}\n  {_fmt(decompose_file(args[1], flip))}")
        print(f"\ndAET={d['d_aet']:+.3f}  =  d_travel {d['d_travel']:+.3f}  +  "
              f"d_turn {d['d_turn']:+.3f}  +  d_coupling {d['d_coupling']:+.3f}")
        print(f"coupling share of dAET = {100*d['frac_coupling']:.1f}%   "
              f"(turn+travel share = {100*(1-d['frac_coupling']):.1f}%)")
        print(f"per-agent: {d['n_better']} better / {d['n_worse']} worse / {d['n_same']} same")
        print("delta identity OK (d_travel + d_turn + d_coupling == dAET)")
