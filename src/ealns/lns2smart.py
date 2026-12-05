#!/usr/bin/env python3
"""A2 converter: MAPF-LNS2 `--outputPaths` -> SMART DISCRETE input format.

MAPF-LNS2 emits:  Agent i:(a,b)->(a,b)->...          (cell pairs, NO timestep)
SMART consumes:   Agent i:(x,y,t)->(x,y,t)->...      (t = sequential step index)

Convention (replicates the validated round-trip `example_paths_xy.txt`):
  lns coords are SWAPPED (a,b)->(b,a) and the running step index t is appended,
  then consumed by SMART at --flip_coord=0 (and adg_surrogate.py flip_coord=False).
  Proof of the swap: lns agent-0 start (16,5) == example agent-0 start (5,16) on
  the same scenario (a deterministic start) -> the two tools use transposed (row,col)
  vs (col,row) conventions; swapping reconciles them at flip_coord=0.

Waits (repeated cells in the lns path) pass through unchanged (same cell, next t).
Usage: python3 lns2smart.py <lns_paths.txt> <smart_plan.txt>
"""
from __future__ import annotations
import sys


def convert(in_path: str, out_path: str) -> int:
    n_agents = 0
    with open(in_path) as fin, open(out_path, "w") as fout:
        for line in fin:
            line = line.strip()
            if not line.startswith("Agent"):
                continue
            head, rest = line.split(":", 1)
            cells = []
            for tok in rest.split("->"):
                tok = tok.strip().strip("()")
                if not tok:
                    continue
                a, b = tok.split(",")
                cells.append((int(a), int(b)))
            # swap (a,b)->(b,a); append running step index t
            triples = "->".join(f"({b},{a},{t})" for t, (a, b) in enumerate(cells))
            fout.write(f"{head}:{triples}\n")
            n_agents += 1
    return n_agents


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: python3 lns2smart.py <lns_paths.txt> <smart_plan.txt>")
    n = convert(sys.argv[1], sys.argv[2])
    print(f"converted {sys.argv[1]} -> {sys.argv[2]}  ({n} agents)")
