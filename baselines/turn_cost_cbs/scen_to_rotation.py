#!/usr/bin/env python3
"""Convert a standard MovingAI .scen -> MAPF_T rotation scen (adds start/goal headings).

MAPF_T (Zhang 2023, CBS-with-rotation) needs a 'rotation' scen: each agent line carries a
start heading and a goal heading. Direction encoding (from MAPF_T src/Instance.cpp
moves_forward_offset = {-cols, +1, +cols, -1}): 0=North, 1=East, 2=South, 3=West.

FAIRNESS (matches how SMART executes every plan):
  - start heading = SMART's spawn heading = North = 0  (so MAPF_T plans the SAME initial
    rotation SMART will actually execute; a free start heading would unfairly skip it).
  - goal heading  = -1 (free): SMART measures completion = reaching the goal CELL and does
    not penalize final heading, so MAPF_T should not waste a final rotation.

Standard scen line:  bucket  map  W  H  scol  srow  gcol  grow  optlen
Rotation scen line:  bucket  map  W  H  scol  srow  SDIR  gcol  grow  GDIR  optlen
Header line: 'rotation 1' (MAPF_T's Instance parser keys on first char 'r').

Usage: python3 scen2rotation.py <in.scen> <out.scen> [start_dir=0] [goal_dir=-1]
"""
from __future__ import annotations
import sys


def convert(src: str, dst: str, sdir: int = 0, gdir: int = -1) -> int:
    n = 0
    with open(src) as fin, open(dst, "w") as fout:
        fout.write("rotation 1\n")
        for line in fin:
            p = line.split()
            if not p or p[0] == "version":
                continue
            if len(p) < 9:
                continue
            bucket, mp, W, H, scol, srow, gcol, grow, opt = p[:9]
            fout.write("\t".join([bucket, mp, W, H, scol, srow, str(sdir),
                                   gcol, grow, str(gdir), opt]) + "\n")
            n += 1
    return n


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit("usage: python3 scen2rotation.py <in.scen> <out.scen> [sdir=0] [gdir=-1]")
    sd = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    gd = int(sys.argv[4]) if len(sys.argv) > 4 else -1
    print(f"converted {convert(sys.argv[1], sys.argv[2], sd, gd)} agents -> {sys.argv[2]}")
