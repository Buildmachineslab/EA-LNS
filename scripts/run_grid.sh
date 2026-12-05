#!/usr/bin/env bash
# Parameterized EA-LNS batch planning runner over MovingAI instances.
#
# Required environment variables:
#   MAPF_LNS2_DIR  Path to built MAPF-LNS2 directory containing build/lns and build/ealns
#   MAP_DIR        Directory containing MovingAI .map and .scen files
#   BUDGET_S       EA-LNS planning budget in seconds
#
# Optional environment variables:
#   OUT_DIR        Output directory for generated plans (default: ./grid_out)
#   INC_BUDGET_S   MAPF-LNS2 incumbent budget in seconds (default: 30)
#   N_INST         Number of scenario files per map (default: 25)
set -euo pipefail

MAPF_LNS2_DIR="${MAPF_LNS2_DIR:?Set MAPF_LNS2_DIR to your built MAPF-LNS2 directory}"
MAP_DIR="${MAP_DIR:?Set MAP_DIR to directory containing MovingAI .map and .scen files}"
BUDGET_S="${BUDGET_S:?Set BUDGET_S to the EA-LNS planning budget in seconds}"
OUT_DIR="${OUT_DIR:-./grid_out}"
INC_BUDGET_S="${INC_BUDGET_S:-30}"
N_INST="${N_INST:-25}"

LNS="$MAPF_LNS2_DIR/build/lns"
EALNS="$MAPF_LNS2_DIR/build/ealns"
mkdir -p "$OUT_DIR"

NCORES=$(nproc)
MAX=$((NCORES > 64 ? 64 : NCORES))

MAPS=(
  "wh|warehouse-10-20-10-2-1.map|warehouse-10-20-10-2-1-random"
  "rand|random-32-32-20.map|random-32-32-20-random"
  "room|room-64-64-8.map|room-64-64-8-random"
  "maze|maze-32-32-4.map|maze-32-32-4-random"
)
NS=(50 100 200)

JOBS=()
for m in "${MAPS[@]}"; do
  IFS='|' read -r lab mapfile scenpre <<< "$m"
  for N in "${NS[@]}"; do
    for ((s=1; s<=N_INST; s++)); do
      scen="${scenpre}-${s}.scen"
      [ -f "$MAP_DIR/$mapfile" ] && [ -f "$MAP_DIR/$scen" ] || continue
      JOBS+=("${lab}_N${N}_s${s}|$mapfile|$scen|$N")
    done
  done
done

plan_one() {
  local tag=$1 mapfile=$2 scen=$3 N=$4 core=$5
  if [ -s "$OUT_DIR/ealns_${tag}.lns" ]; then return; fi
  taskset -c "$core" "$LNS" -m "$MAP_DIR/$mapfile" -a "$MAP_DIR/$scen" -k "$N" \
    -t "$INC_BUDGET_S" --seed 0 --outputPaths "$OUT_DIR/inc_${tag}.lns" \
    -o "/tmp/ealns_inc_${tag}.csv" >/dev/null 2>&1
  [ -s "$OUT_DIR/inc_${tag}.lns" ] || { echo "INC_FAIL $tag"; return; }
  taskset -c "$core" "$EALNS" \
    "$MAP_DIR/$mapfile" "$MAP_DIR/$scen" "$N" \
    "$OUT_DIR/inc_${tag}.lns" "$OUT_DIR/ealns_${tag}.lns" "$BUDGET_S" 8 0 turn \
    > "$OUT_DIR/ealns_${tag}.sum" 2>&1
  echo "planned $tag"
}

echo "Running ${#JOBS[@]} jobs (inc=${INC_BUDGET_S}s, ealns=${BUDGET_S}s, max_cores=${MAX})"
i=0
total=${#JOBS[@]}
while [ $i -lt $total ]; do
  for ((c=0; c<MAX && i<total; c++, i++)); do
    IFS='|' read -r tag mapfile scen N <<< "${JOBS[$i]}"
    plan_one "$tag" "$mapfile" "$scen" "$N" "$c" &
  done
  wait
done
echo "GRID_PLANNING_DONE"
