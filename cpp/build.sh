#!/usr/bin/env bash
# Build ealns (EA-LNS anytime planner) and adg_cost (standalone ADG evaluator)
# against a pre-built MAPF-LNS2 checkout.
#
# Environment variables:
#   MAPF_LNS2_DIR  Path to a built MAPF-LNS2 checkout (required)
#   CXX            C++ compiler (default: g++)
#   PREFIX         Optional prefix containing Boost/Eigen headers & libs (default: $CONDA_PREFIX or /usr)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAPF_LNS2_DIR="${MAPF_LNS2_DIR:?Set MAPF_LNS2_DIR to your built MAPF-LNS2 directory}"
CXX="${CXX:-g++}"
PREFIX="${PREFIX:-${CONDA_PREFIX:-/usr}}"

if [ ! -d "$MAPF_LNS2_DIR/build/CMakeFiles/lns.dir" ]; then
  echo "ERROR: $MAPF_LNS2_DIR/build/CMakeFiles/lns.dir not found. Build MAPF-LNS2 first." >&2
  exit 1
fi

cp -f "$SCRIPT_DIR/kinodynamics.h"      "$MAPF_LNS2_DIR/inc/kinodynamics.h"
cp -f "$SCRIPT_DIR/adg_cost_core.h"     "$MAPF_LNS2_DIR/inc/adg_cost_core.h"
cp -f "$SCRIPT_DIR/adg_incremental.h"   "$MAPF_LNS2_DIR/inc/adg_incremental.h"
cp -f "$SCRIPT_DIR/OrientationSIPP.h"   "$MAPF_LNS2_DIR/inc/OrientationSIPP.h"
cp -f "$SCRIPT_DIR/OrientationSIPP.cpp" "$MAPF_LNS2_DIR/src/OrientationSIPP.cpp"
cp -f "$SCRIPT_DIR/ealns.cpp"           "$MAPF_LNS2_DIR/ealns.cpp"
cp -f "$SCRIPT_DIR/adg_cost.cpp"        "$MAPF_LNS2_DIR/adg_cost.cpp"

cd "$MAPF_LNS2_DIR"

INC_FLAGS=(
  -Iinc -Iinc/CBS -Iinc/PIBT
  -isystem "$PREFIX/include"
  -isystem "$PREFIX/include/eigen3"
)

echo "=== Compiling OrientationSIPP.cpp ==="
"$CXX" -O3 -DNDEBUG -std=gnu++14 "${INC_FLAGS[@]}" -c src/OrientationSIPP.cpp -o build/OrientationSIPP.o

echo "=== Compiling ealns.cpp ==="
"$CXX" -O3 -DNDEBUG -std=gnu++14 "${INC_FLAGS[@]}" -c ealns.cpp -o build/ealns.o

OBJ=$(ls build/CMakeFiles/lns.dir/src/*.o \
         build/CMakeFiles/lns.dir/src/CBS/*.o \
         build/CMakeFiles/lns.dir/src/PIBT/*.o 2>/dev/null | grep -v 'driver\.cpp\.o' | grep -v 'OrientationSIPP\.cpp\.o' || true)

echo "=== Linking ealns ==="
"$CXX" -O3 -DNDEBUG build/ealns.o build/OrientationSIPP.o $OBJ \
  -L"$PREFIX/lib" -Wl,-rpath,"$PREFIX/lib" \
  -lboost_program_options -lboost_filesystem -lboost_container \
  -o build/ealns

echo "=== Building standalone adg_cost ==="
"$CXX" -O3 -DNDEBUG -std=gnu++14 -Iinc adg_cost.cpp -o build/adg_cost

echo "BUILT: $MAPF_LNS2_DIR/build/ealns"
echo "BUILT: $MAPF_LNS2_DIR/build/adg_cost"
