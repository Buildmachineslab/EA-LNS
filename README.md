# Beyond Sum-of-Costs (EA-LNS)

This repository contains the **EA-LNS** implementation accompanying [Beyond Sum-of-Costs: Plan-Space Sampling for Execution-Time Optimization in MAPF](https://arxiv.org/abs/2611.38760). See the paper for the method and reported results.

## Repository Contents

- `cpp/` — C++ implementation of EA-LNS (`ealns.cpp`), turn-aware Safe Interval Path Planning (`OrientationSIPP.{h,cpp}`), analytical Action Dependency Graph (ADG) completion-time kernels (`adg_cost_core.h`, `adg_incremental.h`, `adg_cost.cpp`, `kinodynamics.h`), build script (`build.sh`), and C++ self-tests (`tests/test_kinodynamics.cpp`, `tests/test_adg_incremental.cpp`).
- `src/ealns/` — Python analytical ADG completion-time estimator (`adg_estimator.py`), kinodynamic duration model (`kinodynamics.py`), discrete collision and ADG acyclicity validator (`validator.py`), MAPF-LNS2 to SMART plan converter (`lns2smart.py`), and additive travel/turn/coupling delay decomposition (`delay_decomposition.py`).
- `baselines/turn_cost_cbs/` — MovingAI `.scen` to turn-cost CBS rotation scenario converter (`scen_to_rotation.py`).
- `scripts/` — Parameterized batch runner (`run_grid.sh`).
- `tests/` — Python unit tests (`test_ealns_core.py`).

## Dependencies & Setup

- **Python:** Python 3.10+ (standard library only; no third-party Python packages required).
- **C++ planner:** C++14 compiler (`g++`), CMake, Boost (`program_options`, `filesystem`, `container`), Eigen3, and a built checkout of [MAPF-LNS2](https://github.com/Jiaoyang-Li/MAPF-LNS2).

### Building `ealns` and `adg_cost`

```bash
# 1. Clone and build MAPF-LNS2
git clone https://github.com/Jiaoyang-Li/MAPF-LNS2.git /path/to/MAPF-LNS2
cd /path/to/MAPF-LNS2 && cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j

# 2. Build EA-LNS and the standalone ADG evaluator against MAPF-LNS2
MAPF_LNS2_DIR=/path/to/MAPF-LNS2 bash cpp/build.sh
```

## Usage

### Run Python unit tests

```bash
PYTHONPATH=src python -m unittest discover -s tests -v
```

### Run EA-LNS on a MovingAI instance

Download `.map` and `.scen` files from the [MovingAI MAPF Benchmarks](https://movingai.com/benchmarks/mapf.html):

```bash
# 1. Compute an initial feasible incumbent with MAPF-LNS2
/path/to/MAPF-LNS2/build/lns \
    -m <map.map> -a <scenario.scen> -k <N> -t <inc_budget_s> \
    --seed 0 --outputPaths inc.lns -o inc_stats.csv

# 2. Run EA-LNS execution-aware repair
/path/to/MAPF-LNS2/build/ealns \
    <map.map> <scenario.scen> <N> inc.lns ealns.lns <budget_s> 8 0 turn

# 3. Convert plan to SMART discrete input format
PYTHONPATH=src python -m ealns.lns2smart ealns.lns ealns.smart
```

CLI arguments for `ealns`:

```text
ealns <map> <scen> <N> <incumbent.txt> <out.txt> <budget_s> [k=8] [seed=0] [select=turn|delay] [iters_cap=200000]
```

Optional environment overrides: `EALNS_INCREMENTAL=0` (disable incremental ADG updates) and `EALNS_NODECAP=<N>` (per-search node expansion cap, default `3000000`).

To execute accepted plans in kinodynamic simulation, install [SMART](https://github.com/SMART-MAPF/SMART) (ARGoS3 foot-bot configuration: $v_{\max} = 2.0\text{ m/s}$, $a = 0.5\text{ m/s}^2$, $\omega = 90^\circ/\text{s}$, 1 m cell).

## Citation

```bibtex
@misc{s2026beyondsoc,
  title         = {Beyond Sum-of-Costs: Plan-Space Sampling for Execution-Time Optimization in MAPF},
  author        = {Abhishek S and Badrikanath Praharaj and Lakshmi Prasad S and Sreeram M.V.},
  year          = {2026},
  eprint        = {2611.38760},
  archivePrefix = {arXiv}
}
```

## License

MIT License. See [LICENSE](LICENSE).
