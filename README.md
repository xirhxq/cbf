# Localization-Constrained Swarm Search with Formation Changes (`formation-reconfiguration`)

Reference C++17 simulation, verification, and figure-reproduction code for the paper:

> **Localization-Constrained Swarm Search with Formation Changes for GNSS-Denied Maritime Surveillance**

This branch packages the complete closed-loop pipeline with **zero external C++ solver dependencies** using bundled header-only **PIQP 0.6.1** (`vendor/include/piqp`):

- **1-hop 4D D-optimal Split Covariance Intersection (SCI)** local estimator (`LocalSecondOrderSciEstimator.hpp`, `sci_det4d_all`) alongside the Interim-Master D-EKF baseline (`InterimMasterDekf.hpp`)
- **Unified similarity-constrained search policy ($A_i$)** with parameter-free inter-unit nominal clearance, conflict-free turn-taking, and continuous multi-pass revisit support (`RouteBUnifiedAiSearch.hpp`, `RouteBUnifiedAiPilot.hpp`)
- **Symmetric three-reference Make-Before-Break (MBB) handover and concurrent pipelined transfer scheduler** (`RouteBPlanner.hpp`, `RouteBPipelinedExecutor.hpp`, `RouteBSpeedAndMergeTrial.hpp`)
- **Second-order uncertainty-aware HOCBF-QP safety filter** backed by vendored header-only PIQP 0.6.1 (`GrandFinaleSwarmAdapter.hpp`, `include/optimisers/PIQP.hpp`)

## Requirements

- C++17 compiler toolchain and CMake >= 3.16
- All required C++ dependencies are bundled in-tree:
  - **Eigen** (`external/Eigen`, MPL-2.0)
  - **PIQP 0.6.1** (`vendor/include/piqp`, `vendor/PIQP-LICENSE`, BSD-2-Clause)
  - **nlohmann/json** (`external/nlohmann/json.hpp`, MIT)
  - **doctest** (`external/doctest/doctest.h`, MIT)
- Python 3.10+ with `numpy` and `matplotlib` (see `scripts/formation_reconfiguration/requirements.txt`) for regenerating PDF figures from simulation JSON outputs.

## Build (Default Vendored Header-Only PIQP Backend)

The default CMake configuration enables vendored header-only `PIQP 0.6.1` (`-DENABLE_PIQP=ON`) and keeps all optional external solvers disabled (`OFF`):

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_PIQP=ON
cmake --build build -j8 --target GrandFinaleRouteBRunner
```

Optional external QP/LP backends (`ENABLE_GUROBI`, `ENABLE_OSQP`, `ENABLE_HIGHS`, `ENABLE_PROXQP`) remain available via standard `-DENABLE_<SOLVER>=ON` CMake options for legacy targets.

## Run Unit Tests and Closed-Loop Regressions

`scripts/formation_reconfiguration/run_campaigns.sh` configures the pure-PIQP Release build and executes the core unit and closed-loop verification suites:

```sh
# Core pure-PIQP unit & closed-loop regression suite (20 targets)
./scripts/formation_reconfiguration/run_campaigns.sh tests

# Extended regression suite including legacy comparative suites (29 targets)
./scripts/formation_reconfiguration/run_campaigns.sh tests_full
```

You can also build and run individual key test executables directly:

```sh
cmake --build build -j8 --target \
  testRouteBPiqpSolver \
  testRouteBPipelinedTransitions \
  testRouteBWave9Validations \
  testRouteBSpeedAndMergeTrial20261127 \
  testRouteBUnifiedAiPilot20261127 \
  testRouteBProbes20261127
./build/testRouteBProbes20261127
```

## Reproduce Paper Simulations

The default `paper` mode reproduces all 5 paired 1-hop 4D SCI confirmatory scenarios (Keep vs. Change formation, nominal channel, $R = 400\text{ m}$, $v_{\text{axis}} = 25\text{ m/s}$; degraded channel selectable via `--channel degraded`) plus the 6-sUAV direct-merge transfer into `outputs/sim/`:

```sh
# Reproduce all 5 SCI paired missions + 6-sUAV direct-merge run
./scripts/formation_reconfiguration/run_campaigns.sh paper

# Or reproduce individual scenarios
./scripts/formation_reconfiguration/run_campaigns.sh direct_merge_6uav
./scripts/formation_reconfiguration/run_campaigns.sh deep_offshore
./scripts/formation_reconfiguration/run_campaigns.sh small_belt
./scripts/formation_reconfiguration/run_campaigns.sh super_belt
./scripts/formation_reconfiguration/run_campaigns.sh parallel_p1
./scripts/formation_reconfiguration/run_campaigns.sh parallel_p3
```

Equivalent direct `GrandFinaleRouteBRunner` invocations:

```sh
# 6-sUAV concurrent direct-merge transfer (Fig. 6)
./build/GrandFinaleRouteBRunner --output-dir outputs/sim --mode direct_merge_6uav_20261127

# Deep offshore 7+7 -> 14 (1-hop 4D SCI + draw frames for Fig. 7 & Fig. 9)
./build/GrandFinaleRouteBRunner --mode unified_ai_pilot_20261127 \
  --scenario pilot_deep_offshore_77_to_14 --channel nominal --estimator sci_det4d_all \
  --out outputs/sim/conf_deep_offshore_sci.json \
  --draw-dir outputs/sim/videos/deep_offshore_sci --draw-dt 0.5

# Small belt 14 -> 7+7 (1-hop 4D SCI)
./build/GrandFinaleRouteBRunner --mode unified_ai_pilot_20261127 \
  --scenario pilot_small_belt_14_k7 --channel nominal --estimator sci_det4d_all \
  --out outputs/sim/conf_small_belt_sci.json

# Wide belt 14 -> 7+7 (1-hop 4D SCI)
./build/GrandFinaleRouteBRunner --mode unified_ai_pilot_20261127 \
  --scenario pilot_super_belt_14_k7 --channel nominal --estimator sci_det4d_all \
  --out outputs/sim/conf_super_belt_sci.json

# Parallel 2x12 -> 6x4, single pass P=1 (1-hop 4D SCI)
./build/GrandFinaleRouteBRunner --mode unified_ai_pilot_20261127 \
  --scenario pilot_parallel_2x12_to_6x4 --channel nominal --passes 1 --estimator sci_det4d_all \
  --out outputs/sim/conf_parallel_2x12_6x4_p1_sci.json

# Parallel 2x12 -> 6x4, three continuous passes P=3 (1-hop 4D SCI + draw frames)
./build/GrandFinaleRouteBRunner --mode unified_ai_pilot_20261127 \
  --scenario pilot_parallel_2x12_to_6x4 --channel nominal --passes 3 --estimator sci_det4d_all \
  --out outputs/sim/conf_parallel_2x12_6x4_p3_sci.json \
  --draw-dir outputs/sim/videos/parallel_2x12_6x4_p3_sci --draw-dt 0.5
```

## Reproduce Paper Figures

Install Python plotting dependencies and generate the vector PDFs (`v2-merge-gantt.pdf`, `v2-coverage-*.pdf`, `v2-deep-frame-1..12.pdf`) into `outputs/figures/`:

```sh
pip install -r scripts/formation_reconfiguration/requirements.txt
./scripts/formation_reconfiguration/plot_figures.sh \
  --sim-dir outputs/sim \
  --out-dir outputs/figures
```

Individual figure groups can be rendered via `--only {all|coverage|merge|snapshots}` (and custom paths via `--merge-json` / `--draw-json`).

## Repository Layout

- `include/grand_finale/` — 1-hop 4D SCI estimator (`LocalSecondOrderSciEstimator.hpp`), Interim-Master D-EKF, unified $A_i$ search & multi-pass pilot (`RouteBUnifiedAiSearch.hpp`, `RouteBUnifiedAiPilot.hpp`), pipelined MBB transfer scheduler (`RouteBPlanner.hpp`, `RouteBPipelinedExecutor.hpp`, `RouteBSpeedAndMergeTrial.hpp`), HOCBF-QP adapter (`GrandFinaleSwarmAdapter.hpp`), and certified coverage tracker
- `include/optimisers/PIQP.hpp` — Vendored PIQP 0.6.1 adapter matching the repository `Optimiser` interface
- `src/GrandFinaleRouteBRunner.cpp` — Closed-loop simulation runner exporting JSON metrics and frame trajectories
- `tests/` — Unit and closed-loop doctest suites (`testRouteBPiqpSolver.cpp`, `testRouteBUnifiedAiPilot20261127.cpp`, `testRouteBProbes20261127.cpp`, `testRouteBSpeedAndMergeTrial20261127.cpp`, etc.)
- `scripts/formation_reconfiguration/` — Self-contained campaign runner (`run_campaigns.sh`), figure script (`plot_confirmatory_sci.py`, `plot_figures.sh`), and Python dependencies (`requirements.txt`)
- `vendor/` — Bundled header-only PIQP 0.6.1 headers and license (`vendor/PIQP-LICENSE`)
- `external/` — Bundled Eigen, nlohmann/json, and doctest headers

## Third-Party Licenses

Bundled third-party components carry their respective upstream licenses:

- PIQP 0.6.1 (`vendor/PIQP-LICENSE`, BSD 2-Clause)
- Eigen (`external/Eigen/`, MPL-2.0)
- nlohmann/json (`external/nlohmann/json.hpp`, MIT)
- doctest (`external/doctest/doctest.h`, MIT)
