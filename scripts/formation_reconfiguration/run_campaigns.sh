#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_DIR="${BUILD_DIR:-${REPO_ROOT}/build}"
OUT_DIR="${OUT_DIR:-${REPO_ROOT}/outputs/sim}"
JOBS="${JOBS:-8}"
MODE="${1:-paper}"

mkdir -p "${OUT_DIR}"

cmake -S "${REPO_ROOT}" -B "${BUILD_DIR}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DENABLE_PIQP=ON \
  -DGRAND_FINALE_SOLVER_PROFILE=piqp

CORE_TEST_TARGETS=(
  testDistanceRangeAvailability
  testInterimMasterDekf
  testReferenceEligibility
  testCertifiedCoverageTracker
  testSearchPolygonDomain
  testCanonicalHardRows
  testCanonicalGammaStarFeedback
  testCanonicalHocbfQpController
  testTransitionCertifier
  testOpenSourceCheckpoint
  testRouteBCbf2026AndMinimalGating
  testRouteBPolarEntry
  testRouteBPipelinedTransitions
  testRouteBYawControl
  testRouteBPiqpSolver
  testRouteBWave9Validations
  testRouteBSpeedAndMergeTrial20261127
  testRouteBUnifiedAiPilot20261127
  testRouteBProbes20261127
  testRouteBSmoothCAndAdaptive20261206
)

EXTENDED_TEST_TARGETS=(
  "${CORE_TEST_TARGETS[@]}"
  testRouteBTwoRegimeMissions
  testRouteBMultiseedMonteCarlo
  testRouteBGeometryClosedLoopContrast
  testRouteBNonuniformPentagon
  testRouteBMissionSnapshots
  testRouteBCoverageAcceleration
  testRouteBWave10Validations
  testRouteBWave11Validations
  testRouteBPendingComparisons20261126
)

run_tests() {
  local -a targets=("$@")
  cmake --build "${BUILD_DIR}" -j"${JOBS}" --target "${targets[@]}"
  for t in "${targets[@]}"; do
    echo "=== Running ${t} ==="
    "${BUILD_DIR}/${t}"
  done
}

build_runner() {
  cmake --build "${BUILD_DIR}" -j"${JOBS}" --target GrandFinaleRouteBRunner
}

run_direct_merge_6uav() {
  "${BUILD_DIR}/GrandFinaleRouteBRunner" \
    --output-dir "${OUT_DIR}" \
    --mode direct_merge_6uav_20261127
}

run_deep_offshore() {
  "${BUILD_DIR}/GrandFinaleRouteBRunner" \
    --mode unified_ai_pilot_20261127 \
    --scenario pilot_deep_offshore_77_to_14 \
    --channel nominal \
    --estimator sci_det4d_all \
    --out "${OUT_DIR}/conf_deep_offshore_sci.json" \
    --draw-dir "${OUT_DIR}/videos/deep_offshore_sci" \
    --draw-dt 0.5
}

run_small_belt() {
  "${BUILD_DIR}/GrandFinaleRouteBRunner" \
    --mode unified_ai_pilot_20261127 \
    --scenario pilot_small_belt_14_k7 \
    --channel nominal \
    --estimator sci_det4d_all \
    --out "${OUT_DIR}/conf_small_belt_sci.json"
}

run_super_belt() {
  "${BUILD_DIR}/GrandFinaleRouteBRunner" \
    --mode unified_ai_pilot_20261127 \
    --scenario pilot_super_belt_14_k7 \
    --channel nominal \
    --estimator sci_det4d_all \
    --out "${OUT_DIR}/conf_super_belt_sci.json"
}

run_parallel_p1() {
  "${BUILD_DIR}/GrandFinaleRouteBRunner" \
    --mode unified_ai_pilot_20261127 \
    --scenario pilot_parallel_2x12_to_6x4 \
    --channel nominal \
    --passes 1 \
    --estimator sci_det4d_all \
    --out "${OUT_DIR}/conf_parallel_2x12_6x4_p1_sci.json"
}

run_parallel_p3() {
  "${BUILD_DIR}/GrandFinaleRouteBRunner" \
    --mode unified_ai_pilot_20261127 \
    --scenario pilot_parallel_2x12_to_6x4 \
    --channel nominal \
    --passes 3 \
    --estimator sci_det4d_all \
    --out "${OUT_DIR}/conf_parallel_2x12_6x4_p3_sci.json" \
    --draw-dir "${OUT_DIR}/videos/parallel_2x12_6x4_p3_sci" \
    --draw-dt 0.5
}

case "${MODE}" in
  tests)
    run_tests "${CORE_TEST_TARGETS[@]}"
    ;;
  tests_full)
    run_tests "${EXTENDED_TEST_TARGETS[@]}"
    ;;
  paper)
    build_runner
    run_direct_merge_6uav
    run_deep_offshore
    run_small_belt
    run_super_belt
    run_parallel_p1
    run_parallel_p3
    ;;
  direct_merge_6uav)
    build_runner
    run_direct_merge_6uav
    ;;
  deep_offshore)
    build_runner
    run_deep_offshore
    ;;
  small_belt)
    build_runner
    run_small_belt
    ;;
  super_belt)
    build_runner
    run_super_belt
    ;;
  parallel_p1)
    build_runner
    run_parallel_p1
    ;;
  parallel_p3)
    build_runner
    run_parallel_p3
    ;;
  *)
    echo "Usage: $0 {paper|tests|tests_full|direct_merge_6uav|deep_offshore|small_belt|super_belt|parallel_p1|parallel_p3}" >&2
    exit 2
    ;;
esac
