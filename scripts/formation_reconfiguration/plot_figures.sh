#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SCRIPT_DIR="${REPO_ROOT}/scripts/formation_reconfiguration"
PYTHON_BIN="${PYTHON_BIN:-python3}"

SIM_DIR="${REPO_ROOT}/outputs/sim"
MERGE_JSON=""
DRAW_JSON=""
OUT_DIR="${REPO_ROOT}/outputs/figures"
ONLY="all"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --sim-dir)
      SIM_DIR="$2"
      shift 2
      ;;
    --merge-json)
      MERGE_JSON="$2"
      shift 2
      ;;
    --draw-json)
      DRAW_JSON="$2"
      shift 2
      ;;
    --out-dir)
      OUT_DIR="$2"
      shift 2
      ;;
    --only)
      ONLY="$2"
      shift 2
      ;;
    *)
      echo "Usage: $0 [--sim-dir DIR] [--merge-json FILE] [--draw-json FILE] [--out-dir DIR] [--only all|coverage|merge|snapshots]" >&2
      exit 2
      ;;
  esac
done

mkdir -p "${OUT_DIR}"

ARGS=(--sim-dir "${SIM_DIR}" --out-dir "${OUT_DIR}" --only "${ONLY}")
if [[ -n "${MERGE_JSON}" ]]; then
  ARGS+=(--merge-json "${MERGE_JSON}")
fi
if [[ -n "${DRAW_JSON}" ]]; then
  ARGS+=(--draw-json "${DRAW_JSON}")
fi

"${PYTHON_BIN}" "${SCRIPT_DIR}/plot_confirmatory_sci.py" "${ARGS[@]}"
