#!/usr/bin/env bash
set -euo pipefail

# ====================================================
# RRV-EMU Spinel AOT ビルドスクリプト (WSL / Linux 用)
# Usage: bash tools/build_spinel.sh <input.rb> [output_bin] [opt_level]
# ====================================================

SRC_RB="${1:?Usage: build_spinel.sh <input.rb> [output_bin] [opt_level]}"
OUT_BIN="${2:-/tmp/rrv_$(basename "${SRC_RB}" .rb)}"
OPT_LEVEL="${3:-2}"
JOBS="${JOBS:-$(nproc)}"

SPINEL_DIR="${SPINEL_DIR:-${HOME}/spinel}"
if [ -f "${SPINEL_DIR}/bin/spinel" ]; then
    SPINEL_BIN="${SPINEL_DIR}/bin/spinel"
else
    SPINEL_BIN="spinel"
fi

echo "=== Spinel AOT Compiling: ${SRC_RB} (-O${OPT_LEVEL}, jobs=${JOBS}) ==="
"${SPINEL_BIN}" \
    --warn-widen \
    --no-inline-hot \
    --incremental \
    "--jobs=${JOBS}" \
    "-O${OPT_LEVEL}" \
    "${SRC_RB}" \
    -o "${OUT_BIN}"

echo "=== Build Complete: ${OUT_BIN} ==="
