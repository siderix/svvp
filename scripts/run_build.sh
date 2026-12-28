#!/usr/bin/env bash
# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 SVVP Contributors
# Self-contained Vivado 2025.2 build entry point for SVVP on PYNQ-Z2 and RFSoC 4x2.
#
# Usage:
#   ./scripts/run_build.sh [pynq_z2|rfsoc4x2] [validate|synth|route|bitstream]
#
# Environment variables:
#   VIVADO_BIN          Path to vivado executable (default: vivado)
#   VIVADO_JOBS         Vivado thread/job count (default: 16)
#   VIVADO_BOARD_REPO   Optional Vivado board files repository directory

set -euo pipefail

BOARD="${1:-rfsoc4x2}"
STAGE="${2:-bitstream}"

case "$BOARD" in
  pynq_z2|rfsoc4x2) ;;
  *)
    echo "Usage: $0 [pynq_z2|rfsoc4x2] [validate|synth|route|bitstream]" >&2
    exit 2
    ;;
esac

case "$STAGE" in
  validate|synth|route|bitstream) ;;
  *)
    echo "Usage: $0 [pynq_z2|rfsoc4x2] [validate|synth|route|bitstream]" >&2
    exit 2
    ;;
esac

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VIVADO_BIN="${VIVADO_BIN:-vivado}"
BUILD_DIR="${REPO_ROOT}/build/vivado/${BOARD}"
mkdir -p "$BUILD_DIR"

echo "=== SVVP Vivado 2025.2 Build ==="
echo "  Board      : $BOARD"
echo "  Stage      : $STAGE"
echo "  Build dir  : $BUILD_DIR"

if [[ "$STAGE" == "validate" ]]; then
  exec "$VIVADO_BIN" \
    -mode batch \
    -nojournal \
    -log "${BUILD_DIR}/vivado_validate.log" \
    -source "${REPO_ROOT}/scripts/${BOARD}/validate_bd.tcl"
else
  exec "$VIVADO_BIN" \
    -mode batch \
    -nojournal \
    -log "${BUILD_DIR}/vivado_${STAGE}.log" \
    -source "${REPO_ROOT}/scripts/${BOARD}/build_bitstream.tcl" \
    -tclargs "$STAGE"
fi
