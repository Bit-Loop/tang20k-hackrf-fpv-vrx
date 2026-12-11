#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT_DIR}/build"
mkdir -p "${BUILD_DIR}"

# Auto-source OSS CAD Suite if installed in $HOME or /opt
if [ -f "${HOME}/oss-cad-suite/environment" ]; then
    # shellcheck disable=SC1091
    source "${HOME}/oss-cad-suite/environment"
elif [ -f "/opt/oss-cad-suite/environment" ]; then
    # shellcheck disable=SC1091
    source "/opt/oss-cad-suite/environment"
fi

RTL_FILES=(
    "${ROOT_DIR}/rtl/top/fpv_channel_lut.v"
    "${ROOT_DIR}/rtl/usb/usb_ulpi_host_hackrf.v"
    "${ROOT_DIR}/rtl/usb/async_iq_fifo.v"
    "${ROOT_DIR}/rtl/agc/fpga_rf_agc.v"
    "${ROOT_DIR}/rtl/agc/video_sync_agc.v"
    "${ROOT_DIR}/rtl/dsp/cordic_atan2.v"
    "${ROOT_DIR}/rtl/dsp/fm_video_demod.v"
    "${ROOT_DIR}/rtl/video/sync_separator.v"
    "${ROOT_DIR}/rtl/video/bsram_linedoubler.v"
    "${ROOT_DIR}/rtl/video/osd_overlay.v"
    "${ROOT_DIR}/rtl/video/tmds_encoder.v"
    "${ROOT_DIR}/rtl/video/hdmi_tx_top.v"
    "${ROOT_DIR}/rtl/top/tang20k_fpv_vrx_top.v"
)

echo "=== [1/4] Yosys Synthesis (Gowin GW2A-18C) ==="
yosys -p "read_verilog ${RTL_FILES[*]}; synth_gowin -family gw2a -top tang20k_fpv_vrx_top -json ${BUILD_DIR}/tang20k_fpv_vrx.json" \
    | tee "${BUILD_DIR}/yosys.log"

echo "=== [2/4] nextpnr-himbaechel Place & Route (GW2A-LV18PG256C8/I7) ==="
nextpnr-himbaechel \
    --json "${BUILD_DIR}/tang20k_fpv_vrx.json" \
    --write "${BUILD_DIR}/tang20k_fpv_vrx_pnr.json" \
    --device "GW2A-LV18PG256C8/I7" \
    --vopt family=GW2A-18C \
    --vopt cst="${ROOT_DIR}/constraints/tang_primer_20k_dock.cst" \
    --pre-pack "${ROOT_DIR}/scripts/clocks.py" \
    --report "${BUILD_DIR}/pnr_report.json" \
    2>&1 | tee "${BUILD_DIR}/nextpnr.log"

echo "=== [3/4] gowin_pack Bitstream Generation (.fs) ==="
gowin_pack \
    -d GW2A-18C \
    --sspi_as_gpio \
    --mspi_as_gpio \
    --ready_as_gpio \
    --done_as_gpio \
    -o "${BUILD_DIR}/tang20k_fpv_vrx.fs" \
    "${BUILD_DIR}/tang20k_fpv_vrx_pnr.json"

echo "=== [4/4] Resource & Timing Gate Verification ==="
PYTHON_BIN="python3"
if [ -x "${ROOT_DIR}/.venv/bin/python" ]; then
    PYTHON_BIN="${ROOT_DIR}/.venv/bin/python"
fi
"${PYTHON_BIN}" "${ROOT_DIR}/scripts/check_synth_gate.py" \
    "${BUILD_DIR}/pnr_report.json" \
    "${BUILD_DIR}/tang20k_fpv_vrx.fs"
