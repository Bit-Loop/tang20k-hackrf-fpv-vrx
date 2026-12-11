#!/usr/bin/env python3
"""Verify Gowin GW2A-LV18PG256C8/I7 resource utilization & timing closure gates."""

from __future__ import annotations

import json
import sys
from pathlib import Path

MAX_LUT4 = 20736
LUT4_LIMIT_PCT = 80.0
MAX_BSRAM = 46
MAX_MULT18 = 48


def main() -> int:
    if len(sys.argv) < 3:
        print("Usage: check_synth_gate.py <pnr_report.json> <bitstream.fs>")
        return 2

    report_path = Path(sys.argv[1])
    fs_path = Path(sys.argv[2])

    assert fs_path.exists() and fs_path.stat().st_size > 1024, f"Invalid bitstream: {fs_path}"
    data = json.loads(report_path.read_text())

    util = data.get("utilization", {})
    lut4_used = util.get("LUT4", {}).get("used", util.get("LUT", {}).get("used", 0))
    alu_used = util.get("ALU", {}).get("used", 0)
    # Count both standalone LUT4 and ALU cells conservatively against 20,736 LUT4 fabric
    total_logic_luts = lut4_used + alu_used
    dff_used = util.get("DFF", {}).get("used", 0)
    bsram_used = util.get("BSRAM", {}).get("used", 0)
    if bsram_used == 0:
        bsram_used = sum(v.get("used", 0) for k, v in util.items() if any(t in k for t in ("BSRAM", "SDPB", "DPB", "SP")))
    mult_used = sum(v.get("used", 0) for k, v in util.items() if "MULT" in k or "ALU54" in k)

    lut_pct = 100.0 * lut4_used / MAX_LUT4
    comb_pct = 100.0 * total_logic_luts / MAX_LUT4
    print("\n================ SYNTHESIS & P&R GATE SUMMARY ================")
    print(f"Bitstream : {fs_path} ({fs_path.stat().st_size:,} bytes)")
    print(f"LUT4      : {lut4_used:,} / {MAX_LUT4:,} ({lut_pct:.2f}% | + {alu_used:,} ALU = {comb_pct:.2f}% combined | gate < {LUT4_LIMIT_PCT:.0f}%)")
    print(f"DFF       : {dff_used:,} / 15,552 ({100.0 * dff_used / 15552:.2f}%)")
    print(f"BSRAM     : {bsram_used} / {MAX_BSRAM} ({100.0 * bsram_used / MAX_BSRAM:.2f}% | gate <= {MAX_BSRAM})")
    print(f"MULT18X18 : {mult_used} / {MAX_MULT18} ({100.0 * mult_used / MAX_MULT18:.2f}% | gate <= {MAX_MULT18})")

    fmax = data.get("fmax", {})
    assert len(fmax) >= 2, f"Expected >= 2 clock domains in timing report, got {list(fmax.keys())}"
    timing_ok = True
    for clk_name, info in fmax.items():
        achieved = info.get("achieved", 0.0)
        lname = clk_name.lower()
        if "pix" in lname or "27" in lname or "clkdiv" in lname or "ref_clk" in lname:
            req = 27.0
        elif "ser" in lname or "135" in lname or "clkout" in lname:
            req = 135.0
        else:
            # 60 MHz ULPI / DSP / AGC domain (Yosys names flattened clock e.g. u_fm_demod.clk / ulpi_clk)
            req = 60.0
        status = "PASS" if achieved >= req else "FAIL"
        if achieved < req:
            timing_ok = False
        print(f"Clock     : {clk_name:36s} achieved={achieved:6.2f} MHz  req={req:6.2f} MHz  [{status}]")
    print("==============================================================\n")

    assert comb_pct < LUT4_LIMIT_PCT, f"Combined LUT4+ALU utilization {comb_pct:.2f}% >= {LUT4_LIMIT_PCT}%"
    assert bsram_used <= MAX_BSRAM, f"BSRAM usage {bsram_used} > {MAX_BSRAM}"
    assert mult_used <= MAX_MULT18, f"MULT18X18 usage {mult_used} > {MAX_MULT18}"
    assert timing_ok, "One or more clock domains failed Fmax timing closure!"
    print("ALL RESOURCE & TIMING GATES PASSED!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
