"""
Static validation tests for Gowin EDA native project files, SDC timing constraints,
and pinout parity between nextpnr-himbaechel and native Gowin EDA CST files.
"""

from __future__ import annotations

import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


def _parse_cst_locs(path: Path) -> dict[str, list[str]]:
    locs: dict[str, list[str]] = {}
    for line in path.read_text().splitlines():
        m = re.match(r'^\s*IO_LOC\s+"([^"]+)"\s+([A-Z0-9,]+)\s*;', line)
        if m:
            locs[m.group(1)] = [b.strip() for b in m.group(2).split(",")]
    return locs


def test_gowin_sdc_tcl_syntax_and_pin_targets():
    """Verify tang_primer_20k_dock.sdc is valid Gowin SUG940 Tcl/SDC with # comments and pin-based generated clocks."""
    sdc_path = REPO_ROOT / "constraints" / "tang_primer_20k_dock.sdc"
    top_rtl = (REPO_ROOT / "rtl" / "top" / "tang20k_fpv_vrx_top.v").read_text()
    sdc_text = sdc_path.read_text()

    # Gowin SDC is Tcl syntax: C-style '//' comments cause fatal parse errors in gw_sh / Gowin EDA!
    bad_comment_lines = [
        idx + 1 for idx, ln in enumerate(sdc_text.splitlines()) if ln.lstrip().startswith("//")
    ]
    assert not bad_comment_lines, (
        f"Invalid C-style '//' comments in Tcl/SDC file {sdc_path} on lines {bad_comment_lines}; "
        f"use '#' comments per Gowin SUG940!"
    )

    # Gowin SUG940: create_generated_clock must target primitive pins (get_pins), not fragile net names (get_nets)
    assert "get_nets" not in sdc_text, (
        "create_generated_clock in tang_primer_20k_dock.sdc uses [get_nets ...]; "
        "use [get_pins {u_tmds_pll/CLKOUT}] and [get_pins {u_pix_clkdiv/CLKOUT}] per Gowin SUG940!"
    )
    assert "get_pins {u_tmds_pll/CLKOUT}" in sdc_text
    assert "get_pins {u_pix_clkdiv/CLKOUT}" in sdc_text
    # Cross-check referenced RTL instance names actually exist in top-level Verilog
    assert "u_tmds_pll" in top_rtl and "u_pix_clkdiv" in top_rtl

    # If tclsh is installed, execute full Tcl parse with mock SDC commands!
    tclsh = shutil.which("tclsh")
    if tclsh:
        harness = f"""
set seen_cmds [list]
proc create_clock {{args}} {{ global seen_cmds; lappend seen_cmds [list create_clock $args] }}
proc create_generated_clock {{args}} {{ global seen_cmds; lappend seen_cmds [list create_generated_clock $args] }}
proc set_clock_latency {{args}} {{ global seen_cmds; lappend seen_cmds [list set_clock_latency $args] }}
proc set_clock_groups {{args}} {{ global seen_cmds; lappend seen_cmds [list set_clock_groups $args] }}
proc get_ports {{args}} {{ return "PORT:$args" }}
proc get_pins {{args}} {{ return "PIN:$args" }}
proc get_clocks {{args}} {{ return "CLK:$args" }}
source "{sdc_path}"
puts "PARSED_OK:[llength $seen_cmds]"
"""
        proc = subprocess.run([tclsh], input=harness, text=True, capture_output=True, check=False)
        assert proc.returncode == 0, f"tclsh failed to parse {sdc_path}:\n{proc.stderr}\n{proc.stdout}"
        assert "PARSED_OK:6" in proc.stdout, f"Expected 6 SDC commands parsed, got: {proc.stdout}"


def test_gowin_project_tcl_and_cst_parity():
    """Verify tang20k_fpv_vrx.gprj, scripts/build_gowin.tcl, and both .cst files stay strictly in sync."""
    tcl_path = REPO_ROOT / "scripts" / "build_gowin.tcl"
    gprj_path = REPO_ROOT / "tang20k_fpv_vrx.gprj"
    oss_cst = REPO_ROOT / "constraints" / "tang_primer_20k_dock.cst"
    gowin_cst = REPO_ROOT / "constraints" / "tang_primer_20k_dock_gowin.cst"

    # Parse build_gowin.tcl
    tcl_files: list[str] = []
    tcl_text = tcl_path.read_text()
    for ln in tcl_text.splitlines():
        m = re.match(r"^\s*add_file\s+-type\s+\S+\s+(\S+)", ln)
        if m:
            tcl_files.append(m.group(1))
    assert tcl_files, "No add_file entries found in scripts/build_gowin.tcl"
    for rel in tcl_files:
        assert (REPO_ROOT / rel).exists(), f"Missing file referenced by build_gowin.tcl: {rel}"

    # Parse tang20k_fpv_vrx.gprj XML
    root = ET.fromstring(gprj_path.read_text())
    gprj_files = [elem.attrib["path"] for elem in root.findall("./FileList/File")]
    assert gprj_files == tcl_files, (
        f"File list mismatch between tang20k_fpv_vrx.gprj and scripts/build_gowin.tcl:\n"
        f"gprj={gprj_files}\ntcl={tcl_files}"
    )
    assert "constraints/tang_primer_20k_dock_gowin.cst" in gprj_files
    assert "constraints/tang_primer_20k_dock.sdc" in gprj_files

    # Validate build_gowin.tcl parses cleanly in tclsh if installed
    tclsh = shutil.which("tclsh")
    if tclsh:
        harness = f"""
proc set_device {{args}} {{}}
proc add_file {{args}} {{}}
proc set_option {{args}} {{}}
proc run {{args}} {{}}
source "{tcl_path}"
puts "TCL_BUILD_OK"
"""
        proc = subprocess.run([tclsh], input=harness, text=True, capture_output=True, check=False)
        assert proc.returncode == 0 and "TCL_BUILD_OK" in proc.stdout, (
            f"tclsh failed to parse {tcl_path}:\n{proc.stderr}\n{proc.stdout}"
        )

    # Verify exact pinout parity between nextpnr-himbaechel CST and native Gowin EDA CST
    oss_locs = _parse_cst_locs(oss_cst)
    gowin_locs = _parse_cst_locs(gowin_cst)

    diff_pairs = [
        ("tmds_clk_p", "tmds_clk_n"),
        ("tmds_d_p[0]", "tmds_d_n[0]"),
        ("tmds_d_p[1]", "tmds_d_n[1]"),
        ("tmds_d_p[2]", "tmds_d_n[2]"),
    ]
    diff_names = {n for pair in diff_pairs for n in pair}

    # Every single-ended pin must match ball-for-ball
    oss_se = {k: v for k, v in oss_locs.items() if k not in diff_names}
    gowin_se = {k: v for k, v in gowin_locs.items() if k not in diff_names}
    assert oss_se == gowin_se, f"Single-ended pinout mismatch between OSS and Gowin CST: {oss_se} vs {gowin_se}"

    # Every differential TMDS lane must match exact P,N ball pair
    for p_name, n_name in diff_pairs:
        assert len(oss_locs[p_name]) == 1 and len(oss_locs[n_name]) == 1
        assert gowin_locs[p_name] == [oss_locs[p_name][0], oss_locs[n_name][0]], (
            f"Differential pair mismatch for {p_name}/{n_name}: OSS={oss_locs[p_name]},{oss_locs[n_name]} "
            f"vs Gowin={gowin_locs[p_name]}"
        )
        assert n_name not in gowin_locs, f"Gowin paired CST must not duplicate separate IO_LOC for {n_name}"
