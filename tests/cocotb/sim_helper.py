"""Shared cocotb runner utility locating OSS CAD Suite tools cleanly."""

from __future__ import annotations

import os
import sys
from pathlib import Path
from cocotb_tools.runner import get_runner

REPO_ROOT = Path(__file__).resolve().parents[2]
RTL_DIR = REPO_ROOT / "rtl"
SIM_MODELS_DIR = REPO_ROOT / "tests" / "sim_models"
ARTIFACTS_DIR = REPO_ROOT / "artifacts"


def ensure_oss_cad_in_path() -> None:
    """Locate OSS CAD Suite tools cleanly without letting oss-cad-suite's Python 3.11 shadow the active venv."""
    py_bin = str(Path(sys.executable).parent)
    candidates = [
        Path.home() / "oss-cad-suite" / "bin",
        Path("/opt/oss-cad-suite/bin"),
    ]
    raw_entries = [p for p in os.environ.get("PATH", "").split(os.pathsep) if p]
    # Strip oss-cad-suite/py3bin (bundled Python 3.11 tabbypy3) which breaks Verilator's verilator_includer
    cleaned = [p for p in raw_entries if not p.rstrip("/").endswith("oss-cad-suite/py3bin")]

    # Ensure OSS CAD Suite tool bin is present (after active Python bin so python3 stays Python 3.12!)
    oss_bins = [str(c) for c in candidates if c.is_dir()]
    ordered: list[str] = []
    for entry in [py_bin, *oss_bins, *cleaned]:
        if entry and entry not in ordered:
            ordered.append(entry)
    os.environ["PATH"] = os.pathsep.join(ordered)
    os.environ.pop("PYTHONHOME", None)
    if "oss-cad-suite" in os.environ.get("VIRTUAL_ENV", ""):
        venv_root = Path(sys.executable).parents[1]
        if (venv_root / "pyvenv.cfg").exists():
            os.environ["VIRTUAL_ENV"] = str(venv_root)
        else:
            os.environ.pop("VIRTUAL_ENV", None)


def run_cocotb_test(
    *,
    sources: list[Path],
    toplevel: str,
    test_module: str,
    build_name: str,
    parameters: dict[str, int] | None = None,
    sim: str = "icarus",
    extra_env: dict[str, str] | None = None,
) -> None:
    """Compile RTL sources and execute a cocotb test module."""
    ensure_oss_cad_in_path()
    missing = [str(s) for s in sources if not s.exists()]
    if missing:
        raise FileNotFoundError(f"Missing RTL source files: {missing}")

    build_dir = REPO_ROOT / "sim_build" / build_name
    runner = get_runner(sim)
    build_args = []
    if sim == "icarus":
        build_args = ["-g2012"]
    elif sim == "verilator":
        build_args = ["--timing", "-Wno-WIDTH", "-Wno-CASEINCOMPLETE", "-Wno-UNOPTFLAT"]

    runner.build(
        sources=[str(s) for s in sources],
        hdl_toplevel=toplevel,
        build_dir=str(build_dir),
        parameters=parameters or {},
        build_args=build_args,
        always=False,
    )
    env = dict(extra_env or {})
    env["PYTHONPATH"] = str(REPO_ROOT) + os.pathsep + os.environ.get("PYTHONPATH", "")
    # Avoid oss-cad-suite bundled libexpat conflict with system libpython3.12 on Ubuntu 24.04
    sys_expat = Path("/usr/lib/x86_64-linux-gnu/libexpat.so.1")
    if sys_expat.exists():
        cur_preload = os.environ.get("LD_PRELOAD", "")
        if str(sys_expat) not in cur_preload:
            env["LD_PRELOAD"] = f"{sys_expat}:{cur_preload}".rstrip(":")
    runner.test(
        hdl_toplevel=toplevel,
        test_module=test_module,
        build_dir=str(build_dir),
        extra_env=env,
    )
