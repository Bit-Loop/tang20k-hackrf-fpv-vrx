"""Shared cocotb runner utility locating OSS CAD Suite tools cleanly."""

from __future__ import annotations

import os
from pathlib import Path
from cocotb_tools.runner import get_runner

REPO_ROOT = Path(__file__).resolve().parents[2]
RTL_DIR = REPO_ROOT / "rtl"
SIM_MODELS_DIR = REPO_ROOT / "tests" / "sim_models"
ARTIFACTS_DIR = REPO_ROOT / "artifacts"


def ensure_oss_cad_in_path() -> None:
    """Prepend oss-cad-suite/bin to PATH if present on the machine."""
    candidates = [
        Path.home() / "oss-cad-suite" / "bin",
        Path("/opt/oss-cad-suite/bin"),
    ]
    cur_path = os.environ.get("PATH", "")
    for cand in candidates:
        if cand.is_dir() and str(cand) not in cur_path.split(os.pathsep):
            os.environ["PATH"] = f"{cand}{os.pathsep}{cur_path}"
            cur_path = os.environ["PATH"]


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
