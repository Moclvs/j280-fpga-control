"""Locate the local simulators for the V87 offline tests."""
import os
import re
import shutil
import subprocess
from pathlib import Path


def icarus(executable=None):
    compiler = shutil.which(executable or os.environ.get("J280_IVERILOG", "iverilog"))
    if not compiler:
        raise FileNotFoundError("Install Icarus Verilog or set J280_IVERILOG to the iverilog executable.")
    compiler = Path(compiler).resolve()
    runtime = compiler.with_name("vvp.exe" if os.name == "nt" else "vvp")
    if not runtime.is_file():
        raise FileNotFoundError(f"vvp was not found alongside {compiler}")
    # Version 14 defaults to strict declaration order. The shipped RTL uses
    # forward references accepted by Gowin and the older Icarus releases.
    version = subprocess.run([compiler, "-V"], capture_output=True, text=True, errors="replace", check=True)
    match = re.search(r"Icarus Verilog version (\d+)", version.stdout)
    flags = ["-gno-strict-declaration"] if match and int(match.group(1)) >= 14 else []
    return [compiler, *flags], runtime


def gowin_primitives():
    home = os.environ.get("GOWIN_HOME")
    if not home:
        raise ValueError("Set GOWIN_HOME to the Gowin installation directory for mapped tests.")
    primitive = Path(home) / "IDE/simlib/gw2a/prim_sim.v"
    if not primitive.is_file():
        raise FileNotFoundError(primitive)
    return primitive
