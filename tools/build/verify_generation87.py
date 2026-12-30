"""Regenerate V87 in isolation. Compare all deployed RTL and ROM bytes exactly."""
import argparse
import hashlib
import json
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
V = HERE.parents[1]
SCRIPTS = ("encoder_scale79", "generate69", "generate_gain72", "generate_tracking74",
           "generate_tracking76", "generate_capture69", "generate_ordinary79",
           "generate_trajectory78", "emit_rtl")
TABLES = ("coeff69", "gain72", "tracking74", "tracking76", "capture69_lut", "ordinary79")
RTL = ("arm_scale79.vh", "balance69_coeffs.vh", "gain72_coeffs.vh", "tracking74_coeffs.vh",
       "tracking76_coeffs.vh", "ordinary79_coeffs.vh", "trajectory78_params.vh",
       "ui61/quintic78.hex", "rip_core.v")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def same_values(a, b):
    if type(a) is not type(b):
        return False
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(same_values(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return len(a) == len(b) and all(same_values(x, y) for x, y in zip(a, b))
    if isinstance(a, float):
        return math.isclose(a, b, rel_tol=1e-10, abs_tol=1e-12)
    return a == b


def table_matches(path, staged):
    # Linear algebra backends can round floating-point diagnostics differently.
    # Keep integer coefficients exact and validate each tree's own source hashes.
    tables = []
    for base in (V, staged):
        table = json.loads((base / path).read_text(encoding="utf-8"))
        for source, digest in table.get("source_sha256", {}).items():
            if sha(base / path.parent / source) != digest:
                raise ValueError(f"Invalid source hash in {path}: {source}")
        if "coeff69.json" in table.get("source_sha256", {}):
            table["source_sha256"]["coeff69.json"] = "verified"
        tables.append(table)
    return same_values(*tables)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--strict", action="store_true", help="Require identical JSON bytes too.")
    args = parser.parse_args()
    files = [Path("tools/v50") / (k + ".json") for k in TABLES]
    files += [Path("projects/V50/src") / k for k in RTL]
    files += [Path("projects/V50/src/ui61")/k for k in ("bg.hex","ui61_layout.vh","arm.hex","sin.hex","wave.hex","f22.hex","f40.hex","spr.hex")]
    expected = {str(f): sha(V/f) for f in files}
    with tempfile.TemporaryDirectory(prefix="j280_v87_generate_") as temp:
        staged = Path(temp)
        scripts = staged / "tools/v50"
        scripts.mkdir(parents=True)
        for path in (V/"tools/v50").iterdir():
            if path.is_file() and path.suffix in (".py", ".v", ".json"):
                shutil.copyfile(path, scripts/path.name)
        shutil.copytree(V/"tools/ui61", staged/"tools/ui61", ignore=shutil.ignore_patterns("__pycache__"))
        shutil.copyfile(V/"VERSION", staged/"VERSION")
        mem = staged/"projects/V50/src/ui61"
        mem.mkdir(parents=True)
        shutil.copyfile(V/"projects/V50/src/ui61/wave.hex", mem/"wave.hex")
        for name in SCRIPTS:
            p = subprocess.run([sys.executable, "-B", str(scripts/(name+".py"))],
                               cwd=staged, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            if p.returncode:
                raise RuntimeError(name + ": " + p.stdout.decode(errors="replace"))
        subprocess.run([sys.executable, "-B", str(staged/"tools/ui61/ui61_gen.py"), "--emit"], cwd=staged, check=True)
        actual = {str(f): sha(staged/f) for f in files}
        differences = [f for f in files if expected[str(f)] != actual[str(f)]]
        for path in differences:
            if args.strict or path.suffix != ".json" or not table_matches(path, staged):
                raise ValueError(f"Regenerated content differs: {path}")
    report_dir = V / "docs/reports/v87"
    report_dir.mkdir(parents=True, exist_ok=True)
    (report_dir / "generation.json").write_text(json.dumps(dict(passed=True, version="v87",
        outputs=actual, reference_sha256=expected, numeric_tables=[str(f) for f in differences],
        runner_sha256=sha(Path(__file__))), indent=2), encoding="utf-8")
    print(f"Verified {len(files)} resources: {len(files) - len(differences)} byte-identical, "
          f"{len(differences)} numerically equivalent JSON tables.")


if __name__ == "__main__":
    main()

