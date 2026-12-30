"""Compare every ADC code with the V85 model/RTL and probe the built top netlist."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

from rip_model import Core
from sim_tools import icarus, gowin_primitives

ROOT = Path(__file__).resolve().parents[2]
REPORT = ROOT / "docs/reports/v87"
SOURCE = ROOT / 'projects/V50/src'
TURN = 1 << 24
REFERENCE = 959


def expected(code):
    # Independent specification: the old transfer measured 90 degrees over
    # 1113 codes and another 90 over 1146. Re-reference both segments to the hanging reference measured on the bench.
    low = round((1 << 24) / 1113)
    high = round((1 << 24) / 1146)
    raw = ((code-952)*low // 4 if code < 2065 else
           TURN//4 + (code-2065)*high // 4)
    origin = (REFERENCE-952)*low // 4
    return (raw-origin+TURN//2) % TURN - TURN//2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--build', type=Path, help='Use the mapped top of this build')
    args = parser.parse_args()
    out = REPORT / ('angle_mapped' if args.build else 'angle_rtl')
    out.mkdir(parents=True, exist_ok=True)
    core = Core()
    codes = list(range(1 << 13))
    assert all(core.angle_meas(c) == expected(c) for c in codes)
    assert expected(REFERENCE) == 0 and expected(REFERENCE-1) < 0 < expected(REFERENCE+1)
    upright = min(range(137, 4226), key=lambda c: TURN//2-abs(expected(c)))
    assert upright == 3218 and abs(expected(upright)) >= TURN//2 - (1 << 12)
    if args.build:
        # Both slopes, the measurement wrap, physical rails and new resting pose.
        codes = sorted(set(codes[::79]) | set(range(upright-8,upright+9)) | set(range(REFERENCE-12,REFERENCE+13)) |
                       {135,136,137,138,951,952,2064,2065,2066,3211,4224,4225,4226,4227})
    vectors = out / 'angles.txt'
    vectors.write_text(''.join(f'{c} {expected(c)} {int(136<c<4226)}\n' for c in codes))
    executable = out / 'test.vvp'
    bench = ROOT / 'projects/V50/sim/rod_calibration81_tb.v'
    compiler, vvp = icarus()
    cmd = [*compiler, '-g2012', '-s', 'rod_calibration81_tb', '-o', executable]
    result = dict(passed=False, transactions=len(codes), model_codes=1 << 13,
                  measured_hanging_code=REFERENCE, predicted_upright_code=upright)
    if args.build:
        build = args.build.resolve()
        netlist = build / 'projects/V50/impl/gwsynthesis/V50.vg'
        prim = gowin_primitives()
        cmd += ['-DMAPPED', bench, netlist, prim]
        cwd = build / 'projects/V50'
        result.update(netlist=str(netlist), netlist_sha256=hashlib.sha256(netlist.read_bytes()).hexdigest())
    else:
        cmd += ['-I', SOURCE, bench, SOURCE/'rip_core.v', SOURCE/'balance69.v']
        cwd = ROOT / 'projects/V50'
    with (out/'compile.log').open('w') as log:
        subprocess.run(cmd, cwd=cwd, stdout=log, stderr=subprocess.STDOUT, check=True)
    run = subprocess.run([vvp, '-n', executable,
                          '+vectors='+vectors.as_posix()], cwd=cwd, capture_output=True, text=True)
    (out/'simulation.log').write_text(run.stdout+run.stderr)
    run.check_returncode()
    assert f'PASS {len(codes)} sensor transactions' in run.stdout, run.stdout[-1500:]
    result['passed'] = True
    name = 'rod_calibration_mapped.json' if args.build else 'rod_calibration_rtl.json'
    (REPORT/name).write_text(json.dumps(result, indent=2))
    print(json.dumps(result))


if __name__ == '__main__':
    main()
