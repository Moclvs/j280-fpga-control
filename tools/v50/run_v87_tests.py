"""v87 production control, interface and full-screen LCD regression."""
import argparse
import datetime
from concurrent.futures import ThreadPoolExecutor
from threading import Lock
import hashlib
import json
import os
from pathlib import Path
import re
from sim_tools import icarus
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]
V=ROOT/'projects/V50';T=ROOT/'projects/TEST/src';SIM=V/'sim'
REPORT=ROOT/'docs/reports/v87'

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--iverilog', help='Icarus compiler path, defaults to J280_IVERILOG or PATH')
    ap.add_argument('--control-only',action='store_true',help='Rerun changed control RTL and all top-level control interfaces; retain separately verified unchanged LCD evidence.')
    ap.add_argument('--out',type=Path,help='Independent run directory for logs, simulators and the LCD frame')
    args=ap.parse_args()
    outdir=(args.out or ROOT/'docs/reports/v87/behavioral').resolve();outdir.mkdir(parents=True,exist_ok=True)
    REPORT.mkdir(parents=True,exist_ok=True)
    compiler, vvp = icarus(args.iverilog)
    os.environ['J280_IVERILOG'] = str(compiler[0])
    summary_name='control_regression.json' if args.control_only else 'regression.json'
    case_names=("rip_core_tb","top_v50_smoke_tb","top_v61_keys_tb","top_v63_keypad_tb","top_angle80_tb","circle80_geometry_tb","top_sine85_tb","ui_data61_tb","ui61_cont_tb","dash61_frame_tb","balance79_tb")
    def hashes():
        paths=[*sorted((V/'src').glob('*80*.vh')),*sorted((ROOT/'tools/v50').glob('*80*.json')),ROOT/'tools/v50/encoder_scale79.py',V/'src/arm_scale79.vh',*[SIM/(name+'.v') for name in case_names],V/'src/ordinary79_coeffs.vh',ROOT/'tools/v50/ordinary79.json',ROOT/'tools/v50/reference78_model.py',V/'src/trajectory78_planner.vh',V/'src/ui61/quintic78.hex',ROOT/'tools/v50/trajectory78.json',ROOT/'tools/v50/generate_trajectory78.py',V/'src/trajectory78_params.vh',ROOT/'tools/v50/tracking76.json',V/'src/tracking76_coeffs.vh',ROOT/'tools/v50/tracking74.json',ROOT/'tools/v50/design_tracking74.json',ROOT/'tools/v50/generate_tracking74.py',V/'src/tracking74_coeffs.vh',ROOT/"tools/v50/gain72.json",ROOT/"tools/v50/generate_gain72.py",V/"src/gain72_coeffs.vh",ROOT/"tools/v50/sim_tools.py",V/'src/v50_telemetry.v',V/'src/rip_core.v',V/'src/balance69.v',V/'src/balance69_coeffs.vh',ROOT/'tools/v50/rip_core.tmpl.v',
               ROOT/'tools/v50/rip_model.py',ROOT/'tools/v50/gen_params.py',ROOT/'tools/v50/balance69_model.py',
               ROOT/'tools/v50/capture69_model.py',ROOT/'tools/v50/coeff69.json',ROOT/'tools/v50/capture69_lut.json',
               ROOT/'tools/v50/design69.json',V/'src/top_v50.v',V/'src/lcd_dash61.v',V/'src/lcd_driver.v',V/'src/ui_data61.v',V/'src/ui61/bg.hex',
               Path(__file__),ROOT/'tools/v50/test_core86.py',ROOT/'tools/v50/test_balance86.py',ROOT/'tools/v50/make_vectors.py',ROOT/'tools/v50/plant.py',ROOT/'tools/v50/real_plant.py',ROOT/'VERSION',
               ROOT/'tools/ui61/verify_version.py',ROOT/'tools/ui61/frame_tb_gen.py',SIM/'position87_tb.v',V/'src/ui_core61.v',ROOT/'tools/ui61/check_position87.py']
        return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    initial_hashes=hashes()
    results=[]; result_lock=Lock()
    def run(label,cmd,cwd=ROOT,expect=None,expected_negative_controls=False):
        print('RUN',label,flush=True)
        started=datetime.datetime.now(datetime.timezone.utc).isoformat()
        p=subprocess.run(list(map(str,cmd)),cwd=cwd,capture_output=True,text=True,errors='replace')
        output=p.stdout+p.stderr
        (outdir/(label+'.log')).write_text(output,encoding='utf-8')
        print(output,flush=True)
        # Anchored error forms avoid treating the successful '0 mismatches' as failure.
        failed=p.returncode!=0 or (not expected_negative_controls and bool(re.search(r'^\s*(?:FAIL(?:ED)?\b|MISMATCH\b|FATAL:)|Unable to open',output,re.M|re.I)))
        if expect and expect not in output:failed=True
        with result_lock:
            results.append(dict(name=label,command=list(map(str,cmd)),cwd=str(cwd),started=started,exit_code=p.returncode,passed=not failed))
            (outdir/summary_name).write_text(json.dumps(dict(passed=not failed and all(r['passed'] for r in results),complete=False,source_hashes=initial_hashes,checks=results),indent=2),encoding='utf-8')
        if failed:raise RuntimeError('Regression failed: '+label)
    # Full core regression runs independently; avoid writing its vectors concurrently.
    run('balance69_unit',[sys.executable,ROOT/'tools/v50/test_balance86.py'],expect='PASS balance72 independent verification',expected_negative_controls=True)
    run('single_turn_commands',[sys.executable,ROOT/'tools/v50/test_angles80.py'],expect='OK')
    run('host_telemetry',[sys.executable,ROOT/'tools/capture71/test_protocol.py'],expect='OK')
    run('rod_calibration',[sys.executable,ROOT/'tools/v50/test_rod_calibration86.py'],expect='"passed": true')
    run('make_vectors',[sys.executable,ROOT/'tools/v50/make_vectors.py'],expect='samples; mode histogram')
    if not args.control_only:
        run('frame_inputs',[sys.executable,ROOT/'tools/ui61/frame_tb_gen.py','gen'],expect='written')
    ui=SIM/'ui61';ui.mkdir(exist_ok=True)
    (ui/'ui61_paths.vh').write_text((V/'src/ui61/ui61_paths.vh').read_text().replace('"src/ui61/','"../src/ui61/'),encoding='utf-8')
    top=[V/'src'/x for x in ('top_v50.v','rip_core.v','balance69.v','v50_telemetry.v','keypad4x4.v','clk_div.v','lcd_driver.v','ui_snapshot.v','ui_core61.v','ui_data61.v','lcd_dash61.v')]
    top += [T/x for x in ('adc.v','encoder.v','motor_ctrl.v','uart_tx.v','uart_rx.v')]
    history=(outdir/'position87_history.hex').as_posix()
    if not args.control_only:
        exe=outdir/'position87_tb.vvp'
        run('position87_compile',[*compiler,'-g2005','-s','position87_tb','-DV50_SIMULATION',f'-I{V / "src"}','-o',exe,SIM/'position87_tb.v',*top],SIM)
        run('position87_history',[vvp,'-n',exe,'+history='+history],SIM,expect='PASS position history')
    cases=[('rip_core_tb',[V/'src/rip_core.v',V/'src/balance69.v']),
           ('top_v50_smoke_tb',top),('top_v61_keys_tb',top),('top_v63_keypad_tb',top),
           ('top_angle80_tb',top),('top_sine85_tb',top),
           ('circle80_geometry_tb',[V/'src/rip_core.v',V/'src/balance69.v']),
           ('ui_data61_tb',[V/'src/ui_data61.v']),('ui61_cont_tb',[V/'src/ui_data61.v']),
           ('dash61_frame_tb',[V/'src/lcd_dash61.v',V/'src/lcd_driver.v'])]
    if args.control_only:cases=cases[:7]
    def run_testbench(case):
        name,sources=case
        out=outdir/(name+'.vvp')
        bench=SIM/(name+'.v')
        if name=='dash61_frame_tb':
            frame=(outdir/'dash61_frame.txt').as_posix()
            bench=outdir/'dash61_frame_tb.v'
            bench.write_text((SIM/'dash61_frame_tb.v').read_text().replace(chr(34)+'dash61_frame.txt'+chr(34),chr(34)+frame+chr(34)))
        run(name+'_compile',[*compiler,'-g2005','-DV50_SIMULATION',f'-I{V / "src"}','-o',out,bench,*sources],SIM)
        run(name,[vvp,'-n',out]+(['+history='+history] if name=='dash61_frame_tb' else []),SIM,expect='dumped 384000 pixels' if name=='dash61_frame_tb' else 'PASS')
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(run_testbench,cases))
    if not args.control_only:
        run('lcd_pixels',[sys.executable,ROOT/'tools/ui61/frame_tb_gen.py','check',outdir/'dash61_frame.txt'],expect='mismatches 0')
        run('position87_pixels',[sys.executable,ROOT/'tools/ui61/check_position87.py',outdir/'dash61_frame.txt',history,300],expect='PASS trajectory pixels')
        for visible in (0, 79):
            dump=(outdir/f'position_{visible}.txt').as_posix()
            run(f'position87_frame_{visible}',[vvp,'-n',outdir/'dash61_frame_tb.vvp','+history='+history,f'+count={visible}','+dump='+dump],SIM,expect='dumped 384000 pixels')
            run(f'position87_pixels_{visible}',[sys.executable,ROOT/'tools/ui61/check_position87.py',dump,history,visible],expect='PASS trajectory pixels')
        run('version_pixels',[sys.executable,ROOT/'tools/ui61/verify_version.py',outdir/'dash61_frame.txt'],expect='PASS')
    final_hashes=hashes()
    if initial_hashes!=final_hashes:raise RuntimeError('Source changed while regression was running; results must not be attributed to final sources')
    report=dict(run_directory=str(outdir),version=(ROOT/'VERSION').read_text().strip(),passed=True,complete=True,checks=results,
                source_hashes=final_hashes,
                scope='v87 controller and six-state balance unit, closed-loop vectors and top interfaces; LCD excluded in this control-only pass.' if args.control_only else 'v87 controller, six-state balance unit with negative controls, closed-loop input vectors, top interfaces, full LCD and version pixels; no hardware access.')
    (REPORT/summary_name).write_text(json.dumps(report,indent=2),encoding='utf-8')
    print('PASS v87 final control regressions' if args.control_only else 'PASS ALL v87 regressions',flush=True)

if __name__=='__main__':main()




