"""Independent balance69 transactions, RTL equality and negative controls.

Only generates files and invokes Icarus. No serial/JTAG access.
"""
import argparse
import hashlib
import json
import math
import random
import re
import subprocess
import sys
from pathlib import Path
from fractions import Fraction
import numpy as np

from balance69_model import Balance69,DATA,TRACK74
from sim_tools import icarus

ROOT=Path(__file__).resolve().parents[2]
SIM=ROOT/'projects/V50/sim'
REPORT=ROOT/'docs/reports/v87/balance_unit'

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def moving_equilibrium_audit():
    """Independent dimensional check against v_ref/Kc, not the generated multiplier.

    Normal initialization and three real integer commits establish all inputs;
    no private model or RTL observer state is assigned. Fractional equilibrium
    drives are bounded by the nearest physically representable integer command.
    """
    gain=sum(DATA['matrices']['K'][4:]);qk=DATA['controller_fraction_bits']
    kc=Fraction(str(DATA['config']['motor_design']['Kc']));dt=Fraction(3,1000)
    rows=[]
    for compensate in (False,True):
        for vr in (-1248,-127,-64,-1,0,1,64,127,1248):
            exact_reference=Fraction(vr)/(dt*kc)
            applied=round(exact_reference/256);previous=applied*256
            b=Balance69()
            for _ in range(3):b.commit(applied)
            b.compute(0,0,0,vr,0,0,0,vr,True,compensate=compensate)
            actual_delta=b.request_q8-previous
            independent_delta=-(gain*(Fraction(previous)-exact_reference)//(1<<qk))
            missing_reference_delta=-((gain*previous)>>qk)
            assert abs(actual_delta-independent_delta)<=2,(vr,compensate,actual_delta,independent_delta)
            if abs(vr)==1248:
                assert abs(actual_delta)<=1,'Exact integer moving equilibrium lost'
                assert abs(missing_reference_delta)>256,'Missing-reference negative case not discriminating'
            if vr==0:assert actual_delta==0
            rows.append(dict(vr_q8=vr,compensate=compensate,applied_duty=applied,
                independent_reference_duty=float(exact_reference/256),actual_delta_q8=actual_delta,
                independent_delta_q8=int(independent_delta),missing_reference_delta_q8=missing_reference_delta))
    return dict(passed=True,cases=rows,
        scope='Moving-equilibrium arithmetic at zero pole/position/velocity error. Includes both signs, actual integer command histories and compensate on/off. No nonlinear tracking or reference preview claim.')

def linear_design_audit():
    """Nominal joint poles include sensor lag, quantized observer and delay.

    This is an unsaturated linear check, not a nonlinear or hardware result.
    Use the original floating physical plant against quantized controller
    matrices, so controller arithmetic is not also treated as plant truth.
    """
    scales=np.asarray(DATA['state_scales_per_physical_unit'],float)
    M=DATA['matrices'];qf=DATA['observer_fraction_bits'];qk=DATA['controller_fraction_bits']
    F=np.asarray(M['F'],float)/2**qf*scales[None,:]/scales[:,None]
    G=np.asarray(M['G'],float)/2**qf*256/scales
    L=np.asarray(M['L'],float)/2**qf*scales[[4,2]][None,:]/scales[:,None]
    K=np.asarray(M['K'],float)/2**qk;K[:4]*=scales[:4]/256
    physicalF=np.asarray(DATA['floating']['F'],float)[:5,:5]
    physicalG=np.asarray(DATA['floating']['G'],float)[:5]
    C=np.zeros((2,6));C[0,4]=1;C[1,2]=1
    def step(s):
        true=s[:5];estimated=s[5:11];history=s[11:14]
        actual=physicalF@true+physicalG*history[0]
        predicted=F@estimated+G*history[0]
        observed=np.array([actual[4],actual[2]])
        updated=predicted+L@(observed-C@predicted)
        load=updated[5]
        augmented=np.r_[updated[:4],history[1]+load,history[2]+load,history[2]+load]
        command=history[2]-float(K@augmented)
        return np.r_[actual,updated,history[1],history[2],command]
    joint=np.column_stack([step(v) for v in np.eye(14)])
    radius=float(np.max(np.abs(np.linalg.eigvals(joint))))
    observer_radius=float(np.max(np.abs(np.linalg.eigvals((np.eye(6)-L@C)@F))))
    assert radius<1,('Quantized joint nominal linear instability',radius)
    assert observer_radius<1,('Quantized observer instability',observer_radius)
    return dict(joint_nominal_radius=radius,observer_radius=observer_radius,states=14,
        scope='Original floating physical plant with angle-sensor lag, quantized six-state observer and controller, actual three-command history for two-sample input delay. Excludes saturation, clipping, friction, backlash, quantization noise and unknown dynamics.')

def transactions(compensate=True):
    b=Balance69();snap=[0]*3;rows=[];coverage=dict(computes=0,disabled=0,reinitializations=0,invalid=0,
        positive_outputs=0,negative_outputs=0,physical_saturated=0,virtual_saturated=0,load_saturated=0,
        origin_shifts=0,external_different_commands=0,history_distinct=0,state_clipped=0,
        positive_reference_velocity=0,negative_reference_velocity=0,zero_reference_velocity=0,schedule_zero=0,schedule_mid=0,schedule_full=0,schedule_weak=0)
    def step(reset=0,run=1,valid=1,psi=0,w=0,x=0,v=0,angle=0,raw=0,xh=0,vr=0,applied=None,origin=0,zero_integral=False):
        nonlocal b,snap
        ordinary=int(run and valid and (len(rows)%5==0) and abs(psi)<1638 and vr==0 and not zero_integral); weight=len(rows)%17; integral=0 if zero_integral else round(20000000*math.sin(len(rows)*.041))
        if ordinary:weight=integral=0
        if reset:b=Balance69();snap=[0]*3
        if not run:b.reset_observer()
        if run:
            if not b.initialized:coverage['reinitializations']+=1
            snap=b.history.copy();b.compute(psi,w,x,v,angle,raw,xh,vr,bool(valid),compensate=compensate,tracking_weight=weight,tracking_integral=integral,trajectory_task=bool(len(rows)%2),ordinary_hold=bool(ordinary))
        if applied is None:applied=b.u if run else 0
        assert -240<=applied<=240
        if origin:b.shift_origin(origin)
        b.commit(applied)
        inp=[reset,run,valid,psi,w,x,v,angle,raw,xh,vr,applied,origin,weight,integral,ordinary]
        expected=[b.u,b.request_q8,*b.z,*b.history,int(b.initialized),b.load_q8,b.virtual_q8,
                  b.innovation_theta,b.innovation_arm,*snap,b.schedule_weight,int(b.schedule_weak),b.tracking_weight,b.tracking_integral,int(b.ordinary_hold)]
        rows.append(inp+expected)
        coverage['schedule_zero']+=run and b.schedule_weight==0
        coverage['schedule_mid']+=run and 0<b.schedule_weight<16
        coverage['schedule_full']+=run and b.schedule_weight==16
        coverage['schedule_weak']+=run and b.schedule_weak
        coverage['ordinary_hold_samples']=coverage.get('ordinary_hold_samples',0)+ordinary
        coverage['computes']+=run;coverage['disabled']+=not run;coverage['invalid']+=run and not valid
        coverage['positive_outputs']+=run and b.u>0;coverage['negative_outputs']+=run and b.u<0
        coverage['physical_saturated']+=run and abs(b.u)==240
        coverage['virtual_saturated']+=run and abs(b.virtual_q8)==DATA['config']['virtual_limit_duty']*256
        coverage['load_saturated']+=run and abs(b.z[5])==DATA['config']['load_limit_duty']*65536
        coverage['state_clipped']+=run and any(abs(z)==(1<<34)-1 for z in b.z)
        coverage['origin_shifts']+=bool(origin);coverage['external_different_commands']+=applied!=b.u
        coverage['history_distinct']+=len(set(snap))==3
        coverage['positive_reference_velocity']+=run and vr>0
        coverage['negative_reference_velocity']+=run and vr<0
        coverage['zero_reference_velocity']+=run and vr==0

    # Delayed physical input can differ from the optimizer request due to an
    # outer mode, independent saturation or a capture-brake command.
    step(reset=1,run=0,applied=240)
    step(run=0,applied=-240)
    step(run=0,applied=73)
    for i in range(80):step(psi=0,angle=0,raw=0,applied=[240,-240,0,73,-61][i%5])
    for direction in (-1,1):
        step(reset=1,run=0,applied=direction*240)
        for i in range(400):
            psi=direction*round(1100*math.sin(i*.031))
            x=direction*round(80*256*math.sin(i*.011))
            step(psi=psi,w=direction*round(18000*math.cos(i*.031)),x=x,v=direction*round(600*math.cos(i*.011)),
                 angle=psi*256+direction*((i%9)-4),raw=x*256+direction*((i%11)-5),
                 xh=round(20*256*math.sin(i*.007)),vr=direction*(i%60-30),
                 valid=int(not (100<=i<120)),applied=direction*240 if 130<=i<150 else None,
                 origin=direction*1080 if i==250 else 0)
        for i in range(10):step(run=0,applied=0,origin=-direction*1080 if i==2 else 0)
        for i in range(25):step(psi=-direction*1000,angle=-direction*1000*256,raw=direction*15*65536)

    # Exact positive/negative thresholds, retained hysteresis, full blends and reset.
    for sign in (-1,1):
        step(reset=1,run=0)
        for psi0 in [3276]*4+[3277]*20+[2000]*8+[1638]*4+[1637]*20+[3277]*8:
            step(psi=sign*psi0,angle=sign*psi0*256,raw=sign*65536)
        step(run=0)
        assert b.schedule_weight==0 and not b.schedule_weak
        step(psi=sign*1638,angle=sign*1638*256)
        assert b.schedule_weight==0 and not b.schedule_weak
    rng=random.Random(690069)
    for i in range(3000):
        reset=int(i%401==0);run=int(i%127 not in (0,1,2,3,4));valid=int(i%31!=0)
        psi=rng.randrange(-8000,8001);x=rng.randrange(-150000,150001)
        step(reset=reset,run=run,valid=valid,psi=psi,w=rng.randrange(-160000,160001),x=x,v=rng.randrange(-15000,15001),
             angle=psi*256+rng.randrange(-256,257),raw=x*256+rng.randrange(-1024,1025),
             xh=rng.randrange(-500000,500001),vr=rng.randrange(-512,513),
             applied=rng.choice([-240,-239,-1,0,1,239,240]) if i%4==0 else None,
             origin=rng.choice([-1080,1080]) if i%173==0 else 0)

    # Numeric boundaries of the actual 32-bit input interface. The reference
    # and hardware must clip internal observer states rather than wrap them.
    for sign in (-1,1):
        step(reset=1,run=0,applied=sign*240)
        for i in range(15):
            step(psi=sign*32767,w=sign*2147483647,x=sign*2147483647,v=-sign*2147483647,
                 angle=-sign*8388607,raw=-sign*2147483647,xh=sign*500000,vr=-sign*512,
                 valid=int(i%4!=0),applied=-sign*240,origin=sign*1080 if i==7 else 0)
    # Encoder-count plateaus and single-count innovations exercise the v70
    # observer sensitivity at the real encoder resolution. The subsequent
    # angle/arm ramps cross both signed saturation boundaries without forcing
    # any internal state. These are arithmetic exercises, not plant trials.
    for sign in (-1,1):
        step(reset=1,run=0,applied=0)
        for i in range(96):
            count=sign*((i//12)%2)
            psi=sign*((i%7)-3)
            step(psi=psi,angle=psi*256,raw=count*65536)
        for i in range(64):
            psi=sign*min(8500,i*180)
            step(psi=psi,w=sign*60000,x=sign*i*256,v=sign*256,
                 angle=psi*256,raw=sign*i*65536)
    # Exact nominal moving equilibrium: vr=1248 counts/sample Q8 requires
    # 125 duty at Kc=13 and Ts=3 ms. Load histories only through normal commits.
    for sign in (-1,1):
        step(reset=1,run=0,applied=sign*125)
        step(run=0,applied=sign*125)
        step(run=0,applied=sign*125)
        step(v=sign*1248,vr=sign*1248,zero_integral=True)
        assert abs(b.request_q8-sign*125*256)<=1
        step(run=0,applied=0,origin=sign*1080)
        for vr in (sign*64,0,-sign*64):
            step(run=0,applied=0)
            step(v=vr,vr=vr)
    required=('ordinary_hold_samples','computes','disabled','reinitializations','invalid','positive_outputs','negative_outputs',
        'virtual_saturated','load_saturated','origin_shifts','external_different_commands','history_distinct','state_clipped',
        'positive_reference_velocity','negative_reference_velocity','zero_reference_velocity','schedule_zero','schedule_mid','schedule_full','schedule_weak')
    assert all(coverage[k]>0 for k in required),coverage
    assert coverage['physical_saturated']>0 if compensate else coverage['physical_saturated']==0,coverage
    return rows,coverage

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--no-negative-controls',action='store_true');args=ap.parse_args()
    REPORT.mkdir(parents=True,exist_ok=True);SIM.mkdir(parents=True,exist_ok=True)
    audit=linear_design_audit()
    moving=moving_equilibrium_audit()
    before={str(p.relative_to(ROOT)):sha(p) for p in (ROOT/'projects/V50/src/ordinary79_coeffs.vh',Path(__file__).with_name('ordinary79.json'),ROOT/'projects/V50/src/balance69.v',ROOT/'projects/V50/src/balance69_coeffs.vh',
        ROOT/'projects/V50/src/tracking76_coeffs.vh',Path(__file__).with_name('tracking76.json'),ROOT/'projects/V50/src/tracking74_coeffs.vh',Path(__file__).with_name('tracking74.json'),Path(__file__).with_name('generate_tracking74.py'),Path(__file__).with_name('design_tracking74.json'),ROOT/'projects/V50/src/gain72_coeffs.vh',Path(__file__).with_name('gain72.json'),Path(__file__).with_name('generate_gain72.py'),Path(__file__),Path(__file__).with_name('balance69_model.py'),Path(__file__).with_name('coeff69.json'),SIM/'balance79_tb.v')}
    checks=[];coverage={}
    compiler, vvp = icarus()
    def run(label,module,compensate,expect_pass=True):
        vector=SIM/f'balance79_vectors_{compensate}.txt';exe=REPORT/(label+'.vvp')
        cmd=[*compiler,'-g2005','-s','balance79_tb',f'-Pbalance79_tb.COMPENSATE={compensate}',
             '-I',str(ROOT/'projects/V50/src'),'-o',str(exe),str(SIM/'balance79_tb.v'),str(module)]
        p=subprocess.run(cmd,capture_output=True,text=True);log=p.stdout+p.stderr
        (REPORT/(label+'_compile.log')).write_text(log,encoding='utf-8')
        if p.returncode:raise RuntimeError(label+' compile failed: '+log)
        p=subprocess.run([vvp,'-n',str(exe),'+vectors='+str(vector)],capture_output=True,text=True);log=p.stdout+p.stderr
        (REPORT/(label+'.log')).write_text(log,encoding='utf-8')
        passed=p.returncode==0 and 'PASS balance69' in log and not re.search(r'FAIL|MISMATCH|FATAL',log)
        print(label,log[-1600:],flush=True)
        if expect_pass and not passed:raise RuntimeError(label+' failed')
        if not expect_pass and passed:raise RuntimeError(label+' negative control escaped detection')
        checks.append(dict(label=label,expected_pass=expect_pass,passed=passed,negative_control_detected=not passed if not expect_pass else None))
    for compensate in (1,0):
        rows,cov=transactions(bool(compensate));coverage[str(compensate)]=cov
        path=SIM/f'balance79_vectors_{compensate}.txt';path.write_text(''.join(' '.join(map(str,r))+'\n' for r in rows),encoding='ascii')
        run('compensated' if compensate else 'no_compensation',ROOT/'projects/V50/src/balance69.v',compensate)
    if not args.no_negative_controls:
        source=(ROOT/'projects/V50/src/balance69.v').read_text()
        mutations={
            'ordinary_bank_disabled':source.replace('else if(ordinary_hold_l) mb<=coeff_ordinary79(col);', "else if(1'b0) mb<=coeff_ordinary79(col);"),
            'trajectory_bank_disabled':source.replace('trajectory_task_l ? coeff_K76T(col,tracking_weight_l)', '1\'b0 ? coeff_K76T(col,tracking_weight_l)'),
            'tracking_disabled':source.replace('coeff_K74(col,tracking_weight_l)',"coeff_K74(col,5'd0)"),
            'missing_integral':source.replace('default:control_at=tracking_integral_l;',"default:control_at=36'sd0;"),
            'schedule_disabled':source.replace('if(SCHEDULE72_ENABLE)', 'if(0)'),
            'wrong_exit_threshold':source.replace('psi < SCHEDULE72_EXIT && psi > -SCHEDULE72_EXIT','psi <= SCHEDULE72_EXIT && psi >= -SCHEDULE72_EXIT'),
            'wrong_blend_signed_shift':source.replace('du<=schedule_numerator>>>4;', 'du<=schedule_numerator>>4;'),
            'missing_schedule_disable_reset':source.replace('initialized<=0;schedule_weight<=0;schedule_weak<=0;', 'initialized<=0;'),
            'wrong_weak_profile':source.replace('coeff_K72_weak(col)', 'coeff_K(col)'),
            'wrong_input_delay':source.replace('z_at(col) : $signed(sh0)','z_at(col) : $signed(sh1)'),
            'wrong_signed_rounding':source.replace("rounded8=value<0 ? -(((-value)+72'sd128)>>>8) : ((value+72'sd128)>>>8);","rounded8=value<0 ? ((value-72'sd128)>>>8) : ((value+72'sd128)>>>8);"),
            'missing_load_clip':source.replace('state_clip(clipped(temp,-LOAD_LIMIT,LOAD_LIMIT))','state_clip(temp)'),
            'missing_reference_equilibrium':source.replace('-reference_input_q8',''),
        }
        # The archived V69 gains are the negative-control fixture from this release.
        stale_gain = [-4820, -143895, -11791, -7430226, 2378179, 2305942, 35948265]
        stale = ['function signed [35:0] coeff_K74; input [2:0] index; input [4:0] weight; begin case(index)']
        for i, value in enumerate(stale_gain):
            sign = '-' if value < 0 else ''
            stale.append(f"3'd{i}: coeff_K74 = {sign}36'sd{abs(value)};")
        stale += ["default: coeff_K74=36'sd0;endcase end endfunction"]
        mutations['stale_v69_tracking_table'] = source.replace('`include "tracking74_coeffs.vh"', '\n'.join(stale))
        for name,text in mutations.items():
            assert text!=source,'Mutation did not apply: '+name
            file=REPORT/(name+'.v');file.write_text(text,encoding='ascii');run(name,file,1,False)
    assert before=={rel:sha(ROOT/rel) for rel in before},'Input changed during test'
    report=dict(passed=True,kind='standalone_behavioral_balance_unit_not_hardware',checks=checks,coverage=coverage,
        nominal_linear_audit=audit,moving_equilibrium_audit=moving,
        source_sha256=before,vector_sha256={str(p.relative_to(ROOT)):sha(p) for p in SIM.glob('balance79_vectors_*.txt')},
        scope='Compares all six observer states, command, request, innovation, virtual/load values, actual command history and initialization. Includes schedule weight and hysteresis state. No internal RTL states are forced.',
        limits='Not a full-core or final synthesis equivalence check; parent controller and I/O tested separately.')
    (REPORT/'result.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print('PASS balance72 independent verification',flush=True)

if __name__=='__main__':main()
