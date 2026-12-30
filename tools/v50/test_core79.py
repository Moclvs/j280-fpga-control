"""Shared V79 scenarios and field definitions for the V87 full-core regression."""
import json
import math
from pathlib import Path

from gen_params import gen
from rip_model import Core

CORE_KEYS=['u','mode','psi','w','x','v','E','origin','n','sq','ei','ufq','hr','q_level','q_count','q_anchor','q_wavg','vf','capture_brake','capture_brake_n','energy_brake','xh','tb','tbi',
           'precision_state','precision_weight','precision_dwell','precision_rate_q8','vr']
KEYS=CORE_KEYS+['z'+str(i) for i in range(6)]+['h'+str(i) for i in range(3)]+['binit','brequest','bload','bvirtual','bgain','bweak','btrack','bintegral']
KEYS+=['startup76_active','startup76_age','energy_pending77','energy_rearm77','ordinary_hold79','turn_gap79']
INPUTS=['code','encoder','sw1','sw2','tracking','target_q4','reset']
def startup79_cases():
    rows=json.loads(Path(__file__).with_name('startup79_turn_inputs.json').read_text())['rows']
    code,encoder=rows[-1][:2]
    return [('startup79_repeated_positive_integral_turn',rows+[(code,encoder,0,1,0,0)])]

def startup77_cases(short=False):
    fixture=Path(__file__).with_name('startup77_inputs.json')
    return [('startup77_missed_blind_turn_then_stop',json.loads(fixture.read_text())['rows'])]
def up(n=410,origin=10000):
    return [(3211,origin,int(i==2),0,0,0) for i in range(n)]

def quantized_sequence(n=96):
    """External one-count encoder plateaus, small ADC noise and signed ramps."""
    seq=up()
    seq += [(3211+(i%7)-3,10000+(i//12)%2,0,0,0,0) for i in range(n)]
    for direction in (1,-1):
        seq += [(3211+direction*min(600,i*12),10000+direction*i,0,0,0,0) for i in range(64)]
        seq += [(3211,10000,0,1,0,0)]*3
        seq += up(16)
    return seq

def ordinary_wall_cases(short=False):
    """Enter HOLD outside the wall and exercise exactly +/-100 and adjacent encoder counts."""
    out=[]
    for sign in ((1,) if short else (-1,1)):
        rows=[(952,10000,int(i==2),0,0,0) for i in range(8)]
        rows += [(952,10000+sign*110,0,0,0,0)]*36
        rows += [(3211,10000+sign*110,0,0,0,0)]*520
        for counts in (101,100,99,-101,-100,-99):
            rows += [(3211,10000+sign*counts,0,0,0,0)]*48
        rows += [(3211,10000,0,1,0,0)]
        out.append(('cold_hold_outside_wall_then_signed_exact_boundaries_'+str(sign),rows))
    return out

def task_cases(short=False):
    """Real input strobes cover numeric task routing; no internal state forcing.

    tracking is a two-bit selector: 0 ordinary, 1 position, 2 trajectory.
    Sensor trajectories below exercise arithmetic, not closed-loop performance.
    """
    dwell=80 if short else 256
    seq=up()
    seq += [(3211,10000,0,0,1,0)]*dwell
    seq += [(3211,10000,0,0,1,640)]*dwell
    # Position -> trajectory without dropping the tracking-enable condition.
    seq += [(3211,10000+(i//16),0,0,2,640+3*i) for i in range(dwell)]
    seq += [(3211,10000+(dwell//16)-(i//16),0,0,2,640+3*dwell-3*i) for i in range(dwell)]
    seq += [(3211,10000,0,0,1,-640)]*dwell
    # Precision recovery must enter/bypass at risk and return gradually.
    seq += [(3211+round(21/360*4*1146),10000,0,0,1,-640)]*48
    seq += [(3211,10000,0,0,1,0)]*(dwell*2)
    seq += [(3211,10000,0,0,2,(-1 if i<dwell//2 else 1)*16) for i in range(dwell)]
    seq += [(3211,10000,0,0,0,0)]*dwell
    seq += [(3211,10000,0,0,2,0)]*dwell
    seq += [(3211,10000,0,0,3,30000)]*16  # reserved selector is ordinary
    seq += [(3211,10000,0,1,2,16)]*5
    result=[('task_position_trajectory_switch_recovery_stop',seq)]
    if not short:
        seq=up()+[(3211,10000,0,0,2,0)]*256
        seq += [(4000,10000,0,0,2,1000)]*160
        seq += [(3211,10000,0,0,2,0)]*600
        seq += [(0,10000,0,0,1,0)]*110
        seq += [(952,10000,0,1,1,0)]*5
        seq += [(3211,10000,int(i==2),0,1,0) for i in range(600)]
        seq += [(3211,10000,0,0,0,0)]*16
        result.append(('task_loss_blind_fault_stop_restart',seq))
        for direction in (-1,1):
            seq=up()
            for task in (1,2,1,0,2):
                seq += [(3211,10000,0,0,task,direction*32767)]*400
            seq += [(3211,10000,0,1,0,0)]*5
            result.append(('task_reference_velocity_limits_'+str(direction),seq))
    return result

def startup_cases(short=False):
    out=[]
    for direction in (-1,1):
        initial=3211+round(direction*-math.radians(45)*719)
        seq=[(initial,10000,0,0,0,0)]*100
        seq += [(3211+round(direction*(-math.radians(45)+3*.003*i)*719),10000,int(i==0),0,0,0) for i in range(80)]
        seq += [(3211,10000,0,1,0,0)]*4
        out.append(('startup76_slow_approach_'+str(direction),seq))
    if not short:
        out.append(('startup76_timeout_stop_restart',[(952,10000,int(i==3),0,0,0) for i in range(2010)]+[(952,10000,0,1,0,0)]*3+[(952,10000,int(i==2),0,0,0) for i in range(12)]))
    return out

def cases():
    first=up()
    first += [(3211+round(25*math.sin(i*.147)),10000+round(4*math.sin(i*.147+.7)),0,0,0,0) for i in range(600)]
    first += [(3211,10000,0,0,1,640 if i<90 else -640) for i in range(180)]
    first += [(0,10000,0,0,0,0) for i in range(110)]
    first += [(952,10000,0,1,0,0) for _ in range(8)]
    first += [(952,10000,int(i==2),0,0,0) for i in range(20)]
    out=[('natural_hold_track_blind_stop_restart',first)]
    out.append(('encoder_plateaus_and_signed_saturation',quantized_sequence()))
    for sign in (-1,1):
        seq=up()
        seq += [(3211,10000,0,0,1,sign*16)]*1024
        seq += [(3211,10000,0,0,1,-sign*16)]*1024
        seq += [(3211,10000,0,0,0,0)]*8
        seq += [(3211,10000,0,0,1,sign)]*64
        seq += [(3211,10000,0,1,0,0)]*3
        out.append(('small_tracking_integral_'+str(sign),seq))
    for direction,origin in ((1,10000),(-1,65534)):
        seq=up(origin=origin)
        seq += [(3211,(origin+direction*i)&65535,0,0,0,0) for i in range(1,651)]
        seq += [(952,(origin+direction*1300)&65535,0,0,0,0) for _ in range(700)]
        seq += [(952,(origin+direction*1300)&65535,0,1,0,0) for _ in range(5)]
        out.append(('arm_boundary_wrap_'+str(direction),seq))
    seq=up()
    for code,n in ((3450,80),(2800,120),(3850,180),(2500,180),(3211,450)):
        seq += [(code,10000,0,0,0,0)]*n
    seq += [(3211,10000,0,1,0,0)]*5
    out.append(('both_large_angle_signs',seq))
    # Externally driven ADC trajectories cross the predictive-capture domain.
    # These are bit-exact arithmetic exercises, not physical recovery claims.
    for direction in (1,-1):
        initial=3211+round(direction*-math.radians(45)*719)
        seq=[(initial,10000,0,0,0,0)]*100
        seq += [(3211+round(direction*(-math.radians(45)+9*.003*i)*719),10000,int(i==0),0,0,0) for i in range(47)]
        seq += [(3211,10000,0,0,0,0)]*400
        seq += [(3211,10000,0,1,0,0)]*5
        out.append(('capture_approach_'+str(direction),seq))
    return out+task_cases()+startup_cases()+integral_handoff_cases()+startup77_cases()+startup79_cases()+ordinary_wall_cases()

def integral_handoff_cases():
    """Accumulate through real sensor/target strobes before a high-state handoff.

    The stopping condition sizes the fixture for the final position ramp. No
    controller state is injected, including in mapped-top replay.
    """
    out=[]
    for sign in (-1,1):
        seq=up();c=Core()
        for sample in seq:c.step(*sample)
        limit=c.p['TRK_BMAX']<<c.p['TRK_ISH']
        for _ in range(2400):
            sample=(3211,10000,0,0,1,sign*32767)
            seq.append(sample);c.step(*sample)
            if abs(c.tbi)>limit//4:break
        else:raise AssertionError('Natural input trace did not reach rebase boundary')
        seq += [(3211,10000,0,0,2,sign*32767)]*8
        seq += [(3211,10000,0,0,1,sign*32767)]*8
        seq += [(3211,10000,0,1,2,0)]*3
        out.append(('high_integral_task_handoff_'+str(sign),seq))
    return out
