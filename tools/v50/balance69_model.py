"""Independent integer reference for the v69 clock-sequenced balance unit."""
from pathlib import Path
import json

DATA=json.loads(Path(__file__).with_name('coeff69.json').read_text())
CFG=DATA['config'];M=DATA['matrices'];QF=DATA['observer_fraction_bits'];QK=DATA['controller_fraction_bits']
TRACK74=json.loads(Path(__file__).with_name('tracking74.json').read_text())
TRACK76=json.loads(Path(__file__).with_name('tracking76.json').read_text())
GAIN72=json.loads(Path(__file__).with_name('gain72.json').read_text())
ORDINARY79=json.loads(Path(__file__).with_name('ordinary79.json').read_text())

def clip(v,lo,hi):return max(lo,min(hi,v))
def rnd8(v):return (v+128)>>8 if v>=0 else -((-v+128)>>8)

class Balance69:
    def __init__(s):
        s.z=[0]*6;s.history=[0]*3;s.initialized=False;s.request_q8=0;s.load_q8=0;s.virtual_q8=0
        s.innovation_theta=0;s.innovation_arm=0;s.u=0
        s.schedule_weight=0;s.schedule_weak=False;s.tracking_weight=0;s.tracking_integral=0;s.ordinary_hold=False
    def reset_observer(s):s.initialized=False;s.schedule_weight=0;s.schedule_weak=False;s.tracking_weight=0;s.tracking_integral=0;s.ordinary_hold=False
    def commit(s,u):s.history=s.history[1:]+[int(u)*256]
    def shift_origin(s,counts):s.z[2]-=counts*65536
    def compute(s,psi,w,x,v,angle_q8,raw_arm_q16,xh,vr,valid,compensate=True,tracking_weight=0,tracking_integral=0,trajectory_task=False,ordinary_hold=False):
        s.tracking_weight=clip(tracking_weight,0,16);s.tracking_integral=tracking_integral
        s.ordinary_hold=bool(ordinary_hold)
        if GAIN72['enabled']:
            if abs(psi)>=GAIN72['enter_abs_psi_bam']:s.schedule_weak=True
            elif abs(psi)<GAIN72['exit_abs_psi_bam']:s.schedule_weak=False
            s.schedule_weight=clip(s.schedule_weight+(1 if s.schedule_weak else -1),0,16)
        else:s.schedule_weight=0;s.schedule_weak=False
        if not s.initialized:
            pred=[psi<<16,w<<8,x<<8,v<<8,psi<<16,0]
            s.initialized=True
        else:
            # history[0] was applied during the interval that just ended.
            # history[1:3] are still pending at the measured sample boundary.
            pred=[(sum(int(a)*b for a,b in zip(M['F'][i],s.z))+int(M['G'][i])*s.history[0])>>QF for i in range(6)]
        error=[clip((angle_q8<<8)-pred[4],-(1<<34)+1,(1<<34)-1) if valid else 0,
               clip(raw_arm_q16-pred[2],-(1<<34)+1,(1<<34)-1)]
        s.innovation_theta,s.innovation_arm=error
        s.z=[clip(pred[i]+(sum(int(a)*b for a,b in zip(M['L'][i],error))>>QF),-(1<<34)+1,(1<<34)-1) for i in range(6)]
        load_lim=CFG['load_limit_duty']*65536;s.z[5]=clip(s.z[5],-load_lim,load_lim)
        s.load_q8=rnd8(s.z[5]) if compensate else 0
        # Moving equilibrium: input history must be relative to the nominal
        # drive needed to sustain reference velocity, not relative to zero.
        ref_product=vr*DATA['reference_input_gain_q16']
        ref_u=(ref_product+32768)>>16 if ref_product>=0 else -((-ref_product+32768)>>16)
        ref_u=clip(ref_u,-CFG['physical_limit_duty']*256,CFG['physical_limit_duty']*256)
        states=[s.z[0],s.z[1],s.z[2]-(xh<<8),s.z[3]-(vr<<8),
                s.history[1]+s.load_q8-ref_u,s.history[2]+s.load_q8-ref_u,s.history[2]+s.load_q8-ref_u,s.tracking_integral]
        gains=(TRACK76 if trajectory_task else TRACK74)['interpolated_K'][s.tracking_weight]
        if s.ordinary_hold:gains=ORDINARY79['K']
        du=-(sum(int(a)*b for a,b in zip(gains,states))>>QK)
        if s.schedule_weight:
            weak_du=-(sum(int(a)*b for a,b in zip(GAIN72['weak_K'],states))>>QK)
            du=(du*(16-s.schedule_weight)+weak_du*s.schedule_weight)>>4
        limit=CFG['virtual_limit_duty']*256
        s.virtual_q8=clip(s.history[2]+s.load_q8+du,-limit,limit)
        s.request_q8=s.virtual_q8-s.load_q8
        limit=CFG['physical_limit_duty'];s.u=clip(rnd8(s.request_q8),-limit,limit)
        return s.u
