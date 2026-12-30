"""Integer reference of the V85 top reference scheduler; no plant/control feedback."""
from pathlib import Path
from encoder_scale79 import POS_STEP_COUNTS

POS_MID_COUNTS = 2 * POS_STEP_COUNTS
POS_LIMIT_COUNTS = 4 * POS_STEP_COUNTS
import json
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
CONFIG=json.loads((HERE/'trajectory78.json').read_text())
ROM=[int(s,16) for s in (ROOT/'projects/V50/src/ui61/wave.hex').read_text().split()]
ROM=[v-256 if v>=128 else v for v in ROM]
LUT=[int(s,16) for s in (ROOT/'projects/V50/src/ui61/quintic78.hex').read_text().split()]
def wrap_counts(value):
    """Canonical single-turn counts, with +540 for the half-turn tie."""
    return (value + 539) % 1080 - 539


def clip(v,lo,hi):return max(lo,min(hi,v))
class Reference78:
    def __init__(self,planner_enabled=True):self.planner_enabled=bool(planner_enabled);self.reset()
    def reset(self):
        self.ext_mode=self.traj_type=self.pos_target=self.phase=self.ref1=self.ref2=0
        self.angle_line=False;self.angle_text=""
        self.plan_kind=0;self.plan_x=0;self.plan_v=0;self.ref_delta=0;self.square_segment=7;self.square_start=0;self.reference_pending=0
    def raw_q8(self):
        if self.ext_mode!=2:return self.pos_target*256
        ph=self.phase;j=ph>>8;k=self.traj_type*256
        w=ROM[k+j]*256+(ROM[k+((j+1)&255)]-ROM[k+j])*(ph&255)
        return (w*CONFIG['amplitude_counts'])>>7
    def output(self):
        return self.pos_target << 4 if self.ext_mode == 1 else self.ref2 >> 4
    def state(self):
        return {k:getattr(self,k) for k in ('ext_mode','traj_type','pos_target','phase','ref1','ref2','plan_kind','plan_x','plan_v','ref_delta','square_segment','square_start','reference_pending')}
    def step(self,mode,x_q8,done=True,rx_byte=None,kp_ev=0,sw3=False,sw4=False):
        # Events observe pre-clock state, as Verilog nonblocking assignments do.
        old_task,old_wave,old_pos=self.ext_mode,self.traj_type,self.pos_target
        if isinstance(rx_byte,str):rx_byte=ord(rx_byte)
        selection = None
        if rx_byte is not None:
            char = chr(rx_byte)
            if char == '@':
                self.angle_line=True;self.angle_text=''
            elif self.angle_line:
                if char in '\r\n':
                    digits=self.angle_text
                    if len(digits)==3 and digits.isascii() and digits.isdigit() and int(digits)<=360:
                        selection=wrap_counts(int(digits)*3)
                    self.angle_line=False
                elif len(self.angle_text)<4:
                    self.angle_text+=char
                rx_byte=None
        raw=self.raw_q8();old_ref=self.ref2
        if done:
            pending=self.reference_pending;self.reference_pending=0
            if mode!=3:self.phase=0
            elif old_task==2:self.phase=(self.phase+CONFIG['phase_step'])&65535
            if mode!=3 or old_task!=2:
                self.ref1=self.ref2=x_q8;self.plan_x=x_q8<<4;self.plan_v=self.ref_delta=0;self.plan_kind=0;self.square_segment=7;self.square_start=x_q8<<4
            elif pending:
                self.phase=0;self.ref1=old_ref;self.plan_x=old_ref<<4;self.plan_v=self.ref_delta=0;self.plan_kind=0;self.square_segment=7;self.square_start=old_ref<<4
            elif self.planner_enabled and old_task==2 and old_wave==2:
                t=CONFIG['triangle'];ph=(self.phase-CONFIG['phase_step']+t['preview_phase'])&65535
                px=self.plan_x if self.plan_kind==2 else old_ref<<4
                pv=self.plan_v if self.plan_kind==2 else self.ref_delta
                ff=t['velocity_q12'] if ph<16384 or ph>=49152 else -t['velocity_q12']
                wanted=clip(ff+(((raw<<4)-px)>>t['error_shift']),-t['velocity_q12'],t['velocity_q12'])
                self.plan_v=clip(wanted,pv-t['acceleration_q12'],pv+t['acceleration_q12']);self.plan_x=px+self.plan_v
                sh=t['output_filter_shift'];self.ref2=old_ref+(((self.plan_x>>4)-old_ref+(1<<(sh-1)))>>sh);self.ref1=self.ref2
                self.ref_delta=(self.ref2-old_ref)<<4;self.plan_kind=2;self.square_segment=7;self.square_start=self.plan_x
            elif self.planner_enabled and old_task==2 and old_wave==3:
                ph=(self.phase-CONFIG['phase_step'])&65535;end=CONFIG['square']['endpoint_q12']
                if ph<8192:seg=0;fraction=ph*8;goal=end
                elif ph<24576:seg=1;fraction=0;goal=end
                elif ph<40960:seg=2;fraction=(ph-24576)*4;goal=-end
                elif ph<57344:seg=3;fraction=0;goal=-end
                else:seg=4;fraction=(ph-57344)*8;goal=0
                px=self.plan_x if self.plan_kind==3 else old_ref<<4
                base=self.square_start if self.plan_kind==3 and self.square_segment==seg else px
                if seg in (1,3):new=goal
                else:
                    j=fraction>>8;f=fraction&255;weight=LUT[j]+((LUT[j+1]-LUT[j])*f>>8)
                    new=base+((goal-base)*weight>>16)
                self.plan_x=new;self.plan_v=new-px;self.square_start=base;self.square_segment=seg;self.plan_kind=3
                sh=CONFIG['square']['output_filter_shift']
                self.ref2=old_ref+(((new>>4)-old_ref+(1<<(sh-1)))>>sh) if sh else new>>4
                self.ref1=self.ref2;self.ref_delta=(self.ref2-old_ref)<<4
            else:
                sh=4 if old_task==2 and old_wave in (0,2) else 5;prev=self.ref1
                self.ref1+=((raw-self.ref1+(1<<(sh-1)))>>sh);self.ref2+=((prev-self.ref2+(1<<(sh-1)))>>sh)
                self.ref_delta=(self.ref2-old_ref)<<4;self.plan_x=self.ref2<<4;self.plan_v=self.ref_delta;self.plan_kind=0;self.square_segment=7;self.square_start=self.plan_x
        # Same-cycle task changes have final assignment priority.
        if sw3 or kp_ev&(1<<4) or rx_byte==ord('p'):
            self.plan_kind=0;self.reference_pending=0
            if old_task!=1:self.ext_mode=1;self.pos_target=0;self.ref1=self.ref2=x_q8;self.ref_delta=0
            elif sw3:self.pos_target=wrap_counts(old_pos+3)
        if sw4 or kp_ev&(1<<3) or rx_byte==ord('t'):
            self.plan_kind=0;self.reference_pending=1
            if old_task!=2:self.ext_mode=2;self.traj_type=0;self.phase=0
            elif old_wave==3:self.ext_mode=0
            else:self.traj_type=old_wave+1;self.phase=0
        if rx_byte==ord('n') or kp_ev&(1<<2):self.ext_mode=0;self.plan_kind=0;self.reference_pending=0
        if kp_ev&0x0f00:
            self.ext_mode=2;self.phase=0;self.plan_kind=0;self.reference_pending=1
            self.traj_type=next(i for i in range(4) if kp_ev&(1<<(8+i)))
        kp_pos=bool(kp_ev&0xf0e0)
        if kp_pos or selection is not None:
            base=old_pos if old_task==1 else 0
            if selection is not None:goal=selection
            elif kp_ev&(1<<5):goal=wrap_counts(base-POS_STEP_COUNTS)
            elif kp_ev&(1<<7):goal=wrap_counts(base+POS_STEP_COUNTS)
            elif kp_ev&(1<<12):goal=-POS_LIMIT_COUNTS
            elif kp_ev&(1<<13):goal=-POS_MID_COUNTS
            elif kp_ev&(1<<14):goal=POS_MID_COUNTS
            elif kp_ev&(1<<15):goal=POS_LIMIT_COUNTS
            else:goal=0
            if old_task!=1:self.ext_mode=1;self.ref1=self.ref2=x_q8;self.ref_delta=0
            self.pos_target=goal;self.plan_kind=0;self.reference_pending=0
        if rx_byte==ord('c'):self.pos_target=0
        if rx_byte==ord('d'):self.pos_target=wrap_counts(old_pos+POS_STEP_COUNTS)
        if rx_byte==ord('a'):self.pos_target=wrap_counts(old_pos-POS_STEP_COUNTS)
        return self.output()
