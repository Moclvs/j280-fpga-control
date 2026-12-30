"""Fixed-point V86 rotary inverted-pendulum controller."""
import numpy as np
from balance69_model import Balance69,CFG as CFG69
from capture69_model import candidate as capture69_candidate
def sx(v,bits):            # wrap to signed 'bits'
    v&=(1<<bits)-1
    return v-(1<<bits) if v>>(bits-1) else v
def asr(v,n): return v>>n   # python >> on negative ints is arithmetic (floor) == verilog >>>
def clip(v,lo,hi): return lo if v<lo else hi if v>hi else v
def round_fine(v): return (v+128)>>8 if v>=0 else -((-v+128)>>8)
def circle_error(delta, turn):
    """Signed shortest displacement in Q8. A half-turn tie goes positive."""
    return turn//2 - ((turn//2 - delta) % turn) if turn else delta
SIN=[int(round(16384*np.sin(2*np.pi*i/256))) for i in range(256)]
from gen_params import gen
P=gen()
IDLE,SWING,CATCH,HOLD,FAULT=0,1,2,3,4
class Core:
    def __init__(s,**kw):
        s.p=dict(P,**kw); s.reset()
    def reset(s):
        s.energy_pending77=False;s.energy_rearm77=False
        s.turn_gap79=0
        s.missed_apex86=False
        s.guard80=0; s.goal80=0; s.goal_code80=0; s.goal_valid80=False
        s.startup76_active=False;s.startup76_age=0
        s.mode=IDLE; s.phi=0; s.w=0; s.x=0; s.v=0; s.blind=0; s.init=0
        s.origin=0; s.u=0; s.n=0; s.xh=0; s.xcen=0; s.E=0; s.psi=0
        s.seed=0; s.sph=0; s.grace=0; s.fcnt=0; s.wneg=0; s.pneg=0; s.evf=0; s.ei=0; s.sq=0; s.ufq=0; s.tb=0
        s.xa=0; s.va=0; s.q_level=0; s.q_count=0; s.q_anchor=0; s.q_wavg=0; s.hr=0; s.trk=0
        s.vf=0; s.vfb=0; s.vf_active=False
        s.b69=Balance69();s.energy_brake=False;s.capture_brake=False;s.capture_brake_n=0;s.tbi=0
        s.precision_state=0;s.precision_weight=0;s.precision_dwell=0;s.precision_rate_q8=s.p['TRK_Q8'];s.vr=0
    def update_precision(s,valid):
        p=s.p
        if not p['BALANCE69_ENABLE'] or not p['PRECISION73_ENABLE'] or s.mode!=HOLD or s.trk not in (1,2):
            s.precision_state=0;s.precision_weight=0;s.precision_dwell=0
        elif not valid or s.blind or abs(s.psi)>=p['PRECISION73_ENTER']:
            s.precision_state=3;s.precision_weight=0;s.precision_dwell=0
        elif s.precision_state==3:
            if abs(s.psi)<p['PRECISION73_EXIT']:
                if s.precision_dwell>=p['PRECISION73_DWELL']-1:
                    s.precision_state=s.trk;s.precision_weight=1;s.precision_dwell=0
                else:s.precision_dwell+=1
            else:s.precision_dwell=0
        else:
            s.precision_state=s.trk;s.precision_weight=min(16,s.precision_weight+1);s.precision_dwell=0
        rate_step=p['PRECISION74_TRAJECTORY_STEP_Q8'] if p['TRACKING74_ENABLE'] and s.precision_state==2 else p['PRECISION73_STEP_Q8']
        s.precision_rate_q8=p['TRK_Q8']+s.precision_weight*rate_step
    def update_velocity_feedback(s,valid):
        p=s.p
        s.vf_active=bool(p['VF_ENABLE'] and s.mode==HOLD and not s.trk and valid and s.blind==0
                         and abs(s.psi)<p['VF_PSI'] and abs(s.psi+(s.w>>p['VF_PRED_SH']))<p['VF_PSI']
                         and abs(s.x)<p['ARM_SOFT']*256)
        if s.vf_active:s.vf+=((s.v<<8)-s.vf)>>p['VF_SH']
        else:s.vf=s.v<<8
        s.vfb=round_fine(s.vf) if s.vf_active else s.v
    def angle_meas(s,code):
        p=s.p
        if code>=p['HORZ']: ph=16384*256+asr((code-p['HORZ'])*p['S2'],2)
        else: ph=asr((code-p['DOWN'])*p['S1'],2)
        return sx(ph-p['HANGING_PHASE'],24)
    def centre(s):
        lim=s.p['XCEN_MAX']*256
        return clip(s.x-s.guard80,-lim,lim)
    def update_quiet(s,enc,valid,xh_old,hr):
        p=s.p; psi=s.psi; u=s.ufq>>8; s.hr=hr
        trk=s.trk
        base_ok=(p['Q_ENABLE'] and s.mode==HOLD and not trk and valid and s.blind==0
                 and s.xh==xh_old and abs(s.x)<p['ARM_SOFT']*256)
        moved=abs(sx(enc-s.q_anchor,16))>p['Q_ENC_MAX']
        hard_exit=(not base_ok or abs(psi)>=p['Q_EXIT_PSI'] or abs(s.w)>=p['Q_EXIT_W']
                   or abs(psi+(s.w>>5))>=p['Q_EXIT_PSI'] or abs(s.hr)>=p['Q_U_EXIT']
                   or abs(u)>=p['Q_U_EXIT'] or abs(s.v)>=p['Q_V_EXIT']
                   or ((s.q_count>0 or s.q_level>0) and moved))
        eligible=(base_ok and abs(psi)<p['Q_ENTER_PSI'] and abs(s.w)<p['Q_ENTER_W']
                  and s.q_wavg<(p['Q_AVG_W']<<8) and abs(s.v)<=p['Q_V_ENTER']
                  and abs(s.hr)<=p['Q_U_ENTER'] and abs(u)<=p['Q_U_ENTER'])
        if hard_exit:
            s.q_level=0; s.q_count=0; s.q_anchor=enc
        elif s.q_level:
            if eligible: s.q_level=min(16,s.q_level+1)
        elif eligible:
            if s.q_count==0: s.q_anchor=enc
            if s.q_count>=p['Q_ENTER_N']-1:
                s.q_count=p['Q_ENTER_N']; s.q_level=1
            else: s.q_count+=1
        else:
            s.q_count=0; s.q_anchor=enc
    def compensation_b(s,u):
        p=s.p; psi=s.psi
        b=p['OUTPUT_BOOST']+(p['HFN'] if u<0 else p['HFP'])   # boost 6 + measured motor friction
        # v65: friction already opposes motion while braking. Avoid adding the
        # full reverse breakaway boost on every small HOLD reversal; no output filter.
        if p['BC_ENABLE'] and s.mode==HOLD and abs(psi)<p['BC_PSI'] and ((s.v>p['BC_V'] and u<0) or (s.v<-p['BC_V'] and u>0)):
            b=max(0,b-((p['HFP']+p['HFN'])>>p['BC_SHIFT']))
        if p['Q_ENABLE']:
            b-=((b-min(b,p['OUTPUT_BOOST']))*s.q_level)>>4
        return b
    def step(s,code,enc,sw1,sw2,trk=0,xt=0):
        p=s.p
        # First SW1 attempt only; falls and FAULT recovery keep the established gate.
        if s.mode==IDLE and sw1 and not sw2:
            s.startup76_active=bool(p['STARTUP76_ENABLE'] and p['BALANCE69_ENABLE']);s.startup76_age=0
        if s.startup76_active and (s.mode not in (IDLE,SWING) or s.startup76_age>=p['STARTUP76_WINDOW'] or sw2):s.startup76_active=False
        startup76_window=s.startup76_active
        s.startup76_age+=int(s.startup76_active)
        trk=trk if trk in (1,2) else 0
        # Rebase the shared state when changing its effective task gain.
        # Trajectory uses half weight and half input (one quarter integral gain).
        if p['TRACKING74_ENABLE'] and p['PRECISION73_ENABLE'] and p['BALANCE69_ENABLE'] and s.mode==HOLD and s.trk in (1,2) and trk in (1,2) and s.trk!=trk:
            limit=(p['TRK_BMAX']<<p['TRK_ISH'])*(4 if trk==2 else 1)
            s.tbi=(s.tbi>>2) if trk==1 else clip(s.tbi*4,-limit,limit)
        s.trk=trk
        valid=p['CODE_LO']<code<p['CODE_HI']
        # ---- estimator (always running)
        if not s.init:
            s.phi=s.angle_meas(code) if valid else 0; s.w=0
            s.x=0; s.v=0; s.origin=enc; s.init=1
            s.xa=0; s.va=0
        else:
            sn=SIN[(s.phi>>16)&255]
            php=sx(s.phi+s.w,24)
            wp=s.w-asr(p['GRAV']*sn,14)
            if valid:
                r=sx(s.angle_meas(code)-php,24); r=clip(r,-p['CLAMP'],p['CLAMP'])
                s.phi=sx(php+asr(r,p['ALPHA_SH']),24); s.w=wp+asr(r,p['BETA_SH']); s.blind=0
            else:
                s.phi=php; s.w=wp; s.blind=min(s.blind+1,255)
            xm=sx(enc-s.origin,16)*256
            if p['ARM_FINE_ENABLE']:
                xp=s.xa+s.va; r=(xm<<8)-xp
                s.xa=xp+asr(r*p['ARM_A_NUM'],2); s.va+=asr(r,p['ARM_B_SH'])
                s.x=round_fine(s.xa); s.v=round_fine(s.va)
            else:
                xp=s.x+s.v; r=xm-xp
                s.x=xp+asr(r*p['ARM_A_NUM'],2); s.v+=asr(r,p['ARM_B_SH'])
                s.xa=s.x<<8; s.va=s.v<<8
        # ---- derived quantities
        bam=s.phi>>8
        cs=SIN[((bam>>8)+64)&255]
        psi=sx(bam-32768,16); s.psi=psi
        ws=asr(s.w,6)
        s.E=asr(ws*ws*p['KE'],20)+4096-asr(cs,2)
        travel=s.x-s.guard80
        xc=asr(travel,8)
        turn_q8=p['ARM_REV']*256
        normal_home=s.xh+circle_error(-s.xh,turn_q8)
        # ---- mode machine
        if sw2: s.mode=IDLE
        elif s.mode==IDLE:
            if sw1:
                s.mode=SWING; s.origin=enc; s.x=0; s.v=0; s.xcen=0
                s.guard80=0; travel=0; xc=0
                s.xa=0; s.va=0
                s.seed=1; s.sph=0; s.grace=0; s.evf=1; s.ei=p['EI0']
        elif s.mode==FAULT:
            # Keep the last commanded azimuth even if the braked arm has
            # coasted through a turn. Resolve one equivalent turn per sample.
            if turn_q8 and travel>turn_q8//2:
                s.guard80+=turn_q8
            elif turn_q8 and travel<=-turn_q8//2:
                s.guard80-=turn_q8
            elif s.fcnt>=p['FAULT_N'] and s.E<p['QUIET_E'] and s.blind==0 and abs(s.v)<=64:
                s.mode=SWING; s.xcen=s.centre(); s.seed=1 if s.E<p['SEED_ON'] else 0
                s.sph=0; s.grace=p['GRACE_N']; s.evf=1; s.ei=p['EI0']
        else:
            if (abs(xc)>p['ARM_HARD'] and s.grace==0) or s.blind>p['BLIND_MAX']:
                s.mode=FAULT; s.fcnt=0
            elif s.mode==SWING:
                # Admit a slow inward approach on a later swing or recovery while
                # the phase estimate and protected arm travel leave capture room.
                slow_inward=(abs(s.w)<24031 and 7168<=s.E<=9011 and
                             ((psi<0 and s.w>0) or (psi>0 and s.w<0)))
                startup76_turn=(startup76_window and abs(psi)<p['STARTUP76_ANGLE'] and abs(travel)<30720)
                approach85=(p['BALANCE69_ENABLE'] and p['CAPTURE_PHASE69_ENABLE'] and
                            abs(psi)<p['CATCH85_ANGLE'] and abs(travel)<p['CATCH85_X_Q8'])
                eligible_angle=(abs(psi)<p['CATCH_PSI'] or (slow_inward and (startup76_turn or approach85)))
                ordinary=eligible_angle and abs(s.w)<p['CATCH_W'] and abs(s.E-8192)<p['CATCH_E'] and abs(xc)<p['CATCH_X']
                if p['BALANCE69_ENABLE']:
                    ordinary=ordinary and valid and s.blind==0
                    if p['CAPTURE_PHASE69_ENABLE']:
                        ordinary=ordinary and abs(s.w+104*s.v+((15*psi)>>1))<p['CAPTURE_PHASE69_MAX']
                predicted=bool(p['BALANCE69_ENABLE'] and p['CAPTURE69_ENABLE'] and CFG69['capture_prediction_enabled'] and valid and s.blind==0 and capture69_candidate(psi,s.w,travel,s.v))
                if ordinary or predicted:
                    s.mode=CATCH; s.n=0; s.xh=s.x; s.ufq=0
                    s.capture_brake=bool(predicted and not ordinary);s.capture_brake_n=0
            elif abs(psi)>p['LOST_PSI']:
                s.mode=SWING; s.xcen=s.centre(); s.seed=0; s.sph=0; s.evf=1; s.ei=p['EI0']
            elif s.mode==CATCH and s.n>=p['CATCH_N']: s.mode=HOLD
        if s.mode==HOLD and trk==1:
            if not s.goal_valid80 or xt!=s.goal_code80:
                s.goal80=s.x+circle_error(xt*16-s.x,turn_q8)
            s.goal_code80=xt
            s.goal_valid80=True
        else:
            s.goal_valid80=False
            s.goal80=0
        if s.mode!=SWING:s.startup76_active=False
        if s.mode!=SWING:s.turn_gap79=0
        if s.mode!=SWING or s.evf:
            s.missed_apex86=False
        s.energy_rearm77=False
        if s.mode!=SWING or not p['BALANCE69_ENABLE'] or not p['ENERGY69_ENABLE']:
            s.energy_pending77=False
        # ---- control laws
        if p['BALANCE69_ENABLE']:
            if s.mode not in (CATCH,HOLD):s.b69.reset_observer()
            if s.mode!=CATCH:s.capture_brake=False
            if s.mode!=SWING:s.energy_brake=False
        s.q_wavg+=((abs(s.w)<<8)-s.q_wavg)>>p['Q_AVG_SH']
        s.update_precision(valid)
        s.update_velocity_feedback(valid)
        if s.mode!=HOLD:
            s.q_level=0; s.q_count=0; s.q_anchor=enc
        u=0
        if s.mode==SWING:
            if s.E<p['SEED_ON']: s.seed=1
            elif s.E>p['SEED_OFF']: s.seed=0
            # v54: per-half-swing PI energy regulator. The pump level sq is recomputed only at
            # events (omega changes sign = turning point, or the rod crosses the top) and held for
            # the following half swing. v53's s=(E0-E)/0.3 was far too steep on hardware: a full
            # pump added ~1.8 per half swing, half removal took ~1.8 away, so E jumped 1.3 <-> 3.2.
            was_wneg=s.wneg
            wn=1 if s.w<0 else 0; pn=1 if psi<0 else 0
            turn=wn!=s.wneg
            top=pn!=s.pneg and abs(psi)<p['LATCH_PSI']
            ev=s.evf or turn or top
            # Remember a missed first-climb capture until SWING ends. Detect
            # an outward reversal in the upper half with a valid measurement.
            if (p['COAST86_ENABLE'] and p['ENERGY69_ENABLE'] and startup76_window and valid
                    and not s.evf and turn and wn==pn and not s.turn_gap79
                    and p['TURN86_MIN_PSI']<abs(psi)<p['TURN86_MAX_PSI']
                    and p['TURN86_MIN_E']<=s.E<p['TURN86_MAX_E']):
                s.missed_apex86=True
            # Register a physical turn once for positive integral action. A sign
            # bounce within the next six samples still updates the proportional pump.
            repeat=bool(p['BALANCE69_ENABLE'] and p['ENERGY69_ENABLE'] and
                        turn and not top and not s.evf and s.turn_gap79)
            if s.evf:s.turn_gap79=0
            elif turn and s.turn_gap79==0:s.turn_gap79=6
            else:s.turn_gap79=max(0,s.turn_gap79-1)
            s.wneg=wn; s.pneg=pn; s.evf=0
            if ev:
                e=p['E0']-s.E
                if e<=-p['EI_OV'] and p['EI_RST'] and s.ei>0: s.ei=0   # v58/v59: clear a wound-up integrator on overshoot (checked first)
                elif abs(e)<p['EI_BAND'] and not (repeat and e>0): s.ei=clip(s.ei+asr(e*p['KI'],12),-p['EI_MAX'],p['EI_MAX'])
                s.sq=clip(asr(e*p['KP'],12)+s.ei,-p['SQ_NEG'],4096)
            if p['BALANCE69_ENABLE'] and p['ENERGY69_ENABLE']:
                # A turn during the ADC blind sector must not be discarded.
                # Defer the release until the first valid sample confirms low energy.
                if s.energy_brake and not valid and wn!=was_wneg and s.E<p['E0']-410:
                    s.energy_pending77=True
                s.energy_rearm77=bool(valid and s.energy_brake and s.energy_pending77 and s.E<p['E0']-410)
                # Near-top excess energy: remember it, clear positive pump memory.
                if valid and abs(psi)<p['CATCH_PSI'] and s.E>p['E0']+819:
                    s.energy_brake=True
                # Release at a settled top pass or a genuinely under-energy turn.
                if valid and ((abs(psi)<p['CATCH_PSI'] and s.E<=p['E0']+205)
                              or (wn!=was_wneg and s.E<p['E0']-410) or s.energy_rearm77):
                    s.energy_brake=False
                if s.energy_rearm77:
                    s.sq=clip(asr((p['E0']-s.E)*p['KP'],12)+s.ei,-p['SQ_NEG'],4096)
                if valid or not s.energy_brake:s.energy_pending77=False
                if s.energy_brake:
                    s.ei=0
                    # Current energy error sets braking; no minimum negative pump.
                    s.sq=min(0,clip(p['E0']-s.E,-4096,4096))
            sq=s.sq
            c=cs if (cs>0 or (p['BALANCE69_ENABLE'] and p['ENERGY69_ENABLE'] and s.sq<0)) else 0
            g=asr(s.w*c,14)
            r=clip(asr(g*p['RWS'],16),-4096,4096)
            if s.seed: pump=asr(p['SEED_U']*SIN[(s.sph>>8)&255],14)
            else: pump=asr(asr(p['PA']*sq,12)*r,12)
            if abs(xc)>p['XP'] and ((pump>0 and travel>0) or (pump<0 and travel<0)): pump=0
            spr=asr(p['KVS']*s.v-p['KXS']*(travel-s.xcen),16)
            u=pump+spr
            if u>=2: u+=p['DZP']          # asymmetric motor friction (probe: +34 / -21 duty)
            elif u<=-2: u-=p['DZN']
            u=clip(u,-p['SWING_MAX'],p['SWING_MAX'])
            # Beyond the outward pump limit the returning arm can still add
            # energy through its centering command. Ease that command only
            # while the pole is already fast and inbound, within the soft limit.
            if (s.missed_apex86 and valid and not s.seed and s.E>=p['COAST86_MIN_E']
                    and abs(psi)<p['COAST86_PSI'] and p['XP']*256<abs(travel)<p['ARM_SOFT']*256):
                if (psi<0 and s.w>p['COAST86_MIN_W'] and travel>0 and s.v<0 and u<0
                        or psi>0 and s.w < -p['COAST86_MIN_W'] and travel<0 and s.v>0 and u>0):
                    u = u//2 if u>0 else -((-u)//2)
            s.sph=(s.sph+p['DPH'])&0xFFFF
        elif s.mode in (CATCH,HOLD):
            wl=p['XWALL']*256; tq=s.precision_rate_q8; xh_old=s.xh
            if trk and s.mode==HOLD:              # v61: reference ramps to the arm target
                bias=0 if p['TRACKING74_ENABLE'] and p['BALANCE69_ENABLE'] and p['PRECISION73_ENABLE'] else s.tb
                error=(s.goal80+bias-s.xh if trk==1 else circle_error(xt*16+bias-s.xh,turn_q8))
                if p['TRACKING74_ENABLE'] and trk==1:
                    # v77: slower position reference and earlier deceleration; balance authority is unchanged.
                    rate=min(tq,p['POSITION77_RATE_Q8'])
                    shift=p['POSITION77_DECEL_SHIFT']; rounding=(1<<shift)-1
                    wanted=clip(((error+rounding)>>shift) if error>=0 else -((-error+rounding)>>shift),-rate,rate)
                    velocity=clip(wanted,s.vr-2,s.vr+2)
                    velocity=clip(velocity,min(0,error),max(0,error))
                    s.xh+=velocity
                else:
                    s.xh+=clip(error,-tq,tq)
            elif s.mode==HOLD:
                delta=circle_error(-s.xh,turn_q8)
                if abs(delta)>wl:
                    s.xh+=clip(delta,-p['GLIDE_Q8'],p['GLIDE_Q8'])
                elif valid and not s.blind and abs(psi)<p['PRECISION73_EXIT'] and abs(s.w)<12016:
                    s.xh+=clip(delta,-p['CENTER80_STEP_Q8'],p['CENTER80_STEP_Q8'])
            elif s.xh-s.guard80>wl: s.xh-=p['GLIDE_Q8']
            elif s.xh-s.guard80<-wl: s.xh+=p['GLIDE_Q8']
            if p['BALANCE69_ENABLE']:
                vr=s.xh-xh_old if (trk and s.mode==HOLD) else 0
                s.vr=vr
                if s.capture_brake and abs(s.w)>round(CFG69['capture_brake_stop_rad_s']*8011) and s.capture_brake_n<CFG69['capture_brake_max_samples']:
                    s.capture_brake_n+=1;s.b69.reset_observer();u=240 if s.w>0 else -240
                else:
                    s.capture_brake=False
                    angle_q8=sx(s.angle_meas(code)-(32768<<8),24)
                    raw_arm_q16=sx(enc-s.origin,16)<<16
                    # Position and trajectory tasks use separate gain envelopes.
                    # The position task keeps the stronger v75 table.  For
                    # trajectories, feedback is reduced to the v74 endpoint
                    # while the integral is reduced one more half step; this
                    # damps edge-rich waveforms when the reference filter is
                    # accelerated.  The RTL uses the same state map.
                    if p['TRACKING74_ENABLE']:
                        if s.precision_state==1:
                            tracking_weight=s.precision_weight
                            tracking_integral=s.tbi
                        elif s.precision_state==2:
                            tracking_weight=s.precision_weight>>1
                            tracking_integral=s.tbi>>1
                        else:
                            tracking_weight=0
                            tracking_integral=0
                    else:
                        tracking_weight=0
                        tracking_integral=0
                    near_reference=(abs(s.x)<160*256 and abs(s.x-s.xh)<50*256)
                    ordinary_hold=(p['TRACKING74_ENABLE'] and p['PRECISION73_ENABLE'] and s.mode==HOLD and
                                   trk==0 and valid and s.blind==0 and abs(psi)<p['PRECISION73_EXIT'] and
                                   (abs(s.x)<p['XWALL']*256 or near_reference))
                    u=s.b69.compute(psi,s.w,s.x,s.v,angle_q8,raw_arm_q16,s.xh,vr,valid,bool(p['DISTURB69_ENABLE']),tracking_weight=tracking_weight,tracking_integral=tracking_integral if p['PRECISION73_ENABLE'] else 0,trajectory_task=bool(p['TRACKING74_ENABLE'] and s.precision_state==2),ordinary_hold=ordinary_hold)
                # Ordinary HOLD can lose the pole in roughly 0.1 s once it is falling
                # outward. Boost only a command already driving the corrective way.
                # Allow the capture transient to settle before enabling this boost.
                if s.n>=p['CATCH_N']+p['HOLD85_RESCUE_DWELL'] and s.mode==HOLD and not trk and valid and not s.blind:
                    # In Q3 BAM, 8*psi+w_q8 projects 32 control samples (96 ms).
                    # A projected loss leaves the original corrective duty in place.
                    projected=(psi<<3)+s.w
                    edge=p['LOST_PSI']<<3
                    if psi>=p['HOLD85_DIVERGE_PSI'] and s.w>=p['HOLD85_DIVERGE_W'] and projected<edge and u>0:
                        u=min(240,u+(u>>2))
                    elif psi<=-p['HOLD85_DIVERGE_PSI'] and s.w<=-p['HOLD85_DIVERGE_W'] and projected> -edge and u<0:
                        u=max(-240,u-((-u)>>2))
                s.hr=s.b69.request_q8>>8;s.ufq=u<<8;s.q_level=0;s.q_count=0;s.q_anchor=enc
            else:
                k=('C' if s.mode==CATCH else 'H')
                vr=s.xh-xh_old if (trk and s.mode==HOLD) else 0   # v61: reference velocity feedforward
                s.vr=vr
                acc=p['KA_'+k]*(psi*256)+p['KW_'+k]*s.w+p['KX_'+k]*(s.x-s.xh)+p['KV_'+k]*(s.vfb-vr)
                u=-asr(acc,24); s.hr=u
                # v54: first-order low-pass on the hold command (Q8 state); the 9 Hz limit cycle on
                # hardware is the motor bouncing in the gear gap, fed back through kv/kw.
                s.ufq+=asr((u<<8)-s.ufq,p['HFSH']); u=asr(s.ufq,8)
                s.update_quiet(enc,valid,xh_old,s.hr)
                m=p['CATCH_MAX'] if s.mode==CATCH else p['HOLD_MAX']
                bg=s.mode==HOLD or p['CATCH_BIG']   # v62: CATCH uses the same large-error limits as HOLD
                if bg and (psi>p['BIG_PSI'] or psi<-p['BIG_PSI']): m=p['BIG_MAX']   # v57: large-error output limit
                if bg and ((psi>p['BIG_PSI'] and s.w>=0) or (psi<-p['BIG_PSI'] and s.w<0)): m=p['BIG2_MAX']   # v59: rescue while moving away
                u=clip(u,-m,m)
                magnitude=abs(u)
                b=s.compensation_b(u)
                # v67 changes only the RTL realization to an exact unsigned
                # shift/add product. Keep this independent arithmetic oracle and
                # the intended >>5 knee; do not emulate the faulty v66 netlist.
                compensation=b if magnitude>=(1<<p['HKS']) else asr(magnitude*b,p['HKS'])
                u=(1 if u>=0 else -1)*min(m,magnitude+compensation)
        if not (trk and s.mode==HOLD): s.tb=0;s.tbi=0
        else:
            # Integrate the achievable un-biased ramp reference. The distant
            # final target is not yet available while the reference is slew limited.
            if p['BALANCE69_ENABLE'] and CFG69.get('tracking_ramped_integral_enabled',False):
                lqi=p['TRACKING74_ENABLE'] and p['PRECISION73_ENABLE']
                error=s.xh-(0 if lqi else s.tb)-s.x
                limit=(p['TRK_BMAX']<<p['TRK_ISH'])*(4 if lqi and trk==2 else 1);half=1<<(p['TRK_ISH']-1)
                # v74 jointly designed integral is fed directly to the incremental
                # controller. tb remains a diagnostic; it no longer biases xh.
                # Disabled v74 retains the v73 x2 position-bias path exactly.
                step=error*2 if s.precision_state==1 and not lqi else error
                if lqi and s.precision_state==1 and abs(s.goal80-s.xh)<=512:
                    step=error*p['POSITION80_TERMINAL_GAIN']
                elif lqi and s.precision_state==2:
                    step=error*2
                # Do not carry a stale LQI state through recovery or an
                # invalid/blank measurement window.  Leak it slowly rather
                # than clearing it abruptly, so re-entry remains bumpless.
                if lqi and (s.precision_state==3 or s.precision_weight==0 or not valid or s.blind!=0):
                    s.tbi=s.tbi-(s.tbi>>4)
                else:
                    s.tbi=clip(s.tbi+step,-limit,limit)
                s.tb=(s.tbi+half)>>p['TRK_ISH'] if s.tbi>=0 else -((-s.tbi+half)>>p['TRK_ISH'])
            else:
                s.tb=clip(s.tb+asr(xt*16-s.x,p['TRK_ISH']),-p['TRK_BMAX'],p['TRK_BMAX']);s.tbi=0
        if s.mode==FAULT: s.fcnt=min(s.fcnt+1,65535)
        if s.grace>0: s.grace-=1
        s.n=min(s.n+1,65535)
        if s.mode==IDLE:
            s.guard80=0
        elif s.mode==HOLD and valid and not s.blind and abs(psi)<p['PRECISION73_EXIT']:
            if trk:
                s.guard80+=clip(s.xh-s.guard80,-128,128)
            else:
                delta=normal_home-s.guard80
                s.guard80+=clip(delta,-p['CENTER80_STEP_Q8'],p['CENTER80_STEP_Q8'])
        rev=p['ARM_REV']
        if rev and s.x>(rev//2)*256:
            if p['BALANCE69_ENABLE']:s.b69.shift_origin(rev)
            s.x-=rev*256; s.xa-=rev*65536; s.xh-=rev*256; s.origin=(s.origin+rev)&0xFFFF
            if s.mode!=IDLE:s.guard80-=turn_q8
            if s.goal_valid80:s.goal80-=turn_q8
        elif rev and s.x<-(rev//2)*256:
            if p['BALANCE69_ENABLE']:s.b69.shift_origin(-rev)
            s.x+=rev*256; s.xa+=rev*65536; s.xh+=rev*256; s.origin=(s.origin-rev)&0xFFFF
            if s.mode!=IDLE:s.guard80+=turn_q8
            if s.goal_valid80:s.goal80+=turn_q8
        if p['BALANCE69_ENABLE']:s.b69.commit(u)
        s.u=u
        return u
