"""Physical tuning -> integer parameters for rip_core.v / rip_model.py (single source of truth).

v51 (2026-10-26): energy-pump swing, FAULT auto-recovery (docs/research/J280_v51_实测分析.md).
v52 (2026-10-26): re-fitted to the v51 hardware logs: motor tau 0.1 s (3x faster than assumed),
energy removal above E0=2, no outward pump near the window, softer hold gains, +-288 window
(docs/research/J280_v52_实测分析.md).
v53 (2026-10-27): re-fitted to the v52 SW4 probe: the motor has a large asymmetric friction
(breakaway +38/-27, Coulomb +34/-21 duty) and K/tau ~105, not 170. Seed above the friction,
asymmetric friction compensation in swing and hold, pump steered by the energy latched at the
turning points, stiffer hold (docs/research/J280_v53_实测分析.md).
v54 (2026-10-27): re-fitted to the v53 hardware logs: per-half-swing PI energy regulator, wider
catch (|w|<6), softer hold with an output low-pass and slower arm velocity estimate to stop
the 9 Hz gear-gap limit cycle (docs/research/J280_v54_实测分析.md).
"""
import numpy as np
from encoder_scale79 import ARM_COUNTS_PER_REV, CNT_PER_RAD
TS=0.003; BAM_PER_RAD=65536/(2*np.pi)
W_Q8_PER_RADS=BAM_PER_RAD*TS*256          # w_q8 units per rad/s  (~8011)
V_Q8_PER_RADS=CNT_PER_RAD*TS*256          # v_q8 units per rad/s
PHYS=dict(
    center80_step_q8=16, position80_terminal_gain=3,
    startup76_enable=1,startup76_angle=32.,startup76_window=500,
    catch85_angle=38., catch85_arm_counts=140,
    coast86_enable=1, turn86_min_deg=28., turn86_max_deg=52.,
    turn86_min_energy=1.55, turn86_max_energy=1.90,
    coast86_angle=65., coast86_min_energy=2.12, coast86_min_rate=6.,
    # v79 fixed targets cruise at 64 Q8/tick and begin braking 64 counts out.
    position77_rate_q8=64,position77_decel_shift=8,
    tracking74_enable=1,precision74_trajectory_step_q8=1,
    precision73_enable=1,precision73_step_q8=2,precision73_enter_deg=18.,precision73_exit_deg=9.,precision73_dwell=16,
    balance69_enable=1,
    hold85_diverge_deg=12., hold85_diverge_rad_s=2., hold85_rescue_dwell_s=1.,
    energy69_enable=1, capture69_enable=0, disturb69_enable=1,
    capture_phase69_enable=1, capture_phase69_max=48066,
    down=952, horiz=2065, up=3211,        # Original sensor transfer curve (ADC codes)
    hanging_code=959,                    # 2026-11-21 natural hanging, 60 s median
    f0=1.54,                              # pendulum Hz: free release 10-25 (T=0.649 s), not 1.445
    tau=0.125, kc=13.0,                   # v53 probe fit (counts/s per duty above friction); v52 used 0.10/17
    alpha=0.5, beta=0.125, clamp_deg=2.0, # angle alpha-beta + innovation clamp
    # ---- swing-up: direct energy pump (Astrom) + soft arm spring, no position tracking ----
    #   a = A*sat((E0-E)/E_band)*sat(w*max(cos,0)/ws) - kx*(x-xc) - kv*v   [counts/s^2]
    #   u = (tau*a + v)/kc + sign*dzc                                      [duty]
    # v54 pump level, recomputed once per half swing: s = clip(kp*(E0-E) + I, -sq_neg, 1),
    # I += ki*(E0-E) when |E0-E| < ei_band (no wind-up during the climb), I starts at ei0.
    # v58 (v57 hardware replay, bit-exact): run 02 flew over the top for 38 s because ei sat at +ei_max and
    # every over-top (E 2.6-3.1) was outside ei_band, so it never unwound -> full pump at the next low turning
    # point. Run 01 stalled at E 1.3-1.5 (|e| 0.5-0.7, outside the old band 0.5) with sq 0.3-0.5 for 6 s.
    E0=2.0, kp=0.6, ki=0.2, ei0=0.0, ei_max=0.5, ei_band=0.7, sq_neg=1.0,   # swing54_grid; v58 ei_band 0.5 -> 0.7
    # v59: v58 replay - over-tops ran at E 2.4-2.8 but the reset needed E-E0 >= 0.7, so only 6/18 cleared ei;
    # ei_ov 0.4 (checked before the band test) clears 17/18.
    # v62: v61g hardware over-tops at E 2.23-2.39 still carried ei 0.37-0.43 (pump level +0.2 while over the top);
    # 0.2 clears it on any clear overshoot (recovery MC: t90 14.7 -> 6.8 s together with the catch changes below).
    ei_ov=0.2,                            # overshoot threshold for the ei reset (v59 0.4)
    ei_rst=1,                             # v58: 1 = clear a positive integrator when E-E0 >= ei_band at an event
    pump_acc=12000, pump_ws=0.5,          # arm acceleration amplitude (PA ~115 duty + friction comp); v52 20000 at the wrong K
    kx=40.0, kv=8.85,                     # arm spring (1.0 Hz, zeta 0.7) keeps the arm inside the window
    dzp=34, dzn=18,                       # swing friction compensation per direction (v53 probe: breakaway +43/-23)
    seed_u=60, seed_on=0.03, seed_off=0.10,   # resonant seed at f0 from rest, duty before friction comp (v52: 18, below the friction)
    latch_deg=25,                         # pump energy is latched at turning points and within +-latch_deg of the top
    xp=140,                               # no outward pumping beyond +-xp counts; v58 110 -> 140 (hw arm turns at +-110..175)
    # v57: 60 -> 0. On v56 hardware a re-swing after a push kept the spring centre at +60, so one half of every
    # swing ran past xp=110 with the pump cut; turning-point E stayed 1.1-1.5 for ~10 s (re-swings took 5-19 s).
    xcen_max=0,                           # re-swing spring centre clipped to +-this many counts
    # ---- catch / hold ----
    # v56: catch_deg 20 -> 23. On v55 hardware the first SW1 start reached -25.2 and -21.6 deg at E 1.90/1.92 with
    # omega ~0 (just outside the window), then the energy loop overshot into ~48 s of over-the-top rotation.
    # v57: 23 -> 25. v56 hardware: every catch entered at 22-23 deg reached HOLD; 8 turning points at 23-28 deg
    # with E 1.89-1.91 were missed.
    # v62: catch_w 6 -> 7 rad/s (passes at E 2.1-2.2 cross 25 deg at 6-7 rad/s and were never admitted);
    # catch_x 120 -> 200 (v61g passes at |x| 121-178 were blocked; ARM_HARD now leaves 315 counts of room).
    catch_deg=25, catch_w=7.0, catch_dE=0.3, lost_deg=50, catch_x=200,   # catch only with arm room left
    # v55 hold gains (hold55_grid). On hardware the v54 gains (-400,-16,-30,-30) lost every catch and
    # every hand-placed hold at ~1.8 Hz: kw -16 gives too little damping. The v55 plant set adds
    # 13-20 ms angle lag and a compliant arm link (both reproduce v53 holding / v54 falling); these
    # gains survive 34/36 pushes there. kw -30 sits between v53 (-45, 9 Hz chatter) and v54.
    Kc=(-450,-30,-30,-40),                # catch gains = hold gains; duty per rad, rad/s, rad, rad/s
    Kh=(-450,-30,-30,-40),
    output_boost=6,                       # small-signal boost, max +6 duty units (user choice, kept)
    # v65: reduce command-direction friction overcompensation while already braking.
    brake_comp_enable=1, brake_comp_deg=6.0, brake_comp_vq8=16, brake_comp_shift=1,
    # v66: independent estimator precision and low-activity compensation ablations.
    arm_fine_enable=1,
    # v68: only the positive motor-side velocity feedback is bandwidth-limited.
    # Instant bypass/preload outside ordinary HOLD, on risk or while tracking.
    velocity_filter_enable=1, velocity_filter_sh=3, velocity_filter_deg=12.0,
    velocity_predict_sh=5,
    quiet_enable=1, quiet_enter_deg=2.0, quiet_exit_deg=3.0,
    quiet_enter_w=0.35, quiet_exit_w=0.45, quiet_avg_w=0.15,
    quiet_avg_sh=5, quiet_enter_n=34, quiet_v_enter=16, quiet_v_exit=48,
    quiet_u_enter=12, quiet_u_exit=24, quiet_enc_max=2,
    hold_fsh=1,                           # hold output low-pass: uf += (u-uf)>>hold_fsh (0 = off); v54 2 added lag
    arm_b_sh=4,                           # arm alpha-beta: beta = 2^-arm_b_sh
    # v67 retains all v66 tuning. Fix the synthesis implementation, not HKS.
    hold_fp=24, hold_fn=16, hold_knee=32, # motor friction compensation in CATCH/HOLD (duty), knee = power of 2; v55 back near v53
    catch_s=1.0, swing_max=240, catch_max=120, hold_max=120,   # v52 80 left no room to reject a push
    # v57: v56 pushes were lost with u pinned at +-120 while psi sat at 20-30 deg. Raise the HOLD limit only for
    # |psi|>12 deg (hardware hold psi std 2.1-2.7 deg, so normal hold keeps hold_max). Large-push grid 13 -> 21.
    # v59: v58 pushes stalled at psi ~31 deg with u pinned at -140, then fell. While the rod is still moving away
    # (sign w = sign psi) the HOLD limit rises to 240 (= swing_max); large-push grid over 3 seeds 56 -> 71.
    big_deg=12, big_max=140, big2_max=240,
    catch_big=1,                          # v62: CATCH also uses the big/big2 limits (v61g: every lost catch sat at +-catch_max 120)
    xwall=100, glide_rads=0.3, trk_rads=0.5, trk_ish=11, trk_bmax=40,   # v61: target ramp rate (rad/s); bias integral 2^-ish/sample, clip +-bmax counts
               # hold reference stays at capture unless beyond +-xwall
    # ---- safety / recovery ----
    arm_rev=ARM_COUNTS_PER_REV,           # 0 override disables the shortest-path wrap for experiments
    # v62: arm_hard 288 -> 515 (+-178 deg). The arm turns freely (no cable); on v61g hardware 9 of 17 HOLD losses
    # (4 of them with |psi| < 11 deg, rod still held) and 1 of 6 lost catches were FAULTs at +-288. Must stay below ARM_REV/2 = 520 so the re-origin never
    # happens in CATCH/HOLD (the hold reference xh is not re-origined).
    arm_soft=240, arm_hard=515, blind_max=100,   # +-515 counts = +-178 deg (v61g: +-288 = +-100 deg); v51 hit +-192 every ~2.5 s (arm reached -984 coasting, no stop)
    fault_s=1.0, quiet_E=1.50, grace_s=1.5)   # FAULT now short-brakes (top_v50), so the arm stays near the edge
def gen(**over):
    p=dict(PHYS,**over); w0=2*np.pi*p['f0']
    S1=round(16384/(p['horiz']-p['down'])*1024); S2=round(16384/(p['up']-p['horiz'])*1024)
    hanging_code=p['hanging_code']
    hanging_phase=((hanging_code-p['down'])*S1 >> 2) if hanging_code<p['horiz'] else (1 << 22)+((hanging_code-p['horiz'])*S2 >> 2)
    c=2*np.pi/(65536*256*TS*w0)            # w_q8 -> omega/w0
    KE=round(0.5*c*c*4096*64*64*2**20)
    def lqr_q24(K):
        ka,kw,kx,kv=K
        return [round(ka/(BAM_PER_RAD*256)*2**24), round(kw/W_Q8_PER_RADS*2**24),
                round(kx/(CNT_PER_RAD*256)*2**24), round(kv/V_Q8_PER_RADS*2**24)]
    KA_C,KW_C,KX_C,KV_C=lqr_q24(p['Kc']); KA_H,KW_H,KX_H,KV_H=lqr_q24(p['Kh'])
    return dict(POSITION77_RATE_Q8=int(p['position77_rate_q8']),POSITION77_DECEL_SHIFT=int(p['position77_decel_shift']),STARTUP76_ENABLE=int(p['startup76_enable']),STARTUP76_ANGLE=round(p['startup76_angle']*65536/360),STARTUP76_WINDOW=int(p['startup76_window']),TRACKING74_ENABLE=int(p['tracking74_enable']),PRECISION74_TRAJECTORY_STEP_Q8=int(p['precision74_trajectory_step_q8']),PRECISION73_ENABLE=int(p['precision73_enable']),PRECISION73_STEP_Q8=int(p['precision73_step_q8']),PRECISION73_ENTER=round(p['precision73_enter_deg']*65536/360),PRECISION73_EXIT=round(p['precision73_exit_deg']*65536/360),PRECISION73_DWELL=int(p['precision73_dwell']),CAPTURE_PHASE69_ENABLE=int(p['capture_phase69_enable']),CAPTURE_PHASE69_MAX=int(p['capture_phase69_max']),BALANCE69_ENABLE=int(p['balance69_enable']),ENERGY69_ENABLE=int(p['energy69_enable']),CAPTURE69_ENABLE=int(p['capture69_enable']),DISTURB69_ENABLE=int(p['disturb69_enable']),VF_ENABLE=int(p['velocity_filter_enable']),VF_SH=p['velocity_filter_sh'],
        VF_PSI=round(np.radians(p['velocity_filter_deg'])*BAM_PER_RAD),VF_PRED_SH=p['velocity_predict_sh'],
        HOLD85_DIVERGE_PSI=round(p['hold85_diverge_deg']*65536/360),
        HOLD85_DIVERGE_W=round(p['hold85_diverge_rad_s']*W_Q8_PER_RADS),
        HOLD85_RESCUE_DWELL=round(p['hold85_rescue_dwell_s']/TS),
        ARM_FINE_ENABLE=int(p['arm_fine_enable']), Q_ENABLE=int(p['quiet_enable']),
        Q_ENTER_PSI=round(np.radians(p['quiet_enter_deg'])*BAM_PER_RAD),
        Q_EXIT_PSI=round(np.radians(p['quiet_exit_deg'])*BAM_PER_RAD),
        Q_ENTER_W=round(p['quiet_enter_w']*W_Q8_PER_RADS), Q_EXIT_W=round(p['quiet_exit_w']*W_Q8_PER_RADS),
        Q_AVG_W=round(p['quiet_avg_w']*W_Q8_PER_RADS), Q_AVG_SH=p['quiet_avg_sh'],
        Q_ENTER_N=p['quiet_enter_n'], Q_V_ENTER=p['quiet_v_enter'], Q_V_EXIT=p['quiet_v_exit'],
        Q_U_ENTER=p['quiet_u_enter'], Q_U_EXIT=p['quiet_u_exit'], Q_ENC_MAX=p['quiet_enc_max'],
        BC_ENABLE=int(p['brake_comp_enable']),BC_PSI=round(p['brake_comp_deg']*BAM_PER_RAD*np.pi/180),
        BC_V=p['brake_comp_vq8'],BC_SHIFT=p['brake_comp_shift'],
        DOWN=p['down'],HORZ=p['horiz'],UP=p['up'],HANGING_PHASE=hanging_phase,S1=S1,S2=S2,CODE_LO=136,CODE_HI=4226,
        GRAV=round(w0**2*TS**2*BAM_PER_RAD*256), ALPHA_SH=int(round(-np.log2(p['alpha']))), BETA_SH=int(round(-np.log2(p['beta']))),
        CLAMP=round(np.radians(p['clamp_deg'])*BAM_PER_RAD*256), ARM_A_NUM=3, ARM_B_SH=p['arm_b_sh'],
        KE=KE, E0=round(p['E0']*4096), KP=round(4096*p['kp']), KI=round(4096*p['ki']), EI0=round(4096*p['ei0']), EI_MAX=round(4096*p['ei_max']), EI_BAND=round(4096*p['ei_band']), SQ_NEG=round(4096*p['sq_neg']),EI_RST=int(p['ei_rst']),EI_OV=round(4096*p['ei_ov']), XP=p['xp'],
        PA=round(p['tau']*p['pump_acc']/p['kc']), RWS=round(4096/(p['pump_ws']*W_Q8_PER_RADS)*65536),
        KXS=round(p['tau']*p['kx']/p['kc']/256*65536), KVS=round((1-p['tau']*p['kv'])/p['kc']/(256*TS)*65536),
        DZP=p['dzp'], DZN=p['dzn'], SEED_U=p['seed_u'],
        LATCH_PSI=round(np.radians(p['latch_deg'])*BAM_PER_RAD),
        HFSH=p['hold_fsh'], HFP=p['hold_fp'], HFN=p['hold_fn'], HKS=int(round(np.log2(p['hold_knee']))), DPH=round(w0*TS*65536/(2*np.pi)),
        SEED_ON=round(p['seed_on']*4096), SEED_OFF=round(p['seed_off']*4096), XCEN_MAX=p['xcen_max'],
        CATCH_PSI=round(np.radians(p['catch_deg'])*BAM_PER_RAD), CATCH_W=round(p['catch_w']*W_Q8_PER_RADS),
        CATCH85_ANGLE=round(np.radians(p['catch85_angle'])*BAM_PER_RAD), CATCH85_X_Q8=p['catch85_arm_counts']*256,
        COAST86_ENABLE=int(p['coast86_enable']),
        TURN86_MIN_PSI=round(p['turn86_min_deg']*65536/360), TURN86_MAX_PSI=round(p['turn86_max_deg']*65536/360),
        TURN86_MIN_E=round(p['turn86_min_energy']*4096), TURN86_MAX_E=round(p['turn86_max_energy']*4096),
        COAST86_PSI=round(p['coast86_angle']*65536/360), COAST86_MIN_E=round(p['coast86_min_energy']*4096),
        COAST86_MIN_W=round(p['coast86_min_rate']*W_Q8_PER_RADS),
        CATCH_E=round(p['catch_dE']*4096), CATCH_X=p['catch_x'], LOST_PSI=round(np.radians(p['lost_deg'])*BAM_PER_RAD),
        KA_C=KA_C,KW_C=KW_C,KX_C=KX_C,KV_C=KV_C,KA_H=KA_H,KW_H=KW_H,KX_H=KX_H,KV_H=KV_H,
        CATCH_N=round(p['catch_s']/TS), OUTPUT_BOOST=p['output_boost'], CENTER80_STEP_Q8=p['center80_step_q8'],
        POSITION80_TERMINAL_GAIN=p['position80_terminal_gain'],
        XWALL=p['xwall'], GLIDE_Q8=max(1,round(p['glide_rads']*CNT_PER_RAD*TS*256)),TRK_Q8=max(1,round(p['trk_rads']*CNT_PER_RAD*TS*256)),TRK_ISH=p['trk_ish'],TRK_BMAX=p['trk_bmax']*256,
        SWING_MAX=p['swing_max'],BIG_PSI=round(np.radians(p['big_deg'])*BAM_PER_RAD),BIG_MAX=p['big_max'],BIG2_MAX=p['big2_max'],CATCH_BIG=int(p['catch_big']),CATCH_MAX=p['catch_max'],HOLD_MAX=p['hold_max'],
        ARM_REV=p['arm_rev'],ARM_SOFT=p['arm_soft'],ARM_HARD=p['arm_hard'],BLIND_MAX=p['blind_max'],
        FAULT_N=round(p['fault_s']/TS), QUIET_E=round(p['quiet_E']*4096), GRACE_N=round(p['grace_s']/TS))
if __name__=='__main__':
    for k,v in gen().items(): print(k,v)
