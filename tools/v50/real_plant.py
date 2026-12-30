"""Plant settings re-fitted to J280 hardware logs.

REAL_V50: first fit on the V50 logs (tau 0.30). It under-predicts the arm's high-frequency
response by about 3x.
REAL: re-fit on the v51 logs of 2026-10-26 (docs/research/J280_v52_实测分析.md). The HOLD
cross-spectrum gives |x/u| ~0.045 count/duty at 8-12 Hz, so K/tau ~140-200 count/s^2/duty.
tau=0.1 with gear backlash 4 counts and 2 samples of delay reproduces the measured 9 Hz
hold limit cycle (u_rms ~90, 40% saturation with the v51 M gains). In FAULT (motor high-Z)
the pendulum alone pushes the arm (rho ~0.15).
"""
REAL_V50=dict(f0=1.54, damp=0.3, fc=0.79, tau=0.30, Kc=14.0, deadzone=20, delay=2, kappa=1.655, rho=0.1)
REAL=dict(f0=1.54, damp=0.3, fc=0.79, tau=0.10, Kc=17.0, deadzone=20, delay=2, kappa=1.655, rho=0.15, backlash=4)
# v53: re-fit on the v52 SW4 probe (3 runs, 2026-10-27). The motor has a large asymmetric
# friction: breakaway ~+38 / -27 duty from rest, Coulomb ~34 / 21 while moving, K ~13 counts/s
# per duty above friction, tau ~0.125 s with arm+pendulum attached, gear backlash ~8 counts.
# The v51 HOLD spectrum (K/tau 140-200) was the motor bouncing inside the backlash, not the arm.
REAL_V52=dict(REAL)
REAL=dict(f0=1.54, damp=0.3, fc=0.79, tau=0.125, Kc=13.0, cp=34, cn=21, bp=38, bn=27,
          delay=2, kappa=1.655, rho=0.15, backlash=8)
# robustness corners used by the v52 grids
CORNERS={
 'nom':  dict(REAL),
 'fastK20bl8d3': dict(REAL, tau=0.07, Kc=20, backlash=8, delay=3),
 'K12d3': dict(REAL, Kc=12, delay=3),
 'slow_bl8': dict(REAL, tau=0.15, Kc=12, backlash=8),
 'slowK20d3': dict(REAL, tau=0.15, Kc=20, delay=3),
 'bl8d3': dict(REAL, backlash=8, delay=3),
 'old': dict(REAL_V50, backlash=4),
 'fastK12bl2': dict(REAL, tau=0.07, Kc=12, backlash=2),
}

# v53 corners around the probe fit (friction, gain, lag, backlash, delay all varied)
CORNERS53={
 'nom':      dict(REAL),
 'hiFric':   dict(REAL, cp=40, cn=28, bp=44, bn=33),
 'loFric':   dict(REAL, cp=26, cn=15, bp=30, bn=20),
 'weakSlow': dict(REAL, Kc=10, tau=0.18, delay=3),
 'strongFast': dict(REAL, Kc=16, tau=0.09),
 'bl12d3':   dict(REAL, backlash=12, delay=3),
 'bl4':      dict(REAL, backlash=4),
 'weakHiFric': dict(REAL, Kc=10, cp=40, cn=28, bp=44, bn=33, backlash=10),
}

# v54: re-fit on the v53 hold logs (9 Hz limit cycle, u_rms 93-99, 41-51% saturated, 19 sign
# flips/s). Inside the gear gap the motor accelerates much faster (tau_free 0.05) and the gap is
# ~10 counts; with these two the v53 gains reproduce the hardware cycle (u_rms 100, 54%, 9.1 Hz).
REAL_V53=dict(REAL)
# v53 probe (2 runs): breakaway +42..43 / -22..23, i.e. even more asymmetric than the v52 probe.
REAL=dict(REAL_V53, tau_free=0.05, backlash=10, cp=37, cn=19, bp=43, bn=23)
CORNERS54={
 'nom':      dict(REAL),
 'hiFric':   dict(REAL, cp=43, cn=24, bp=48, bn=28),
 'loFric':   dict(REAL, cp=30, cn=15, bp=36, bn=19),
 'weakSlow': dict(REAL, Kc=10, tau=0.18, delay=3),
 'strongFast': dict(REAL, Kc=16, tau=0.09),
 'bl14d3':   dict(REAL, backlash=14, delay=3, tau_free=0.04),
 'bl6':      dict(REAL, backlash=6, tau_free=0.06),
 'weakHiFric': dict(REAL, Kc=10, cp=43, cn=24, bp=48, bn=28, backlash=12),
}

# v55: the v54 hold (kw -16) fell on hardware at ~1.8 Hz although REAL said it holds. The SW4 chirp shows
# the pendulum code lagging the motor encoder like a 2nd-order system at ~3.9 Hz. Two plant variants
# reproduce both hardware results (v53 gains hold, v54 gains fall): REAL + angle lag sens_tau 13-20 ms,
# and (for chatter) a compliant motor->arm link f_link ~4 Hz. hold55_grid.C55 holds the design set.
REAL55=dict(REAL, sens_tau=0.013)
