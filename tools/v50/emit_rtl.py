"""Render projects/V50/src/rip_core.v from rip_core.tmpl.v + gen_params.gen().

Usage:  python tools/v50/emit_rtl.py [name=value ...]   (physical units, see gen_params.PHYS)
e.g.    python tools/v50/emit_rtl.py pump_acc=10000 E0=2.2 hold_max=120
Then run test_core86.py and run_v87_tests.py for the control and RTL regressions.
"""
import sys, ast, json
from pathlib import Path
import numpy as np
from gen_params import gen
HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "projects" / "V50" / "src" / "rip_core.v"
ORDER = ['STARTUP76_ENABLE','STARTUP76_ANGLE','STARTUP76_WINDOW','BALANCE69_ENABLE','ENERGY69_ENABLE','CAPTURE69_ENABLE','DISTURB69_ENABLE','CAPTURE_PHASE69_ENABLE','CAPTURE_PHASE69_MAX','VF_ENABLE','VF_SH','VF_PSI','VF_PRED_SH','ARM_FINE_ENABLE','Q_ENABLE','Q_ENTER_PSI','Q_EXIT_PSI','Q_ENTER_W','Q_EXIT_W','Q_AVG_W','Q_AVG_SH','Q_ENTER_N','Q_V_ENTER','Q_V_EXIT','Q_U_ENTER','Q_U_EXIT','Q_ENC_MAX',
         'BC_ENABLE','BC_PSI','BC_V','BC_SHIFT','DOWN','HORZ','UP','HANGING_PHASE','S1','S2','CODE_LO','CODE_HI','GRAV','ALPHA_SH','BETA_SH','CLAMP','ARM_A_NUM','ARM_B_SH',
         'KE','E0','KP','KI','EI0','EI_MAX','EI_BAND','SQ_NEG','EI_RST','EI_OV','XP','PA','RWS','KXS','KVS','DZP','DZN','SEED_U','LATCH_PSI','DPH','SEED_ON','SEED_OFF','XCEN_MAX',
         'CATCH_PSI','CATCH_W','CATCH_E','CATCH_X','LOST_PSI','KA_C','KW_C','KX_C','KV_C','KA_H','KW_H','KX_H','KV_H',
         'CATCH_N','OUTPUT_BOOST','HFSH','HFP','HFN','HKS','XWALL','GLIDE_Q8','TRK_Q8','TRK_ISH','TRK_BMAX','ARM_REV','SWING_MAX','CATCH_MAX','HOLD_MAX','BIG_PSI','BIG_MAX','BIG2_MAX','CATCH_BIG','ARM_SOFT','ARM_HARD',
         'BLIND_MAX','FAULT_N','QUIET_E','GRACE_N']
ORDER += ['TRACKING74_ENABLE','PRECISION74_TRAJECTORY_STEP_Q8','PRECISION73_ENABLE','PRECISION73_STEP_Q8','PRECISION73_ENTER','PRECISION73_EXIT','PRECISION73_DWELL','POSITION77_RATE_Q8','POSITION77_DECEL_SHIFT']
ORDER.extend(['CENTER80_STEP_Q8', 'POSITION80_TERMINAL_GAIN'])
ORDER.extend(['CATCH85_ANGLE', 'CATCH85_X_Q8'])
ORDER.extend(['COAST86_ENABLE','TURN86_MIN_PSI','TURN86_MAX_PSI','TURN86_MIN_E','TURN86_MAX_E',
              'COAST86_PSI','COAST86_MIN_E','COAST86_MIN_W'])
ORDER.extend(['HOLD85_DIVERGE_PSI', 'HOLD85_DIVERGE_W', 'HOLD85_RESCUE_DWELL'])
def overrides(argv):
    o = {}
    for a in argv:
        k, v = a.split("=", 1)
        o[k] = ast.literal_eval(v)
    return o
def config69_text():
    """Embed generated capture data and configuration in the actual core RTL."""
    cfg=json.loads((HERE/'design69.json').read_text(encoding='utf-8'))
    table=json.loads((HERE/'capture69_lut.json').read_text(encoding='utf-8'))
    axes=[table[k] for k in ('theta_bam','omega_q8','velocity_q8','position_q8')]
    names=('THETA','OMEGA','VELOCITY','POSITION')
    lines=['    // Generated v69 configuration and numerical capture-candidate map.',
           f"    localparam integer TRACK_RAMP70_CONFIG_ENABLE = {int(cfg.get('tracking_ramped_integral_enabled',False))};",
           f"    localparam integer ENERGY69_CONFIG_ENABLE = {int(cfg['energy_enabled'])};",
           f"    localparam integer ENERGY69_BOTH = {int(cfg['energy_both_halves'])};",
           f"    localparam integer ENERGY69_MEMORY = {int(cfg['energy_braking_memory'])};",
           f"    localparam integer CAPTURE69_CONFIG_ENABLE = {int(cfg['capture_prediction_enabled'])};",
           f"    localparam integer CAPTURE69_STOP_W = {round(cfg['capture_brake_stop_rad_s']*8011)};",
           f"    localparam integer CAPTURE69_MAX_N = {int(cfg['capture_brake_max_samples'])};"]
    for name,axis in zip(names,axes):
        step=axis[1]-axis[0]
        assert step>0 and step&(step-1)==0, 'Capture axes must use power-of-two steps'
        assert all(b-a==step for a,b in zip(axis,axis[1:])), 'Capture grid is not uniform'
        lines += [f'    localparam integer CAP69_{name}_MIN = {axis[0]}, CAP69_{name}_MAX = {axis[-1]};',
                  f'    localparam integer CAP69_{name}_SHIFT = {step.bit_length()-1}, CAP69_{name}_N = {len(axis)-1};']
    width=len(table['bits_hex'])*4
    assert width&(width-1)==0
    lines += [f"    localparam [{width-1}:0] CAPTURE69_MAP = {width}'h{table['bits_hex']};",
              f'    localparam integer CAPTURE69_ADDRESS_BITS = {width.bit_length()-1};']
    return '\n'.join(lines)
if __name__ == "__main__":
    P = gen(**overrides(sys.argv[1:]))
    sin = [int(round(16384*np.sin(2*np.pi*i/256))) for i in range(256)]
    rom = "\n".join(f"            8'd{i}: sin_q14 = {'-' if v < 0 else ''}16'sd{abs(v)};" for i, v in enumerate(sin))
    params = ",\n".join(f"    parameter integer {k} = {P[k]}" for k in ORDER)
    text = (HERE / "rip_core.tmpl.v").read_text(encoding="utf-8").replace("@@PARAMS@@", params) \
        .replace("@@ROM@@", rom).replace('@@CONFIG69@@',config69_text())
    OUT.write_text(text, encoding="utf-8")
    print("wrote", OUT)
    for k in ORDER: print(f"  {k} = {P[k]}")
