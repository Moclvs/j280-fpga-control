"""Compare V86 RTL and integer control state on natural input transactions."""
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

sys.dont_write_bytecode = True
from gen_params import gen
from sim_tools import icarus
from rip_model import CATCH, Core, FAULT, HOLD, IDLE, SWING
from test_core79 import CORE_KEYS, INPUTS, KEYS as OLD_KEYS, cases as inherited_cases

ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / "projects/V50/sim"
SRC = ROOT / "projects/V50/src"
OUT = ROOT / "docs/reports/v87/core"
REPORT = ROOT / "docs/reports/v87"
KEYS = OLD_KEYS + ["guard80", "goal80", "goal_valid80", "xcen", "fcnt", "goal_code80", "missed_apex86"]
REV = 1080
Q = 256


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def shortest(delta):
    return (delta + REV * Q // 2 - 1) % (REV * Q) - REV * Q // 2 + 1


def sample(offset=0, *, base=10000, code=3218, task=0, target=0, start=0, stop=0):
    return code, (base + offset) & 65535, start, stop, task, target * 16


def upright(base):
    return [sample(base=base, start=int(i == 2)) for i in range(350)]


def seam_case(sign):
    # Start on the appropriate side of the 16-bit encoder rollover. The
    # raw arm is displaced before capture so the core must initialize its
    # reference from the measured position and then move its protection anchor.
    base = 65520 if sign > 0 else 16
    rows = [sample(base=base, code=959, start=int(i == 2)) for i in range(5)]
    rows.extend(sample(sign * min(145, 4*i), base=base, code=959) for i in range(53))
    oracle = Core()
    for row in rows:
        oracle.step(*row)

    def append(offset, **kw):
        row = sample(sign * offset, base=base, **kw)
        rows.append(row)
        oracle.step(*row)

    for i in range(1100):
        append(145, task=1, target=sign * 180)
        if oracle.mode == HOLD and sign * oracle.guard80 >= 64 * Q:
            break
    else:
        raise AssertionError(("failed to reach displaced HOLD naturally", sign, oracle.mode, oracle.guard80))
    for offset in range(150, 556, 5):
        append(offset, task=1, target=sign * 510)
    for _ in range(12):
        append(555, task=1, target=-sign * 525)
    for _ in range(8):
        append(555, task=2, target=-sign * 524)
    for _ in range(3):
        append(555)
    append(555, stop=1)
    return "cross_antipode_and_encoder_rollover_" + str(sign), rows


def fault_cases():
    # Enter SWING with the pole down so only the arm criterion is exercised.
    result = []
    for sign in (1, -1):
        rows = [sample(code=959, start=int(i == 2)) for i in range(5)]
        rows.extend(sample(sign * offset, code=959) for offset in range(40, 881, 40))
        rows.extend(sample(sign * (2800+i),code=959) for i in range(390))
        rows.extend([sample(sign * 3189,code=959)]*90)
        rows.extend([sample(sign * 3189, code=959, stop=1)] * 2)
        result.append(("uncommanded_arm_fault_" + str(sign), rows))
    rows = [sample(code=959, start=int(i == 2)) for i in range(5)]
    rows.extend([sample(code=0)] * 105)
    rows.extend([sample(stop=1), sample(), sample(start=1)])
    result.append(("blind_fault_stop_restart", rows))
    return result


def full_circle(sign):
    base = 65510 if sign > 0 else 25
    rows = upright(base)
    position = 0
    for final, target in ((360, 360), (720, -360), (1077, -3), (1083, 3), (1077, -3), (1080, 0)):
        delta = 1 if final > position else -1
        for offset in range(position, final, delta):
            rows.extend([sample(sign * offset, base=base, task=1, target=sign * target)] * 12)
        rows.extend([sample(sign * final, base=base, task=1, target=sign * target)] * 700)
        position = final
    rows.extend([sample(sign * position, base=base)] * 30)
    rows.append(sample(sign * position, base=base, stop=1))
    return "complete_commanded_turn_and_zero_crossings_" + str(sign), rows


def boundary_case():
    rows = upright(10000)
    rows.extend([sample(task=1, target=540)] * 5)
    rows.extend(sample(v, task=1, target=540) for v in (1,-1,2,-2,1,-1,0))
    rows.extend([sample(task=2, target=-1)] * 18)
    rows.extend([sample(task=1, target=1)] * 18)
    rows.append(sample(stop=1))
    return "exact_half_turn_lock_task_change_and_stop", rows


def capture_and_rescue(sign):
    """Both V85 control changes must be observable with ordinary sensor samples."""
    rows = []
    core = Core()
    narrow = Core(CATCH85_ANGLE=0)
    no_rescue = Core(HOLD85_DIVERGE_PSI=50000)
    no_dwell = Core(HOLD85_RESCUE_DWELL=0)
    early = protected_before_settling = changed_duty = False
    for i in range(890):
        falling = max(0,i-780)
        if 400 <= i < 454:
            falling = min(i-400,454-i)
        angle = max(0,40-max(0,i-18)*0.37) if i < 166 else min(58,falling*0.65)
        code = round(3218 + sign*angle*1146/90)
        row = (code, round(10000-sign*falling*1.5), int(i==20), int(i==889), 0, 0)
        rows.append(row)
        core.step(*row)
        narrow.step(*row)
        no_rescue.step(*row)
        no_dwell.step(*row)
        early |= core.mode == CATCH and narrow.mode == SWING and abs(core.psi)*360/65536 > 32
        if 400 <= i < 454:
            assert core.u == no_rescue.u
            protected_before_settling |= core.u != no_dwell.u
        if i >= 780:
            changed_duty |= (core.mode == HOLD and sign*core.u > sign*no_rescue.u > 0 and abs(core.u)<240)
    assert early and protected_before_settling and changed_duty and core.mode == IDLE and core.u == 0
    return "inward_capture_then_outward_push_"+str(sign), rows


def missed_turn_and_return(sign, scenario="inbound"):
    """A missed 43-degree turn followed by a fast pass in either direction."""
    core = Core()
    previous = Core(COAST86_ENABLE=0)
    rows = []
    hits = 0
    armed = False
    delay = 510 if scenario == "late" else 0
    for i in range(143+delay):
        j = i-40-delay
        if j < 0:
            angle = 65
        elif j < 32:
            angle = 65-j*.72
        elif j < 60:
            angle = 42+(j-32)*.9
        else:
            angle = max(7,67.2-(j-60)*1.9)
        arm = min(200,i*8) if j<30 else 200-(j-30)*.6
        if scenario=="beyond_soft":
            arm += min(125,max(0,i-3)*4)
        if scenario=="outward" and j>=30:
            arm = 180+(j-30)*.4
        row = (round(3218+sign*angle*1146/90),10000-sign*round(arm),
               int(i==3),int(i==142+delay),0,0)
        core.step(*row)
        previous.step(*row)
        rows.append(row)
        armed |= core.missed_apex86
        if core.mode==SWING and core.u!=previous.u:
            assert core.missed_apex86 and core.u==int(previous.u/2)
            hits+=1
    assert not core.missed_apex86 and core.mode==IDLE and core.u==0
    assert armed == (scenario!="late") and (hits>=6 if scenario=="inbound" else hits==0), (sign,scenario,hits)
    return f"missed_turn_{scenario}_{sign}", rows


def fields(c):
    b = c.b69
    return [
        *(int(getattr(c, key)) for key in CORE_KEYS), *b.z, *b.history,
        int(b.initialized), b.request_q8, b.load_q8, b.virtual_q8,
        b.schedule_weight, int(b.schedule_weak), b.tracking_weight, b.tracking_integral,
        int(c.startup76_active), c.startup76_age, int(c.energy_pending77),
        int(c.energy_rearm77), int(b.ordinary_hold), c.turn_gap79,
        c.guard80, c.goal80, int(c.goal_valid80), c.xcen, c.fcnt, c.goal_code80, int(c.missed_apex86),
    ]


def vectors(name, selected, balance=1, tracking=1):
    filename = OUT / (name + ".txt")
    cases = []
    count = 0
    with filename.open("w", encoding="ascii", newline="\n") as fh:
        for label, rows in selected:
            model = Core(**gen(balance69_enable=balance, tracking74_enable=tracking))
            observed_modes, shifts, goal_updates = set(), [], 0
            max_guard_step, start, prev_target = 0, count, None
            goal_checks = tie_checks = locked_samples = center_samples = guard_checks = 0
            fault_turns = speed_blocks = recoveries = 0
            for i, args in enumerate(rows):
                old_origin, old_goal, old_guard = model.origin, model.goal80, model.guard80
                old_mode, old_xh = model.mode, model.xh
                old_fcnt = model.fcnt
                old_valid = bool(model.goal_valid80)
                model.step(*args)
                expected = fields(model)
                assert len(expected) == len(KEYS)
                fh.write(" ".join(map(str, (*args, int(i == 0), *expected))) + "\n")
                count += 1
                observed_modes.add(model.mode)
                shift = ((model.origin - old_origin + 32768) % 65536) - 32768
                if i and shift in (REV, -REV):
                    shifts.append(shift)
                if i and not args[2] and shift in (-REV, 0, REV):
                    max_guard_step = max(max_guard_step, abs(model.guard80 + shift*Q - old_guard))
                if old_mode == FAULT and not args[3]:
                    travel = model.x + shift*Q - old_guard
                    whole_turn = REV*Q if travel>REV*Q//2 else -REV*Q if travel<=-REV*Q//2 else 0
                    assert model.guard80 + shift*Q == old_guard + whole_turn,(label,i,"fault anchor lost phase")
                    fault_turns += int(bool(whole_turn))
                    eligible = old_fcnt >= model.p["FAULT_N"] and model.E < model.p["QUIET_E"] and not model.blind
                    speed_blocks += int(eligible and not whole_turn and abs(model.v)>64)
                    assert model.mode==(SWING if eligible and abs(model.v)<=64 and not whole_turn else FAULT)
                    if model.mode==SWING:
                        limit=model.p["XCEN_MAX"]*Q
                        assert model.xcen == max(-limit,min(limit,travel)),(label,i,"fault restart center")
                        recoveries += 1
                if i and model.mode == HOLD:
                    centered = (model.p["CODE_LO"] < args[0] < model.p["CODE_HI"] and model.blind == 0 and
                                abs(model.psi) < model.p["PRECISION73_EXIT"])
                    guard_target = model.xh + shift*Q if args[4] in (1,2) else old_xh + shortest(-old_xh)
                    guard_step = 128 if args[4] in (1,2) else model.p["CENTER80_STEP_Q8"]
                    delta = max(-guard_step,min(guard_step,guard_target-old_guard)) if centered else 0
                    assert model.guard80 + shift*Q == old_guard + delta, (label,i,"protection anchor")
                    guard_checks += 1
                    if args[4] not in (1,2) and old_mode == HOLD:
                        to_home = shortest(-old_xh)
                        limit = 0
                        if abs(to_home) > model.p["XWALL"]*Q:
                            limit = model.p["GLIDE_Q8"]
                        elif centered and abs(model.w)<12016:
                            limit = model.p["CENTER80_STEP_Q8"]
                        change = max(-limit,min(limit,to_home))
                        assert model.xh + shift*Q == old_xh + change, (label,i,"ordinary HOLD return")
                        center_samples += int(change != 0)
                if model.goal_valid80:
                    if not old_valid or prev_target != args[5]:
                        goal_updates += 1
                        assert model.goal80 == model.x + shortest(args[5]*16 - model.x), (label, i, "nearest goal",model.goal80,model.x,args)
                        goal_checks += 1
                        tie_checks += int(shortest(args[5]*16 - model.x) == REV*Q//2)
                    elif old_valid:
                        assert model.goal80 + shift*Q == old_goal, (label, i, "goal did not stay on its branch")
                        locked_samples += 1
                if args[3]:
                    assert model.mode == IDLE and model.u == 0, (label, i, "stop")
                prev_target = args[5]
            row = dict(name=label, start=start, samples=len(rows), modes=sorted(observed_modes),
                       full_turn_relocations=shifts, goal_changes=goal_updates,
                       nearest_goal_checks=goal_checks, positively_resolved_half_turns=tie_checks,
                       unchanged_target_lock_checks=locked_samples, normal_recentering_steps=center_samples,
                       fault_anchor_whole_turns=fault_turns, delayed_for_arm_motion=speed_blocks,
                       natural_fault_recoveries=recoveries,
                       guard_update_checks=guard_checks, max_guard_step_q8=max_guard_step)
            if label.startswith(("cross_antipode", "complete_commanded")):
                sign = int(label.split("_")[-1])
                assert sign*REV in shifts and HOLD in observed_modes and FAULT not in observed_modes, row
                assert locked_samples and goal_updates >= 2, row
            if label.startswith("exact_half_turn"):
                assert tie_checks and locked_samples, row
            if label.startswith(("blind_fault", "uncommanded_arm_fault")):
                assert FAULT in observed_modes and model.mode in (IDLE,SWING), row
            if label.startswith("uncommanded_arm_fault"):
                assert fault_turns>=2 and speed_blocks>=20 and recoveries==1,row
            cases.append(row)
    return dict(path=str(filename), samples=count, cases=cases, fields=len(KEYS), vector_sha256=sha(filename))


def run(name, command, need=None):
    run_result = subprocess.run(list(map(str, command)), cwd=SIM, capture_output=True, text=True, errors="replace")
    log = run_result.stdout + run_result.stderr
    (OUT / (name + ".log")).write_text(log)
    if run_result.returncode or re.search(r"FAIL|FATAL|MISMATCH", log) or (need and need not in log):
        raise RuntimeError(name + "\n" + log[-3500:])
    print(name, log[-180:].strip(), flush=True)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    REPORT.mkdir(parents=True, exist_ok=True)
    relevant = [Path(__file__), Path(__file__).with_name("test_core79.py"), SIM/"core86_tb.v",
                SRC/"rip_core.v", SRC/"balance69.v", *SRC.glob("*.vh"),
                *Path(__file__).parent.glob("*.json"),
                *(Path(__file__).with_name(name) for name in
                  ("gen_params.py", "rip_model.py", "balance69_model.py", "capture69_model.py", "encoder_scale79.py"))]
    hashes = {str(p.relative_to(ROOT)): sha(p) for p in relevant}
    mapped_cases = [missed_turn_and_return(1), missed_turn_and_return(-1)]
    blocked = [missed_turn_and_return(sign,scene) for sign in (-1,1) for scene in ("outward","beyond_soft","late")]
    full = [*mapped_cases, *blocked, capture_and_rescue(1), capture_and_rescue(-1), seam_case(1), seam_case(-1), boundary_case(),
            *fault_cases(), full_circle(1), full_circle(-1), *inherited_cases()]
    # These parameter combinations are built only for legacy datapath regression.
    legacy = [(name, seq) for name, seq in inherited_cases() if not name.startswith("high_integral_")]
    fixtures = {"quick_netlist": vectors("quick", mapped_cases), "enabled": vectors("full", full),
                "fallback": vectors("fallback", legacy, balance=0),
                "tracking_disabled": vectors("tracking_disabled", legacy, tracking=0)}
    compiler, vvp = icarus()
    for name, (balance,tracking) in {"quick_netlist":(1,1),"enabled":(1,1),"fallback":(0,1),"tracking_disabled":(1,0)}.items():
        exe = OUT / f"behavioral_{balance}_{tracking}.vvp"
        if name != "enabled":
            run("compile_"+name,[*compiler,"-g2005","-I",SRC,f"-Pcore86_tb.ENABLE={balance}",
                                f"-Pcore86_tb.TRACKING_ENABLE={tracking}","-s","core86_tb","-o",exe,
                                SIM/"core86_tb.v",SRC/"rip_core.v",SRC/"balance69.v"])
        result = fixtures[name]
        run(name,[vvp,"-n",exe,"+vectors="+result["path"]],
            f"PASS v86 full core enabled={balance} samples={result['samples']} ")
        result["rtl_passed"] = True
        if name == "quick_netlist":
            assert hashes == {str(p.relative_to(ROOT)):sha(p) for p in relevant}
            (OUT/"netlist_fixture.json").write_text(json.dumps(dict(passed=True,complete=True,
                source_sha256=hashes,quick_netlist=result),indent=2),encoding="utf-8")
    assert hashes == {str(p.relative_to(ROOT)):sha(p) for p in relevant}
    report = dict(version="v87", passed=True, complete=True, source_sha256=hashes,
                  schema=dict(input=INPUTS,expected=KEYS), **fixtures)
    (REPORT/"core86_regression.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
    print("PASS v86 core behavioral regression", flush=True)


if __name__ == "__main__":
    main()
