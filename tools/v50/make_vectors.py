"""Write projects/V50/sim/vectors.txt (code enc sw1 sw2 trk xt u mode reset) from closed-loop runs of
the golden model; rip_core_tb.v replays them and requires bit-exact u and mode."""
from pathlib import Path
import numpy as np
from plant import Plant, TS
from rip_model import Core
from real_plant import REAL
OUT = Path(__file__).resolve().parents[2] / "projects" / "V50" / "sim" / "vectors.txt"
def scenario(seed, T, events, target=None, **pk):
    p = Plant(seed=seed, **pk); c = Core(); u = 0; rows = []
    for i in range(int(T / TS)):
        t = i * TS
        for te, kind in events:
            if abs(t - te) < TS / 2 and kind == "push": p.st[1] += 7.0
            if abs(t - te) < TS / 2 and kind == "shove": p.st[2] += 2.2   # arm displaced past the hard window
            if abs(t - te) < TS / 2 and kind == "fling": p.st[2] += 4 * np.pi   # v61: arm flung two full turns
        code, enc = p.step(u); enc16 = (enc + 10000) & 0xFFFF
        sw1 = int(any(abs(t - te) < 0.05 and k == "sw1" for te, k in events))
        sw2 = int(any(abs(t - te) < 0.05 and k == "sw2" for te, k in events))
        trk, xt = target(t) if target else (0, 0)
        u = c.step(code, enc16, sw1, sw2, trk, xt)
        rows.append((code, enc16, sw1, sw2, trk, xt, u, c.mode))
    return rows
if __name__ == "__main__":
    runs = [
        scenario(0, 20, [(0.3, "sw1"), (8.0, "push"), (19.5, "sw2")], **REAL),
        scenario(3, 12, [(0.5, "sw1"), (6.0, "sw2"), (6.5, "sw1")], **dict(REAL, delay=4, backlash=4)),
        scenario(5, 16, [(0.3, "sw1"), (5.0, "shove")], **dict(REAL, Kc=10.0, cp=43, cn=24, bp=48, bn=28)),
        scenario(8, 12, [(0.3, "sw1")], **dict(REAL, Kc=20.0)),   # v58: strong motor overshoots -> ei cleared (EI_RST)
        scenario(4, 20, [(0.3, "sw1"), (6.0, "fling")], **REAL),   # v61: shortest-path arm return (origin moved by a turn)
        # v62: compliant link (hardware-like recovery): pushes -> falls -> re-catches with the CATCH big limits, wide arm window
        scenario(6, 24, [(0.3, "sw1"), (8.0, "push"), (15.0, "push")], **dict(REAL, sens_tau=0.013, f_link=4.2, z_link=0.4)),
        # v61: extension task - arm target steps +90 / -90 / 0 counts while balancing (ramp + target bias)
        scenario(2, 16, [(0.3, "sw1")], target=lambda t: (0, 0) if t < 5 else (1, int(16 * 60 * np.sin(2 * np.pi * (t - 5) / 6))), **REAL),   # Q4 sine
    ]
    # Exercise both bits of the selector against a continuous rotating-arm plant.
    def task80(t):
        if t < 4 or t >= 17:
            return 0, 0
        if t < 8:
            return 1, 60 * 16
        if t < 13:
            return 2, round(16 * 90 * np.sin(2 * np.pi * (t - 8) / 6))
        return 1, -90 * 16
    mixed = scenario(9, 18, [(0.3, "sw1"), (17.5, "sw2")], target=task80, **REAL)
    assert {row[4] for row in mixed if row[7] == 3} == {0,1,2}
    runs.append(mixed)
    V = [row + (int(i == 0),) for run in runs for i, row in enumerate(run)]
    np.savetxt(OUT, np.array(V, dtype=int), fmt="%d")
    m = np.array(V)[:, 7]
    print("wrote", OUT, len(V), "samples; mode histogram", {k: int((m == k).sum()) for k in range(5)})
