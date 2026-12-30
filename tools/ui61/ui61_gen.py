"""V61 dashboard asset generator and pixel-exact preview (800x480 RGB565).

Static layer: a 16-colour palette image (4 bit/pixel) holding panels, labels, dial art and grid.
Dynamic layer: fixed-cell 2-bit anti-aliased digit fonts, text sprites (state badge, mode chip),
anti-aliased line segments (arm, target, rod), traces and bars. The preview below composes exactly
the same bitmaps and integer rules that lcd_dash61.v implements.

  python tools/ui61/ui61_gen.py            -> preview PNG
  python tools/ui61/ui61_gen.py --emit     -> update the display ROMs and headers
"""
import math, json, sys
import os
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/v50'))
FW_VERSION = (ROOT / 'VERSION').read_text(encoding='utf-8').strip().upper()
OUT = ROOT / "projects" / "V50" / "src" / "ui61"
W, H = 800, 480
FD = Path(os.environ.get("J280_FONT_DIR", Path(os.environ.get("WINDIR", "")) / "Fonts"))

def rgb565(c):
    r, g, b = c
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
def q(c):  # what the panel shows for an RGB colour
    v = rgb565(c); return (((v >> 11) & 31) << 3, ((v >> 5) & 63) << 2, (v & 31) << 3)

# ---------------- palette (calm graphite, restrained accents) ----------------
BG, PANEL, EDGE, GRID = (13, 16, 21), (23, 27, 34), (40, 46, 56), (32, 37, 46)
TXT, TXT2, TICK = (230, 234, 240), (138, 148, 166), (66, 74, 88)
CYAN, AMBER, VIOLET, GREEN, RED = (79, 195, 247), (255, 181, 71), (167, 139, 250), (52, 211, 153), (248, 113, 113)
def mix(a, b, t): return tuple(int(round(a[i] * (1 - t) + b[i] * t)) for i in range(3))
PAL = [BG, PANEL, EDGE, GRID,
       mix(PANEL, TXT, 1 / 3), mix(PANEL, TXT, 2 / 3), TXT,
       mix(PANEL, TXT2, 0.5), TXT2,
       mix(PANEL, RED, 0.22), TICK, mix(PANEL, CYAN, 0.5), CYAN,
       mix(BG, TXT, 0.5), mix(PANEL, AMBER, 0.5), AMBER]
P_BG, P_PANEL, P_EDGE, P_GRID, P_T1, P_T2, P_T3, P_S1, P_S2, P_LIMIT, P_TICK, P_C1, P_C2, P_TB, P_A1, P_A2 = range(16)
TEXT_RAMP = {"main": (P_PANEL, P_T1, P_T2, P_T3), "dim": (P_PANEL, P_S1, P_S1, P_S2),
             "cyan": (P_PANEL, P_C1, P_C1, P_C2), "amber": (P_PANEL, P_A1, P_A1, P_A2),
             "title": (P_BG, P_TB, P_TB, P_T3)}

# ---------------- layout ----------------
TOP = 52
PANELS = {                       # x0, y0, x1, y1 (inclusive) ; corner radius 10
    "view": (16, 62, 404, 332), "data": (414, 62, 784, 332),
    "trace": (16, 342, 556, 466), "task": (566, 342, 784, 466),
}
R_CORNER = 10
# 3-D view: arm circle seen from 62 deg above -> ellipse; rod stands on the arm tip
VIEW_C = (210, 262)              # motor axis on screen
ARM_RX, ARM_RY = 128, 46         # ellipse radii (pixels)
ROD_L = 118                      # rod length on screen (pixels)
# data tiles: 2 columns x 3 rows
TILES = [("psi", "摆杆角 ψ", "°"), ("w", "摆杆角速度", "°/s"), ("th", "摆臂角 θ", "°"),
         ("thv", "摆臂角速度", "°/s"), ("E", "能量 E/E0", ""), ("pwm", "电机 PWM", "%")]
TILE_W, TILE_H = 177, 82
def tile_xy(i):
    c, r = i % 2, i // 2
    return 422 + c * (TILE_W + 8), 92 + r * (TILE_H + 0)
TRACE_BOX = (26, 368, 218, 458)
TRACE_N = 192
POSITION_X = 246
POSITION_N = 300

# ---------------- fonts ----------------
def render_text(text, font, size, fill_scale=1.0):
    f = ImageFont.truetype(str(FD / font), size, layout_engine=ImageFont.Layout.BASIC)
    l, t, r, b = f.getbbox(text)
    im = Image.new("L", (r + 2, size + 8), 0)
    ImageDraw.Draw(im).text((0, 0), text, font=f, fill=255)
    return np.array(im, dtype=np.float32) / 255.0, f

def level4(a):                   # coverage 0..1 -> 0..3 with a slight bias toward crisp edges
    return np.clip(np.floor(a * 3.999 + 0.15), 0, 3).astype(np.uint8)

DIGITS40 = "0123456789+-. "
DIGITS22 = "0123456789+-.:%sx ABCDEF"
def digit_font(chars, font, size, cell_w, cell_h, y_off):
    f = ImageFont.truetype(str(FD / font), size, layout_engine=ImageFont.Layout.BASIC)
    glyphs = []
    for ch in chars:
        im = Image.new("L", (cell_w, cell_h), 0)
        d = ImageDraw.Draw(im)
        w = d.textlength(ch, font=f)
        d.text(((cell_w - w) / 2, y_off), ch, font=f, fill=255)
        glyphs.append(level4(np.array(im, dtype=np.float32) / 255.0))
    return glyphs
F40 = dict(chars=DIGITS40, font="bahnschrift.ttf", size=40, cw=20, ch=40, yo=-4)
F22 = dict(chars=DIGITS22, font="bahnschrift.ttf", size=22, cw=12, ch=18, yo=-2)

# sprites: state badges and mode chips (2-bit coverage of white text; colour chosen at run time)
STATES = ["待机", "起摆", "捕获", "直立保持", "故障"]
STATE_COL = [TXT2, AMBER, CYAN, GREEN, RED]
MODES = ["普通", "定点", "正弦", "抽样", "三角", "方波"]
MODE_COL = [TXT2, VIOLET, AMBER, AMBER, AMBER, AMBER]
BADGE = (300, 11, 128, 30)       # x, y, w, h
CHIP = (436, 11, 70, 30)
def sprite(text, w, h, font="msyhbd.ttc", size=18):
    f = ImageFont.truetype(str(FD / font), size, layout_engine=ImageFont.Layout.BASIC)
    im = Image.new("L", (w, h), 0); d = ImageDraw.Draw(im)
    tw = d.textlength(text, font=f); l, t, r, b = f.getbbox(text)
    d.text(((w - tw) / 2 + 8, (h - (b - t)) / 2 - t), text, font=f, fill=255)
    return level4(np.array(im, dtype=np.float32) / 255.0)

# ---------------- static background ----------------
def round_rect_mask(x0, y0, x1, y1, r, ss=4):
    w, h = x1 - x0 + 1, y1 - y0 + 1
    big = Image.new("L", (w * ss, h * ss), 0)
    ImageDraw.Draw(big).rounded_rectangle((0, 0, w * ss - 1, h * ss - 1), r * ss, fill=255)
    return np.array(big.resize((w, h), Image.BOX), dtype=np.float32) / 255.0

def put_text(idx, x, y, text, font, size, ramp):
    a, _ = render_text(text, font, size)
    lv = level4(a); r = TEXT_RAMP[ramp]
    hh, ww = lv.shape
    sub = idx[y:y + hh, x:x + ww]
    m = lv[:sub.shape[0], :sub.shape[1]]
    sub[m > 0] = np.array(r)[m[m > 0]]
    return ww

def ellipse_pt(deg, rx=ARM_RX, ry=ARM_RY, c=VIEW_C):
    a = math.radians(deg)
    return c[0] - rx * math.sin(a), c[1] + ry * math.cos(a)   # theta = 0 at the front (toward the viewer)

def position_legend(idx):
    put_text(idx, 32, 296, "定点 0–359°", "msyh.ttc", 12, "dim")
    put_text(idx, 32, 313, "SW1 启动   SW2 停止   SW3 定点 +1°   SW4 轨迹切换", "msyh.ttc", 12, "dim")

def background():
    idx = np.full((H, W), P_BG, np.uint8)
    for name, (x0, y0, x1, y1) in PANELS.items():
        outer = round_rect_mask(x0, y0, x1, y1, R_CORNER)
        inner = round_rect_mask(x0 + 1, y0 + 1, x1 - 1, y1 - 1, R_CORNER - 1)
        sub = idx[y0:y1 + 1, x0:x1 + 1]
        sub[outer > 0.5] = P_EDGE
        sub[1:-1, 1:-1][inner > 0.5] = P_PANEL
    # top bar
    put_text(idx, 20, 13, "J280 实时姿态控制系统", "msyhbd.ttc", 22, "title")
    put_text(idx, 540, 6, "直立计时", "msyh.ttc", 12, "title")
    put_text(idx, 650, 6, "起摆用时", "msyh.ttc", 12, "title")
    put_text(idx, 744, 17, FW_VERSION, "bahnschrift.ttf", 16, "title")
    # panel titles
    put_text(idx, 30, 70, "姿态视图", "msyhbd.ttc", 15, "main")
    put_text(idx, 104, 72, "俯视摆臂 · 正视摆杆", "msyh.ttc", 12, "dim")
    put_text(idx, 428, 70, "实时数据", "msyhbd.ttc", 15, "main")
    put_text(idx, 26, 348, "平衡", "msyhbd.ttc", 14, "main")
    put_text(idx, 64, 349, "4 s", "msyh.ttc", 12, "dim")
    put_text(idx, 110, 349, "— ψ", "msyh.ttc", 13, "cyan")
    put_text(idx, 164, 349, "— u", "msyh.ttc", 13, "amber")
    put_text(idx, 246, 348, "旋臂位置", "msyhbd.ttc", 14, "main")
    put_text(idx, 311, 349, "19.8 s", "msyh.ttc", 12, "dim")
    put_text(idx, 374, 349, "— 实际", "msyh.ttc", 13, "cyan")
    put_text(idx, 459, 349, "┄ 预定", "msyh.ttc", 13, "amber")
    put_text(idx, 580, 348, "赛题任务", "msyhbd.ttc", 15, "main")
    # dial: limit zones, ellipse ring and ticks (static); motor hub
    img = Image.new("L", (W * 4, H * 4), 0); dr = ImageDraw.Draw(img)
    cx, cy = VIEW_C
    dr.ellipse(((cx - ARM_RX) * 4, (cy - ARM_RY) * 4, (cx + ARM_RX) * 4, (cy + ARM_RY) * 4), outline=255, width=6)
    for d in range(0, 360, 30):
        x0, y0 = ellipse_pt(d, ARM_RX - 7, ARM_RY - 3); x1, y1 = ellipse_pt(d, ARM_RX + 7, ARM_RY + 3)
        dr.line((x0 * 4, y0 * 4, x1 * 4, y1 * 4), fill=255, width=8 if d % 90 == 0 else 5)
    ring = np.array(img.resize((W, H), Image.BOX), dtype=np.float32) / 255.0
    view = np.zeros((H, W), bool); x0, y0, x1, y1 = PANELS["view"]; view[y0 + 2:y1 - 1, x0 + 2:x1 - 1] = True
    idx[(ring > 0.35) & view] = P_TICK
    for d, lab in ((0, "0°"), (90, "+90°"), (270, "-90°")):
        x, y = ellipse_pt(d, ARM_RX + 24, ARM_RY + 16)
        put_text(idx, int(x) - 14, int(y) - 8, lab, "bahnschrift.ttf", 13, "dim")
    position_legend(idx)
    # tiles: label + unit (numbers are dynamic)
    for i, (key, lab, unit) in enumerate(TILES):
        tx, ty = tile_xy(i)
        put_text(idx, tx, ty, lab, "msyh.ttc", 13, "dim")
        if unit: put_text(idx, tx + 124, ty + 26, unit, "msyh.ttc", 14, "dim")
    for i in range(6):
        tx, ty = tile_xy(i)
        if i % 2 == 0: idx[ty + 4:ty + 76, tx + TILE_W + 3] = P_GRID
        if i < 4: idx[ty + TILE_H - 2, tx:tx + TILE_W - 6] = P_GRID
    tx, ty = tile_xy(2); put_text(idx, tx + 96, ty, "目标", "msyh.ttc", 13, "dim")
    # trace grid and legend
    x0, y0, x1, y1 = TRACE_BOX
    for gx in range(x0, x1 + 1, 48): idx[y0:y1 + 1, gx] = P_GRID
    for gy in (y0, (y0 + y1) // 2, y1): idx[gy, x0:x1 + 1] = P_GRID
    right = POSITION_X + POSITION_N
    for gx in range(POSITION_X, right + 1, 75):
        idx[y0:y1 + 1, gx] = P_GRID
    for row, label in ((383, "40°"), (413, "0°"), (443, "−40°")):
        idx[row, POSITION_X:right] = P_TICK if row == 413 else P_GRID
        put_text(idx, 219, row - 8, label, "msyh.ttc", 10, "dim")
    # task list
    for i, t in enumerate(["起摆", "自平衡", "抗扰恢复", "定点控制", "轨迹运动"]):
        put_text(idx, 600, 372 + i * 19, t, "msyh.ttc", 13, "main")
    return idx

# ---------------- preview of a full frame (sample state) ----------------
def blend(bgc, fgc, lv):
    return mix(bgc, fgc, lv / 3)

def draw_digits(rgb, x, y, s, font, glyphs, fg, bgc):
    for k, ch in enumerate(s):
        g = glyphs[font["chars"].index(ch)]
        for yy in range(g.shape[0]):
            for xx in range(g.shape[1]):
                if g[yy, xx]: rgb[y + yy, x + k * font["cw"] + xx] = q(blend(bgc, fg, g[yy, xx]))

def seg_aa(rgb, a, b, half, col, cap=False):
    ax, ay = a; bx, by = b; dx, dy = bx - ax, by - ay; L = math.hypot(dx, dy) or 1
    ux, uy = dx / L, dy / L
    xs = range(int(min(ax, bx) - half - 2), int(max(ax, bx) + half + 3))
    ys = range(int(min(ay, by) - half - 2), int(max(ay, by) + half + 3))
    for y in ys:
        for x in xs:
            px, py = x - ax, y - ay
            al = px * ux + py * uy; d = abs(px * uy - py * ux)   # same integer rule in RTL (Q8)
            if cap: d = math.hypot(px, py) if al < 0 else (math.hypot(x - bx, y - by) if al > L else d)
            elif al < 0 or al > L: continue
            cov = min(1.0, max(0.0, half + 0.5 - d))
            if cov > 0:
                lv = int(cov * 3.999); rgb[y, x] = q(blend(tuple(rgb[y, x]), col, lv))

def preview(idx, st, path):
    rgb = np.array([q(PAL[i]) for i in range(16)], np.uint8)[idx]
    g40 = digit_font(F40["chars"], F40["font"], F40["size"], F40["cw"], F40["ch"], F40["yo"])
    g22 = digit_font(F22["chars"], F22["font"], F22["size"], F22["cw"], F22["ch"], F22["yo"])
    # badge + chip
    for (x, y, w, h), spr, col, dot in ((BADGE, sprite(STATES[st["state"]], *BADGE[2:]), STATE_COL[st["state"]], True),
                                         (CHIP, sprite(MODES[st["mode"]], *CHIP[2:], size=15), MODE_COL[st["mode"]], False)):
        bgc = mix(BG, col, 0.16); m = round_rect_mask(x, y, x + w - 1, y + h - 1, 8)
        for yy in range(h):
            for xx in range(w):
                if m[yy, xx] > 0.5:
                    c = bgc if spr[yy, xx] == 0 else blend(bgc, col, spr[yy, xx])
                    rgb[y + yy, x + xx] = q(c)
        if dot:
            for yy in range(-4, 5):
                for xx in range(-4, 5):
                    if xx * xx + yy * yy <= 16: rgb[y + h // 2 + yy, x + 14 + xx] = q(col)
    draw_digits(rgb, 540, 22, st["hold"], F22, g22, TXT, BG)
    draw_digits(rgb, 650, 22, st["swing"], F22, g22, TXT, BG)
    # tiles
    vals = {"psi": (st["psi"], CYAN), "w": (st["w"], TXT), "th": (st["th"], AMBER), "thv": (st["thv"], TXT),
            "E": (st["E"], GREEN), "pwm": (st["pwm"], AMBER)}
    for i, (key, lab, unit) in enumerate(TILES):
        tx, ty = tile_xy(i); s, col = vals[key]
        draw_digits(rgb, tx, ty + 22, s, F40, g40, col, PANEL)
    tx, ty = tile_xy(2); draw_digits(rgb, tx + 126, ty - 2, st["tgt"], F22, g22, VIOLET, PANEL)
    # pwm bar and energy bar
    tx, ty = tile_xy(5); bx0, by = tx, ty + 70
    for x in range(bx0, bx0 + 160): rgb[by:by + 4, x] = q(GRID)
    c = bx0 + 80; n = int(st["pwm_v"] / 100 * 80)
    for x in range(min(c, c + n), max(c, c + n)): rgb[by:by + 4, x] = q(AMBER)
    tx, ty = tile_xy(4); by = ty + 70
    for x in range(tx, tx + 160): rgb[by:by + 4, x] = q(GRID)
    for x in range(tx, tx + int(min(1.5, st["E_v"]) / 1.5 * 160)): rgb[by:by + 4, x] = q(GREEN)
    # 3-D view: arm and rod
    th, psi, tgt = st["th_v"], st["psi_v"], st["tgt_v"]
    tip = ellipse_pt(th); c = VIEW_C
    seg_aa(rgb, c, ellipse_pt(tgt), 1.0, VIOLET)
    tp = ellipse_pt(tgt)
    for yy in range(-6, 7):
        for xx in range(-6, 7):
            if xx * xx + yy * yy <= 30: rgb[int(tp[1]) + yy, int(tp[0]) + xx] = q(VIOLET)
    seg_aa(rgb, c, tip, 3.0, AMBER, cap=True)
    a = math.radians(th); p = math.radians(psi)
    rod_end = (tip[0] - ROD_L * math.sin(p) * math.cos(a), tip[1] - ROD_L * math.cos(p) - ROD_L * math.sin(p) * math.sin(a) * ARM_RY / ARM_RX)
    seg_aa(rgb, tip, rod_end, 2.5, CYAN, cap=True)
    for yy in range(-7, 8):
        for xx in range(-7, 8):
            if xx * xx + yy * yy <= 49: rgb[int(rod_end[1]) + yy, int(rod_end[0]) + xx] = q(CYAN)
    for yy in range(-8, 9):
        for xx in range(-8, 9):
            if xx * xx + yy * yy <= 64: rgb[c[1] + yy, c[0] + xx] = q(mix(PANEL, TXT2, 0.6))
    # traces
    x0, y0, x1, y1 = TRACE_BOX; mid = (y0 + y1) // 2
    rng = np.random.default_rng(3); prev = None
    for k in range(TRACE_N):
        t = k / TRACE_N * 4.16
        ps = 2.5 * math.sin(2 * math.pi * 1.1 * t) + (12 * math.sin((t - 2.6) / 0.35 * math.pi) if 2.6 < t < 2.95 else 0)
        u = -3.2 * ps + rng.normal(0, 2)
        for v, col, sc in ((u, AMBER, 0.33), (ps, CYAN, 2.6)):
            yy = int(np.clip(mid - v * sc, y0 + 1, y1 - 1)); rgb[yy, x0 + k] = q(col)
            if col == CYAN: rgb[min(yy + 1, y1 - 1), x0 + k] = q(col)
    # task values
    vals = [("2.9s", GREEN, True), ("42.7s", GREEN, True), ("x3", GREEN, True), ("031", VIOLET, True), ("", TXT2, False)]
    for i, (s, col, on) in enumerate(vals):
        y = 372 + i * 19
        for yy in range(-4, 5):
            for xx in range(-4, 5):
                if xx * xx + yy * yy <= 16: rgb[y + 9 + yy, 586 + xx] = q(col if on else TICK)
        if s: draw_digits(rgb, 704, y - 2, s.rjust(5), F22, g22, col, PANEL)
    Image.fromarray(rgb).save(path)

# ---------------- hardware assets ----------------
F40_FIELDS = [("psi", 0, 5), ("w", 1, 4), ("th", 2, 5), ("thv", 3, 4), ("E", 4, 4), ("pwm", 5, 4)]
def f40_xy(tile): tx, ty = tile_xy(tile); return tx, ty + 22
F22_FIELDS = [("hold", 540, 22, 7), ("swing", 650, 22, 5), ("tgt", tile_xy(2)[0] + 126, tile_xy(2)[1] - 2, 3)] +              [("task%d" % i, 704, 370 + i * 19, 5) for i in range(5)] + [("tdbg", 136, 312, 22)]
LUT_N = 1024
def emit():
    OUT.mkdir(parents=True, exist_ok=True)
    idx = background()
    # static layer: two pixels per byte, address = (y*800+x)>>1, low nibble = even x
    flat = idx.reshape(-1)
    with open(OUT / "bg.hex", "w") as f:
        for i in range(0, flat.size, 2): f.write("%02x\n" % (flat[i] | (flat[i + 1] << 4)))
    pal = [rgb565(c) for c in PAL]
    g40 = digit_font(F40["chars"], F40["font"], F40["size"], F40["cw"], F40["ch"], F40["yo"])
    g22 = digit_font(F22["chars"], F22["font"], F22["size"], F22["cw"], F22["ch"], F22["yo"])
    def glyph_rom(name, glyphs, cw, ch):        # word = one glyph row, 2 bits per pixel, MSB = left
        with open(OUT / name, "w") as f:
            for g in glyphs:
                for r in range(ch):
                    v = 0
                    for c in range(cw): v = (v << 2) | int(g[r, c])
                    f.write("%0*x\n" % ((cw * 2 + 3) // 4, v))
    glyph_rom("f40.hex", g40, F40["cw"], F40["ch"]); glyph_rom("f22.hex", g22, F22["cw"], F22["ch"])
    # sprites: 5 states (128x30) then 3 modes (70x30, padded to 128): word = row, 2 bit/pixel
    sp = [sprite(s, BADGE[2], BADGE[3]) for s in STATES] + [np.pad(sprite(m, CHIP[2], CHIP[3], size=15), ((0, 0), (0, BADGE[2] - CHIP[2]))) for m in MODES]
    glyph_rom("spr.hex", sp, BADGE[2], BADGE[3])
    # arm LUT over a full turn: tip offset (Q4 pixels, signed 12b each) and unit vector (Q12, signed 14b each)
    with open(OUT / "arm.hex", "w") as f:
        for k in range(LUT_N):
            deg = k * 360 / LUT_N; a = math.radians(deg)
            ex, ey = -ARM_RX * math.sin(a), ARM_RY * math.cos(a); L = math.hypot(ex, ey)   # 0 deg at the front
            ux, uy = ex / L, ey / L
            q12 = lambda v: max(-2047, min(2047, round(v * 16)))     # signed 12-bit Q4: +2048 would wrap to -2048
            vals = [(q12(ex), 12), (q12(ey), 12), (round(ux * 4096), 14), (round(uy * 4096), 14), (round(L), 8)]
            v = 0
            for x, b in vals: v = (v << b) | (x & ((1 << b) - 1))
            f.write("%015x\n" % v)
    # trajectory waveforms, 4 x 256 samples, Q7 signed: sine, sinc pulse, triangle, smooth square (all start at 0)
    def wave(k, ph):
        if k == 0: return math.sin(2 * math.pi * ph)
        if k == 1: x = (ph - 0.5) * 6 * math.pi; return 1.0 if abs(x) < 1e-9 else math.sin(x) / x
        if k == 2: return 4 * ph if ph < 0.25 else 2 - 4 * ph if ph < 0.75 else 4 * ph - 4
        def rc(a): return 0.5 - 0.5 * math.cos(math.pi * min(1, max(0, a)))      # raised-cosine 0 -> 1
        if ph < 0.125: return rc(ph / 0.125)
        if ph < 0.375: return 1.0
        if ph < 0.625: return 1 - 2 * rc((ph - 0.375) / 0.25)
        if ph < 0.875: return -1.0
        return -1 + rc((ph - 0.875) / 0.125)
    with open(OUT / "wave.hex", "w") as f:
        for k in range(4):
            for i in range(256): f.write("%02x\n" % (round(127 * wave(k, i / 256)) & 0xFF))
    with open(OUT / "sin.hex", "w") as f:       # sin over a full turn, Q14 signed 16b
        for k in range(LUT_N): f.write("%04x\n" % (round(16384 * math.sin(2 * math.pi * k / LUT_N)) & 0xFFFF))
    # Verilog include: palette, colours, layout constants
    def c565(c): return "16'h%04X" % rgb565(c)
    L = ["// generated by tools/ui61/ui61_gen.py - do not edit"]
    for i, v in enumerate(pal): L.append("localparam [15:0] PAL%d = 16'h%04X;" % (i, v))
    for n, c in (("C_BG", BG), ("C_PANEL", PANEL), ("C_GRID", GRID), ("C_TXT", TXT), ("C_TXT2", TXT2), ("C_TICK", TICK),
                 ("C_CYAN", CYAN), ("C_AMBER", AMBER), ("C_VIOLET", VIOLET), ("C_GREEN", GREEN), ("C_RED", RED),
                 ("C_HUB", mix(PANEL, TXT2, 0.6))):
        L.append("localparam [15:0] %s = %s;" % (n, c565(c)))
    for i, c in enumerate(STATE_COL): L.append("localparam [15:0] C_ST%d = %s, C_STB%d = %s;" % (i, c565(c), i, c565(mix(BG, c, 0.16))))
    for i, c in enumerate(MODE_COL): L.append("localparam [15:0] C_MD%d = %s, C_MDB%d = %s;" % (i, c565(c), i, c565(mix(BG, c, 0.16))))
    L.append("localparam VIEW_CX = %d, VIEW_CY = %d, ROD_L = %d, ARM_RY = %d, ARM_RX = %d;" % (VIEW_C[0], VIEW_C[1], ROD_L, ARM_RY, ARM_RX))
    vx0, vy0, vx1, vy1 = PANELS["view"]; L.append("localparam VIEW_X0 = %d, VIEW_Y0 = %d, VIEW_X1 = %d, VIEW_Y1 = %d;" % (vx0 + 2, vy0 + 2, vx1 - 2, vy1 - 2))
    L.append("localparam BADGE_X = %d, BADGE_Y = %d, BADGE_W = %d, BADGE_H = %d, CHIP_X = %d, CHIP_Y = %d, CHIP_W = %d, CHIP_H = %d;" % (*BADGE, *CHIP))
    x0, y0, x1, y1 = TRACE_BOX; L.append("localparam TR_X0 = %d, TR_Y0 = %d, TR_X1 = %d, TR_Y1 = %d, TR_N = %d;" % (x0, y0, x1, y1, TRACE_N))
    L.append("localparam POS_X0 = %d, POS_N = %d;" % (POSITION_X, POSITION_N))
    for i, (key, tile, n) in enumerate(F40_FIELDS):
        x, y = f40_xy(tile); L.append("localparam F40_%s_X = %d, F40_%s_Y = %d, F40_%s_N = %d;" % (key, x, key, y, key, n))
    for key, x, y, n in F22_FIELDS: L.append("localparam F22_%s_X = %d, F22_%s_Y = %d, F22_%s_N = %d;" % (key, x, key, y, key, n))
    bx, by = tile_xy(5); ex, ey = tile_xy(4)
    L.append("localparam PWMBAR_X = %d, PWMBAR_Y = %d, EBAR_X = %d, EBAR_Y = %d;" % (bx, by + 70, ex, ey + 70))
    (OUT / "ui61_layout.vh").write_text("\n".join(L) + "\n", encoding="utf-8")
    json.dump(dict(F40=F40["chars"], F22=F22["chars"]), open(OUT / "charsets.json", "w"))
    return idx

if __name__ == "__main__":
    if '--version-only' in sys.argv or '--position-panel' in sys.argv:
        b=np.array([int(line,16) for line in (OUT/'bg.hex').read_text().splitlines()],dtype=np.uint8)
        idx=np.stack([b&15,b>>4],-1).reshape(H,W)
        old=idx.copy()
        if '--position-panel' in sys.argv:
            dial = idx[190:310, 75:345]
            dial[dial == P_LIMIT] = P_PANEL
            idx[296:312, 30:110] = P_PANEL
            idx[313:331, 30:390] = P_PANEL
            position_legend(idx)
        idx[0:52,736:792]=P_BG
        put_text(idx,744,17,FW_VERSION,'bahnschrift.ttf',16,'title')
        packed=idx.reshape(-1,2)
        (OUT/'bg.hex').write_text(''.join('%02x\n'%int(a|(b<<4)) for a,b in packed),encoding='ascii')
        changed=np.argwhere(idx!=old)
        rgb=np.array([q(c) for c in PAL],dtype=np.uint8)[idx]
        Image.fromarray(rgb).save(OUT/'background_version.png')
        print('version updated:',FW_VERSION,'changed pixels:',len(changed))
        sys.exit(0)
    if "--emit" in sys.argv:
        emit(); print("assets written to", OUT); sys.exit(0)
    OUT.mkdir(parents=True, exist_ok=True)
    idx = background()
    st = dict(state=3, mode=1, hold="00:42.7", swing=" 2.9s", psi=" +2.4", w=" -31", th="+24.1", thv=" +12",
              E=" 1.00", pwm="  37", tgt="031", psi_v=6.0, th_v=24.0, tgt_v=31.0, E_v=1.0, pwm_v=37)
    preview(idx, st, OUT / "preview_v61.png")
    print("preview written")
