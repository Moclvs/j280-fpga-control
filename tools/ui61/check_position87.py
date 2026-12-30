"""Compare every trajectory plot pixel on the actual RGB565 output."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image
import ui61_gen as G


def check(dump, samples, visible, output):
    words = np.array([int(line, 16) for line in samples.read_text().splitlines()])
    assert words.shape == (300,) and 0 <= visible <= 300
    frame = np.full((480, 800), -1, dtype=np.int32)
    for line in dump.read_text().splitlines():
        y, x, color = line.split()
        frame[int(y), int(x)] = int(color, 16)
    assert np.all(frame >= 0), "Incomplete frame"
    bg = np.array([int(s, 16) for s in (G.OUT/'bg.hex').read_text().splitlines()])
    idx = np.stack([bg & 15, bg >> 4], -1).reshape(480, 800)
    expected = np.array([G.rgb565(c) for c in G.PAL])[idx][368:459, 246:546].copy()
    cyan, amber = G.rgb565(G.CYAN), G.rgb565(G.AMBER)
    for col in range(300-visible, 300):
        prev = col if col == 300-visible else col-1
        for shift, color in [(8, cyan), (0, amber)]:
            if color == amber and (246+col) % 8 >= 4:
                continue
            a, b = sorted([(words[i] >> shift) & 255 for i in (prev, col)])
            expected[a:b+1, col] = color
    actual = frame[368:459, 246:546]
    mismatches = int(np.sum(expected != actual))
    if mismatches:
        y, x = np.argwhere(expected != actual)[0]
        raise ValueError(f'{mismatches} wrong chart pixels, first at {x+246},{y+368}')
    report = dict(visible_columns=visible, pixels=int(actual.size), mismatches=mismatches,
                  actual_color_pixels=int(np.sum(actual == cyan)), requested_color_pixels=int(np.sum(actual == amber)),
                  history_sha256=hashlib.sha256(samples.read_bytes()).hexdigest(),
                  frame_sha256=hashlib.sha256(dump.read_bytes()).hexdigest())
    output.mkdir(parents=True, exist_ok=True)
    (output/f'position_pixels_{visible}.json').write_text(json.dumps(report, indent=2))
    if visible == 300:
        rgb = np.stack([((frame >> 11) & 31) << 3, ((frame >> 5) & 63) << 2, (frame & 31) << 3], -1)
        Image.fromarray(rgb.astype(np.uint8)).save(output/'trajectory_lcd_sim.png')
    print('PASS trajectory pixels', report)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('dump', type=Path)
    parser.add_argument('samples', type=Path)
    parser.add_argument('visible', type=int)
    args = parser.parse_args()
    check(args.dump, args.samples, args.visible, G.ROOT/'docs/reports/v87')
