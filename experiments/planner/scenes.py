"""Write the scenes. usage: python scenes.py OUT_DIR [EXTRACT_DIR with drive.npz]"""
import sys
from pathlib import Path
import numpy as np
import yaml
root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / 'src/nav_bringup'))
from nav_bringup.world import load_map
out = Path(sys.argv[1]).resolve(); out.mkdir(parents=True, exist_ok=True)

def scene(name, occ, res, origin, *lines):
    (out / f'{name}.bin').write_bytes((occ.astype(np.int8) * 100).tobytes())
    h, w = occ.shape
    (out / f'{name}.txt').write_text('\n'.join([f'map {w} {h} {res} {origin[0]} {origin[1]} {out / name}.bin', *lines]) + '\n')

for name, start in (('test', '1.5 1.5'), ('innowing', '-1.1 0.2')):
    occ, res, origin = load_map(root / f'src/nav_bringup/maps/{name}.yaml')
    goals = yaml.safe_load((root / f'src/nav_bringup/tours/{name}.yaml').read_text())['goals']
    scene(name, occ, res, origin, f'start {start}', *(f'goal {x} {y}' for x, y in goals))

def room(w=14, h=6):
    a = np.zeros((round(h / .05), round(w / .05)), bool); a[:2] = a[-2:] = True; a[:, :2] = a[:, -2:] = True
    return a
def box(a, x0, x1, y0, y1): a[round(y0 / .05):round(y1 / .05), round(x0 / .05):round(x1 / .05)] = True
for gap in (0.80, 0.90):                    # the robot is 0.70 m wide
    a = room(); box(a, 6.5, 7.0, 0, 3 - gap / 2); box(a, 6.5, 7.0, 3 + gap / 2, 6)
    scene(f'gap{round(gap * 100)}', a, .05, (0, 0), 'start 1.5 1.5', 'goal 12.5 4.5', 'goal 1.5 4.5')
a = room(16)                                # walls to swerve round
for i, x in enumerate((4, 6.5, 9, 11.5)): box(a, x, x + .2, *((0, 3.6) if i % 2 else (2.4, 6)))
scene('slalom', a, .05, (0, 0), 'start 1.5 3', 'goal 14.5 3', 'goal 1.5 3')
a = room(20)
scene('popup', a, .05, (0, 0), 'start 1.5 3', *(f'goal {x} {y}' for x, y in ((18.5, 3), (1.5, 2))),
      'disc 6 3.1 0.2 0 0 1.5', 'disc 11 2.8 0.2 0 0 1.2', 'disc 15.5 3 0.2 0 0 1.0')
for i, v in enumerate((0.6, 1.0, 1.4)):     # people who cross the way and do not give way
    lines = [f'disc {x} {3 + s * 2.2} 0.25 0 {-s * v} {d}' for x, s, d in ((5, 1, 3.2), (9, -1, 3.4), (13, 1, 2.8), (17, -1, 3.0))]
    scene(f'cross{i}', a, .05, (0, 0), 'start 1.5 3', 'goal 18.7 3', *lines)

if len(sys.argv) > 2:                       # the costmaps the robot had on its first drive, 2 per second
    d = np.load(Path(sys.argv[2]) / 'drive.npz'); ci = d['costi']; w, h = int(ci[0, 1]), int(ci[0, 2])
    bad = np.unpackbits(d['cost'], axis=1)[:, :w * h]
    m, o = d['m2o'][np.searchsorted(d['m2o'][:, 0], d['goal'][:, 0])], d['odom']
    frames = np.flatnonzero(bad.any(1)); lines = [f'frames {len(frames)} {out}/recorded.frames']
    for g, (t, tx, ty, _, a) in zip(d['goal'], m):
        k = np.searchsorted(o[:, 8], g[0]); x, y = o[k, 1:3]
        lines.append(f'goal {g[1]} {g[2]} {tx + np.cos(a) * x - np.sin(a) * y} {ty + np.sin(a) * x + np.cos(a) * y} {g[0]}')
    (out / 'recorded.frames').write_bytes(ci[frames, 0].tobytes() + (bad[frames] * 100).astype(np.int8).tobytes())
    scene('recorded', np.zeros((h, w), bool), ci[0, 3], ci[0, 4:6], 'start 0 0', *lines)
