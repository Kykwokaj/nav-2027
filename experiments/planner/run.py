"""Run arms over scenes and print one line per arm, plant and group of scenes. See README.md."""
import argparse, itertools, json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
here = Path(__file__).resolve().parent
GROUPS = {'tours': ['test', 'innowing'], 'tight': ['gap80', 'gap90', 'slalom'], 'popup': ['popup'], 'crossing': ['cross0', 'cross1', 'cross2'], 'recorded': ['recorded']}
p = argparse.ArgumentParser()
p.add_argument('arms', nargs='+', help='an arm, with options: "tuned kp=0.2"')
p.add_argument('--groups', nargs='+', default=list(GROUPS)); p.add_argument('--plants', nargs='+', default=['sim', 'fitted'])
p.add_argument('--speeds', nargs='+', default=['1.5']); p.add_argument('--seeds', type=int, default=3); p.add_argument('--jobs', type=int, default=5)
p.add_argument('--save'); p.add_argument('--by-scene', action='store_true')
a = p.parse_args()

def run(job):
    arm, plant, speed, scene, seed = job
    name, *options = arm.split()
    r = subprocess.run([here / 'sim', here / f'scenes/{scene}.txt', f'arm={name}', f'plant={plant}', f'speed={speed}', f'seed={seed}', *options], capture_output=True, text=True)
    if r.returncode: print(f'CRASH {job}: code {r.returncode} {r.stderr[-200:]}', file=sys.stderr); return []
    return [dict(json.loads(l), scene=scene, seed=seed, plant=plant, speed=speed, config=arm) for l in r.stdout.splitlines()]

scenes = [(g, s) for g in a.groups for s in GROUPS[g]]
jobs = [(arm, pl, sp, s, k) for arm in a.arms for pl in a.plants for sp in a.speeds for _, s in scenes for k in range(a.seeds)]
with ThreadPoolExecutor(a.jobs) as ex: rows = [r for q in ex.map(run, jobs) for r in q]
if a.save: Path(a.save).parent.mkdir(exist_ok=True, parents=True); Path(a.save).write_text('\n'.join(map(json.dumps, rows)))
w = max(map(len, a.arms))
print(f'{"arm":<{w}} plant  speed scenes     reached  time/goal  least clear  drove into  stops  dcmd p50/p95 mm/s  jerk  solve p50/p99/max ms  fallbacks')
for sp, g, pl, arm in itertools.product(a.speeds, [s for _, s in scenes] if a.by_scene else a.groups, a.plants, a.arms):
    q = [r for r in rows if r['config'] == arm and r['plant'] == pl and r['speed'] == sp and (r['scene'] == g if a.by_scene else r['scene'] in GROUPS[g])]
    m = lambda k, f=np.mean: f([r[k] for r in q])
    print(f'{arm:<{w}} {pl:<6} {sp:>5} {g:<9} {sum(r["ok"] for r in q):>4}/{len(q):<4} {m("time"):>8.2f} {m("clear", np.min):>10.3f} {m("hits", np.sum):>10} {m("stops", np.sum):>8} {m("du50"):>9.0f}/{m("du95"):<5.0f} {m("jerk"):>9.1f} {m("solve50"):>9.2f}/{m("solve99", np.max):.2f}/{m("solvemax", np.max):.2f} {m("fallbacks", np.sum):>9}')
