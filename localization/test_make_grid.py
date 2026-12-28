"""Build a small TLMAP01 file and check the grid made from it."""

import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image

VOXEL = 0.25


def write_tlmap(path, points):
    keys, voxel = np.unique(np.floor(points / VOXEL).astype(np.int32), axis=0, return_inverse=True)
    voxel = voxel.ravel()
    with open(path, "wb") as f:
        f.write(b"TLMAP01\0" + struct.pack("<IdQ", 1, VOXEL, len(keys)))
        for i, key in enumerate(keys):
            p = points[voxel == i]
            cov = np.cov(p.T, bias=True) if len(p) > 1 else np.zeros((3, 3))
            f.write(struct.pack("<3iI3d6d", *key, len(p), *p.mean(axis=0), *cov[np.triu_indices(3)]))
        f.write(b"{}" + struct.pack("<Q", 2))


def surface(x, y, z):
    """Points every 5 cm over a box given as three (low, high) ranges. Equal ends make it flat."""
    axes = [np.arange(a, b, 0.05) + 0.025 if b > a else [a] for a, b in (x, y, z)]
    return np.stack(np.meshgrid(*axes), axis=-1).reshape(-1, 3)


def make_grid(tmp_path, points, *args):
    write_tlmap(tmp_path / "in.tlmap", points)
    script = Path(__file__).with_name("make_grid.py")
    subprocess.run([sys.executable, script, tmp_path / "in.tlmap", tmp_path / "out", *args], check=True)
    grid = np.asarray(Image.open(tmp_path / "out.pgm"))[::-1]
    line = next(s for s in (tmp_path / "out.yaml").read_text().splitlines() if s.startswith("origin"))
    ox, oy = (float(v) for v in line.split("[")[1].split(",")[:2])
    return lambda x, y: grid[int((y - oy) / 0.05), int((x - ox) / 0.05)]


def arena(ground=lambda x, y: 0 * x - 0.5):
    """10 x 6 m floor, a wall at x = 5, a 0.1 m curb, a ceiling and one stray point. Heights are
    above the floor, which is 0.5 m below the IMU."""
    points = np.concatenate([
        surface((-5, 5), (-3, 3), (0, 0)),
        surface((5, 5), (-3, 3), (0, 2)),
        surface((-1, 0), (1, 2), (0.1, 0.1)),
        surface((-5, 5), (-3, 3), (2.5, 2.5)),
        [[2.0, -1.0, 0.5]],
    ])
    points[:, 2] += ground(points[:, 0], points[:, 1])
    return points


def check_arena(at):
    assert at(5.02, 1.0) == 0  # wall
    assert at(-3.0, 0.0) == 254 and at(4.0, 2.0) == 254  # floor at both ends
    assert at(-0.5, 1.5) == 254  # curb below --min-height
    assert at(2.0, -1.0) == 254  # stray point


def test_level_floor(tmp_path):
    check_arena(make_grid(tmp_path, arena()))


def test_tilted_floor(tmp_path):
    # 1.7 degrees: 0.30 m of rise end to end, twice --min-height.
    check_arena(make_grid(tmp_path, arena(lambda x, y: 0.03 * x - 0.5)))


def test_ground_override(tmp_path):
    # A ground 0.2 m too low turns the whole floor into an obstacle.
    assert make_grid(tmp_path, arena(), "--ground-z", "-0.7")(-3.0, 0.0) == 0
