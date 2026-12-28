#!/usr/bin/env python3
"""Turn a TriLIO map (.tlmap) into a PGM and YAML for nav2_map_server.

TriLIO stores the mean and covariance of the points in each 0.25 m voxel. Most voxels hold one flat
patch of a surface, so this fills each patch with sample points and rasterizes those.
"""

import argparse
import struct
from pathlib import Path

import numpy as np
from PIL import Image

OCCUPIED, FREE, UNKNOWN = 0, 254, 205  # nav2's trinary PGM values


def read_tlmap(path):
    """Return point count, mean and covariance per voxel. Format: trilio-core/src/prior.rs."""
    data = Path(path).read_bytes()
    if data[:8] != b"TLMAP01\0" or struct.unpack_from("<I", data, 8)[0] != 1:
        raise SystemExit(f"{path} is not a TLMAP01 version 1 map")
    (n,) = struct.unpack_from("<Q", data, 20)
    record = np.dtype([("key", "<i4", 3), ("count", "<u4"), ("mean", "<f8", 3), ("cov", "<f8", 6)])
    voxels = np.frombuffer(data, record, n, offset=28)
    if n == 0:
        raise SystemExit(f"{path} has no voxels")
    cov = voxels["cov"][:, [0, 1, 2, 1, 3, 4, 2, 4, 5]].reshape(-1, 3, 3)
    return voxels["count"], voxels["mean"], cov


def fit_ground(count, mean, cov):
    """Fit z = a x + b y + c to the largest level surface below the IMU's start. Return (a, b, c).

    The gravity estimate can be off by half a degree, which is 9 cm over 10 m, so the floor needs
    a slope as well as a height.
    """
    normal = np.linalg.eigh(cov)[1][:, :, 0]
    floor = (count >= 6) & (np.abs(normal[:, 2]) > 0.95) & (mean[:, 2] < 0)
    if floor.sum() < 20:
        raise SystemExit("too little floor in the map to find the ground: pass --ground-z")
    p = mean[floor]
    # Start from the 10 cm height band that holds the most voxels.
    z = np.sort(p[:, 2])
    in_band = np.searchsorted(z, z + 0.1, side="right") - np.arange(len(z))
    plane = np.array([0.0, 0.0, z[np.argmax(in_band)] + 0.05])
    a = np.column_stack([p[:, :2], np.ones(len(p))])
    for tolerance in (0.2, 0.1, 0.05, 0.05):
        near = np.abs(p[:, 2] - a @ plane) < tolerance
        plane = np.linalg.lstsq(a[near], p[near, 2], rcond=None)[0]
    return plane


def sample_patches(mean, cov, spacing):
    """Fill each voxel's patch with points. A uniform patch of width w has variance w²/12."""
    variance, axes = np.linalg.eigh(cov)
    half = np.sqrt(3 * np.maximum(variance, 0))
    # 0.25 m voxels are at most 0.43 m corner to corner.
    steps = np.linspace(-1, 1, int(np.ceil(0.44 / spacing)) + 1)
    u, v = (g.ravel() for g in np.meshgrid(steps, steps))
    # The two long axes only: the third is the surface's thickness.
    offsets = np.stack([np.zeros_like(u), u, v], axis=1)
    return mean[:, None] + np.einsum("nij,nj,sj->nsi", axes, half, offsets)


def drop_speckle(mask, min_cells):
    """Clear 8-connected groups with fewer than min_cells cells."""
    todo = {tuple(c) for c in np.argwhere(mask)}
    while todo:
        group = [todo.pop()]
        for r, c in group:
            for cell in ((r + i, c + j) for i in (-1, 0, 1) for j in (-1, 0, 1)):
                if cell in todo:
                    todo.remove(cell)
                    group.append(cell)
        if len(group) < min_cells:
            mask[tuple(np.transpose(group))] = False


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("map", type=Path, help="TriLIO .tlmap")
    parser.add_argument("output", type=Path, help="output path without extension")
    parser.add_argument("--resolution", type=float, default=0.05, help="cell size, m (%(default)s)")
    parser.add_argument("--ground-z", type=float, help="level ground height in the map frame, m (default: fitted)")
    parser.add_argument("--min-height", type=float, default=0.15, help="lowest obstacle above ground, m (%(default)s)")
    parser.add_argument("--max-height", type=float, default=0.80, help="highest obstacle above ground, m (%(default)s)")
    parser.add_argument("--min-area", type=float, default=0.02, help="drop smaller obstacles and gaps in the floor, m² (%(default)s)")
    args = parser.parse_args()
    if args.resolution <= 0 or args.min_height >= args.max_height:
        parser.error("need --resolution > 0 and --min-height < --max-height")

    count, mean, cov = read_tlmap(args.map)
    if args.ground_z is None:
        plane = fit_ground(count, mean, cov)
    else:
        plane = np.array([0.0, 0.0, args.ground_z])
    slope = np.degrees(np.arctan(np.hypot(*plane[:2])))
    print(f"ground: z = {plane[2]:.3f} {plane[0]:+.4f} x {plane[1]:+.4f} y ({slope:.2f} deg)")

    points = sample_patches(mean, cov, args.resolution / 2).reshape(-1, 3)
    height = points[:, 2] - points[:, :2] @ plane[:2] - plane[2]
    ground = np.abs(height) < args.min_height
    obstacle = (height >= args.min_height) & (height <= args.max_height)
    used = ground | obstacle
    if not used.any():
        raise SystemExit("nothing between the ground and --max-height: check --ground-z")
    origin = np.floor(points[used, :2].min(axis=0) / args.resolution) * args.resolution
    cell = np.floor((points[:, :2] - origin) / args.resolution).astype(int)
    width, rows = cell[used].max(axis=0) + 1

    occupied = np.zeros((rows, width), bool)
    occupied[cell[obstacle, 1], cell[obstacle, 0]] = True
    unknown = np.ones((rows, width), bool)
    unknown[cell[used, 1], cell[used, 0]] = False
    for mask in (occupied, unknown):
        drop_speckle(mask, args.min_area / args.resolution**2)
    grid = np.full((rows, width), FREE, np.uint8)
    grid[unknown] = UNKNOWN
    grid[occupied] = OCCUPIED

    args.output.parent.mkdir(parents=True, exist_ok=True)
    pgm = args.output.with_name(args.output.name + ".pgm")
    Image.fromarray(grid[::-1]).save(pgm)  # the first image row is the map's largest y
    args.output.with_name(args.output.name + ".yaml").write_text(
        f"image: {pgm.name}\n"
        f"resolution: {args.resolution}\n"
        f"origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\n"
        # 0.196 keeps UNKNOWN unknown: (255 - 205) / 255 is 0.1961, and map_server frees lower values.
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n"
    )
    print(f"{pgm}: {width} x {rows} cells, {occupied.sum()} occupied, {(grid == FREE).sum()} free")


if __name__ == "__main__":
    main()
