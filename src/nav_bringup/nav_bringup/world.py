"""An occupancy map with extra round obstacles: ray casting and clearance."""
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

RAYS = 300          # directions per scan
ELEVATIONS = 12     # points per direction
PHASES = 8          # scans before the directions repeat
FAR = 3.0           # clearance beyond this is reported as this


def load_map(path):
    """Return occupied cells (row 0 at the lowest y), resolution and the (x, y) origin."""
    path = Path(path)
    info = yaml.safe_load(path.read_text())
    if info['origin'][2]:
        raise ValueError(f'{path}: a rotated map origin is not supported')
    pixels = np.asarray(Image.open(path.parent / info['image']).convert('L'), float)
    occupancy = pixels / 255 if info['negate'] else 1 - pixels / 255
    return occupancy[::-1] > info['occupied_thresh'], info['resolution'], info['origin'][:2]


class World:
    def __init__(self, occupied, resolution, origin, max_range=12.0, wall_height=1.0):
        self.occupied, self.resolution = occupied, resolution
        self.origin = np.asarray(origin, float)
        self.max_range, self.wall_height = max_range, wall_height
        self.obstacles = np.empty((0, 3))       # x, y, radius
        # A free border, so that indices clipped to the edge never hit.
        self.padded = np.pad(occupied, 1)
        self.steps = np.arange(1, int(2 * max_range / resolution) + 1, dtype=np.float32) / 2   # cells
        turn = 2 * np.pi / RAYS
        self.angles = turn * (np.arange(RAYS) + np.arange(PHASES)[:, None] / PHASES)

    def ranges(self, x, y, phase=0):
        """Distance to the first surface in each direction, inf when nothing is in range."""
        dirs = np.stack([np.cos(self.angles[phase]), np.sin(self.angles[phase])])
        rows, cols = self.padded.shape
        start = (np.array([x, y]) - self.origin) / self.resolution + 1
        travel = dirs.astype(np.float32)[:, :, None] * self.steps
        col = np.clip(travel[0] + np.float32(start[0]), 0, cols - 1).astype(np.int32)
        row = np.clip(travel[1] + np.float32(start[1]), 0, rows - 1).astype(np.int32)
        hit = self.padded.ravel()[row * cols + col]
        first = hit.argmax(1)
        found = hit[np.arange(RAYS), first]
        result = np.where(found, self.steps[first] * self.resolution, np.inf)
        for ox, oy, radius in self.obstacles:
            along = dirs[0] * (ox - x) + dirs[1] * (oy - y)
            half = radius ** 2 - ((ox - x) ** 2 + (oy - y) ** 2 - along ** 2)
            near = along - np.sqrt(np.maximum(half, 0))
            result = np.where((half > 0) & (near > 0), np.minimum(result, near), result)
        return result

    def scan(self, x, y, height, phase=0):
        """Points (map axes, relative to a LiDAR `height` above the floor) on surfaces and floor."""
        ranges = self.ranges(x, y, phase)
        # The MID360 sees 52 degrees below the horizon and 7 above when mounted upside down.
        spread = (np.arange(ELEVATIONS) + phase / PHASES) / ELEVATIONS
        slope = np.tan(np.radians(-52 + 59 * spread))
        floor = np.where(slope < 0, -height / np.minimum(slope, -1e-6), np.inf)
        distance = np.minimum(ranges[:, None], floor)
        z = np.where(np.isfinite(distance), distance, 0) * slope
        keep = (distance < self.max_range) & (z + height <= self.wall_height)
        ray, _ = np.nonzero(keep)
        distance, angle = distance[keep], self.angles[phase][ray]
        return np.column_stack([distance * np.cos(angle), distance * np.sin(angle), z[keep]])

    def clearance(self, x, y):
        """Distance from a point to the nearest occupied cell or obstacle, at most FAR."""
        reach = int(FAR / self.resolution) + 1
        cx, cy = (np.array([x, y]) - self.origin) / self.resolution
        r0, c0 = max(int(cy) - reach, 0), max(int(cx) - reach, 0)
        rows, cols = np.nonzero(self.occupied[r0:max(int(cy) + reach, 0), c0:max(int(cx) + reach, 0)])
        nearest = FAR
        if len(rows):
            # To the cells' edges, not their centres.
            dx = np.maximum(np.abs(cols + c0 + 0.5 - cx) - 0.5, 0)
            dy = np.maximum(np.abs(rows + r0 + 0.5 - cy) - 0.5, 0)
            nearest = min(nearest, np.sqrt((dx * dx + dy * dy).min()) * self.resolution)
        for ox, oy, radius in self.obstacles:
            nearest = min(nearest, max(np.hypot(ox - x, oy - y) - radius, 0))
        return float(nearest)
