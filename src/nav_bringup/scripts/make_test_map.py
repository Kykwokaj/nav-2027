#!/usr/bin/env python3
"""Draw maps/test.pgm: 12 x 8 m, a dividing wall with a 1.0 m gap, a stub wall and a pillar."""
from pathlib import Path

import numpy as np
from PIL import Image

RESOLUTION = 0.05
WIDTH, HEIGHT = 12.0, 8.0

x, y = np.meshgrid((np.arange(WIDTH / RESOLUTION) + 0.5) * RESOLUTION,
                   (np.arange(HEIGHT / RESOLUTION) + 0.5) * RESOLUTION)
border = (x < 0.1) | (x > WIDTH - 0.1) | (y < 0.1) | (y > HEIGHT - 0.1)
divider = (abs(x - 6.0) < 0.1) & ((y < 3.5) | (y > 4.5))
stub = (abs(x - 3.5) < 0.1) & (y < 4.0)
pillar = np.hypot(x - 8.5, y - 4.0) < 0.3
occupied = border | divider | stub | pillar

maps = Path(__file__).resolve().parent.parent / 'maps'
Image.fromarray(np.where(occupied, 0, 254).astype(np.uint8)[::-1]).save(maps / 'test.pgm')
(maps / 'test.yaml').write_text(f"""image: test.pgm
mode: trinary
resolution: {RESOLUTION}
origin: [0.0, 0.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
""")
