"""Clouds of the drive for the bench. usage: python export.py EXTRACT_DIR OUT.bin"""
import sys, numpy as np
d = dict(np.load(sys.argv[1] + '/drive.npz')); o = d['odom']; end = np.cumsum(d['pci'][:, 1]).astype(int)
with open(sys.argv[2], 'wb') as f:
    for (t, n), b in zip(d['pci'], end):
        k = min(np.searchsorted(o[:, 0], t), len(o) - 1)
        f.write(np.array([t, *o[k, 1:4], n]).tobytes()); f.write(d['pc'][b - int(n):b].astype('<f4').tobytes())
print(len(end), 'clouds, median', np.median(d['pci'][:, 1]), 'points')
