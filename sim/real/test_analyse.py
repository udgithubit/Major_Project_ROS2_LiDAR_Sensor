"""Offline test with synthetic data (numpy only): python3 test_analyse.py"""
import numpy as np
from analyse_bag import analyse, summarise

rng = np.random.default_rng(1)

def walls(n):
    pts = []
    for ax, sign in ((0, 1), (0, -1), (1, 1), (1, -1)):
        p = np.column_stack([rng.uniform(-4, 4, n), rng.uniform(-4, 4, n), rng.uniform(-0.8, 2.2, n)])
        p[:, ax] = sign * 4.0
        pts.append(p)
    floor_ceiling = np.column_stack([rng.uniform(-4, 4, n), rng.uniform(-4, 4, n), np.full(n, 2.2)])
    return np.vstack(pts + [floor_ceiling])

def person(cx, cy, n=600, r=0.22, z0=-0.3, z1=0.9):
    a = rng.uniform(0, 2*np.pi, n)
    return np.column_stack([cx + r*np.cos(a), cy + r*np.sin(a), rng.uniform(z0, z1, n)])

def noisy(p):
    return (p + rng.normal(0, 0.02, p.shape)).astype(np.float32)

bg_frames = [noisy(walls(6000)) for _ in range(20)]
frames = [noisy(np.vstack([walls(6000), person(2.0, 0.0)])) for _ in range(10)]
results, n_bg, fg = analyse(bg_frames, frames)
print("background voxels:", n_bg)
summarise(results, expected=2.0)
top = [cl[0] for _, cl in results if cl]
assert len(top) == 10, len(top)
assert all(abs(t['rng'] - 2.0) < 0.3 for t in top), [t['rng'] for t in top]
assert all(t['n'] > 300 for t in top)
assert 1.0 < np.median([t['zhi'] - t['zlo'] for t in top]) < 1.4
from analyse_bag import person_like
assert all(person_like(t) for t in top)
# empty room against itself must give nothing
res2, _, _ = analyse(bg_frames, [noisy(walls(6000)) for _ in range(5)])
assert sum(len(cl) for _, cl in res2) == 0, [len(cl) for _, cl in res2]
print("ok")
