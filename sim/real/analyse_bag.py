#!/usr/bin/env python3
"""Find a person in recorded RS-Bpearl point clouds by subtracting an empty-room recording.

Usage (on the computer with ROS 2, after:  source /opt/ros/jazzy/setup.bash):
    python3 analyse_bag.py --bag ~/bpearl_data/bpearl_person_2m --background ~/bpearl_data/bpearl_empty --expected 2.0

Steps: (1) build a background model from the empty-room bag (voxels that are occupied in most frames),
(2) remove those voxels from every frame of the person bag, (3) group the remaining points into objects
in the horizontal plane, (4) report the largest object per frame: distance, bearing, height range, size.
Sensor frame: z along the dome axis. With the dome pointing up, x-y is the horizontal plane.
The core functions use numpy only; ROS is imported only when reading a bag.
"""
import argparse
import math
import numpy as np

K, M = 1024, 2048     # key packing for voxel indices (supports about +-150 m at 0.15 m voxels)
_DTYPES = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}


def cloud_to_xyz(msg):
    """PointCloud2 -> (N, 3) float32 array of finite points."""
    dtype = np.dtype({'names': [f.name for f in msg.fields], 'formats': [_DTYPES[f.datatype] for f in msg.fields],
                      'offsets': [f.offset for f in msg.fields], 'itemsize': msg.point_step})
    arr = np.frombuffer(bytes(msg.data), dtype=dtype)
    xyz = np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float32)
    return xyz[np.isfinite(xyz).all(axis=1)]


def read_bag(path, topic, step, max_frames):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    except Exception:
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    frames, i = [], 0
    while reader.has_next():
        name, data, _ = reader.read_next()
        if name != topic:
            continue
        if i % step == 0:
            frames.append(cloud_to_xyz(deserialize_message(data, PointCloud2)))
            if len(frames) >= max_frames:
                break
        i += 1
    return frames


def in_range(xyz, rmin, rmax):
    r = np.linalg.norm(xyz, axis=1)
    return xyz[(r >= rmin) & (r <= rmax)]


def voxel_keys(xyz, v):
    ijk = np.floor(xyz / v).astype(np.int64) + K
    return (ijk[:, 0] * M + ijk[:, 1]) * M + ijk[:, 2]


def build_background(frames, v, min_frac, rmin, rmax):
    """Voxels occupied in at least min_frac of the frames, plus their 26 neighbours (tolerates range noise)."""
    allk = np.concatenate([np.unique(voxel_keys(in_range(f, rmin, rmax), v)) for f in frames])
    u, c = np.unique(allk, return_counts=True)
    bg = u[c >= min_frac * len(frames)]
    offs = [dx * M * M + dy * M + dz for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)]
    return np.unique(np.concatenate([bg + o for o in offs])), len(bg)


def foreground(xyz, bg, v, rmin, rmax):
    xyz = in_range(xyz, rmin, rmax)
    return xyz[~np.isin(voxel_keys(xyz, v), bg)]


def cluster_xy(xyz, cell, min_points):
    """Connected components of occupied x-y grid cells (8-neighbourhood); heights are ignored."""
    if len(xyz) == 0:
        return []
    ij = np.floor(xyz[:, :2] / cell).astype(np.int64)
    cells = {}
    for k, key in enumerate(map(tuple, ij)):
        cells.setdefault(key, []).append(k)
    seen, out = set(), []
    nb = [(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1) if (a, b) != (0, 0)]
    for s in cells:
        if s in seen:
            continue
        seen.add(s)
        stack, members = [s], []
        while stack:
            c = stack.pop()
            members.extend(cells[c])
            for a, b in nb:
                n2 = (c[0] + a, c[1] + b)
                if n2 in cells and n2 not in seen:
                    seen.add(n2)
                    stack.append(n2)
        if len(members) >= min_points:
            out.append(np.array(members))
    return out


def describe(xyz, idx):
    p = xyz[idx]
    lo, hi, c = p.min(axis=0), p.max(axis=0), p.mean(axis=0)
    return dict(n=len(idx), rng=float(math.hypot(c[0], c[1])), bearing=float(math.degrees(math.atan2(c[1], c[0]))),
                zlo=float(lo[2]), zhi=float(hi[2]), width=float(max(hi[0] - lo[0], hi[1] - lo[1])), centroid=c)


def analyse(bg_frames, frames, voxel=0.15, min_frac=0.3, rmin=0.5, rmax=12.0, cell=0.15, min_points=30):
    bg, n_bg = build_background(bg_frames, voxel, min_frac, rmin, rmax)
    results, fg_last = [], None
    for f in frames:
        fg = foreground(f, bg, voxel, rmin, rmax)
        fg_last = fg
        cl = [describe(fg, idx) for idx in cluster_xy(fg, cell, min_points)]
        cl.sort(key=lambda d: -d['n'])
        results.append((len(fg), cl))
    return results, n_bg, fg_last


def person_like(d):
    """Rough person shape in the sensor frame (height extent, width); temperature is not available for the LiDAR alone."""
    return d['n'] >= 100 and 0.2 <= d['width'] <= 1.0 and 0.4 <= (d['zhi'] - d['zlo']) <= 2.2


def table(cl, k=8):
    print("   #  points  range(m) bearing(deg)  z low..high (m)  width(m)  person-like")
    for i, d in enumerate(cl[:k]):
        print(f"  {i+1:2d}  {d['n']:6d}  {d['rng']:7.2f}  {d['bearing']:10.1f}   {d['zlo']:5.2f}..{d['zhi']:5.2f}    {d['width']:6.2f}    {'yes' if person_like(d) else ''}")


def summarise(results, expected=None, tol=0.5):
    tops = [cl[0] for _, cl in results if cl]
    print(f"frames analysed: {len(results)}; frames with at least one object: {len(tops)}")
    if not tops:
        print("No object found. Check that the person stood in front of the sensor and the empty recording is correct.")
        return
    print(f"foreground points per frame (median): {int(np.median([n for n, _ in results]))}")
    print(f"objects per frame (median): {int(np.median([len(cl) for _, cl in results]))}")
    mid = results[len(results) // 2][1]
    print("objects in the middle frame, largest first:")
    table(mid)
    if expected is not None:
        near = [[d for d in cl if abs(d['rng'] - expected) <= tol] for _, cl in results]
        has = sum(1 for n in near if n)
        has_p = sum(1 for n in near if any(person_like(d) for d in n))
        print(f"frames with any object within {tol} m of the expected {expected} m: {has} of {len(results)}; "
              f"with a person-like one: {has_p}")
        best = [max(n, key=lambda d: d['n']) for n in near if n]
        if best:
            q = lambda key: np.array([t[key] for t in best])
            print(f"the object nearest the expected distance: range {np.median(q('rng')):.2f} m, bearing {np.median(q('bearing')):.1f} deg, "
                  f"points {int(np.median(q('n')))}, z {np.median(q('zlo')):.2f}..{np.median(q('zhi')):.2f} m, width {np.median(q('width')):.2f} m")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True, help='bag folder with the person')
    ap.add_argument('--background', required=True, help='bag folder of the empty room')
    ap.add_argument('--topic', default='/rslidar_points')
    ap.add_argument('--step', type=int, default=3, help='use every n-th message')
    ap.add_argument('--max-frames', type=int, default=60)
    ap.add_argument('--expected', type=float, default=None, help='distance of the person in metres')
    ap.add_argument('--png', default=None, help='save a top-down picture of the foreground points of the last frame')
    ap.add_argument('--min-range', type=float, default=0.5, help='ignore everything closer than this (m), e.g. 1.2 to skip a laptop next to the sensor')
    ap.add_argument('--max-range', type=float, default=12.0)
    ap.add_argument('--frames', action='store_true', help='also list the biggest objects of every frame')
    a = ap.parse_args()
    print("reading the empty room ...")
    bg_frames = read_bag(a.background, a.topic, a.step, a.max_frames)
    print("reading the person recording ...")
    frames = read_bag(a.bag, a.topic, a.step, a.max_frames)
    if not bg_frames or not frames:
        raise SystemExit("no point clouds read; check the bag folders and the topic name")
    results, n_bg, fg_last = analyse(bg_frames, frames, rmin=a.min_range, rmax=a.max_range)
    print(f"background voxels: {n_bg}")
    summarise(results, a.expected)
    if a.frames:
        print("per frame: (range m, bearing deg, points) of objects with at least 40 points, largest 3")
        for i, (_, cl) in enumerate(results):
            objs = [f"({d['rng']:.1f} m, {d['bearing']:.0f} deg, {d['n']})" for d in cl if d['n'] >= 40][:3]
            print(f"  frame {i:2d}: " + (", ".join(objs) if objs else "-"))
    if a.png:
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            plt.figure(figsize=(6, 6))
            plt.scatter(fg_last[:, 0], fg_last[:, 1], s=2)
            plt.plot(0, 0, 'r^')
            plt.axis('equal'); plt.grid(True); plt.xlabel('x (m)'); plt.ylabel('y (m)')
            plt.title('foreground points, last frame (red triangle = sensor)')
            plt.savefig(a.png, dpi=100)
            print("picture saved to", a.png)
        except Exception as e:
            print("could not make the picture:", e)


if __name__ == '__main__':
    main()
