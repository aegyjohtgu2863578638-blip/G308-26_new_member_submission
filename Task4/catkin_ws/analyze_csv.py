#!/usr/bin/env python3
"""Analyze vins_result CSV: radius, speed, heading rate, z stability.

Handles both formats: no-loop (11 cols: t,x,y,z,qw,qx,qy,qz,vx,vy,vz)
and loop (8 cols: t,x,y,z,qw,qx,qy,qz).
"""
import math
import sys

import numpy as np

path = sys.argv[1] if len(sys.argv) > 1 else "/home/zzl/catkin_ws/output/vins_result_no_loop.csv"
rows = []
with open(path) as f:
    for line in f:
        parts = [s for s in line.strip().split(",") if s]
        if len(parts) < 8:
            continue
        try:
            rows.append([float(x) for x in parts[:11]])
        except ValueError:
            continue
d = np.array(rows)
t = (d[:, 0] - d[0, 0]) / 1e9
p = d[:, 1:4]
has_v = d.shape[1] >= 11
v = d[:, 8:11] if has_v else None

n = len(d)
print(f"file: {path}")
print(f"rows: {n}, duration: {t[-1]:.1f} s")
print(f"|P| start: {np.linalg.norm(p[0]):.2f} m   final: {np.linalg.norm(p[-1]):.2f} m")
# full-run circle fit: centroid of 7 laps == circle center (arc-centroid bias
# disappears when all angles are covered)
centroid = p.mean(axis=0)
radius = np.linalg.norm(p - centroid, axis=1).mean()
print(f"circle center: ({centroid[0]:.2f}, {centroid[1]:.2f}, {centroid[2]:.2f})   (truth ~(-2.5, 0, 0) local)")
print(f"circle radius (full run): {radius:.2f} m   (truth 2.5)")
if has_v:
    print(f"|V| max: {np.linalg.norm(v, axis=1).max():.2f} m/s   (truth max ~2.04)")
    print(f"|V| mean last 5s: {np.linalg.norm(v[t > t[-1] - 5], axis=1).mean():.2f} m/s   (truth varies 0.47~2.04)")
z_tail = p[t > t[-1] - 5, 2]
print(f"z last 5s: {z_tail.mean():.2f} +/- {z_tail.std():.2f} m   (truth bobbing +/-0.5, local start=0)")

# heading rate: from velocity direction when available, else position deltas
if has_v:
    hdg = np.arctan2(v[:, 1], v[:, 0])
    m = np.linalg.norm(v, axis=1) > 0.3
    tt = t
else:
    dp = np.diff(p, axis=0)
    hdg = np.unwrap(np.arctan2(dp[:, 1], dp[:, 0]))
    m = np.linalg.norm(dp, axis=1) > 1e-3
    tt = t[1:]
dh = np.diff(np.unwrap(hdg[m])) / np.diff(tt[m])
dh = dh[np.isfinite(dh) & (np.abs(dh) < 2.0)]
print(f"heading rate: {np.median(np.abs(dh)):.3f} rad/s   (truth ~0.4-0.6)")
