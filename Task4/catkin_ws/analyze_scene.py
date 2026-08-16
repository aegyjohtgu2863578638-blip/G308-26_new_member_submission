#!/usr/bin/env python3
"""Analyze visible-disc density vs orbit phase for the synthetic scene."""
import math

import numpy as np

FX, FY, CX, CY = 461.6, 460.3, 363.0, 248.1
W, H = 752, 480
R_CIRCLE = 2.5
W0 = 0.5
A1, W1 = 0.25, 0.1
A2, W2 = 0.15, 0.6
Z0, AZ, WZ, PHZ = 1.5, 0.25, 0.4, 0.7
ROLL_A, ROLL_W = 0.10, 0.7
PITCH_A, PITCH_W, PITCH_PH = 0.08, 0.5, 0.3


def theta(t):
    return W0 * t + A1 * math.sin(W1 * t) + A2 * math.sin(W2 * t)


def pose(t):
    th = theta(t)
    p = np.array([R_CIRCLE * math.cos(th), R_CIRCLE * math.sin(th),
                  Z0 + AZ * math.sin(WZ * t + PHZ)])
    x_b = np.array([math.sin(th), -math.cos(th), 0.0])
    y_b = np.array([0.0, 0.0, 1.0])
    z_b = np.array([-math.cos(th), -math.sin(th), 0.0])
    R = np.column_stack([x_b, y_b, z_b])
    Rx = np.array([[1.0, 0.0, 0.0],
                   [0.0, math.cos(ROLL_A * math.sin(ROLL_W * t)), -math.sin(ROLL_A * math.sin(ROLL_W * t))],
                   [0.0, math.sin(ROLL_A * math.sin(ROLL_W * t)), math.cos(ROLL_A * math.sin(ROLL_W * t))]])
    pt = PITCH_A * math.sin(PITCH_W * t + PITCH_PH)
    Ry = np.array([[math.cos(pt), 0.0, math.sin(pt)],
                   [0.0, 1.0, 0.0],
                   [-math.sin(pt), 0.0, math.cos(pt)]])
    return p, R @ Ry @ Rx


def build_scene():
    rng = np.random.default_rng(42)
    pts = []
    for _ in range(350):
        ang = rng.uniform(0.0, 2.0 * math.pi)
        rad = rng.uniform(0.6, 4.0)
        pts.append([rad * math.cos(ang), rad * math.sin(ang), rng.uniform(0.2, 3.0)])
    for _ in range(120):
        ang = rng.uniform(0.0, 2.0 * math.pi)
        rad = rng.uniform(5.5, 6.5)
        pts.append([rad * math.cos(ang), rad * math.sin(ang), rng.uniform(0.1, 4.0)])
    for _ in range(80):
        ang = rng.uniform(0.0, 2.0 * math.pi)
        rad = rng.uniform(0.8, 6.0)
        pts.append([rad * math.cos(ang), rad * math.sin(ang), rng.uniform(0.05, 0.2)])
    return np.array(pts)


def visible_count(scene, t):
    p_w, R = pose(t)
    R_cw = R.T
    pc = (scene - p_w) @ R_cw
    z = pc[:, 2]
    mask = z > 0.4
    xs = FX * pc[mask, 0] / z[mask] + CX
    ys = FY * pc[mask, 1] / z[mask] + CY
    inside = (xs >= 2) & (xs < W - 2) & (ys >= 2) & (ys < H - 2)
    return int(inside.sum())


scene = build_scene()
print("t   theta_deg  visible_discs")
for t in np.arange(0.0, 13.0, 0.25):
    n = visible_count(scene, t)
    print(f"{t:5.2f}  {math.degrees(theta(t)) % 360:7.1f}   {n}")
