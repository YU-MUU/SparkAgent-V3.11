"""检验动作 v4：自身运动从画面估计，不读坐标。

光流场的仿射模型：
    u(x,y) = tx + e·(x-cx)
    v(x,y) = ty + e·(y-cy)
tx/ty 是平移，e 是膨胀率（前进时为正）。

判据：
    blocks    命令前进，估出来的自身运动却接近 0
    pushes    命令不动，估出来的自身运动却明显不为 0
    self_moved 站着时 e 的符号来回变
"""
from __future__ import annotations

import math

import numpy as np

from world_v2 import Agent, World2, render

FPS = 10.0
FW, FH = 64, 48
FOV = 0.9
BX, BY = 4, 3


def inside(region, p) -> bool:
    x0, x1, z0, z1 = region
    return x0 <= p[0] <= x1 + 1 and z0 <= p[1] <= z1 + 1


def frame_of(w, a):
    return np.frombuffer(render(w, (float(a.pos[0]), float(a.pos[1])),
                                a.yaw, 0.0, FW, FH, FOV),
                         dtype=np.uint8).reshape(FH, FW).astype(float)


def block_flow(f1, f2, rng=8):
    """每个块的位移，用归一化互相关找。"""
    bw, bh = FW // BX, FH // BY
    pts = []
    for by in range(BY):
        for bx in range(BX):
            x0, y0 = bx * bw, by * bh
            patch = f1[y0:y0 + bh, x0:x0 + bw]
            if patch.std() < 1e-6:
                continue
            best, bd = -1e9, (0, 0)
            for dy in range(-rng, rng + 1):
                for dx in range(-rng, rng + 1):
                    nx, ny = x0 + dx, y0 + dy
                    if nx < 0 or ny < 0 or nx + bw > FW or ny + bh > FH:
                        continue
                    win = f2[ny:ny + bh, nx:nx + bw]
                    if win.std() < 1e-6:
                        continue
                    c = np.corrcoef(patch.ravel(), win.ravel())[0, 1]
                    if c > best:
                        best, bd = c, (dx, dy)
            if best > 0.3:
                pts.append((x0 + bw / 2, y0 + bh / 2, bd[0], bd[1]))
    return pts


def ego(pts):
    """拟合 u = tx + e·(x-cx)，v = ty + e·(y-cy)。返回 (|t|, e)。"""
    if len(pts) < 4:
        return 0.0, 0.0
    cx, cy = FW / 2, FH / 2
    A = np.array([[1.0, x - cx] for x, y, u, v in pts])
    bu = np.array([u for x, y, u, v in pts])
    bv = np.array([v for x, y, u, v in pts])
    try:
        (tx, e1), *_ = np.linalg.lstsq(A, bu, rcond=None)
        (ty, e2), *_ = np.linalg.lstsq(A, bv, rcond=None)
        return float(abs(tx) + abs(ty)), float((e1 + e2) / 2)
    except np.linalg.LinAlgError:
        return 0.0, 0.0


def ego_robust(pts):
    """先拟合，去掉残差大的块，再拟合。移动的树叶会被当离群点丢掉。"""
    if len(pts) < 6:
        return ego(pts)
    cx, cy = FW / 2, FH / 2
    A = np.array([[1.0, x - cx] for x, y, u, v in pts])
    bu = np.array([u for x, y, u, v in pts])
    bv = np.array([v for x, y, u, v in pts])
    try:
        (tx, e1), *_ = np.linalg.lstsq(A, bu, rcond=None)
        (ty, e2), *_ = np.linalg.lstsq(A, bv, rcond=None)
    except np.linalg.LinAlgError:
        return 0.0, 0.0
    pred_u = tx + e1 * (np.array([x for x, y, u, v in pts]) - cx)
    pred_v = ty + e2 * (np.array([y for x, y, u, v in pts]) - cy)
    res = np.abs(bu - pred_u) + np.abs(bv - pred_v)
    keep = res <= max(2.0, float(np.median(res)) * 2)
    if keep.sum() >= 4:
        A2, bu2 = A[keep], bu[keep]
        bv2 = bv[keep]
        try:
            (tx, e1), *_ = np.linalg.lstsq(A2, bu2, rcond=None)
            (ty, e2), *_ = np.linalg.lstsq(A2, bv2, rcond=None)
        except np.linalg.LinAlgError:
            pass
    return float(abs(tx) + abs(ty)), float((e1 + e2) / 2)


def step_ego(w, a, speed, span=3):
    """比较相隔 span 个 tick 的两帧，放大可观测的流动。"""
    f1 = frame_of(w, a)
    for _ in range(span):
        a.step(1.0 / FPS, 0.0, speed, w)
        w.step(1.0 / FPS, a.pos, a.contacts)
    t, e = ego(block_flow(f1, frame_of(w, a)))
    return t, e / span


def goto(w, a, target, ticks=120):
    for _ in range(ticks):
        a.yaw = math.atan2(target[0] - a.pos[0], target[1] - a.pos[1])
        a.step(1.0 / FPS, 0.0, 1.0, w)
        w.step(1.0 / FPS, a.pos, a.contacts)


def act5(w, a, prop, region, reference=(0.0, -5.0)):
    x0, x1, z0, z1 = region
    center = ((x0 + x1 + 1) / 2.0, (z0 + z1 + 1) / 2.0)
    goto(w, a, center)
    near = math.hypot(a.pos[0] - center[0], a.pos[1] - center[1]) < 2.0
    if not (inside(region, a.pos) or (prop == "blocks" and near)):
        return None, False

    def measure(speed, n):
        trans = 0.0
        signs = set()
        for _ in range(n):
            t, e = step_ego(w, a, speed)
            trans += t
            if abs(e) > 1e-4:
                signs.add(int(np.sign(e)))
        return trans, signs

    if prop == "blocks":
        here, _ = measure(1.0, 12)
        a.pos = np.array(reference, dtype=float)
        there, _ = measure(1.0, 12)
        return here < there * 0.5, True

    if prop == "pushes":
        here, _ = measure(0.0, 40)
        a.pos = np.array(reference, dtype=float)
        there, _ = measure(0.0, 40)
        return here > there * 2, True

    if prop == "self_moved":
        _, signs = measure(0.0, 120)
        return len(signs) > 1, True

    return None, False
