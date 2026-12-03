"""检验动作 v6：噪声底从数据里学。

1  在安静处反复站，记录自身运动估计的波动
2  波动范围就是噪声底（取观测到的最大值）
3  区域里测到的量 > 噪声底，才算"真的动了"
"""
from __future__ import annotations

import math

import numpy as np

from test_actions4 import block_flow, ego, ego_robust, frame_of
from world_v2 import Agent, World2

FPS = 10.0
QUIET = (0.0, -5.0)


def inside(region, p) -> bool:
    x0, x1, z0, z1 = region
    return x0 <= p[0] <= x1 + 1 and z0 <= p[1] <= z1 + 1


def magnitude(e_t: float, e_exp: float) -> float:
    """把平移和膨胀合成一个量。半径按像素算（几何，不是先验）。"""
    return abs(e_t) + abs(e_exp) * 32.0


def sample(w: World2, a: Agent, speed: float, n: int, span: int = 3):
    vals = []
    for _ in range(n):
        f1 = frame_of(w, a)
        for _ in range(span):
            a.step(1.0 / FPS, 0.0, speed, w)
            w.step(1.0 / FPS, a.pos, a.contacts)
        t, e = ego_robust(block_flow(f1, frame_of(w, a)))
        vals.append(magnitude(t, e / span))
    return vals


def learn_floor(w: World2, a: Agent) -> float:
    """在安静处站着，测一批，取观测到的最大值作为噪声底。"""
    a.pos = np.array(QUIET, dtype=float)
    a.speed = 0.0
    vals = sample(w, a, 0.0, 30)
    return max(vals) if vals else 0.0


def goto(w: World2, a: Agent, target, ticks=120):
    for _ in range(ticks):
        a.yaw = math.atan2(target[0] - a.pos[0], target[1] - a.pos[1])
        a.step(1.0 / FPS, 0.0, 1.0, w)
        w.step(1.0 / FPS, a.pos, a.contacts)


def act6(w: World2, a: Agent, prop: str, region, floor: float):
    x0, x1, z0, z1 = region
    center = ((x0 + x1 + 1) / 2.0, (z0 + z1 + 1) / 2.0)
    goto(w, a, center)
    near = math.hypot(a.pos[0] - center[0], a.pos[1] - center[1]) < 2.0
    if not (inside(region, a.pos) or (prop == "blocks" and near)):
        return None, False

    if prop == "blocks":
        vals = sample(w, a, 1.0, 8)
        return max(vals) <= floor, True      # 走不动：不比噪声大

    if prop == "pushes":
        vals = sample(w, a, 0.0, 12)
        return max(vals) > floor, True        # 站着却在动：超过噪声

    if prop == "self_moved":
        vals = sample(w, a, 0.0, 24)
        return max(vals) > floor, True     # 大幅来回：明显超过噪声

    return None, False
