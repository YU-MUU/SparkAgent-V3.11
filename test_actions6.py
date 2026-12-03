"""检验动作 v7：该用哪个传感器，就用哪个。

规矩：有感受器的，必须用感受器。
    推力         压力感受器（P 区）直接给      → 不用视觉去猜
    走不走得动   没有"位移传感器"              → 只能从画面推

所以：
    blocks    视觉：命令前进，画面却没怎么动
    pushes    触觉：站着时有没有压力
    self_moved 触觉：压力方向有没有来回变
"""
from __future__ import annotations

import math

import numpy as np

from test_actions5 import learn_floor, magnitude
from test_actions4 import block_flow, ego_robust, frame_of
from world_v2 import Agent, Sensors, World2

FPS = 10.0


def inside(region, p) -> bool:
    x0, x1, z0, z1 = region
    return x0 <= p[0] <= x1 + 1 and z0 <= p[1] <= z1 + 1


def goto(w, a, target, ticks=120):
    for _ in range(ticks):
        a.yaw = math.atan2(target[0] - a.pos[0], target[1] - a.pos[1])
        a.step(1.0 / FPS, 0.0, 1.0, w)
        w.step(1.0 / FPS, a.pos, a.contacts)


def vision_motion(w, a, speed, n, span=3):
    vals = []
    for _ in range(n):
        f1 = frame_of(w, a)
        for _ in range(span):
            a.step(1.0 / FPS, 0.0, speed, w)
            w.step(1.0 / FPS, a.pos, a.contacts)
        t, e = ego_robust(block_flow(f1, frame_of(w, a)))
        vals.append(magnitude(t, e / span))
    return max(vals) if vals else 0.0


def act7(w, a, prop, region, floor):
    x0, x1, z0, z1 = region
    center = ((x0 + x1 + 1) / 2.0, (z0 + z1 + 1) / 2.0)
    goto(w, a, center)
    near = math.hypot(a.pos[0] - center[0], a.pos[1] - center[1]) < 2.0
    if not (inside(region, a.pos) or (prop in ("blocks", "pushes") and near)):
        return None, False

    if prop == "blocks":
        return vision_motion(w, a, 1.0, 8) <= floor, True

    if prop == "pushes":
        # 压力 + 位移：站着有压力、而且真的被挪动了，才叫"被推"
        pressed = 0
        for _ in range(150):
            a.step(1.0 / FPS, 0.0, 0.0, w)
            w.step(1.0 / FPS, a.pos, a.contacts)
            pressed += sum(Sensors.touch(a, w).values())
            if pressed > 0 and _ > 20:
                break
        if pressed == 0:
            return False, True
        moved = vision_motion(w, a, 0.0, 6) > floor
        return bool(moved), True

    if prop == "self_moved":
        dirs = set()
        for _ in range(240):
            a.step(1.0 / FPS, 0.0, 0.0, w)
            w.step(1.0 / FPS, a.pos, a.contacts)
            t = Sensors.touch(a, w)
            for k, v in t.items():
                if v > 0:
                    dirs.add(k)
            if len(dirs) > 1:
                break
        return len(dirs) > 1, True

    return None, False
