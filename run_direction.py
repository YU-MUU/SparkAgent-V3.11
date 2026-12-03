"""命令和位移都要分方向。

向前走、左边被推：
    前向位移有 → 不是前面挡路
    横向位移有、横向命令为零 → 侧向被推
"""
from __future__ import annotations

import math

import numpy as np

from test_actions4 import block_flow, ego_robust, frame_of
from test_actions5 import magnitude
from world_v2 import Agent, Mover, World2

FPS = 10.0
SPAN = 3


def sample(w: World2, a: Agent, speed: float, n: int):
    """返回 (前向运动, 横向运动) 的最大值。"""
    fwd, lat = [], []
    for _ in range(n):
        f1 = frame_of(w, a)
        for _ in range(SPAN):
            a.step(1.0 / FPS, 0.0, speed, w)
            w.step(1.0 / FPS, a.pos, a.contacts)
        f2 = frame_of(w, a)
        pts = block_flow(f1, f2)
        t, e = ego_robust(pts)
        fwd.append(abs(e / SPAN) * 32.0)
        lat.append(abs(t) / SPAN)
    return (max(fwd) if fwd else 0.0), (max(lat) if lat else 0.0)


def learn_floor(w: World2, a: Agent):
    a.pos = np.array([0.0, -5.0])
    a.speed = 0.0
    f, l = sample(w, a, 0.0, 12)
    return f, l


def main() -> None:
    # 场景一：向前走，侧面有一块挡板
    w = World2()
    w.movers.append(Mover([1.6, 0.8, -2.0]))
    a = Agent((1.0, -5.0))
    f_floor, l_floor = learn_floor(w, a)
    print(f"噪声底：前向 {f_floor:.3f}  横向 {l_floor:.3f}")

    # 走进挡板旁边
    for _ in range(80):
        a.yaw = math.atan2(0.0, 1.0)
        a.step(1.0 / FPS, 0.0, 1.0, w)
        w.step(1.0 / FPS, a.pos, a.contacts)
    fwd, lat = sample(w, a, 1.0, 10)
    print(f"\n向前走（旁边有挡板）：前向 {fwd:.3f}  横向 {lat:.3f}")
    print(f"  前向命令 1.0，前向位移 {'有' if fwd > f_floor else '无'} "
          f"→ 前面{'挡路' if fwd <= f_floor else '不挡路'}")
    print(f"  横向命令 0.0，横向位移 {'有' if lat > l_floor else '无'} "
          f"→ 侧面{'被推' if lat > l_floor else '没有东西'}")

    # 场景二：正对实体走
    w2 = World2()
    a2 = Agent((0.0, -5.0))
    a2.yaw = math.atan2(2.4 - a2.pos[0], 2.1 - a2.pos[1])
    for _ in range(120):
        a2.step(1.0 / FPS, 0.0, 1.0, w2)
        w2.step(1.0 / FPS, a2.pos, a2.contacts)
    fwd2, lat2 = sample(w2, a2, 1.0, 10)
    print(f"\n正对实体走：前向 {fwd2:.3f}  横向 {lat2:.3f}")
    print(f"  前向命令 1.0，前向位移 {'有' if fwd2 > f_floor else '无'} "
          f"→ 前面{'挡路' if fwd2 <= f_floor else '不挡路'}")


if __name__ == "__main__":
    main()
