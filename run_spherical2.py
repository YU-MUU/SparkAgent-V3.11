"""方向域：受力和命令都用方位角表示，判据是角度关系。"""
from __future__ import annotations

import math

import numpy as np

from run_spherical import force_body
from world_v2 import Agent, Mover, World2

FPS = 10.0


def run_case(name, make_world, make_agent, ticks, speed, dt=1.0 / FPS):
    w = make_world()
    a = make_agent()
    for _ in range(ticks):
        a.step(dt, 0.0, speed, w)
        w.step(dt, a.pos, a.contacts)
    az, el, mag, n = force_body(w, a)
    cmd = 0.0 if speed > 0.05 else None
    print(f"{name}: 接触 {n}  力方位 {az:+7.1f}°  大小 {mag:.2f}  "
          f"命令 {'前进' if cmd is not None else '无'}", end="")
    if cmd is not None and n:
        d = abs(((az - cmd + 180) % 360) - 180)
        print(f"  夹角 {d:.0f}°")
    else:
        print()


def main() -> None:
    # 正对实体
    def w1():
        w = World2()
        w.solids = [(np.array([0.0, 0.9, 2.0]), 0.6)]
        return w

    def a1():
        a = Agent((0.0, 0.0))
        a.yaw = 0.0
        return a

    run_case("正对实体", w1, a1, 60, 1.0)

    # 正左方一个球，走过去碰
    def w2():
        w = World2()
        w.solids = [(np.array([-0.9, 0.9, 0.6]), 0.4)]
        return w

    def a2():
        a = Agent((0.0, 0.0))
        a.yaw = math.atan2(-0.9 - 0.0, 0.6 - 0.0)
        return a

    run_case("朝左前方的球走", w2, a2, 60, 1.0)

    # 侧面被挡板刷到
    def w3():
        w = World2()
        w.movers = [Mover([0.75, 0.8, 0.0])]
        return w

    def a3():
        a = Agent((0.0, 0.0))
        a.yaw = 0.0
        return a

    run_case("侧面被挡板刷", w3, a3, 60, 0.0)


if __name__ == "__main__":
    main()
