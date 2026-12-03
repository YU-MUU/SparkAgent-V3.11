"""手臂和腿：跳过障碍、抬手够到高处。

跳：竖直速度 + 重力；高过障碍时不再被挡。
手：抬起到某个角度，末端位置由角度算出。
"""
from __future__ import annotations

import math

import numpy as np

from Body.v3b import Ard, Judgment
from run_spherical import force_body
from world_v2 import Agent, Sensors, World2, arm_tip, jump, reach

FPS = 10.0
DT = 1.0 / FPS


def walk(w, a, ticks, speed=1.0):
    for _ in range(ticks):
        a.step(DT, 0.0, speed, w)
        w.step(DT, a.pos, a.contacts)


def main() -> None:
    j = Judgment(Ard())
    # 一 低障碍：走过去被挡，跳过去不被挡
    w = World2()
    w.solids = [(np.array([0.0, 0.3, 1.2]), 0.35)]
    a = Agent((0.0, -1.0))
    a.yaw = 0.0
    walk(w, a, 40)
    print(f"走过去：位置 z {a.pos[1]:.2f}  被挡过 {a.blocked} 次")

    w2 = World2()
    w2.solids = [(np.array([0.0, 0.3, 1.2]), 0.35)]
    b = Agent((0.0, -1.0))
    b.yaw = 0.0
    for _ in range(12):
        b.step(DT, 0.0, 1.0, w2)
        w2.step(DT, b.pos, b.contacts)
    walk(w2, b, 20)
    started = jump(b)
    above = 0
    for _ in range(30):
        b.step(DT, 0.0, 1.2, w2)
        w2.step(DT, b.pos, b.contacts)
        d = math.hypot(b.pos[0] - 0.0, b.pos[1] - 1.2)
        if d < 0.7 and b.y > 0.65:
            above += 1
    print(f"跳起：跳成功 {started}  最高到过 {b.y + 0.0:.2f}  "
          f"越顶的 tick 数 {above}")
    walk(w2, b, 20)
    print(f"跳过去：位置 z {b.pos[1]:.2f}  被挡过 {b.blocked} 次")

    # 二 抬手够高处
    w3 = World2()
    w3.solids = [(np.array([0.0, 1.85, 0.4]), 0.15)]
    c = Agent((0.0, 0.0))
    c.yaw = 0.0
    for angle in (0, 30, 60, 90):
        c.arm_angle = angle
        tip = arm_tip(c)
        hit = reach(c, w3)
        print(f"抬手 {angle:>2}°  末端 y {tip[1]:.2f} z {tip[2]:.2f}  "
              f"碰到 {hit}")
        if hit:
            # 记录受力方向：从末端指向物体
            dx = float(w3.solids[0][0][0]) - float(c.pos[0])
            dz = float(w3.solids[0][0][2]) - float(c.pos[1])
            dy = float(w3.solids[0][0][1]) - (1.2 + c.y)
            d = math.sqrt(dx * dx + dy * dy + dz * dz)
            az = 0.0
            el = math.degrees(math.asin(dy / d))
            j.note_direction(0, az, el, 1.0, "force")
            print(f"  受力方向：方位 {az:+.0f}°  仰角 {el:+.0f}°")
            break


if __name__ == "__main__":
    main()
