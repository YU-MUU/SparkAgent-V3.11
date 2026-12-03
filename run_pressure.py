"""把受力写进 P 区，判据从记录上读。

P 区只存"哪里、有没有力"，不存"这是什么力"。
推力/挡路是 P + 位移 + 命令 的组合，属于派生。
"""
from __future__ import annotations

import math

import numpy as np

from Body.v3b import Ard, Judgment
from test_actions4 import block_flow, ego_robust, frame_of
from test_actions5 import magnitude
from world_v2 import Agent, Mover, Sensors, World2

FPS = 10.0
DIRS = ("front", "back", "left", "right")


def record_pressure(j: Judgment, t: int, w: World2, a: Agent) -> None:
    touch = Sensors.touch(a, w)
    payload = bytes(1 if touch[d] > 0 else 0 for d in DIRS)
    j.ard.add("P", t, payload, name=f"P_{t}")


def pressure_of(j: Judgment, t: int) -> dict:
    rid = j.ard.by_name.get(f"P_{t}")
    if rid is None:
        return {d: 0 for d in DIRS}
    b = j.ard.raw(rid).payload
    return {d: b[i] for i, d in enumerate(DIRS)}


def main() -> None:
    w = World2()
    w.movers.append(Mover([1.0, 0.8, -2.0]))
    a = Agent((0.0, -5.0))
    j = Judgment(Ard())
    dt = 1.0 / FPS

    # 安静处：学位移噪声底
    vals = []
    for t in range(30):
        f1 = frame_of(w, a)
        for _ in range(3):
            a.step(dt, 0.0, 0.0, w)
            w.step(dt, a.pos, a.contacts)
        mt, e = ego_robust(block_flow(f1, frame_of(w, a)))
        vals.append(magnitude(mt, e / 3))
        record_pressure(j, t, w, a)
    floor = max(vals) if vals else 0.0
    print(f"噪声底 {floor:.3f}")

    # 走到挡板的路径上站着
    for _ in range(120):
        a.yaw = math.atan2(1.0 - a.pos[0], -2.0 - a.pos[1])
        a.step(dt, 0.0, 1.0, w)
        w.step(dt, a.pos, a.contacts)
    t0 = 30
    for k in range(150):
        f1 = frame_of(w, a)
        for _ in range(3):
            a.step(dt, 0.0, 0.0, w)
            w.step(dt, a.pos, a.contacts)
            record_pressure(j, t0 + k, w, a)
        mt, e = ego_robust(block_flow(f1, frame_of(w, a)))
        j.record.add("motion", f"M{t0 + k}", t0 + k,
                     value=round(magnitude(mt, e / 3), 3))

    # 判据：全部从记录上读
    pressed = [t for t in range(t0, t0 + 150)
               if any(pressure_of(j, t).values())]
    moving = [e.value for e in j.record.of("motion")]
    print(f"有压力的 tick {len(pressed)} 个")
    print(f"位移中位 {np.median(moving):.3f}  最大 {max(moving):.3f}")
    pushed = any(v > floor for v in moving) and bool(pressed)
    print(f"\n判读：")
    print(f"  P 区有受力     {bool(pressed)}")
    print(f"  位移超过噪声底 {any(v > floor for v in moving)}")
    print(f"  → 外力推着走   {pushed}")

    print(f"\nP 区记录 {len(j.ard.by_zone['P'])} 条，"
          f"其中前 {len(DIRS)} 字节表示 {DIRS}")


if __name__ == "__main__":
    main()
