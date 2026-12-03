"""把受力和命令都放进方向域（方位角 + 仰角），不按四向切。

力的方向：各接触点的向量和，转换到身体坐标系
命令方向：身体坐标系里的前进方向

于是判据变成角度关系：
    力与命令反向、沿命令无位移   → 挡路
    命令为零、却有位移与力       → 被推
    力与命令同向、沿命令有位移   → 被推着走
"""
from __future__ import annotations

import math

import numpy as np

from world_v2 import Agent, Mover, World2

FPS = 10.0


def force_body(w: World2, a: Agent) -> tuple:
    """返回 (方位角°, 仰角°, 大小, 接触数)。仰角以身体中心 1.0 米为基准。"""
    vx = vz = vy = 0.0
    n = 0
    for kind, i in a.contacts:
        if kind == "mover":
            p = w.movers[i].pos
        elif kind == "leaf":
            p = w.leaves[i].pos
        else:
            p = w.solids[i][0]
        dx = float(p[0]) - float(a.pos[0])
        dz = float(p[2]) - float(a.pos[1])
        dy = float(p[1]) - 1.0    # 身体中心
        d = math.sqrt(dx * dx + dz * dz + dy * dy)
        if d < 1e-6:
            continue
        dx, dy, dz = dx / d, dy / d, dz / d
        fx = math.sin(a.yaw)
        fz = math.cos(a.yaw)
        rx = math.cos(a.yaw)
        rz = -math.sin(a.yaw)
        vx += dx * fx + dz * fz          # 前向分量
        vz += dx * rx + dz * rz          # 右向分量
        vy += dy
        n += 1
    if n == 0:
        return 0.0, 0.0, 0.0, 0
    az = math.degrees(math.atan2(vz, vx))
    el = math.degrees(math.atan2(vy, math.hypot(vx, vz)))
    return az, el, math.hypot(vx, vz), n


def command_dir(speed: float) -> float:
    """命令方向：身体坐标系里，前进就是 0°。"""
    return 0.0 if speed > 0.05 else float("nan")


def report(name: str, w: World2, a: Agent, speed: float, ahead: float) -> None:
    az, el, mag, n = force_body(w, a)
    cmd = command_dir(speed)
    if n == 0:
        print(f"{name}: 无接触")
        return
    ang = "" if math.isnan(cmd) else f"{abs(((az - cmd + 180) % 360) - 180):.0f}°"
    print(f"{name}: 力方位 {az:+7.1f}°  仰角 {el:+5.1f}°  大小 {mag:.2f} "
          f"接触 {n}  命令 {'无' if math.isnan(cmd) else '前进'}  "
          f"夹角 {ang}  沿命令位移 {ahead:+.2f}")


def main() -> None:
    dt = 1.0 / FPS

    # 一 正对实体走：力在前方，命令在前方，沿命令几乎没位移
    w = World2()
    a = Agent((0.0, -3.0))
    a.yaw = math.atan2(2.4 - a.pos[0], 2.1 - a.pos[1])
    for _ in range(120):
        a.step(dt, 0.0, 1.0, w)
        w.step(dt, a.pos, a.contacts)
    report("正对实体", w, a, 1.0, ahead=0.0)

    # 二 侧面被挡板推：力在侧面，命令为零
    w = World2()
    w.movers.append(Mover([1.0, 0.8, -2.0]))
    a = Agent((1.0, -2.0))
    a.yaw = 0.0
    for _ in range(60):
        a.step(dt, 0.0, 0.0, w)
        w.step(dt, a.pos, a.contacts)
        if a.contacts:
            break
    report("侧面被推", w, a, 0.0, ahead=0.0)

    # 三 背后被推着走
    w = World2()
    w.movers.append(Mover([0.0, 0.8, -6.0], amp=0.0, period=6.0))
    a = Agent((0.0, -6.0))
    a.yaw = 0.0
    for _ in range(30):
        a.step(dt, 0.0, 0.0, w)
        w.step(dt, a.pos, a.contacts)
    report("背后被推", w, a, 0.0, ahead=0.0)


if __name__ == "__main__":
    main()
