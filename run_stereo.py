"""双眼视差：静止不动也能测深度。

双眼基线 b，各自渲染一张图。
同一物体在两张图里的横向差 = 视差 → 深度 = f·b / 视差。

对照：
    单眼   必须动（运动视差）
    双眼   不动就能测
"""
from __future__ import annotations

import numpy as np

from world_v2 import World2, render

W, H = 128, 96
CAM_Z = -5.0
BASELINE = 0.30
FOV = 0.9
SPHERES = [(0.0, -1.0, 0.45), (-2.6, 3.0, 0.7), (4.0, 6.0, 0.9)]
DISTS = [4.0, 8.0, 11.0]


def world() -> World2:
    w = World2()
    w.plain = True
    w.solids = [(np.array([x, 0.9, z]), r) for x, z, r in SPHERES]
    return w


def blobs(frame: bytes) -> list[float]:
    img = np.frombuffer(frame, dtype=np.uint8).reshape(H, W)
    col = (img > 110).sum(axis=0)
    need = max(6, H // 16)
    out, run = [], []
    for x, v in enumerate(col):
        if v >= need:
            run.append(x)
        elif run:
            if len(run) >= 6:
                out.append(sum(run) / len(run))
            run = []
    if len(run) >= 6:
        out.append(sum(run) / len(run))
    return out


def eye(w: World2, sign: float) -> list[float]:
    dx = sign * BASELINE / 2
    return blobs(render(w, (dx, CAM_Z), 0.0, 0.0, W, H))


def main() -> None:
    w = world()
    left = eye(w, -1.0)
    right = eye(w, +1.0)
    print(f"左眼 {len(left)} 块  {[round(x,1) for x in left]}")
    print(f"右眼 {len(right)} 块  {[round(x,1) for x in right]}")
    if not (len(left) == len(right) == 3):
        print("亮块数量不对")
        return

    # 逐个配对：每个左眼块找最近的右眼块
    pairs = []
    for l in left:
        r = min(right, key=lambda x: abs(x - l))
        pairs.append((l, r, abs(l - r)))
    pairs.sort(key=lambda t: -t[2])          # 视差大的在前
    print("\n按视差从大到小：")
    print("  左眼   右眼   视差(像素)")
    for l, r, d in pairs:
        print(f"  {l:>5.1f}  {r:>5.1f}  {d:>6.1f}")
    print("\n视差最大的是最近的；三个球真实距离 4 / 8 / 11 米")
    print(f"单眼需要移动，双眼不需要：这一步相机没有动")

    # 视差 = 0 的情况（无穷远）
    print(f"\n单眼需要移动，双眼不需要：这一步相机没有动")


if __name__ == "__main__":
    main()
