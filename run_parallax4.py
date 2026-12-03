"""主动视觉：测不准的地方，看细一点。

视差的误差来自像素量化：
    位移 1 像素时的相对误差 = 1 像素 / 位移

策略：
    选位移最小的那一块（相对误差最大）
    把视野收窄到它身上，同样像素数 → 角度分辨率提高
    重测，看误差有没有下降
"""
from __future__ import annotations

import numpy as np

from world_v2 import World2, render

W, H = 128, 96
CAM_Z = -5.0
FOV = 0.9
NEAR = (0.0, -1.0, 0.5)
FAR = (-2.4, 3.0, 1.0)


def world() -> World2:
    w = World2()
    w.plain = True
    w.solids = [(np.array([NEAR[0], 0.9, NEAR[1]]), NEAR[2]),
                (np.array([FAR[0], 0.9, FAR[1]]), FAR[2])]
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


def shot(w, dx, fov=FOV, center=0.0):
    frame = render(w, (dx, CAM_Z), center, 0.0, W, H, fov=fov)
    return blobs(frame)


def main() -> None:
    w = world()
    step = 0.3
    a = shot(w, 0.0)
    b = shot(w, step)
    d = [x - y for x, y in zip(a, b)]
    quantum = 2 * FOV * (W / H) / W          # 每像素对应的角度
    print(f"全局视野：两块位移 {d[0]:.1f} / {d[1]:.1f} 像素")
    print(f"每像素对应 {quantum*1000:.1f} 毫弧度 → 位移 1 像素时误差 100%")

    # 选位移最小的块
    i = 0 if d[0] < d[1] else 1
    center = (a[i] / W * 2 - 1) * FOV * (W / H)
    print(f"选块 {i}（位移 {d[i]:.1f} 像素），把视野收到它身上")

    zoom = 4
    fov2 = FOV / zoom
    a2 = shot(w, 0.0, fov=fov2, center=center)
    b2 = shot(w, step, fov=fov2, center=center)
    if a2 and b2:
        a_pick = min(a2, key=lambda x: abs(x - W / 2))
        b_pick = min(b2, key=lambda x: abs(x - a_pick))
        d2 = a_pick - b_pick
        q2 = 2 * fov2 * (W / H) / W
        print(f"收窄后：位移 {d2:.1f} 像素")
        print(f"每像素对应 {q2*1000:.2f} 毫弧度")
        print(f"角度分辨率提高 {quantum/q2:.1f} 倍")
        e1 = (1.0 / d[i] * 100) if d[i] else 100.0
        e2 = (1.0 / abs(d2) * 100) if d2 else 100.0
        print(f"相对误差（1 像素 / 位移）：{e1:.0f}% → {e2:.0f}%")
    else:
        print("收窄后看不到目标")


if __name__ == "__main__":
    main()
