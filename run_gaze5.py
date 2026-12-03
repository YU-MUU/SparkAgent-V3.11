"""主动注视 v5：按左右顺序配对。

顺序在小的平移下不变（只要两个目标不交换前后）。
所以不去找"最近的"，而是把左右眼各自的块按横坐标排序，逐个对上。
"""
from __future__ import annotations

import numpy as np

from Body.v3b import Ard, Judgment
from world_v2 import World2, render

W, H = 128, 96
CAM_Z = -5.0
FOV = 0.9
BASE = 0.30
SPHERES = [(0.0, -1.0, 0.45), (-2.6, 3.0, 0.7), (4.0, 6.0, 0.9)]
DISTS = [8.0, 4.0, 11.0]          # 按左到右：8 / 4 / 11 米


def world() -> World2:
    w = World2()
    w.plain = True
    w.solids = [(np.array([x, 0.9, z]), r) for x, z, r in SPHERES]
    return w


def blobs(frame: bytes, w: int, h: int, thr: int = 110) -> list[float]:
    img = np.frombuffer(frame, dtype=np.uint8).reshape(h, w)
    col = (img > thr).sum(axis=0)
    need = max(4, h // 16)
    out, run = [], []
    for x, v in enumerate(col):
        if v >= need:
            run.append(x)
        elif run:
            if len(run) >= 4:
                out.append(sum(run) / len(run))
            run = []
    if len(run) >= 4:
        out.append(sum(run) / len(run))
    return out


def stereo(w, center, fov, fw=W, fh=H):
    """左右眼各检测，按横坐标顺序配对。"""
    left = sorted(blobs(render(w, (-BASE / 2, CAM_Z), center, 0.0,
                              fw, fh, fov), fw, fh))
    right = sorted(blobs(render(w, (+BASE / 2, CAM_Z), center, 0.0,
                               fw, fh, fov), fw, fh))
    if len(left) != len(right) or not left:
        return None
    q = 2 * fov * (fw / fh) / fw
    return [(l - r, l, r) for l, r in zip(left, right)], q


def main() -> None:
    w = world()
    j = Judgment(Ard())
    res = stereo(w, 0.0, FOV)
    if res is None:
        print("左右眼块数不一致")
        return
    pairs, q = res
    print(f"全局视野：{len(pairs)} 块，每像素 {q*1000:.2f} 毫弧度")
    print(f"{'目标':<5}{'距离':<6}{'视差(px)':<10}{'角视差':<10}{'理论':<8}{'相对误差'}")
    for i, (d, l, r) in enumerate(pairs):
        ang = abs(d) * q * 1000
        print(f"{i:<5}{DISTS[i]:<6.0f}{d:<10.1f}{ang:<10.1f}"
              f"{BASE/DISTS[i]*1000:<8.1f}{100/max(abs(d),1e-9):.0f}%")
        j.estimate_depth(f"obj{i}", 1 / DISTS[i], 1 / max(abs(d), 1), "stereo", 0)

    # 选误差最大的，收窄后重测
    i = min(range(len(pairs)), key=lambda k: abs(pairs[k][0]))
    center = (pairs[i][1] / W * 2 - 1) * FOV * (W / H)
    print(f"\n选误差最大的目标 {i}（视差 {pairs[i][0]:.1f}），收窄视野：")
    fov = FOV
    prev = None
    for step in range(1, 5):
        fov /= 2
        r = stereo(w, center, fov)
        if r is None:
            print(f"  第 {step} 步：块数不一致，停")
            break
        ps, q2 = r
        k = min(range(len(ps)), key=lambda x: abs(ps[x][1] - W / 2))
        d = ps[k][0]
        ang = abs(d) * q2
        print(f"  第 {step} 步：视野 {fov:.3f}  视差 {d:+.1f} px  "
              f"角视差 {ang*1000:6.1f} mrad  误差棒 {q2*1000:.2f}  "
              f"相对误差 {100/max(abs(d),1e-9):.0f}%")
        if prev is not None and abs(ang - prev) <= q2:
            print("  收敛")
            break
        prev = ang


if __name__ == "__main__":
    main()
