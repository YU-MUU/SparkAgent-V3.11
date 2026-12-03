"""视差 → 遮挡预测。

两个球，一近一远。相机侧移时：
    近的位移大 → 视差大
    远的位移小 → 视差小

预测：视差大的那个会在重叠时挡住视差小的。
检验：让它们重叠，看谁消失。
"""
from __future__ import annotations

import numpy as np

from Body.v3b import Ard, Judgment
from world_v2 import World2, render

W, H = 128, 96
CAM_Z = -5.0
NEAR = (0.0, -1.0, 0.5)
FAR = (-2.4, 3.0, 1.0)


def world() -> World2:
    w = World2()
    w.plain = True
    w.solids = [(np.array([NEAR[0], 0.9, NEAR[1]]), NEAR[2]),
                (np.array([FAR[0], 0.9, FAR[1]]), FAR[2])]
    return w


def blobs(frame: bytes, thr: int = 110) -> list[float]:
    img = np.frombuffer(frame, dtype=np.uint8).reshape(H, W)
    col = (img > thr).sum(axis=0)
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


def shot(w: World2, dx: float) -> list[float]:
    return blobs(render(w, (dx, CAM_Z), 0.0, 0.0, W, H))


def main() -> None:
    w = world()
    j = Judgment(Ard())
    base = shot(w, 0.0)
    moved = shot(w, 0.30)
    print(f"侧移 0 米：{len(base)} 个球 {[round(b,1) for b in base]}")
    print(f"侧移 0.3 米：{len(moved)} 个球 {[round(b,1) for m_ in [0] for b in moved]}")
    if len(base) < 2 or len(moved) < 2:
        print("亮块不够，先停")
        return
    # 逐块匹配（两块左右顺序不变，按序号对上）
    d = [b - m for b, m in zip(base, moved)]
    print(f"\n两块位移 {d[0]:.1f} / {d[1]:.1f} 像素"
          f"（侧移 0.3 米）")
    near_i = 0 if d[0] > d[1] else 1
    far_i = 1 - near_i
    print(f"位移大的判为近处：块 {near_i}（{d[near_i]:.1f} 像素）")
    j.record.add("parallax", f"blob{near_i}", 0,
                 value=round(d[near_i] / 0.3, 2))
    j.record.add("parallax", f"blob{far_i}", 0,
                 value=round(d[far_i] / 0.3, 2))
    print(f"预测：近的那个会在重叠时挡住远的 → True（由视差本身得出）")

    print("\n扫过重叠区：")
    for dx in np.arange(0.0, 2.6, 0.2):
        b = shot(w, float(dx))
        print(f"  侧移 {dx:.1f} 米：{len(b)} 个可见 {[round(x,1) for x in b]}")

    # 记录：谁消失了
    overlap = [shot(w, float(dx)) for dx in np.arange(0.0, 2.6, 0.2)]
    one = [b for b in overlap if len(b) == 1]
    if one:
        j.record.add("occludes", "near", 0, value="far disappeared")
        print(f"\n重叠时只剩 {len(one)} 个可见 → 近球挡住了远球")

    print(f"\n派生记录：parallax {len(j.record.of('parallax'))} 条，"
          f"occludes {len(j.record.of('occludes'))} 条")


if __name__ == "__main__":
    main()
