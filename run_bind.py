"""跨模态绑定：同一个地方，几个模态在支持。

两个场景：
    阵风区    树叶动（视觉）+ 有风声（听觉）+ 被吹到有压力（触觉）
    蜂鸣器    只响，不动任何东西（听觉有，视觉没有）
"""
from __future__ import annotations

import math

import numpy as np

from Body.v3b import Ard, Judgment
from world_v2 import Agent, Mover, Sensors, World2

FPS = 10.0
EPS = 2e-3
GUST = (1.2, -2.0)
BUZZ = (-3.5, 3.5)


def run(seconds=60):
    w = World2()
    w.movers.append(Mover([1.0, 0.8, -2.0]))
    w.buzzers.append((np.array([BUZZ[0], 1.2, BUZZ[1]]), 3.0))
    a = Agent((0.0, -4.0))
    dt = 1.0 / FPS
    ticks = int(seconds * FPS)
    sound_in = {"gust": [], "buzz": []}
    sound_out = []
    press_in = {"gust": 0, "buzz": 0}
    moved_in = {"gust": 0, "buzz": 0}
    prev_leaf = [l.pos.copy() for l in w.leaves]

    for t in range(ticks):
        if t < 200:
            tx, tz = GUST
        elif t < 320:
            tx, tz = -1.0, 1.0
        else:
            tx, tz = BUZZ
        a.yaw = math.atan2(tx - a.pos[0], tz - a.pos[1])
        spd = 0.8 if abs(tx - a.pos[0]) + abs(tz - a.pos[1]) > 0.4 else 0.0
        a.step(dt, 0.0, spd, w)
        w.step(dt, a.pos, a.contacts)
        snd = Sensors.sound(a, w)
        touch = Sensors.touch(a, w)
        in_gust = (World2.GUST_X[0] <= a.pos[0] <= World2.GUST_X[1]
                   and World2.GUST_Z[0] <= a.pos[1] <= World2.GUST_Z[1])
        in_buzz = math.hypot(a.pos[0] - BUZZ[0], a.pos[1] - BUZZ[1]) < 1.0
        for i, leaf in enumerate(w.leaves):
            d = float(np.linalg.norm(leaf.pos - prev_leaf[i]))
            if d > EPS:
                lx, lz = float(leaf.pos[0]), float(leaf.pos[2])
                if (World2.GUST_X[0] <= lx <= World2.GUST_X[1]
                        and World2.GUST_Z[0] <= lz <= World2.GUST_Z[1]):
                    moved_in["gust"] += 1
                if math.hypot(lx - BUZZ[0], lz - BUZZ[1]) < 1.0:
                    moved_in["buzz"] += 1
            prev_leaf[i] = leaf.pos.copy()
        if in_gust:
            sound_in["gust"].append(snd)
            press_in["gust"] += sum(touch.values())
        elif in_buzz:
            sound_in["buzz"].append(snd)
            press_in["buzz"] += sum(touch.values())
        else:
            if abs(a.speed) < 0.05:
                sound_out.append(snd)
    return sound_in, sound_out, press_in, moved_in


def main() -> None:
    sound_in, sound_out, press_in, moved_in = run()
    base = float(np.mean(sound_out))
    j = Judgment(Ard())
    print(f"区外声级基线 {base:.3f}")
    for key, name in (("gust", "阵风区"), ("buzz", "蜂鸣器")):
        snd = float(np.mean(sound_in[key])) if sound_in[key] else 0.0
        sound_support = snd > base          # 只比大小，不留余量
        vision_support = moved_in[key] > 0
        touch_support = press_in[key] > 0
        print(f"\n{name}")
        print(f"  声级 {snd:.3f} → 听觉支持 {sound_support}")
        print(f"  树叶动 {moved_in[key]} 次 → 视觉支持 {vision_support}")
        print(f"  压力 {press_in[key]} → 触觉支持 {touch_support}")
        j.note_evidence(key, "sound", sound_support, 0)
        j.note_evidence(key, "vision", vision_support, 0)
        j.note_evidence(key, "touch", touch_support, 0)
        b = j.bind(key, 0)
        print(f"  绑定：支持 {b['support']}  反对 {b['against']}")

    print("\n结论：")
    for key in ("gust", "buzz"):
        b = j.bind(key, 0)
        if len(b["support"]) >= 2 and not b["against"]:
            print(f"  {key}: 多模态一致（{len(b['support'])} 个模态）")
        elif b["support"] and b["against"]:
            print(f"  {key}: 模态冲突 → 开 P4")

    pids = j.check_conflicts(0)
    print(f"\n开了 {len(pids)} 条 P4：{pids}")
    print(f"问题账本：{j.problem_counts()}")

    # 第三步：冲突驱动新变量
    # 只在 buzz 有听觉支持、无视觉/触觉 → 提出"只会响不动东西"的变量
    mods = j.modalities_for("buzz")
    if mods.get("sound") and not mods.get("vision") and not mods.get("touch"):
        name = "V_sound_only"
        j.record.add("variable", name, 0,
                     value={"region": (int(BUZZ[0]) - 1, int(BUZZ[0]) + 1,
                                       int(BUZZ[1]) - 1, int(BUZZ[1]) + 1),
                            "events": 1, "moves_things": False,
                            "blocks": False, "pushes": False,
                            "self_moved": None, "sounds": True,
                            "tested": False})
        j._open_pending(name, 0)
        for pid in pids:
            j.close_problem(pid, f"explained by {name}", 0)
        print(f"\n提出变量 {name}（只会响，不动任何东西）")
        print(f"关闭 P4 {len(pids)} 条，账本 {j.problem_counts()}")
        print(f"新变量的待检验性质：{[p for _, p in j.pending_properties()]}")


if __name__ == "__main__":
    main()
