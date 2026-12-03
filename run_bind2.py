"""冲突提出假设 → 四个性质全部待检验 → 逐个检验。

这是完整的一圈：
    多模态冲突 → P4 → 提出假设（全 None）→ P2 → 主动检验 → 关闭
"""
from __future__ import annotations

import math

import numpy as np

from Body.v3b import Ard, Judgment
from test_actions import act2
from world_v2 import Agent, Mover, Sensors, World2

FPS = 10.0
EPS = 2e-3
BUZZ = (-3.5, 3.5)


def main() -> None:
    # 一 跑一段，采集三种模态
    w = World2()
    w.movers.append(Mover([1.0, 0.8, -2.0]))
    w.buzzers.append((np.array([BUZZ[0], 1.2, BUZZ[1]]), 3.0))
    a = Agent((0.0, -4.0))
    dt = 1.0 / FPS
    sound_buzz, sound_base = [], []
    leaf_moved, press = 0, 0.0
    prev_leaf = [l.pos.copy() for l in w.leaves]
    for t in range(600):
        tx, tz = (1.2, -2.0) if t < 200 else ((-1.0, 1.0) if t < 320 else BUZZ)
        a.yaw = math.atan2(tx - a.pos[0], tz - a.pos[1])
        spd = 0.8 if abs(tx - a.pos[0]) + abs(tz - a.pos[1]) > 0.4 else 0.0
        a.step(dt, 0.0, spd, w)
        w.step(dt, a.pos, a.contacts)
        snd = Sensors.sound(a, w)
        touch = Sensors.touch(a, w)
        near_buzz = math.hypot(a.pos[0] - BUZZ[0], a.pos[1] - BUZZ[1]) < 1.0
        if near_buzz:
            sound_buzz.append(snd)
            press += sum(touch.values())
        elif abs(a.speed) < 0.05:
            sound_base.append(snd)
        for i, leaf in enumerate(w.leaves):
            d = float(np.linalg.norm(leaf.pos - prev_leaf[i]))
            if d > EPS:
                lx, lz = float(leaf.pos[0]), float(leaf.pos[2])
                if math.hypot(lx - BUZZ[0], lz - BUZZ[1]) < 1.0:
                    leaf_moved += 1
            prev_leaf[i] = leaf.pos.copy()

    base = float(np.mean(sound_base))
    snd = float(np.mean(sound_buzz)) if sound_buzz else 0.0
    j = Judgment(Ard())
    j.note_evidence("buzz", "sound", snd > base, 0)
    j.note_evidence("buzz", "vision", leaf_moved > 0, 0)
    j.note_evidence("buzz", "touch", press > 0, 0)
    print(f"声级 {snd:.3f} / 基线 {base:.3f}   树叶动 {leaf_moved}   压力 {press}")

    pids = j.check_conflicts(0)
    print(f"P4：{len(pids)} 条 {pids}")

    region = (int(BUZZ[0]) - 1, int(BUZZ[0]) + 1,
              int(BUZZ[1]) - 1, int(BUZZ[1]) + 1)
    name = j.propose_sound_variable(region, 0)
    for pid in pids:
        j.close_problem(pid, f"explained by {name}", 0)
    print(f"提出 {name}，P4 关闭，账本 {j.problem_counts()}")

    # 二 逐个检验四个待定性质
    attempts = 0
    skipped = set()
    while attempts < 12:
        todo = [p for p in j.pending_properties() if p not in skipped]
        if not todo:
            break
        attempts += 1
        nm, prop = todo[0]
        v = next(x for x in j.variables() if x["name"] == nm)
        value, valid = act2(w, a, prop, v["region"])
        if not valid:
            # 换个方向再来：把主体挪到区域另一侧
            x0, x1, z0, z1 = v["region"]
            cx, cz = (x0 + x1 + 1) / 2, (z0 + z1 + 1) / 2
            a.pos = np.array([cx + 2.0, cz + 2.0])
            print(f"  检验 {prop:<13} → 无法观察（区域里没有可看的东西）")
            skipped.add((nm, prop))
            continue
        j.observe_property(nm, prop, value, 600)
        print(f"  检验 {prop:<13} → {value}")

    v = j.variables()[0]
    print(f"\n最终变量：moves={v['moves_things']} blocks={v['blocks']} "
          f"pushes={v['pushes']} self_moved={v['self_moved']}")
    print(f"账本 {j.problem_counts()}  奖惩 "
          f"{sum(e.value for e in j.record.of('reward')):+.1f}")
    print(f"仍待定：{j.pending_properties()}")


if __name__ == "__main__":
    main()
