"""世界 v2：碰撞体积、接触力、流体（风）、轻物体（树叶）、可移动的相机。

给"无因运动"提供数据：
    树叶会被风吹动（没有接触）
    树叶也会被碰到而移动（有接触）
    主体在空地里走不费力，撞上实体才受阻

没有任何物理公式被写进判定；这里只是世界本身。
"""
from __future__ import annotations

import math

import numpy as np

W, H = 16, 12
ROOM = 6.0
CEIL = 3.0
EYE = 1.2
FOV = 0.9

LIGHT = np.array([0.4, 0.85, 0.35])
LIGHT = LIGHT / np.linalg.norm(LIGHT)


class Leaf:
    """树叶：挂在枝上（弹簧回到原位），会被风吹、被碰动。"""

    def __init__(self, pos, r=0.07, spring=2.5):
        self.home = np.array(pos, dtype=float)
        self.pos = np.array(pos, dtype=float)
        self.r = r
        self.spring = spring
        self.moved = 0.0

    def step(self, dt: float, wind: np.ndarray, contact: bool) -> None:
        pull = (self.home - self.pos) * self.spring
        push = wind * (2.0 if contact else 1.0)
        v = pull + push
        self.pos += v * dt
        self.pos[0] = float(np.clip(self.pos[0], -ROOM + 0.2, ROOM - 0.2))
        self.pos[2] = float(np.clip(self.pos[2], -ROOM + 0.2, ROOM - 0.2))
        self.moved += float(np.linalg.norm(v)) * dt


class Mover:
    """会动的挡板：挡路，而且移动时把人推开。"""

    def __init__(self, base, amp=1.6, period=6.0, r=0.45):
        self.base = np.array(base, dtype=float)
        self.amp = amp
        self.period = period
        self.r = r
        self.pos = self.base.copy()
        self.vel = np.zeros(3)

    def step(self, dt: float, t: float) -> None:
        new = self.base + np.array(
            [0.0, 0.0, self.amp * math.sin(2 * math.pi * t / self.period)])
        self.vel = (new - self.pos) / dt if dt else np.zeros(3)
        self.pos = new


class World2:
    def __init__(self) -> None:
        self.solids = [
            (np.array([2.4, 1.0, 2.1]), 0.8),
            (np.array([-2.8, 0.8, 1.0]), 0.6),
        ]
        # 允许把实体放进程风区，用来测"变量是否会分裂"
        self.leaves = [
            Leaf([0.8, 1.4, -1.6]),
            Leaf([-1.2, 1.6, -2.0]),
            Leaf([2.0, 1.2, -2.4]),
        ]
        self.movers: list[Mover] = []
        self.buzzers: list[tuple] = []     # (位置, 强度)：只会响，不动任何东西
        self.plain = False          # 关掉检查板地面，方便测几何
        self.drawn: list[tuple] = []  # (位置, 半径, 灰度)：给第三视角画主体用
        self.t = 0.0
        # 需要时由脚本塞进去：world.solids.append((np.array([1.2,0.8,-2.2]),0.5))

    # 局部阵风：只在一个区域内出现，区域外几乎没有风
    GUST_X = (0.4, 2.4)
    GUST_Z = (-3.2, -1.0)

    def wind_at(self, pos) -> np.ndarray:
        in_region = (self.GUST_X[0] <= pos[0] <= self.GUST_X[1]
                     and self.GUST_Z[0] <= pos[2] <= self.GUST_Z[1])
        if not in_region:
            return np.array([0.02, 0.0, 0.0])
        # 阵风是间歇的：大约每 10 秒来一次，持续 3 秒
        active = math.sin(0.63 * self.t) > 0.35
        if not active:
            return np.array([0.02, 0.0, 0.0])
        gust = 0.8 + 0.3 * math.sin(2.3 * self.t)
        return np.array([gust, 0.05, 0.1 * math.sin(1.7 * self.t)])

    def wind_at_ground(self, x: float, z: float) -> np.ndarray:
        return self.wind_at(np.array([x, 1.0, z]))

    def step(self, dt: float, agent_pos, contacts) -> None:
        self.t += dt
        for m in self.movers:
            m.step(dt, self.t)
        touched = {c[1] for c in contacts if c[0] == "leaf"}
        for i, leaf in enumerate(self.leaves):
            leaf.step(dt, self.wind_at(leaf.pos), i in touched)

    # -- 求交（相机） ---------------------------------------------------
    def hit(self, o, d):
        best_t, shade = 1e9, 0.0
        if d[1] < -1e-6:
            t = -o[1] / d[1]
            if 0 < t < best_t:
                p = o + d * t
                if abs(p[0]) <= ROOM and abs(p[2]) <= ROOM:
                    if self.plain:
                        best_t, shade = t, 0.22
                    else:
                        check = (int(math.floor(p[0]))
                                 + int(math.floor(p[2]))) % 2
                        best_t, shade = t, 0.75 if check else 0.35
        if d[1] > 1e-6:
            t = (CEIL - o[1]) / d[1]
            if 0 < t < best_t:
                p = o + d * t
                if abs(p[0]) <= ROOM and abs(p[2]) <= ROOM:
                    best_t, shade = t, 0.12 if self.plain else 0.30
        for axis, sign in ((0, 1), (0, -1), (2, 1), (2, -1)):
            if abs(d[axis]) < 1e-6:
                continue
            t = (sign * ROOM - o[axis]) / d[axis]
            if 0 < t < best_t:
                p = o + d * t
                if axis == 0 and abs(p[2]) <= ROOM and 0 <= p[1] <= CEIL:
                    best_t, shade = t, 0.18 if self.plain else 0.45
                elif axis == 2 and abs(p[0]) <= ROOM and 0 <= p[1] <= CEIL:
                    best_t, shade = t, 0.20 if self.plain else 0.55
        for c, r in self.solids:
            oc = o - c
            b = float(np.dot(oc, d))
            disc = b * b - (float(np.dot(oc, oc)) - r * r)
            if disc <= 0:
                continue
            t = -b - math.sqrt(disc)
            if 0 < t < best_t:
                p = o + d * t
                n = (p - c) / r
                lam = max(0.0, float(np.dot(n, LIGHT)))
                best_t, shade = t, 1.15 * (0.55 + 0.75 * lam)
        for m in self.movers:
            oc = o - m.pos
            b = float(np.dot(oc, d))
            disc = b * b - (float(np.dot(oc, oc)) - m.r * m.r)
            if disc > 0:
                t = -b - math.sqrt(disc)
                if 0 < t < best_t:
                    best_t, shade = t, 0.70
        for pos, radius, shade_v in self.drawn:
            oc = o - pos
            b = float(np.dot(oc, d))
            disc = b * b - (float(np.dot(oc, oc)) - radius * radius)
            if disc > 0:
                t = -b - math.sqrt(disc)
                if 0 < t < best_t:
                    best_t, shade = t, shade_v
        for leaf in self.leaves:
            oc = o - leaf.pos
            b = float(np.dot(oc, d))
            disc = b * b - (float(np.dot(oc, oc)) - leaf.r ** 2)
            if disc <= 0:
                continue
            t = -b - math.sqrt(disc)
            if 0 < t < best_t:
                best_t, shade = t, 0.95
        return best_t, shade


def render(world: World2, pos, yaw: float, pitch: float = 0.0,
           w: int = W, h: int = H, fov: float = FOV) -> bytes:
    o = np.array([pos[0], EYE, pos[1]])
    fwd = np.array([math.sin(yaw), 0.0, math.cos(yaw)])
    right = np.array([math.cos(yaw), 0.0, -math.sin(yaw)])
    up = np.array([0.0, 1.0, 0.0])
    out = bytearray(w * h)
    for j in range(h):
        vy = (0.5 - (j + 0.5) / h) * 2 * fov + pitch
        for i in range(w):
            vx = ((i + 0.5) / w * 2 - 1) * fov * (w / h)
            d = fwd + right * vx + up * vy
            d = d / np.linalg.norm(d)
            t, shade = world.hit(o, d)
            fog = 0.04 if world.plain else 0.12
            v = 0 if t >= 1e8 else int(max(0, min(255, 255 * shade / (1 + t * fog))))
            out[j * w + i] = v
    return bytes(out)


class Sensors:
    """多模态：触觉（四向压力）+ 听觉（一个标量声级）。"""

    TOUCH = ("front", "left", "right", "back")

    @staticmethod
    def touch(agent, world) -> dict:
        out = {k: 0.0 for k in Sensors.TOUCH}
        for kind, i in agent.contacts:
            obj = (world.movers[i] if kind == "mover"
                   else world.solids[i] if kind == "solid"
                   else world.leaves[i])
            dx = float(obj.pos[0] - agent.pos[0]) if kind != "solid" else \
                float(world.solids[i][0][0] - agent.pos[0])
            dz = float(obj.pos[2] - agent.pos[1]) if kind != "solid" else \
                float(world.solids[i][0][2] - agent.pos[1])
            fx = math.sin(agent.yaw)
            fz = math.cos(agent.yaw)
            along = dx * fx + dz * fz
            side = dx * fz - dz * fx
            if abs(along) >= abs(side):
                out["front" if along > 0 else "back"] = 1.0
            else:
                out["right" if side > 0 else "left"] = 1.0
        return out

    @staticmethod
    def sound(agent, world) -> float:
        """声级：风噪 + 脚步。不给方向和距离。"""
        wind = float(np.linalg.norm(world.wind_at_ground(
            float(agent.pos[0]), float(agent.pos[1]))))
        noise = 0.03 + 0.6 * wind + 0.25 * abs(agent.speed)
        for pos, strength in world.buzzers:
            d = math.hypot(pos[0] - agent.pos[0], pos[2] - agent.pos[1])
            noise += strength / (1.0 + d * d)
        return min(1.0, noise)


class Agent:
    """有半径、会碰撞、能感到接触；能跳，能抬手。"""

    def __init__(self, pos=(0.0, 0.0)):
        self.pos = np.array(pos, dtype=float)
        self.yaw = 0.0
        self.radius = 0.35
        self.speed = 0.0
        self.contacts: list[tuple] = []
        self.blocked = 0
        self.blocked_now = False
        self.pushed = 0.0
        self.last_push_sign = 0.0
        # 竖直方向：高、竖直速度、是否着地
        self.y = 0.0
        self.vy = 0.0
        self.on_ground = True
        # 手臂：抬起的角度（度），0 表示水平前伸
        self.arm_angle = 0.0

    def step(self, dt: float, yaw_cmd: float, speed_cmd: float,
             world: World2) -> None:
        self.yaw += yaw_cmd * dt
        self.speed += (speed_cmd - self.speed) * min(1.0, dt * 4.0)
        step = self.speed * dt
        # 风也会推主体：不挡路，但会加一个偏移
        wind = world.wind_at_ground(float(self.pos[0]), float(self.pos[1]))
        push = np.array([float(wind[0]), float(wind[2])]) * 0.12 * dt
        self.pushed += float(np.linalg.norm(push))
        nxt = self.pos + np.array([math.sin(self.yaw), math.cos(self.yaw)]) * step + push
        self.contacts = []
        for i, leaf in enumerate(world.leaves):
            d = np.linalg.norm(nxt - leaf.pos[[0, 2]])
            if d < self.radius + leaf.r:
                self.contacts.append(("leaf", i))
        hit_solid = False
        shove = np.zeros(2)
        for i, m in enumerate(world.movers):
            d = np.linalg.norm(nxt - m.pos[[0, 2]])
            if d < self.radius + m.r and self.y < m.pos[1] + m.r:
                self.contacts.append(("mover", i))
                self.last_push_sign = float(np.sign(m.vel[2]))
                hit_solid = True
                # 被挡板推：它压着你走，你走不动，但会被推着挪
                shove = shove + m.vel[[0, 2]] * dt
        for i, (c, r) in enumerate(world.solids):
            d = np.linalg.norm(nxt - c[[0, 2]])
            if d < self.radius + r and self.y < c[1] + r:
                self.contacts.append(("solid", i))
                hit_solid = True
        blocked = bool(hit_solid) or abs(nxt[0]) > ROOM - self.radius \
            or abs(nxt[1]) > ROOM - self.radius
        # 竖直：跳跃与重力
        self.vy -= 9.8 * dt
        self.y += self.vy * dt
        if self.y <= 0.0:
            self.y = 0.0
            self.vy = 0.0
            self.on_ground = True
        else:
            self.on_ground = False

        self.blocked_now = blocked
        if blocked:
            self.blocked += 1
            self.pos = self.pos + shove      # 推不动，但会被押着走
            self.pushed += float(np.linalg.norm(shove))
        else:
            self.pos = nxt


def render_retina(world: World2, pos, yaw: float, pitch: float = 0.0,
                  w: int = 128, h: int = 96, fov: float = FOV,
                  fovea_center: float = 0.0, fovea_fov: float = 0.15,
                  fovea_w: int = 64, fovea_h: int = 48) -> bytes:
    """一张"视网膜"：周边低分辨率 + 中央高分辨率。

    返回 w×h 的字节图；中央区域由 fovea_* 参数决定。
    """
    from PIL import Image      # 只有这个函数需要，核心不依赖
    low = render(world, pos, yaw + fovea_center, pitch, w // 4, h // 4, fov)
    img = np.frombuffer(low, dtype=np.uint8).reshape(h // 4, w // 4)
    out = Image.fromarray(img).resize((w, h), Image.NEAREST)
    if fovea_w and fovea_h:
        patch = render(world, pos, yaw + fovea_center, pitch,
                       fovea_w, fovea_h, fovea_fov)
        pim = Image.frombytes("L", (fovea_w, fovea_h), patch)
        x0 = (w - fovea_w) // 2
        y0 = (h - fovea_h) // 2
        out.paste(pim, (x0, y0))
    return out.tobytes()


# ---------------------------------------------------------------- 四肢
def jump(agent) -> bool:
    if not agent.on_ground:
        return False
    agent.vy = 5.5
    agent.on_ground = False
    return True


def arm_tip(agent) -> np.ndarray:
    """手臂末端的位置（世界坐标）。arm_angle 是抬起角度。"""
    a = math.radians(agent.arm_angle)
    return np.array([
        float(agent.pos[0]) + math.sin(agent.yaw) * 0.55 * math.cos(a),
        1.2 + agent.y + 0.55 * math.sin(a),
        float(agent.pos[1]) + math.cos(agent.yaw) * 0.55 * math.cos(a),
    ])


def reach(agent, world) -> list[tuple]:
    """手臂末端碰到了什么。"""
    tip = arm_tip(agent)
    out = []
    for i, (c, r) in enumerate(world.solids):
        if np.linalg.norm(tip - c) < r + 0.08:
            out.append(("solid", i))
    for i, m in enumerate(world.movers):
        if np.linalg.norm(tip - m.pos) < m.r + 0.08:
            out.append(("mover", i))
    for i, leaf in enumerate(world.leaves):
        if np.linalg.norm(tip - leaf.pos) < leaf.r + 0.08:
            out.append(("leaf", i))
    return out
