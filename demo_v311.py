"""V3.11 演示：第一视角与第三视角并排。

左边  主体看到的（16×12 判定用的视角）
右边  旁观者看到的（带主体的位置和姿态）
"""
from __future__ import annotations

import math
import os
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from Body.field import encode_frame
from Body.v3b import Ard, Judgment
from world_v2 import Agent, Mover, World2, Sensors, render

W, H = 1100, 600
FP_W, FP_H = 64, 48
TP_W, TP_H = 96, 72
FPS = 10
SECONDS = 20

BG = (16, 16, 18)
FG = (236, 236, 240)
DIM = (130, 130, 140)
GREEN = (54, 196, 112)
RED = (225, 80, 80)
BLUE = (95, 155, 240)


def font(size: int):
    for p in ("/usr/share/fonts/dejavu/DejaVuSans.ttf",
              "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def spectator_frame(w: World2, a: Agent) -> bytes:
    """旁观者视角：固定机位，看向主体。"""
    cam = np.array([-2.2, 1.2, 3.4])
    dx = float(a.pos[0]) - cam[0]
    dz = float(a.pos[1]) - cam[2]
    yaw = math.atan2(dx, dz)
    w.drawn = [(np.array([float(a.pos[0]), 1.0 + a.y, float(a.pos[1])]),
                0.45, 0.16)]
    frame = render(w, (float(cam[0]), float(cam[2])), yaw, -0.16,
                   TP_W, TP_H, 0.8)
    w.drawn = []
    return frame


def main() -> None:
    world = World2()
    world.movers.append(Mover([1.0, 0.8, -2.0]))
    body = Agent((0.0, -4.0))
    j = Judgment(Ard())
    dt = 1.0 / FPS
    os.makedirs("demo_frames311", exist_ok=True)
    matched = gaps = 0
    f_big, f_mid, f_small = font(22), font(15), font(12)

    for i in range(int(SECONDS * FPS)):
        t = i * dt
        if t < 5:
            tx, tz, spd = 1.0, -2.0, 0.8
        elif t < 9:
            tx, tz, spd = 1.0, -2.0, 0.0
        elif t < 14:
            tx, tz, spd = -3.0, 2.0, 0.9
        else:
            tx, tz, spd = 1.0, -2.0, 0.9
        body.yaw = math.atan2(tx - body.pos[0], tz - body.pos[1])
        body.step(dt, 0.0, spd, world)
        world.step(dt, body.pos, body.contacts)

        fp = render(world, (float(body.pos[0]), float(body.pos[1])),
                    body.yaw, 0.0, FP_W, FP_H, 0.9)
        res = j.judge_frame("F", i, fp, FP_W, FP_H)
        m = sum(1 for r in res if r[0] == "A")
        g = sum(1 for r in res if r[0] == "gap")
        matched += m
        gaps += g
        tp = spectator_frame(world, body)

        canvas = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(canvas)
        d.text((26, 18), "V3.11  ·  first-person and third-person", font=f_big, fill=FG)
        d.text((26, 50), "left: what the body sees   right: what a spectator sees",
               font=f_small, fill=DIM)

        fpi = Image.frombytes("L", (FP_W, FP_H), fp).resize((480, 360), Image.NEAREST).convert("RGB")
        canvas.paste(fpi, (40, 100))
        d.rectangle([40, 100, 519, 459], outline=(70, 70, 78))
        d.text((40, 470), "first person (16x12 units)", font=f_small, fill=DIM)

        tpi = Image.frombytes("L", (TP_W, TP_H), tp).resize((576, 432), Image.NEAREST).convert("RGB")
        canvas.paste(tpi, (560, 100))
        d.rectangle([560, 100, 1135, 531], outline=(70, 70, 78))
        d.text((560, 540), "third person (spectator)", font=f_small, fill=DIM)

        rate = matched / (matched + gaps) * 100 if matched + gaps else 0
        d.text((40, 500), f"matched {matched:6d}   gaps {gaps:6d}   rate {rate:5.1f}%",
               font=f_mid, fill=FG)
        touch = Sensors.touch(body, world)
        pressed = [k for k, v in touch.items() if v > 0]
        d.text((40, 528), f"touch: {pressed if pressed else 'none'}",
               font=f_small, fill=BLUE)
        d.text((560, 560), f"t={t:4.1f}s   y={body.y:4.2f}   blocked={body.blocked}",
               font=f_small, fill=DIM)
        canvas.save(f"demo_frames311/{i:04d}.png")

    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS),
                    "-i", "demo_frames311/%04d.png", "-c:v", "libx264",
                    "-pix_fmt", "yuv420p", "-crf", "20", "demo_v311.mp4"], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS),
                    "-i", "demo_frames311/%04d.png", "-vf",
                    "fps=10,scale=760:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse",
                    "demo_v311.gif"], check=True)
    print("mp4", os.path.getsize("demo_v311.mp4") // 1024, "KB")
    print("gif", os.path.getsize("demo_v311.gif") // 1024, "KB")


if __name__ == "__main__":
    main()
