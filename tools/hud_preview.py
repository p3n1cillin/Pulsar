#!/usr/bin/env python3
"""Render the operator display to PNG using the real firmware drawing code.

    cmake -S tests -B build/tests && cmake --build build/tests --target hud_preview
    python tools/hud_preview.py build/tests/hud_preview docs/img

Paints a synthetic scene (plywood wall 3 m out with a doorway, camera 1.5 m
high, 66 deg HFOV), then lets tests/hud_preview.c composite the radar
overlay exactly as the ESP32 does. Standard library only.
"""
import math
import random
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

W, H = 320, 240
FOCAL = 160 / math.tan(math.radians(33))
CAM_H = 1.5


def to_rgb565_be(r, g, b):
    v = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    return struct.pack(">H", v)


def from_rgb565_be(two):
    v = struct.unpack(">H", two)[0]
    r = (v >> 11) & 0x1F
    g = (v >> 5) & 0x3F
    b = v & 0x1F
    return (r * 255 // 31, g * 255 // 63, b * 255 // 31)


def y_for(height_m, depth_m):
    return H / 2 + (CAM_H - height_m) * FOCAL / depth_m


def x_for(lateral_m, depth_m):
    return W / 2 + lateral_m * FOCAL / depth_m


def background():
    rnd = random.Random(7)
    wall_d = 3.0
    wall_top = y_for(2.3, wall_d)
    door_x0, door_x1 = x_for(0.95, wall_d), x_for(1.55, wall_d)
    door_top = y_for(2.0, wall_d)
    px = []
    for y in range(H):
        for x in range(W):
            if y < wall_top or (door_x0 <= x <= door_x1 and y >= door_top):
                # Beyond the wall: sky, far treeline, ground.
                if y < H / 2 - 14:
                    c = (150 + y // 3, 175 + y // 4, 205)
                elif y < H / 2 + 2:
                    c = (60, 82, 55)
                else:
                    c = (96, 88, 70)
                # The player in the open, visible through the doorway.
                d = 7.2
                cx = x_for(2.6, d)
                if abs(x - cx) < 0.22 * FOCAL / d and y_for(1.75, d) <= y <= y_for(0.0, d):
                    c = (38, 44, 36)
            else:
                seam = int(x) % 58 in (0, 1)
                n = rnd.randint(-10, 10)
                c = (178 + n, 142 + n, 96 + n) if not seam else (120, 92, 60)
                if abs(x - door_x0) < 2 or abs(x - door_x1) < 2 or (
                        door_x0 <= x <= door_x1 and abs(y - door_top) < 2):
                    c = (110, 84, 54)
            px.append(to_rgb565_be(*[max(0, min(255, v)) for v in c]))
    return b"".join(px)


def write_png(path, raw):
    rows = []
    for y in range(H):
        row = bytearray([0])
        for x in range(W):
            i = (y * W + x) * 2
            row += bytes(from_rgb565_be(raw[i:i + 2]))
        rows.append(bytes(row))
    data = zlib.compress(b"".join(rows), 9)

    def chunk(tag, body):
        return struct.pack(">I", len(body)) + tag + body + struct.pack(
            ">I", zlib.crc32(tag + body) & 0xFFFFFFFF)

    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", W, H, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", data) + chunk(b"IEND", b"")
    Path(path).write_bytes(png)


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    exe, out = sys.argv[1], Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        bg = Path(tmp) / "bg.rgb565"
        cam = Path(tmp) / "cam.rgb565"
        plan = Path(tmp) / "plan.rgb565"
        bg.write_bytes(background())
        subprocess.run([exe, "camera", str(bg), str(cam)], check=True)
        subprocess.run([exe, "plan", str(plan)], check=True)
        write_png(out / "hud_camera.png", cam.read_bytes())
        write_png(out / "hud_plan.png", plan.read_bytes())
    print("wrote", out / "hud_camera.png", "and", out / "hud_plan.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
