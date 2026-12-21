"""Animate the default offline parking geometry and rear-axle trace (Pillow 10.1+)."""
import argparse
import csv
from functools import lru_cache
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


@lru_cache(maxsize=24)
def face(size, bold):
    for name in (("DejaVuSans-Bold.ttf", "arialbd.ttf") if bold else
                 ("DejaVuSans.ttf", "arial.ttf")):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def label(draw, x, y, label_text, size, color, bold=False, align="lm"):
    draw.text((x, y), label_text, fill=color, font=face(size, bold), anchor=align)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("output", type=Path, help="New GIF path")
    args = parser.parse_args()
    with args.trace.open(newline="", encoding="utf-8-sig") as src:
        rows = list(csv.DictReader(src))
    images, duration = render(rows)
    with args.output.open("xb") as dst:
        images[0].save(dst, format="GIF", append_images=images[1:], loop=0,
                       save_all=True, duration=duration, optimize=True)


def palette(image):
    return image.quantize(96, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)


def render(rows):
    samples = [r for r in rows if r["task"] == "apa"]
    if not samples or samples[-1]["done"] != "1":
        raise ValueError("Expected a complete default APA run")
    pos = [(float(r["x_m"]), float(r["y_m"]), float(r["yaw_rad"])) for r in samples]
    speeds = [float(r["v_m_s"]) for r in samples]
    times = [float(r["time_s"]) for r in samples]
    mint, amber, text, steel = "#4ee4bc", "#ffba5e", "#f2f7fb", "#a1bcd2"
    frames = []
    # One sample every 0.5 virtual seconds, plus the terminal sample.
    for i in sorted(set(range(0, len(samples), 10)) | {len(samples) - 1}):
        canvas = Image.new("RGB", (920, 456), "#0d192a")
        pen = ImageDraw.Draw(canvas)
        x, y, yaw = pos[i]
        focus = min(max(0, x - 13), x + 13)
        scale = 22

        def xy(u, v):
            return (round(460 + (u - focus) * scale), round(163 - v * scale))

        def body(cx, cy, angle, color, lo=-0.9, hi=3.6, half_width=0.9):
            corners = [xy(cx + u * math.cos(angle) - v * math.sin(angle),
                          cy + u * math.sin(angle) + v * math.cos(angle))
                       for u, v in ((lo, half_width), (hi, half_width),
                                    (hi, -half_width), (lo, -half_width))]
            pen.polygon(corners, fill=color)

        label(pen, 26, 31, "Reverse parking", 25, text, True)
        label(pen, 251, 31, "SIMULATION   /   BICYCLE MODEL", 14, mint, True)
        label(pen, 891, 31, f"{times[i]:05.1f} s   /   {times[-1]:.1f} s", 19, text, True, "rm")
        pen.rectangle((0, 79, 920, 354), fill="#162b42")
        for bar in (3.8, -8.7):
            pen.line([xy(-50, bar), xy(50, bar)], fill=steel, width=2)
        for edge in (-4.05, -1.35, 1.35, 4.05):
            pen.line([xy(edge, -3.1), xy(edge, -8.7)], fill=steel, width=2)
        for u in (-2.7, 2.7):
            body(u, -5.9, math.pi / 2, "#647f98", -2.25, 2.25)
        pen.line([xy(-0.45, -5.9), xy(0.45, -5.9)], fill=mint, width=2)
        pen.line([xy(0, -5.45), xy(0, -6.35)], fill=mint, width=2)
        for j in range(1, i + 1):
            color = amber if samples[j]["gear"] == "R" else mint
            pen.line([xy(*pos[k][:2]) for k in (j - 1, j)], fill=color, width=3)
        color = amber if samples[i]["gear"] == "R" else mint
        body(x, y, yaw, color)
        body(x, y, yaw, "#102236", 1.85, 2.5, 0.78)
        u, v = xy(x, y)
        pen.ellipse((u - 4, v - 4, u + 4, v + 4), fill="#102236")
        for j in range(-15, 36, 5):
            u, v = xy(j, 2.9)
            if 30 < u < 889:
                label(pen, u, v, f"{j} m", 13, steel, False, "mm")
        pen.rectangle((0, 355, 920, 455), fill="#0d192a")
        state = ("Complete" if samples[i]["done"] == "1" else "Stopped" if abs(speeds[i]) < 0.01
                 else "Reverse" if speeds[i] < 0 else "Forward")
        label(pen, 26, 383, state, 21, color, True)
        label(pen, 26, 419, f"{speeds[i]:+.2f} m/s", 18, text)
        label(pen, 200, 383, "Steering", 15, steel)
        label(pen, 200, 419, f"{math.degrees(float(samples[i]['steer_rad'])):+.1f} deg", 18, text)
        points = [(round(366 + 526 * t / times[-1]), round(415 - 18 * speed))
                  for t, speed in zip(times, speeds)]
        pen.line((366, 415, 892, 415), fill="#4a6881")
        pen.line(points, fill="#45647f", width=2)
        pen.line(points[:i + 1], fill=text, width=2)
        u, v = points[i]
        pen.line((u, 365, u, 442), fill=color)
        pen.ellipse((u - 4, v - 4, u + 4, v + 4), fill=color)
        frames.append(palette(canvas))
    return frames, 90


if __name__ == "__main__":
    main()
