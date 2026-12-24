"""Both conveyor robots clamp a goal and score a lane of six rings at the same time: python score_both.py

The large robot is the 2025 design. The small one is the 2026 improvement and starts folded inside its 15 in cube.
The ring lanes are a demo layout, not the official starting layout.
"""
import imageio.v2 as iio, mujoco, numpy as np
from PIL import Image, ImageDraw, ImageFont
from parts import IN
from build import scene
from field import ring
from drive import Drive
from render import settle, shot
from conveyor import Conveyor, Collector, scored
from ringtest import TOP_SPIN

XS = (-14, 0, 14, 28, 42, 55)
BOTS = {"big": dict(y=-44, x=-42, rings=range(0, 6), az=62, name="Large robot, 2025"),
        "small2": dict(y=44, x=-44, rings=range(6, 12), az=118, name="Small robot, 2026 improvement")}
extra = "".join(ring(b["rings"][i], x, b["y"], 1.02, "red") for b in BOTS.values() for i, x in enumerate(XS))
n = 12
for x in (-60, -36, 36, 60):
    for y in (-60, -20 if abs(x) == 60 else -26, 20 if abs(x) == 60 else 26, 62):
        for z, c in ((1.02, "red" if x < 0 else "blue"), (3.05, "blue" if x < 0 else "red")):
            extra += ring(n, x, y, z, c); n += 1
md = scene("field_both", [(k, c, (b["x"], b["y"], 0), 0) for (k, b), c in zip(BOTS.items(), "AB")], rings=False, extra=extra,
           layout=dict(goals=((-58, -44), (-58, 44), (48, 14), (48, -14), (-48, 0))))
d = mujoco.MjData(md); settle(md, d, .3, stowed=True)
for k, b in BOTS.items():
    b.update(cv=Conveyor(md, d, k), dr=Drive(md, d, k, 3/5), col=Collector(d, k, b["rings"]), held=None, t0=0, log={}, s=[])
stow = {j: d.actuator(j).ctrl[0] for j in ("small2_tilt", "small2_flip")}
font, small = ImageFont.truetype("arialbd.ttf", 30), ImageFont.truetype("arial.ttf", 18)
every, UNFOLD = round(1 / 30 / md.opt.timestep), 1.2


def control(k, b, t):
    x, y = d.body(k).xpos[:2] / IN
    R = d.body(k).xmat.reshape(3, 3); yaw = np.arctan2(R[1, 0], R[0, 0]); e = y - b["y"]; w = 0
    if t < UNFOLD + .3:
        v = a = 0
    elif b["held"] is None:                              # back onto the goal until the clamp closes
        v, a = -.35, np.clip(-1.5 * yaw + .02 * e, -.3, .3)
        b["held"] = b["cv"].try_clamp(); b["t0"] = t
    else:
        v, w = b["col"].step(md.opt.timestep)
        if t < b["t0"] + .4 or (x > 49 and v > 0) or len(b["s"]) == 6: v = 0
        a = np.clip(-1.5 * yaw - .04 * e, -.3, .3) if v else 0
    b["dr"].step(v - a, v + a)
    b["cv"].step(1 if b["held"] is not None and len(b["s"]) < 6 else 0)
    d.actuator(f"{k}_intake").ctrl[0] = w


with mujoco.Renderer(md, 720, 640) as r, iio.get_writer("out/both_scoring.mp4", fps=30, quality=8) as out:
    i, end = 0, None
    while True:
        t = i * md.opt.timestep
        for j, v in stow.items(): d.actuator(j).ctrl[0] = v * max(0, 1 - t / UNFOLD)
        d.actuator("small2_top").ctrl[0] = TOP_SPIN
        for k, b in BOTS.items(): control(k, b, t)
        mujoco.mj_step(md, d)
        if i % 10 == 0:
            for k, b in BOTS.items():
                b["s"] = scored(d, b["held"], range(n)) if b["held"] is not None else []
                for q in b["s"]: b["log"].setdefault(q, round(t, 1))
        if i % every == 0:
            ims = []
            for k, b in BOTS.items():
                p = d.body(k).xpos
                im = Image.fromarray(shot(r, d, [p[0] - .02, p[1], .22], 1.35 if k == "big" else 1.2, b["az"], -12)); dw = ImageDraw.Draw(im)
                dw.rectangle((16, 16, 390, 112), fill=(18, 20, 26))
                dw.text((30, 22), b["name"], font=small, fill=(200, 206, 216))
                dw.text((30, 44), f"{len(b['s'])} of 6 rings", font=font, fill="white")
                dw.text((30, 84), f"{t:4.1f} s   simulation, demo layout", font=small, fill=(170, 176, 186))
                ims.append(np.asarray(im))
            f = np.hstack(ims); out.append_data(f)
            if i // every in (0, 60, 200, 350, 500): Image.fromarray(f).save(f"out/both_{i//every:03d}.png")
        if end is None and (all(len(b["s"]) == 6 for b in BOTS.values()) or t > 34): end = t + 1.5
        if end and t > end: break
        i += 1
    Image.fromarray(f).save("out/both_final.png")
for k, b in BOTS.items(): print(k, "clamped", b["held"], "at", b["t0"], "| scored at", b["log"], "| on stake", len(b["s"]), "| jams", b["cv"].jams)
print("end", round(t, 1))
