"""Both Worlds robots driving the field: python video.py"""
import imageio.v2 as iio, mujoco, numpy as np
from drive import Drive
from render import settle, shot

RATIO = 3 / 5
PATHS = {"big": [(-41, 0), (-54, 0), (-41, 0), (-54, 0)], "small": [(-30, -34), (0, -40), (-20, -40), (0, -40)]}

md = mujoco.MjModel.from_xml_path("field_worlds.xml"); d = mujoco.MjData(md); settle(md, d)
drv = {k: Drive(md, d, k, RATIO) for k in PATHS}
todo = {k: list(p) for k, p in PATHS.items()}
fps, T = 30, 14
every = round(1 / fps / md.opt.timestep)
with mujoco.Renderer(md, 720, 1280) as r, iio.get_writer("out/worlds_field.mp4", fps=fps, quality=8) as w:
    for i in range(int(T / md.opt.timestep)):
        t = i * md.opt.timestep
        for k in PATHS:
            left = right = 0
            if todo[k]:
                e = np.array(todo[k][0]) * .0254 - d.body(k).xpos[:2]
                R = d.body(k).xmat.reshape(3, 3)
                a = np.arctan2(e[1], e[0]) - np.arctan2(R[1, 0], R[0, 0]); a = (a + np.pi) % (2 * np.pi) - np.pi
                go = np.cos(a) if abs(a) < .35 else 0        # turn on the spot first, then drive
                turn = np.clip(1.6 * a, -.7, .7)
                left, right = np.clip([go - turn, go + turn], -1, 1)
                if np.linalg.norm(e) < .13:
                    todo[k].pop(0)
            drv[k].step(left, right)
        d.actuator("big_arm").ctrl[0] = -.35 - .8 * np.sin(np.pi * t / 7) ** 2
        for j in ("big_intake", "small_intake", "small_top"):
            d.actuator(j).ctrl[0] = 15
        mujoco.mj_step(md, d)
        if i % every == 0:
            im = shot(r, d, [0, 0, .2], 4.6, 118 + 2.2 * t, -34); w.append_data(im)
            if i // every in (90, 210, 330):
                iio.imwrite(f"out/video_{i//every}.png", im)
print("waypoints left:", todo, " unstable steps:", int(d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number))
