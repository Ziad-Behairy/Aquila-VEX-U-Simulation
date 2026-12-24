"""Still pictures of each robot and field: python render.py"""
import mujoco, numpy as np
from PIL import Image
from robots import ROBOTS
from conveyor import CONV, Conveyor

STOW = {"small2_tilt": CONV["small2"]["stow"], "small2_flip": -2.46}          # folded start position
HOME = {"big_arm": -.2, "gearx_shoulder": 0, "gearx_elbow": -.9, "gearx_wrist": .5}


def settle(model, data, seconds=.6, stowed=False):
    for p in CONV:                                # park the conveyor hooks on their chain unless already placed
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{p}_hx0") >= 0 and data.actuator(f"{p}_hx0").ctrl[0] == 0:
            cv = Conveyor(model, data, p)
            if stowed and "park" in CONV[p]:
                cv.s = CONV[p]["park"]; cv.write(teleport=True)
    for k, v in {**HOME, **(STOW if stowed else {})}.items():
        j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, k)
        if j >= 0:
            data.joint(k).qpos[0] = v; data.actuator(k).ctrl[0] = v
    for _ in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)


def shot(r, data, look, dist, az, el):
    cam = mujoco.MjvCamera(); cam.lookat[:] = look; cam.distance = dist; cam.azimuth = az; cam.elevation = el
    opt = mujoco.MjvOption(); opt.geomgroup[3] = 0
    r.update_scene(data, cam, opt); return r.render()


if __name__ == "__main__":
    for k in ROBOTS:
        md = mujoco.MjModel.from_xml_path(f"robot_{k}.xml"); d = mujoco.MjData(md); settle(md, d)
        with mujoco.Renderer(md, 900, 900) as r:
            ims = [shot(r, d, [0.02, 0, .22], 1.45, a, e) for a, e in ((145, -18), (180, -8), (90, -6))]
        Image.fromarray(np.hstack(ims)).save(f"out/robot_{k}.png")
    for n in ("field_worlds", "field_gearx"):
        md = mujoco.MjModel.from_xml_path(f"{n}.xml"); d = mujoco.MjData(md); settle(md, d)
        with mujoco.Renderer(md, 1080, 1920) as r:
            Image.fromarray(shot(r, d, [0, 0, .25], 5.6, 125, -32)).save(f"out/{n}.png")
