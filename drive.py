"""V5 motor model and drive tests: python drive.py"""
import json
import numpy as np, mujoco
from robots import ROBOTS
from render import settle

STALL, FREE = 2.1 / 2, 200 * 2 * np.pi / 60      # N m and rad/s. VEX lists 2.1 N m at 100 rpm; 200 rpm halves it.
KNEE = .35                                       # VEX: full speed is held up to 35 % of stall torque.
WHEELS = ("FL", "BL", "FR", "BR")


def motor_torque(cmd, w):
    """Torque at the motor shaft for a speed command in [-1, 1], with the V5 speed limit."""
    lim = STALL * (1 - (1 - KNEE) * min(abs(w) / FREE, 1))
    return float(np.clip(1.5 * (cmd * FREE - w), -lim, lim))


class Drive:
    """Each side has `motors` motors geared to both of its wheels. ratio = wheel speed / motor speed."""
    def __init__(self, model, data, key, ratio, motors=1):
        self.d, self.k, self.r, self.n = data, key, ratio, motors

    def step(self, left, right):
        for side, u in (("L", left), ("R", right)):
            js = [f"{self.k}_{e}{side}" for e in "FB"]
            w = np.mean([self.d.joint(j).qvel[0] for j in js])
            tau = self.n * motor_torque(u, w / self.r) / self.r / 2
            for j in js:                           # the gear train forces both wheels to one speed
                self.d.actuator(j).ctrl[0] = tau + .05 * (w - self.d.joint(j).qvel[0])


def run(key, ratio, left, right, T):
    md = mujoco.MjModel.from_xml_path(f"robot_{key}.xml"); d = mujoco.MjData(md); settle(md, d)
    dr, log = Drive(md, d, key, ratio), []
    x0 = d.body(key).xpos.copy()
    for i in range(int(T / md.opt.timestep)):
        dr.step(left, right); mujoco.mj_step(md, d)
        R = d.body(key).xmat.reshape(3, 3); v = d.joint(key).qvel
        log.append((i * md.opt.timestep, np.linalg.norm(d.body(key).xpos[:2] - x0[:2]), v[:3] @ R[:, 0], v[5], R[2, 2]))
    return md, np.array(log)


def straight(key, ratio):
    md, a = run(key, ratio, 1, 1, 5)
    v = a[-500:, 2].mean()
    return dict(top_speed=v, no_slip_speed=FREE * ratio * .0508, t90=a[np.argmax(a[:, 2] > .9 * v), 0],
                t_two_tiles=a[np.argmax(a[:, 1] > 1.2192), 0], min_upright=a[:, 4].min(), mass=float(md.body_subtreemass[1]))


def spin(key, ratio):
    _, a = run(key, ratio, -1, 1, 5)
    return dict(turn_rate_deg_s=np.degrees(a[-1000:, 3].mean()), drift_cm=100 * a[:, 1].max())


if __name__ == "__main__":
    out = {}
    for k in ROBOTS:
        for name, r in (("3:7", 3/7), ("3:5", 3/5), ("5:7", 5/7)):
            q = {**straight(k, r), **spin(k, r)}; out[f"{k} {name}"] = q
            print(f"{k:6s} {name}  " + "  ".join(f"{a}={b:.3g}" for a, b in q.items()))
    json.dump(out, open("out/drive_results.json", "w"), indent=1, default=float)
