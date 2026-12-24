"""Hook conveyor, goal clamp and ring scoring.

The hooks are real bodies on force-limited slides, so a jammed ring stalls them. The clamp is a weld that
switches on once a goal sits in the pocket: it stands in for the pneumatic clamp and is not a clamp model.
"""
import numpy as np, mujoco
from parts import *

HOOKS = 3
CONV = {   # ramp surface from base to top, chain from `start` up the ramp, in robot x and z, inches. Depth positions are EST.
    "big": dict(base=(4.8, 1.1), start=3.4, top=(-7.47, 18.15), lip=(7.2, .15), speed=18.0, goal=(-10.5, .5, .06)),
    # Improved small robot: the whole conveyor pivots about its base. `top` is the raised position.
    "small2": dict(base=(4.8, 1.1), start=3.4, top=(-3.9, 16.17), lip=(7.2, .15), speed=16.0, goal=(-7.7, .15, 0.0), stow=-.2269,
                   park=10.0),      # 60 deg raised, 47 deg folded; `park` is the chain position that fits the 15 in cube
}
R_LOOP, OUT = 1.0, 1.0      # sprocket radius, and hook centre height above the ramp surface
TIP = .65                   # fingertip reach beyond the hook centre, EST
LEAN = .8                   # how far the fingertip leans up the ramp, so a lifted ring is pulled in, EST


def axes(c):
    a, b = np.array(c["base"], float), np.array(c["top"], float)
    u = (b - a) / np.linalg.norm(b - a); a = a + u * c["start"]; L = np.linalg.norm(b - a)
    return a, u, np.array([u[1], -u[0]]), L       # n points up and to the front


def loop(c, s):
    """Hook bar position (x, z) and angle at distance s along the chain."""
    a, u, n, L = axes(c)
    r = R_LOOP + OUT; arc = np.pi * r; s = s % (2 * L + 2 * arc)
    o = a - n * R_LOOP                             # sprocket centre line sits below the ramp surface
    if s < L:
        return o + u * s + n * r, 0.0
    if s < L + arc:
        t = (s - L) / r; return o + u * L + r * (n * np.cos(t) + u * np.sin(t)), t
    if s < 2 * L + arc:
        return o + u * (2 * L + arc - s) - n * r, np.pi
    t = (s - 2 * L - arc) / r; return o - r * (n * np.cos(t) + u * np.sin(t)), np.pi + t


def loop_length(c):
    return 2 * axes(c)[3] + 2 * np.pi * (R_LOOP + OUT)


def xml(p, bits, on_top=""):
    """Ramp, side guides and hooks."""
    c = CONV[p]; a, u, n, L = axes(c); b = a + u * L; base = np.array(c["base"], float)
    v = lambda q, y=0: np.array([q[0], y, q[1]])
    s = ""
    def slab(q0, q1, w, t, y=0, nshift=0.0, mat=None):
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float); d = unit(q1 - q0); nn = np.array([d[1], -d[0]])
        mid = (q0 + q1) / 2 + nn * nshift
        look = f'material="{mat}" group="2"' if mat else 'group="3" rgba="1 .5 0 .3"'
        return (f'<geom type="box" pos="{m(v(mid, y))}" xyaxes="{f(v(d))} 0 1 0" size="{m([np.linalg.norm(q1-q0)/2, w/2, t/2])}" '
                f'mass=".02" friction=".15 .005 .0001" {look} {bits}/>')
    lip = slab(c["lip"], base, 7.0, .12, nshift=-.06, mat="clear")
    s += slab(base, b, 5.0, .12, nshift=-.06)
    for sy in (1, -1):
        s += slab(base, b - u * 1.0, .1, 2.6, sy * 3.75, 1.2, "clear")
    for y in (1.75, -1.75):
        s += channel(v(a, y), v(b, y), [0, 1, 0], .5, .5)
    s += chain(v(a - n * .45), v(b - n * .45), 2.4)
    for i in range(HOOKS):
        s += (f'<body name="{p}_hook{i}">'
              f'<joint name="{p}_hx{i}" type="slide" axis="1 0 0"/><joint name="{p}_hz{i}" type="slide" axis="0 0 1"/>'
              f'<joint name="{p}_hr{i}" type="hinge" axis="0 1 0" armature="1e-4"/>'
              + "".join(f'<geom type="capsule" fromto="{m(v(-n*.9, y))} {m(v(n*TIP + u*LEAN, y))}" size="{.18*IN:.5g}" '
                        f'mass=".025" material="red" friction=".4 .005 .0001" group="2" {bits}/>' for y in (-.6, .6))
              + "</body>")
    if "stow" in c:                                # conveyor, hooks and top rollers all ride on one pivot
        s = (f'<body name="{p}_tilt"><joint name="{p}_tilt" axis="0 1 0" pos="{m(v(base))}" range="{c["stow"]:.4g} .02" '
             f'damping="1.5" armature=".02"/><geom type="sphere" size=".005" mass=".25" pos="{m(v((base+b)/2))}" group="3" '
             f'contype="0" conaffinity="0"/>{s}{on_top}</body>')
    return lip + s


def actuators(p):
    s = ""
    if "stow" in CONV[p]:
        s += (f'<position name="{p}_tilt" joint="{p}_tilt" kp="150" kv="6" forcerange="-20 20"/>'
              f'<position name="{p}_flip" joint="{p}_flip" kp="800" kv="8" forcerange="-60 60"/>')
    for i in range(HOOKS):
        for ax in "xz":
            s += (f'<position name="{p}_h{ax}{i}" joint="{p}_h{ax}{i}" kp="4000" kv="28" forcerange="-40 40"/>')
        s += f'<position name="{p}_hr{i}" joint="{p}_hr{i}" kp="30" kv=".15"/>'
    return s


def clamps(p, goals):
    x, z, tilt = CONV[p]["goal"]
    q = [np.cos(tilt/2), 0, np.sin(tilt/2), 0]
    return "".join(f'<weld name="{p}_clamp{g}" body1="{p}" body2="goal{g}" active="false" '
                   f'relpose="{m([x, 0, z])} {f(q)}" solref=".01 1"/>' for g in goals)


class Conveyor:
    def __init__(self, model, data, p):
        self.m, self.d, self.p, self.c, self.s = model, data, p, CONV[p], 0.0
        self.lag, self.stuck, self.back, self.jams = 0.0, 0.0, 0.0, 0
        self.write(teleport=True)

    def targets(self):
        N = loop_length(self.c)
        return [(loop(self.c, self.s + i * N / HOOKS), (self.s + i * N / HOOKS) // N) for i in range(HOOKS)]

    def write(self, teleport=False):
        self.lag = 0.0
        for i, ((q, ang), turns) in enumerate(self.targets()):
            for ax, val in (("x", q[0] * IN), ("z", q[1] * IN), ("r", -(ang + 2*np.pi*turns))):
                j = f"{self.p}_h{ax}{i}"
                if teleport:
                    self.d.joint(j).qpos[0] = val
                elif ax != "r":
                    self.lag = max(self.lag, abs(val - self.d.joint(j).qpos[0]))
                self.d.actuator(j).ctrl[0] = val

    def step(self, on=1.0):
        """Advance the chain. If it stalls for 0.15 s it reverses for 0.35 s, the usual anti-jam routine."""
        dt = self.m.opt.timestep
        # The chain is one loop: if any hook falls behind, the whole chain waits for it.
        slow = np.clip(1.6 - self.lag / (.35 * IN), 0, 1)
        if self.back > 0:
            self.back -= dt; v = -.7
        else:
            v = on * slow
            self.stuck = self.stuck + dt if on > 0 and slow < .15 else 0.0
            if self.stuck > .15:
                self.stuck, self.back = 0.0, .35; self.jams += 1
        self.s += v * self.c["speed"] * dt
        self.write()

    def try_clamp(self, goals=range(5)):
        x, z, _ = self.c["goal"]
        R = self.d.body(self.p).xmat.reshape(3, 3)
        for g in goals:
            i = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_EQUALITY, f"{self.p}_clamp{g}")
            if i < 0 or self.d.eq_active[i]:
                continue
            q = R.T @ (self.d.body(f"goal{g}").xpos - self.d.body(self.p).xpos) / IN
            if abs(q[0] - x) < .8 and abs(q[1]) < .8 and abs(q[2]) < 1:
                self.d.eq_active[i] = 1
                return g
        return None


def intake_busy(data, p, rings):
    """True while a ring is in the mouth of the intake and not yet carried up. A driver would slow down here."""
    b = data.body(p); R = b.xmat.reshape(3, 3); x0 = CONV[p]["base"][0]
    for i in rings:
        q = R.T @ (data.body(f"ring{i}").xpos - b.xpos) / IN
        if x0 - 3 < q[0] < x0 + 5.6 and abs(q[1]) < 5 and q[2] < 5:
            return True
    return False


class Collector:
    """Driving routine for picking up rings: slow at each ring, and if one is stuck for `patience` seconds,
    spin the intake out and back off for 0.45 s, then try again."""
    def __init__(self, data, p, rings, cruise=.5, creep=.12, patience=6.0):
        self.d, self.p, self.r = data, p, rings
        self.cruise, self.creep, self.patience = cruise, creep, patience
        self.busy = self.back = 0.0; self.retries = 0

    def step(self, dt):
        """Returns (drive speed, intake speed)."""
        if self.back > 0:
            self.back -= dt; return -.35, -14
        if not intake_busy(self.d, self.p, self.r):
            self.busy = 0.0; return self.cruise, 18
        self.busy += dt
        if self.busy > self.patience:
            self.busy, self.back = 0.0, .45; self.retries += 1
        return self.creep, 18


def scored(data, goal, rings):
    """Rings that encircle the goal's stake, lowest first. Read from the physics state, never set by hand."""
    g = data.body(f"goal{goal}"); R = g.xmat.reshape(3, 3); out = []
    for i in rings:
        q = R.T @ (data.body(f"ring{i}").xpos - g.xpos) / IN
        flat = abs(R[:, 2] @ data.body(f"ring{i}").xmat.reshape(3, 3)[:, 2])
        if np.hypot(q[0], q[1]) < 1.6 and 1.5 < q[2] < 14.5 and flat > .6:
            out.append((q[2], i))
    return [i for _, i in sorted(out)]
