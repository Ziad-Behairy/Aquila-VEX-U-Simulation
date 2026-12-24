"""One robot, one clamped goal, a line of rings on the floor."""
import os, sys, json, numpy as np, mujoco
from parts import *
from build import scene
from field import goal, ring
from drive import Drive
from render import settle, shot
from conveyor import Conveyor, scored, Collector, CONV


TOP_SPIN = -9     # rad/s, top rollers of the improved small robot


def make(key, offsets, spacing=16, tmp=False):
    gx = CONV[key]["goal"][0]
    extra = goal(0, gx, 0) + "".join(ring(i, 22 + spacing * i, y, 1.02, "red") for i, y in enumerate(offsets))
    return scene(f"out/tmp_{key}_{os.getpid()}" if tmp else f"test_{key}", [(key, "A", (0, 0, 0), 0)], False, extra=extra, goals=[0])


def run(key, offsets, T, speed=.5, frame=None, phase=0.0, tmp=False, careful=False):
    md = make(key, offsets, tmp=tmp); d = mujoco.MjData(md); cv = Conveyor(md, d, key)
    cv.s = phase; cv.write(teleport=True)
    mujoco.mj_forward(md, d); settle(md, d, .3)
    assert cv.try_clamp([0]) == 0, "goal not in the pocket"
    dr = Drive(md, d, key, 3/5)
    col = Collector(d, key, range(len(offsets)), speed)
    for i in range(int(T / md.opt.timestep)):
        a = np.arctan2(*d.body(key).xmat.reshape(3, 3)[[1, 0], 0]) + 2 * d.body(key).xpos[1]
        v, w = col.step(md.opt.timestep) if careful else (speed, 18)
        dr.step(v + a, v - a)
        if i % 50 == 0: full = len(scored(d, 0, range(len(offsets)))) == 6      # stake is full: stop the chain
        cv.step(0 if full else 1)
        d.actuator(f"{key}_intake").ctrl[0] = w
        if key == "small2": d.actuator("small2_top").ctrl[0] = TOP_SPIN
        mujoco.mj_step(md, d)
        if frame: frame(i, md, d)
    return cv, d, scored(d, 0, range(len(offsets)))


def trial(a):
    key, spread, seed, careful = a
    r = np.random.default_rng(1000 + seed); off = r.uniform(-spread, spread, 6)      # seeds not used for tuning
    cv, d, s = run(key, off, 30, .5, phase=r.uniform(0, 40), tmp=True, careful=careful)
    x = d.body(key); R = x.xmat.reshape(3, 3)
    where = [(R.T @ (d.body(f"ring{i}").xpos - x.xpos) / IN).round(1).tolist() for i in range(6) if i not in s]
    return dict(key=key, spread=spread, careful=careful, seed=seed, scored=len(s), jams=cv.jams, missed=where)


if __name__ == "__main__":
    from multiprocessing import Pool
    key, n = sys.argv[1], int(sys.argv[2])
    cases = [(c, sp) for c in (False, True) for sp in (0.5, 1.5, 2.5)]
    with Pool(max(1, os.cpu_count() - 2)) as p:
        res = p.map(trial, [(key, sp, k, c) for c, sp in cases for k in range(n)], chunksize=1)
    for c, sp in cases:
        q = [r for r in res if r["spread"] == sp and r["careful"] == c]
        print(f"{key} {'full routine      ' if c else 'constant speed   '} offset +-{sp} in: "
              f"{sum(r['scored'] for r in q)}/{6*len(q)} rings, per run {[r['scored'] for r in q]}, jams {sum(r['jams'] for r in q)}")
    json.dump(res, open(f"out/ring_results_{key}.json", "w"), indent=1)
