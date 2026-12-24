"""Builds the MuJoCo scenes: python build.py"""
import os
import mujoco
from parts import *
from field import HEAD, field
from robots import ROBOTS, actuators
import conveyor


def scene(name, robots, with_field=True, rings=True, extra="", goals=None, layout={}):
    """robots: list of (key, collision set, position in inches, yaw in radians)."""
    ground = field(rings, **layout) if with_field else (f'<geom name="floor" type="plane" size="6 6 .1" material="tiles" '
                                              f'friction="1 .005 .0001" {FIELD_BITS}/>')
    s = HEAD % name + ground
    s += extra
    goals = range(5) if with_field and goals is None else goals or ()
    for k, b, pos, yaw in robots:
        s += ROBOTS[k]["make"](k, BITS[b], pos, yaw)
    s += "</worldbody><actuator>" + "".join(actuators(k) for k, *_ in robots) + "</actuator>"
    s += "<equality>" + "".join(conveyor.clamps(k, goals) for k, *_ in robots if k in conveyor.CONV) + "</equality></mujoco>"
    if "tmp" in name:                              # parallel tests: build in memory, leave no file behind
        assets = {q: open(f"assets/{q}", "rb").read() for q in os.listdir("assets")}
        return mujoco.MjModel.from_xml_string(s.replace('meshdir="assets" texturedir="assets" ', ""), assets)
    with open(f"{name}.xml", "w") as fh:
        fh.write(s)
    return mujoco.MjModel.from_xml_path(f"{name}.xml")


def all_scenes():
    out = {f"robot_{k}": scene(f"robot_{k}", [(k, "A", (0, 0, 0), 0)], False) for k in ROBOTS}
    out["field_worlds"] = scene("field_worlds", [("big", "A", (-58, 0, 0), 0), ("small", "B", (-58, -36, 0), 0)])
    out["field_gearx"] = scene("field_gearx", [("gearx", "A", (-58, 0, 0), 0)])
    return out


if __name__ == "__main__":
    for n, md in all_scenes().items():
        print(f"{n:14s} bodies {md.nbody:4d}  dof {md.nv:4d}  geoms {md.ngeom:5d}")
