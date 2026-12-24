"""Size and logic checks for every robot: python check_design.py"""
import mujoco, numpy as np
from parts import IN
from render import settle, HOME
from robots import ROBOTS
from conveyor import CONV


def extent(md, d, root):
    """Bounding box in inches of everything on the robot, from mesh, box, capsule and cylinder corners."""
    lo, hi = np.full(3, 9e9), np.full(3, -9e9)
    for g in range(md.ngeom):
        if md.body_rootid[md.geom_bodyid[g]] != md.body(root).id or md.geom_group[g] == 3:
            continue
        c, h = md.geom_aabb[g, :3], md.geom_aabb[g, 3:]
        R = d.geom_xmat[g].reshape(3, 3); p = d.geom_xpos[g] + R @ c; e = np.abs(R) @ h
        lo, hi = np.minimum(lo, p - e), np.maximum(hi, p + e)
    return (hi - lo) / IN, hi[2] / IN


if __name__ == "__main__":
    LIMIT = {"big": 24, "small": 15, "small2": 15, "gearx": 24}
    for k in ROBOTS:
        md = mujoco.MjModel.from_xml_path(f"robot_{k}.xml"); d = mujoco.MjData(md); settle(md, d, stowed=True)
        s, top = extent(md, d, k); com = d.subtree_com[md.body(k).id] / IN
        print(f"{k:6s} L x W x H = {s.round(1)} in, limit {LIMIT[k]}: {'OK' if (s <= LIMIT[k] + .05).all() else 'OVER'}; "
              f"centre of mass x {com[0]:.1f}, z {com[2]:.1f}"
              + (f"; conveyor top {CONV[k]['top'][1]:.1f} against a 14.5 in stake" if k in CONV else ""))
