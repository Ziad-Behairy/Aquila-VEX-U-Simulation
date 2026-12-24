"""The three Aquila ZC robots, rebuilt from photos. Inches, x forward, y left, z up, origin on the floor.

Every size marked EST was read off a photo by scale and is not a measurement of the real robot.
"""
import numpy as np
from parts import *
import conveyor


def frame(L, W, z, w=1.0):
    """Double-rail drive base: outer and inner rail each side, cross members at the rear and middle."""
    s = ""
    for sy in (1, -1):
        for y in (W / 2 - .25, W / 2 - 3.0):
            s += channel([-L/2, sy*y, z], [L/2, sy*y, z], [0, 0, 1], w)
    s += channel([-L/2 + .5, -W/2, z + .6], [-L/2 + .5, W/2, z + .6], [1, 0, 0], w)
    return s


def drive(p, bits, base, track, r=2.0, rear="omni"):
    s = ""
    for side, sy in (("L", 1), ("R", -1)):
        c = lambda x: [x, sy * track / 2, r]
        s += omni(f"{p}_F{side}", c(base/2), bits)
        s += (omni if rear == "omni" else traction)(f"{p}_B{side}", c(-base/2), bits)
    return s


def worlds_big(p="big", bits=BITS["A"], pos=(0, 0, 0), yaw=0):
    """Large robot shown at the 2025 World Championship, Dallas."""
    L, W, Z = 17.5, 15.3, 2.4                               # L EST, W and heights scaled from 4 in wheels
    s = frame(L, W, Z)
    hub = W / 2 - 1.6
    for sy in (1, -1):
        s += gear([L/2-4.0, sy*(hub-.95), 2.0], 60)
        s += channel([-1.5, sy*(W/2-.6), 3], [-1.5, sy*(W/2-.6), 16], [1, 0, 0])            # outer posts
        s += channel([-7.0, sy*4.6, 3], [0.2, sy*4.9, 15.9], [1, 0, 0])                     # slanted arm towers
        s += rod([-1.5, sy*(W/2-.6), 13.5], [3.8, sy*(W/2-1.0), 4.2], .09)                  # piston links
        s += box([1.5, sy*(W/2+.8), 3.2], [13, 1.3, 3.6], "skirt")                          # red side skirts
        s += channel([L/2-.6, sy*4.4, 1.2], [L/2-.6, sy*(W/2), 1.2], [1, 0, 0])
        s += motor([-4.2, sy*3.3, 5.0])
    s += conveyor.xml(p, bits)
    s += rod([-3.4, -4.6, 9], [-3.4, 4.6, 9]) + gear([-3.4, 1.5, 9], 84) + gear([-3.4, -1.5, 9], 84)
    s += (f'<geom type="cylinder" fromto="{m([-1.5, W/2+.75, 5.4])} {m([-1.5, W/2+.75, 13.2])}" '
          f'size="{.8*IN:.4g}" material="tank" {VIS}/>')
    s += box([-1.5, -W/2-.5, 8], [1.3, 1.2, 4.0], "black")                                    # brain
    s += box([5.0, 1.6-W/2, 5.2], [5.5, 1.8, 1.4], "black")                                  # battery
    s += hull([-5.8, 0, 1.1], [.4, 6, 1.4], bits, .2)                                        # goal pocket stop
    for sy in (1, -1):
        s += hull([0, sy*4.9, 3.0], [L-1, .9, 1.6], bits, 1.6)
        s += hull([0, sy*(W/2+.2), 3.0], [L, 1.4, 2.6], bits, .45)
        s += hull([-2.5, sy*(W/2-1.6), 9.5], [2.5, 2, 12], bits, .40)
    s += flex_roller(f"{p}_intake", [L/2-.6, 0, 2.7], [-2.6, 0, 2.6], bits, gears=[(-3.3, 60), (-.7, 60), (1.9, 60)], lift=3.4)
    # Ring arm: two channels, a cross bar and two clear plates that cradle one ring.
    A = 7.5
    a = (f'<body name="{p}_arm" pos="{m([0.2, 0, 15.7])}"><joint name="{p}_arm" axis="0 1 0" range="-2.4 0.6" '
         f'damping=".4" armature=".01"/>')
    for sy in (1, -1):
        a += channel([-1.2, sy*4.4, -1.2], [A, sy*4.4, 4.2], [0, 0, 1])
        a += gear([0, sy*3.6, 0], 84)
        a += plate([A-.3, sy*2.9, 5.4], unit([1, 0, .15]), [0, 1, 0], 4.2, 2.9, .1, "clear")
    a += channel([A-2.6, -6.7, 4.0], [A-2.6, 6.7, 4.0], [0, 0, 1], 1.5)
    a += box([0, 1.5, .1], [2.2, 2.8, 1.3], "black") + box([0, -1.5, .1], [2.2, 2.8, 1.3], "black")
    a += rod([0, -5.4, 0], [0, 5.4, 0], .125)
    a += hull([A-1.5, 0, 4.5], [5, 9, 1.2], bits, .45) + hull([0, 0, 0], [2, 9, 1.6], bits, .5) + "</body>"
    return body(p, pos, yaw, s + a + drive(p, bits, 9.0, 2*hub))


def worlds_small(p="small", bits=BITS["B"], pos=(0, 0, 0), yaw=0):
    """Small robot shown at the 2025 World Championship, Dallas."""
    L, W, Z = 14.0, 13.9, 2.2                               # L EST
    s = frame(L, W, Z)
    hub = W / 2 - 1.6
    for sy in (1, -1):
        s += gear([4.5, sy*(hub-.95), 2.0], 60)
        s += channel([1.0, sy*3.6, 2.6], [1.0, sy*3.6, 10.2], [1, 0, 0])
        s += channel([-3.5, sy*3.6, 2.6], [-3.5, sy*3.6, 11.5], [1, 0, 0])
        s += channel([L/2-.6, sy*4.2, 1.0], [L/2-.6, sy*(W/2), 1.0], [1, 0, 0])
        s += plate([1.0, sy*(W/2+.1), 5.0], [1, 0, 0], [0, 0, 1], 5, 2.6, .5, "skirt")       # number plates
        s += channel([5.0, sy*1.4, 4.4], [-1.8, sy*1.4, 11.6], [0, 1, 0], .5, .5)
        s += motor([-1.5, sy*3.0, 4.6])
    s += channel([1.8, -4.9, 6.6], [1.8, 4.9, 6.6], [1, 0, 0])
    s += chain([4.8, 0, 4.6], [-1.8, 0, 11.6], 1.8)
    s += box([-4.8, -3.0, 7.4], [1.6, 4.2, 3.0], "black") + box([-4.8, 1.8, 4.6], [1.8, 5.5, 1.4], "black")
    s += hull([-.5, 0, 2.8], [L-2.5, W-7.0, 1.6], bits, 2.6)
    for sy in (1, -1):
        s += hull([0, sy*(W/2-.1), 2.8], [L, .8, 2.0], bits, .3)
    s += hull([-2, 0, 7.5], [4, 7, 7], bits, .7)
    s += flex_roller(f"{p}_intake", [5.6, 0, 3.0], [-2.25, 2.25], bits, gears=[(-3.0, 60), (3.0, 60)])
    s += flex_roller(f"{p}_top", [-1.8, 0, 11.7], [-2.05, 2.05], bits, gears=[(-1.35, 60), (1.35, 60)])
    return body(p, pos, yaw, s + drive(p, bits, 8.0, 2*hub))


FUNNEL = ((-1.2, 3.7), (2.2, 5.6), (-2.4, -.5))     # relative to the intake shaft


ROLL = (1.0, .6, 1.25)      # top roller: distance down from the chain end, depth below the ramp, diameter


def worlds_small_v2(p="small2", bits=BITS["B"], pos=(0, 0, 0), yaw=0):
    """2026 improvement of the small robot. Same drive and parts as `small`, with four design changes:
    a pivoting conveyor that rises above the stake, a fold-out floating intake, an open rear pocket for the
    goal, and a hook chain. It starts folded inside the 15 in cube."""
    L, W, Z = 14.0, 14.6, 2.2
    s = ""
    hub = W / 2 - 1.6
    for sy in (1, -1):
        s += channel([-L/2, sy*(W/2-.25), Z], [L/2, sy*(W/2-.25), Z], [0, 0, 1])
        s += channel([-2.0, sy*4.75, 3.1], [L/2, sy*4.75, 3.1], [0, 0, 1])
        s += gear([4.0, sy*(hub-.95), 2.0], 60)
        s += channel([-.4, sy*4.75, 3.2], [-.4, sy*4.75, 11.0], [1, 0, 0])                   # posts that hold the cylinders
        s += rod([-.4, sy*4.5, 6.0], [1.2, sy*4.0, 8.6], .16)
        s += plate([1.0, sy*(W/2+.02), 5.0], [1, 0, 0], [0, 0, 1], 5, 2.6, .1, "skirt")
        s += channel([L/2-.6, sy*4.6, 1.0], [L/2-.6, sy*(W/2-.1), 1.0], [1, 0, 0])
        s += hull([0, sy*(W/2-.3), 2.6], [L, .6, 1.8], bits, .45) + hull([2.5, sy*4.95, 3.2], [8.5, .5, 1.4], bits, .75)
        s += hull([-.4, sy*4.75, 7], [1, .6, 7], bits, .25)
    s += channel([-.4, -W/2, 3.6], [-.4, W/2, 3.6], [1, 0, 0]) + hull([-.4, 0, 3.6], [1, 9, .6], bits, .3)
    s += hull([conveyor.CONV[p]["goal"][0] + 4.8, 0, 1.3], [.3, 5, 1.0], bits, .1)                                      # goal pocket stop
    s += box([.7, 0, 5.0], [1.1, 5.4, 1.5], "black") + hull([.7, 0, 5.0], [1.1, 5.4, 1.5], bits, .5)
    a, u, n, CL = conveyor.axes(conveyor.CONV[p]); q = a + u * (CL - ROLL[0]) - n * ROLL[1]
    top = flex_roller(f"{p}_top", [q[0], 0, q[1]], [-2.05, 2.05], bits, d=ROLL[2])
    s += conveyor.xml(p, bits, top)
    s += flex_roller(f"{p}_intake", [8.15, 0, 2.7], [-2.6, 0, 2.6], bits, gears=[(-3.3, 36), (3.3, 36)], lift=3.4,
                     flip=[-3.15, 0, 2.8], funnel=FUNNEL)
    return body(p, pos, yaw, s + drive(p, bits, 8.0, 2*hub))


def gear_x(p="gearx", bits=BITS["A"], pos=(0, 0, 0), yaw=0):
    """Gear-X as built for the Egyptian national event. Hole counts give the length and gear centres."""
    L, W, Z = 15.0, 15.0, 2.0                               # L = 30 holes. W EST
    BASE = 9.0                                              # 5 + 3 + 4 + 6 holes between shafts
    s = frame(L, W, Z)
    s += channel([L/2-.5, -W/2, Z+.6], [L/2-.5, W/2, Z+.6], [1, 0, 0])
    hub = W / 2 - 1.6
    for sy in (1, -1):
        x = BASE / 2
        for dx, t in ((0, 84), (-2.5, 36), (-1.5, 36), (-2.0, 60), (-3.0, 84)):
            x += dx
            s += gear([x, sy*(hub-.8), 2.0], t)
        y = sy * 3.9
        s += channel([-2.5, y, 2.4], [-2.5, y, 10.6], [1, 0, 0])                             # climber tower
        for z, t in ((3.0, 36), (5.0, 60), (7.0, 36)):
            s += gear([-2.5, y+sy*.8, z], t)
        s += channel([.8, sy*2.6, 2.4], [.8, sy*2.6, 9.4], [1, 0, 0])                        # arm tower
        s += plate([2.2, sy*4.6, 4.2], [1, 0, 0], [0, 0, 1], 5, 2.6, .3, "red")              # number plate
        s += motor([1.6, sy*5.2, 5.2]) + motor([-3.6, sy*2.4, 5.4])
    s += box([-6.0, 0, 5.6], [1.3, 5.2, 4.0], "black") + box([-6.6, 4.5, 3.6], [1.4, 5, 1.6], "black")
    s += hull([0, 0, 2.6], [L-1, W-7.5, 1.4], bits, 2.7)
    for sy in (1, -1):
        s += hull([0, sy*(W/2-.2), 2.2], [L, .7, 1.4], bits, .4)
    s += hull([-1, 0, 6.5], [6, 8, 6], bits, .9)
    H = 12.5                                                # post length EST
    c = (f'<body name="{p}_climb" pos="{m([-2.5, 0, 9.5])}"><joint name="{p}_climb" axis="0 1 0" range="-.3 2.2" '
         f'damping=".5" armature=".02"/>')
    for sy in (1, -1):
        c += gear([0, sy*4.7, 0], 84) + channel([0, sy*5.3, -.8], [0, sy*5.3, H], [0, 1, 0])
        c += channel([-.8, sy*5.9, H*.62], [4.6, sy*5.9, H*.62], [0, 0, 1])                  # hooks
        c += hull([0, sy*5.3, H/2], [.6, 1, H], bits, .18) + hull([2, sy*5.9, H*.62], [5, .6, 1], bits, .05)
    c += rod([0, -5.6, 0], [0, 5.6, 0], .125) + "</body>"
    # Ring arm: shoulder at the top gears, elbow at the front of the base, wrist at the gripper.
    a = (f'<body name="{p}_shoulder" pos="{m([.8, 0, 8.4])}"><joint name="{p}_shoulder" axis="0 1 0" range="-1.6 .5" '
         f'damping=".3" armature=".01"/>' + gear([0, 1.7, 0], 84) + gear([0, -1.7, 0], 84) + gear([0, .5, 0], 60)
         + rod([0, -2.6, 0], [0, 2.6, 0], .125))
    for sy in (1, -1):
        a += channel([0, sy*1.1, 0], [5.0, sy*1.1, -4.8], [0, 1, 0], .5)
    a += chain([0, .5, .9], [5.0, .5, -3.9], .5, .4) + hull([2.5, 0, -2.4], [6, 2, 1], bits, .3, 'euler="0 .765 0"')
    a += (f'<body name="{p}_elbow" pos="{m([5.0, 0, -4.8])}"><joint name="{p}_elbow" axis="0 1 0" range="-2.2 .5" '
          f'damping=".2" armature=".01"/>' + channel([-.5, 0, 0], [11.5, 0, 0], [0, 1, 0]) + gear([0, .8, 0], 36)
          + chain([0, .9, 0], [11, .9, 0], .4, .4) + hull([5.5, 0, 0], [11, 1, .8], bits, .25))
    a += (f'<body name="{p}_wrist" pos="{m([11.0, 0, 0])}"><joint name="{p}_wrist" axis="0 1 0" range="-1.6 1.6" '
          f'damping=".1" armature=".005"/>' + gear([0, .9, 0], 36) + gear([0, -.9, 0], 36))
    for sy in (1, -1):
        a += channel([-1.2, sy*1.7, 0], [4.0, sy*1.7, 0], [0, 0, 1])
        a += plate([5.0, sy*1.7, 0], [1, 0, 0], [0, 0, 1], 3.0, 1.0)
        for x in (1.0, 2.0, 3.0):
            a += rod([x, sy*1.7, -.4], [x, sy*1.7, -2.4], .09)
    a += rod([6.3, -1.8, 0], [6.3, 1.8, 0], .09) + hull([2.5, 0, .3], [7, 4, .5], bits, .18) + "</body></body></body>"
    return body(p, pos, yaw, s + c + a + drive(p, bits, BASE, 2*hub, rear="traction"))


def body(p, pos, yaw, inner):
    x, y, z = pos
    return (f'<body name="{p}" pos="{m([x, y, z + .05])}" euler="0 0 {yaw:.5g}"><freejoint name="{p}"/>'
            f'<site name="{p}" size=".005" rgba="0 0 0 0"/>{inner}</body>')


ROBOTS = {
    "big": dict(make=worlds_big, joints=["big_intake", "big_arm"], label="Worlds 2025, large robot"),
    "small": dict(make=worlds_small, joints=["small_intake", "small_top"], label="Worlds 2025, small robot"),
    "small2": dict(make=worlds_small_v2, joints=["small2_intake", "small2_top"], label="Small robot, 2026 improvement"),
    "gearx": dict(make=gear_x, joints=["gearx_climb", "gearx_shoulder", "gearx_elbow", "gearx_wrist"],
                  label="Gear-X, Egypt national event"),
}
SPIN = {"big_intake", "small_intake", "small_top", "small2_intake", "small2_top"}


def actuators(p):
    s = conveyor.actuators(p) if p in conveyor.CONV else ""
    s += "".join(f'<motor name="{p}_{w}" joint="{p}_{w}" ctrllimited="false"/>' for w in ("FL", "BL", "FR", "BR"))
    for j in ROBOTS[p]["joints"]:
        s += (f'<velocity name="{j}" joint="{j}" kv=".05" forcerange="-1.05 1.05"/>' if j in SPIN
              else f'<position name="{j}" joint="{j}" kp="25" kv="2" forcerange="-5 5"/>')
    return s
