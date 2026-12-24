"""VEX V5 High Stakes field. Official sizes are cited in MEASUREMENTS.md; EST marks the rest."""
import numpy as np
from parts import *

RUNG_TOPS = (18.16, 32.16, 46.16)      # official, game manual v2.0
RUNG_D = 2.03                          # 18.16 top minus 16.13 bottom of the first rung
LADDER_HALF = 24.0                     # EST: posts one tile from the centre


def ring(i, x, y, z, color, bits=FIELD_BITS):
    n, s = 12, f'<body name="ring{i}" pos="{m([x, y, z])}"><freejoint/>'
    for k in range(n):
        a, b = 2*np.pi*k/n, 2*np.pi*(k+1)/n
        s += (f'<geom type="capsule" fromto="{m([2.5*np.cos(a), 2.5*np.sin(a), 0])} {m([2.5*np.cos(b), 2.5*np.sin(b), 0])}" '
              f'size="{IN:.5g}" mass="{.25*.4536/n:.5g}" group="3" friction=".5 .005 .0001" {bits}/>')
    return s + f'<geom type="mesh" mesh="ring" material="ring_{color}" {VIS}/></body>'


def goal(i, x, y):
    return (f'<body name="goal{i}" pos="{m([x, y, .02])}"><freejoint/>'
            f'<geom type="mesh" mesh="goal" material="goal" {VIS}/>'
            f'<geom type="cylinder" pos="{m([0, 0, .9])}" size="{m([4.6, .9])}" mass=".80" group="3" '
            f'friction=".5 .005 .0001" {FIELD_BITS}/>'
            f'<geom type="capsule" fromto="{m([0, 0, 1.9])} {m([0, 0, 14.08])}" size="{m([.42])}" mass=".107" group="3" '
            f'priority="1" friction=".2 .005 .0001" {FIELD_BITS}/></body>')     # round tip; the soft barb is not modelled


def static(kind, a, b, r, mat):
    return f'<geom type="{kind}" fromto="{m(a)} {m(b)}" size="{r*IN:.5g}" material="{mat}" {FIELD_BITS}/>'


def field(rings=True, goals=((-48, 24), (-48, -24), (48, 24), (48, -24), (0, 48))):   # goal layout EST
    s = f'<geom name="floor" type="plane" size="1.83 1.83 .1" material="tiles" friction="1 .005 .0001" {FIELD_BITS}/>'
    s += f'<geom type="plane" pos="0 0 -.02" size="6 6 .1" material="hall" {VIS}/>'
    for x, y, sx, sy in ((72.5, 0, .5, 73), (-72.5, 0, .5, 73), (0, 72.5, 73, .5), (0, -72.5, 73, .5)):
        s += f'<geom type="box" pos="{m([x, y, 6])}" size="{m([sx, sy, 6])}" material="wall" {FIELD_BITS}/>'
        s += f'<geom type="box" pos="{m([x, y, 12.2])}" size="{m([sx+.1, sy+.1, .25])}" material="dark" {VIS}/>'
    P = [np.array([LADDER_HALF*c, LADDER_HALF*d, 0]) for c, d in ((1, 0), (0, 1), (-1, 0), (0, -1))]
    up = lambda p, z: p + [0, 0, z]
    for k, p in enumerate(P):
        s += static("cylinder", p, up(p, RUNG_TOPS[2]), 1.0, "dark")
        for z, mat in zip(RUNG_TOPS, ("dark", "steel", "goal")):
            s += static("capsule", up(p, z - RUNG_D/2), up(P[(k+1) % 4], z - RUNG_D/2), RUNG_D/2, mat)
    s += static("cylinder", up(P[1], RUNG_TOPS[2]), up(P[1], RUNG_TOPS[2] + 4), .42, "goal")   # High Stake, position EST
    for i, (x, y) in enumerate(goals):
        s += goal(i, x, y)
    if rings:
        i = 0
        for x in (-60, -36, 36, 60):                       # 48 rings, layout EST
            mid = 20 if abs(x) == 60 else 30
            for y in (-60, -48, -mid, mid, 48, 60):
                for z, c in ((1.02, "red" if x < 0 else "blue"), (3.05, "blue" if x < 0 else "red")):
                    s += ring(i, x, y, z, c); i += 1
    return s


HEAD = f"""<mujoco model="%s">
<compiler angle="radian" meshdir="assets" texturedir="assets" autolimits="true"/>
<option timestep=".002" integrator="implicitfast" cone="elliptic" impratio="5"/>
<visual><global offwidth="1920" offheight="1080" fovy="38"/><quality shadowsize="8192" offsamples="8"/>
<headlight ambient=".32 .32 .32" diffuse=".35 .35 .35" specular=".1 .1 .1"/><map znear=".01"/></visual>
<asset>
<mesh name="gear36" file="gear36.stl"/><mesh name="gear60" file="gear60.stl"/><mesh name="gear84" file="gear84.stl"/>
<mesh name="ring" file="ring.stl"/><mesh name="goal" file="goal.stl" inertia="shell"/>
<texture name="holes" type="2d" file="holes.png"/>
<texture name="tiles" type="2d" builtin="flat" rgb1=".60 .61 .63" mark="edge" markrgb=".42 .43 .45" width="256" height="256"/>
<texture name="sky" type="skybox" builtin="gradient" rgb1=".93 .94 .96" rgb2=".72 .75 .80" width="256" height="256"/>
<material name="alu" texture="holes" texuniform="true" texrepeat="{2/.0127:.4f} {2/.0127:.4f}" specular=".6" shininess=".6" reflectance=".05"/>
<material name="tiles" texture="tiles" texrepeat="6 6" specular="0"/>
<material name="hall" rgba=".30 .31 .34 1"/><material name="wall" rgba=".85 .88 .92 .28"/>
<material name="shaft" rgba=".75 .77 .8 1" specular=".8"/><material name="steel" rgba=".62 .64 .67 1"/>
<material name="black" rgba=".07 .07 .08 1" specular=".3"/><material name="dark" rgba=".13 .13 .14 1"/>
<material name="chain" rgba=".22 .22 .24 1"/><material name="red" rgba=".80 .07 .09 1" specular=".3"/>
<material name="skirt" rgba=".86 .16 .15 1"/><material name="flex" rgba=".80 .81 .83 1"/><material name="tyre" rgba=".62 .62 .60 1"/>
<material name="roller" rgba=".74 .74 .72 1"/><material name="tank" rgba=".80 .80 .78 1" specular=".9" shininess=".9"/>
<material name="clear" rgba=".85 .92 .97 .45" specular=".9"/><material name="goal" rgba=".82 .90 .10 1"/>
<material name="ring_red" rgba=".84 .10 .13 1" specular=".5"/><material name="ring_blue" rgba=".06 .42 .82 1" specular=".5"/>
</asset>
<worldbody>
<light pos="1.5 -2 4" dir="-.35 .45 -1" diffuse=".65 .65 .65" castshadow="true"/><light pos="-3 2 4" dir=".6 -.4 -1" diffuse=".25 .25 .25" castshadow="false"/>
"""
