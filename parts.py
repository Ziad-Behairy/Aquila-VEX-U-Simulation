"""VEX parts as MuJoCo XML. All lengths are inches here and metres in the XML."""
import numpy as np

IN = 0.0254
STEEL = "alu"
# Collision bits: a robot never hits itself, but hits the field and the other robot.
BITS = {"A": 'contype="1" conaffinity="6"', "B": 'contype="4" conaffinity="3"'}
FIELD_BITS = 'contype="2" conaffinity="7"'
VIS = 'contype="0" conaffinity="0" group="2" mass="0"'


def f(v):
    return " ".join(f"{x:.5g}" for x in np.atleast_1d(v))


def m(v):
    return f(np.asarray(v, float) * IN)


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def plate(c, x, y, L, W, t=0.06, mat=STEEL):
    """Thin sheet centred at c, L along x, W along y. Its face normal is local z so holes map flat."""
    return (f'<geom type="box" pos="{m(c)}" xyaxes="{f(x)} {f(y)}" size="{m([L/2, W/2, t/2])}" '
            f'material="{mat}" {VIS}/>')


def channel(p0, p1, side, w=1.0, flange=0.5):
    """C-channel from p0 to p1. `side` is the direction of the web width."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    x = unit(p1 - p0)
    s = unit(np.asarray(side, float) - np.dot(side, x) * x)
    n, c, L = np.cross(x, s), (p0 + p1) / 2, np.linalg.norm(p1 - p0)
    return (plate(c, x, s, L, w) + plate(c + s * w / 2 + n * flange / 2, x, n, L, flange)
            + plate(c - s * w / 2 + n * flange / 2, x, n, L, flange))


def rod(p0, p1, r=0.0625, mat="shaft"):
    return f'<geom type="cylinder" fromto="{m(p0)} {m(p1)}" size="{r*IN:.5g}" material="{mat}" {VIS}/>'


def box(c, size, mat="black", rot=""):
    return f'<geom type="box" pos="{m(c)}" size="{m(np.asarray(size)/2)}" material="{mat}" {rot} {VIS}/>'


def gear(c, teeth):
    """Spur gear with its axis along y. VEX gears are 24 pitch, so diameter = teeth / 24."""
    return f'<geom type="mesh" mesh="gear{teeth}" pos="{m(c)}" material="red" {VIS}/>'


def hull(c, size, bits, mass, rot=""):
    """Invisible collision and mass box."""
    return (f'<geom type="box" pos="{m(c)}" size="{m(np.asarray(size)/2)}" mass="{mass}" group="3" '
            f'rgba="1 0 0 .3" friction=".4 .005 .0001" {rot} {bits}/>')


def chain(p0, p1, width, pitch=0.5):
    """Ladder of chain plates between two points, seen on both conveyor robots."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    x, L = unit(p1 - p0), np.linalg.norm(p1 - p0)
    n = np.cross(x, [0, 1, 0])
    out = ""
    for i in range(int(L / pitch)):
        for off in (0.35, -0.35):
            out += plate(p0 + x * (i + .5) * pitch + n * off, x, [0, 1, 0], pitch * .8, width, .12, "chain")
    return out


def omni(name, c, bits, d=4.0, rows=2, n=10):
    """Omni wheel with real free-spinning rollers, so sideways sliding comes from the geometry."""
    rr = 0.36
    R = d / 2 - rr
    s = (f'<body name="{name}" pos="{m(c)}"><joint name="{name}" axis="0 1 0" damping=".002" armature=".0004"/>'
         f'<geom type="cylinder" zaxis="0 1 0" size="{m([R-.2, .45])}" material="black" mass=".10" '
         f'contype="0" conaffinity="0" group="2"/>')
    for k in range(rows):
        for i in range(n):
            a = 2 * np.pi * (i + k * .5) / n
            p = [R * np.cos(a), (k - (rows - 1) / 2) * .55, R * np.sin(a)]
            t = [-np.sin(a), 0, np.cos(a)]
            half = np.pi * R / n * .62
            s += (f'<body pos="{m(p)}"><joint axis="{f(t)}" damping="1e-6" armature="1e-7"/>'
                  f'<geom type="ellipsoid" zaxis="{f(t)}" size="{m([rr, rr, half*1.9])}" mass=".003" '
                  f'material="roller" friction="1.0 .005 .0001" {bits}/></body>')
    return s + "</body>"


def traction(name, c, bits, d=4.0, w=0.9):
    return (f'<body name="{name}" pos="{m(c)}"><joint name="{name}" axis="0 1 0" damping=".002" armature=".0004"/>'
            f'<geom type="cylinder" zaxis="0 1 0" size="{m([d/2, w/2])}" material="tyre" mass=".12" '
            f'friction="1.0 .005 .0001" {bits}/>'
            f'<geom type="cylinder" zaxis="0 1 0" size="{m([d/2*.72, w/2+.02])}" material="black" {VIS}/></body>')


def flex_roller(name, c, ys, bits, d=4.0, w=0.9, gears=(), lift=0, flip=None, funnel=None):
    """Shaft with compliant intake wheels, spinning about y. `lift` lets it ride up over a ring on a spring."""
    ride = (f'<joint name="{name}_ride" type="slide" axis="0 0 1" range="0 {lift*IN:.5g}" stiffness="50" '
            f'springref="{-2*IN:.5g}" damping="4"/>') if lift else ""
    spin = f'<joint name="{name}" axis="0 1 0" damping=".002" armature=".0004"/>'
    tail = "</body>"
    if flip:                                       # fold-out arms on a carrier body; `flip` is the pivot relative to the shaft
        arms = "".join(channel([flip[0], sy*3.9, flip[2]], [0, sy*3.9, 0], [0, 0, 1], .5, .3) for sy in (1, -1))
        if funnel:                                 # flared side plates that centre a ring: inner and outer (x, y), then z range
            (x0, y0), (x1, y1), (z0, z1) = funnel
            for sy in (1, -1):
                e = unit([x1 - x0, sy * (y1 - y0), 0])
                arms += (f'<geom type="box" pos="{m([(x0+x1)/2, sy*(y0+y1)/2, (z0+z1)/2])}" xyaxes="{f(e)} 0 0 1" '
                         f'size="{m([np.hypot(x1-x0, y1-y0)/2, (z1-z0)/2, .06])}" material="clear" group="2" mass=".03" '
                         f'friction=".15 .005 .0001" {bits}/>')
        s = (f'<body name="{name}_arms" pos="{m(c)}"><joint name="{name.split("_")[0]}_flip" axis="0 1 0" pos="{m(flip)}" '
             f'range="-2.5 0" damping=".05" armature=".002"/>{ride}<geom type="sphere" size=".004" mass=".12" group="3" '
             f'contype="0" conaffinity="0"/>{arms}<body name="{name}">{spin}')
        tail += "</body>"
    else:
        s = f'<body name="{name}" pos="{m(c)}">{ride}{spin}'
    s += rod([0, min(ys) - 1.2, 0], [0, max(ys) + 1.2, 0])
    for y in ys:
        s += (f'<geom type="cylinder" zaxis="0 1 0" pos="{m([0, y, 0])}" size="{m([d/2, w/2])}" material="flex" '
              f'mass=".08" friction="1.2 .005 .0001" solref=".03 1" {bits}/>'
              f'<geom type="cylinder" zaxis="0 1 0" pos="{m([0, y, 0])}" size="{m([.0875*d, w/2+.03])}" material="black" {VIS}/>')
        for k in range(8):
            a = k * np.pi / 4
            s += (f'<geom type="cylinder" zaxis="0 1 0" pos="{m([.3*d*np.cos(a), y, .3*d*np.sin(a)])}" '
                  f'size="{m([.082*d, w/2+.02])}" material="dark" {VIS}/>')
    for y, t in gears:
        s += gear([0, y, 0], t)
    return s + tail


def motor(c, rot=""):
    """V5 11 W motor body, 2.26 x 2.82 x 1.30 in."""
    return box(c, [2.82, 1.3, 2.26], "black", rot)
