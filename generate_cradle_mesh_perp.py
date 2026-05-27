#!/usr/bin/env python3
"""
generate_cradle_mesh_perp.py
Half-dome cradle — bowl axis PERPENDICULAR to flange z-axis (opening faces +x)

Same specs as generate_cradle_mesh.py:
  Ball:      AppleRound PSB5  Ø127 mm, radius 63.5 mm
  Interface: ISO 9409-1-50-4-M6
  Bowl:      inner R 64.5 mm, wall 5 mm, full hemisphere

Difference: bowl opens in +x instead of +z.
  The flange z-axis is the arm's tool axis.
  This cradle cups the ball from the side — useful for underarm / sidearm throws
  where the arm sweeps in the x-direction to launch the ball.

Geometry (flange frame: +z away from robot, +x perpendicular):
  Adapter plate  r=35 mm, z=0..10 mm            (same ISO interface)
  Horizontal arm r=10 mm, z=20 mm, x=0..-79.5 mm (runs UNDER the bowl)
  Vertical arm   r=10 mm, x=-79.5 mm, z=10..110 mm (runs up the BACK)
  Bowl           hemisphere, center (0, 0, 110 mm), opening faces +x
  Ball centre    (0, 0, 110 mm) = BALL_IN_FLANGE = (0, 0, 0.110)

Bracket geometry explained:
  Z_C = 110 mm so bowl bottom-in-z (at rim, x=0) is 110-69.5=40.5 mm.
  Horizontal arm top is at z=20+10=30 mm < 40.5 mm — clears bowl entirely.
  Vertical arm center at x=-(R_OUT+ARM_R)=-79.5 mm; inner face touches bowl apex.
  Bowl interior is completely unobstructed.

Run:
  python3 generate_cradle_mesh_perp.py
  → writes meshes/cradle_halfdome_perp.obj
"""

import numpy as np
import os

# ─── Dimensions (metres) ─────────────────────────────────────────────────────
R_BALL    = 0.0635
CLEARANCE = 0.0010
R_IN      = R_BALL + CLEARANCE        # 64.5 mm
WALL      = 0.0050
R_OUT     = R_IN + WALL               # 69.5 mm
PLATE_R   = 0.0350                    # adapter plate radius
PLATE_H   = 0.0100                    # adapter plate thickness
ARM_R     = 0.0100                    # bracket arm radius
Z_C       = 0.1100                    # 110 mm — bowl sphere centre

# L-bracket dimensions
Z_ARM     = PLATE_H + ARM_R           # 20 mm — horizontal arm z-centre
X_ARM     = -(R_OUT + ARM_R)          # -79.5 mm — vertical arm x-centre

N_THETA = 64
N_PHI   = 32
N_CYL   = 32   # circumferential divisions for cylinders

verts = []
faces = []

def v(x, y, z):
    verts.append((float(x), float(y), float(z)))
    return len(verts)

def f(*idx):
    faces.append(tuple(idx))

def cap_fan(centre_idx, ring, cw=False):
    n = len(ring)
    for i in range(n):
        j = (i + 1) % n
        if cw:
            f(centre_idx, ring[j], ring[i])
        else:
            f(centre_idx, ring[i], ring[j])

def band(lo, hi, flip=False):
    n = len(lo)
    for i in range(n):
        j = (i + 1) % n
        a, b, c, d = lo[i], lo[j], hi[j], hi[i]
        if flip:
            f(a, d, c, b)
        else:
            f(a, b, c, d)

def cylinder(x0, y0, z0, x1, y1, z1, r, n=N_CYL):
    """Closed cylinder between two centre points."""
    dx, dy, dz = x1-x0, y1-y0, z1-z0
    length = np.sqrt(dx**2 + dy**2 + dz**2)
    if length < 1e-9:
        return
    ax = np.array([dx, dy, dz]) / length
    tmp = np.array([0, 0, 1]) if abs(ax[2]) < 0.9 else np.array([1, 0, 0])
    perp1 = np.cross(ax, tmp); perp1 /= np.linalg.norm(perp1)
    perp2 = np.cross(ax, perp1)

    ring0, ring1 = [], []
    for i in range(n):
        a = 2 * np.pi * i / n
        off = r * (np.cos(a) * perp1 + np.sin(a) * perp2)
        ring0.append(v(x0 + off[0], y0 + off[1], z0 + off[2]))
        ring1.append(v(x1 + off[0], y1 + off[1], z1 + off[2]))

    c0 = v(x0, y0, z0)
    c1 = v(x1, y1, z1)
    cap_fan(c0, ring0, cw=True)
    band(ring0, ring1)
    cap_fan(c1, ring1, cw=False)

def circ_ring_z(cx, cy, cz, r, n=N_CYL):
    """Ring of vertices in xy-plane at height cz."""
    idxs = []
    for i in range(n):
        a = 2 * np.pi * i / n
        idxs.append(v(cx + r*np.cos(a), cy + r*np.sin(a), cz))
    return idxs

# ─────────────────────────────────────────────────────────────────────────────
# 1. ADAPTER PLATE
# ─────────────────────────────────────────────────────────────────────────────
bot_c  = v(0, 0, 0)
bot_rg = circ_ring_z(0, 0, 0,       PLATE_R)
top_rg = circ_ring_z(0, 0, PLATE_H, PLATE_R)
cap_fan(bot_c, bot_rg, cw=True)
band(bot_rg, top_rg)
top_c = v(0, 0, PLATE_H)
cap_fan(top_c, top_rg, cw=False)

# ─────────────────────────────────────────────────────────────────────────────
# 2. HORIZONTAL ARM — runs UNDER the bowl along x-axis
#    From (0, 0, Z_ARM) to (X_ARM, 0, Z_ARM)  at z=20 mm
#    Arm top at z=30 mm; bowl bottom-in-z at x=0 is Z_C-R_OUT=40.5 mm ✓
# ─────────────────────────────────────────────────────────────────────────────
cylinder(0, 0, Z_ARM, X_ARM, 0, Z_ARM, ARM_R)

# ─────────────────────────────────────────────────────────────────────────────
# 3. VERTICAL ARM — runs up the BACK of the bowl along z-axis
#    From (X_ARM, 0, PLATE_H) to (X_ARM, 0, Z_C)
#    Center x = -(R_OUT+ARM_R) = -79.5 mm; inner face at x=-R_OUT (bowl apex) ✓
# ─────────────────────────────────────────────────────────────────────────────
cylinder(X_ARM, 0, PLATE_H, X_ARM, 0, Z_C, ARM_R)

# ─────────────────────────────────────────────────────────────────────────────
# 4. BOWL — hemisphere opening in +x direction
#
#    Sphere centre: (0, 0, Z_C)
#    Bowl axis: x-axis (opening toward +x, closed end toward -x)
#
#    Parametric (phi=0 → closed end at x=-R, phi=π/2 → equatorial rim at x=0):
#      x     = -R · cos(phi)
#      r_yz  =  R · sin(phi)
#      y     =  r_yz · cos(theta)
#      z     =  Z_C + r_yz · sin(theta)
# ─────────────────────────────────────────────────────────────────────────────
def bowl_ring_perp(R, phi, n=N_THETA):
    r_yz = R * np.sin(phi)
    bx   = -R * np.cos(phi)
    idxs = []
    for i in range(n):
        theta = 2 * np.pi * i / n
        idxs.append(v(bx, r_yz * np.cos(theta), Z_C + r_yz * np.sin(theta)))
    return idxs

out_bot = v(-R_OUT, 0, Z_C)
in_bot  = v(-R_IN,  0, Z_C)

phi_start = np.pi / (2 * N_PHI)
phis = np.linspace(phi_start, np.pi / 2, N_PHI)

out_rings = []
in_rings  = []
for p in phis:
    out_rings.append(bowl_ring_perp(R_OUT, p))
    in_rings.append( bowl_ring_perp(R_IN,  p))

# Outer shell
cap_fan(out_bot, out_rings[0])
for k in range(len(out_rings) - 1):
    band(out_rings[k], out_rings[k + 1])

# Inner shell (reversed winding)
cap_fan(in_bot, in_rings[0], cw=True)
for k in range(len(in_rings) - 1):
    band(in_rings[k], in_rings[k + 1], flip=True)

# Bottom annular cap at closed end
band(in_rings[0], out_rings[0], flip=True)

# Rim — annular ring at x=0 (equatorial opening)
out_eq = out_rings[-1]
in_eq  = in_rings[-1]
band(out_eq, in_eq, flip=True)

# ─────────────────────────────────────────────────────────────────────────────
# 5. WRITE OBJ
# ─────────────────────────────────────────────────────────────────────────────
os.makedirs("meshes", exist_ok=True)
obj_path = "meshes/cradle_halfdome_perp.obj"
with open(obj_path, "w") as fp:
    fp.write("# Half-dome cradle (perpendicular) — AppleRound PSB5 (127 mm ball)\n")
    fp.write("# Bowl opening faces +x (perpendicular to flange z-axis)\n")
    fp.write("# Interface: ISO 9409-1-50-4-M6\n")
    fp.write(f"# Ball centre offset from flange: (0, 0, {Z_C*1000:.1f} mm)\n")
    fp.write("# Bracket: L-shaped external (horizontal under bowl + vertical behind bowl)\n\n")
    fp.write("o cradle_halfdome_perp\n\n")
    for x, y, z in verts:
        fp.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
    fp.write("\n")
    for face in faces:
        fp.write("f " + " ".join(str(i) for i in face) + "\n")

print(f"Wrote  {obj_path}  ({len(verts)} verts, {len(faces)} faces)")
print(f"\nBall centre from flange: (0, 0, {Z_C*1000:.1f} mm)")
print(f"BALL_IN_FLANGE = (0.0, 0.0, {Z_C:.4f})")
print(f"\nBracket clears bowl: arm top at z={Z_ARM+ARM_R:.1f} mm, bowl bottom at z={(Z_C-R_OUT)*1000:.1f} mm")
