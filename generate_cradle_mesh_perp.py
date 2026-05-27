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
  Adapter plate  r=35 mm, z=0..10 mm          (same ISO interface)
  Vertical post  r=10 mm, z=10..74.5 mm        (riser to bowl height)
  Horizontal arm r=10 mm, x=0..-69.5 mm @ z=74.5 mm  (connects to bowl bottom)
  Bowl           hemisphere, center (0,0,74.5 mm), opening faces +x
  Ball centre    (0, 0, 74.5 mm) = BALL_IN_FLANGE = (0, 0, 0.0745)  [unchanged]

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
Z_C       = PLATE_H + R_IN            # 74.5 mm — bowl sphere centre (same as upright)
POST_R    = 0.0100                    # vertical post radius
ARM_R     = 0.0100                    # horizontal arm radius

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

def circ_ring(cx, cy, cz, r, axis='z', n=N_CYL):
    """Ring of vertices centred at (cx,cy,cz), radius r, in the plane ⊥ axis."""
    idxs = []
    for i in range(n):
        a = 2 * np.pi * i / n
        if axis == 'z':
            idxs.append(v(cx + r*np.cos(a), cy + r*np.sin(a), cz))
        elif axis == 'x':
            idxs.append(v(cx, cy + r*np.cos(a), cz + r*np.sin(a)))
        elif axis == 'y':
            idxs.append(v(cx + r*np.cos(a), cy, cz + r*np.sin(a)))
    return idxs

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
    """Closed cylinder between two centres. Returns nothing (writes directly)."""
    # Direction vector
    dx, dy, dz = x1-x0, y1-y0, z1-z0
    length = np.sqrt(dx**2 + dy**2 + dz**2)
    if length < 1e-9:
        return
    # Pick axis with least alignment to build perpendicular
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
    cap_fan(c0, ring0, cw=True)    # bottom cap
    band(ring0, ring1)              # side wall
    cap_fan(c1, ring1, cw=False)   # top cap

# ─────────────────────────────────────────────────────────────────────────────
# 1. ADAPTER PLATE  (same as upright version)
# ─────────────────────────────────────────────────────────────────────────────
bot_c  = v(0, 0, 0)
bot_rg = circ_ring(0, 0, 0,      PLATE_R, 'z')
top_rg = circ_ring(0, 0, PLATE_H, PLATE_R, 'z')
cap_fan(bot_c, bot_rg, cw=True)
band(bot_rg, top_rg)
# Top cap — full disk (post will overlap visually, that's fine)
top_c = v(0, 0, PLATE_H)
cap_fan(top_c, top_rg, cw=False)

# ─────────────────────────────────────────────────────────────────────────────
# 2. VERTICAL POST  (z-axis, from plate top to bowl centre height)
# ─────────────────────────────────────────────────────────────────────────────
cylinder(0, 0, PLATE_H, 0, 0, Z_C, POST_R)

# ─────────────────────────────────────────────────────────────────────────────
# 3. HORIZONTAL ARM  (x-axis, from bowl centre toward bowl bottom at -R_OUT)
# ─────────────────────────────────────────────────────────────────────────────
cylinder(0, 0, Z_C, -R_OUT, 0, Z_C, ARM_R)

# ─────────────────────────────────────────────────────────────────────────────
# 4. BOWL — hemisphere opening in +x direction
#
#    Sphere centre: (0, 0, Z_C)
#    Bowl axis: x-axis (opening toward +x, closed end toward -x)
#
#    Parametric (phi=0 → closed end, phi=π/2 → equatorial opening):
#      x     = -R · cos(phi)          [phi=0: x=-R (bottom); phi=π/2: x=0 (rim)]
#      r_yz  =  R · sin(phi)
#      y     =  r_yz · cos(theta)
#      z     =  Z_C + r_yz · sin(theta)
#
#    Truncate outer shell at x = PLATE_H - Z_C (the plate's top face projected
#    to the bowl) — actually bowl bottom is at x=-R_OUT which is well away from
#    the plate, so no truncation needed.
# ─────────────────────────────────────────────────────────────────────────────

phis_out = np.linspace(0, np.pi / 2, N_PHI + 1)   # 0 → π/2
phis_in  = np.linspace(0, np.pi / 2, N_PHI + 1)

def bowl_ring_perp(R, phi, n=N_THETA):
    """One latitudinal ring of the perpendicular bowl."""
    r_yz = R * np.sin(phi)
    bx   = -R * np.cos(phi)           # x coordinate (negative = toward closed end)
    idxs = []
    for i in range(n):
        theta = 2 * np.pi * i / n
        idxs.append(v(bx, r_yz * np.cos(theta), Z_C + r_yz * np.sin(theta)))
    return idxs

# Bottom apex vertices (phi=0)
out_bot = v(-R_OUT, 0, Z_C)
in_bot  = v(-R_IN,  0, Z_C)

out_rings = []
in_rings  = []
# Skip phi=0 (single point) — start from a small angle, fan separately
phi_start = np.pi / (2 * N_PHI)
phis = np.linspace(phi_start, np.pi / 2, N_PHI)

for p in phis:
    out_rings.append(bowl_ring_perp(R_OUT, p))
    in_rings.append( bowl_ring_perp(R_IN,  p))

# Outer shell
cap_fan(out_bot, out_rings[0])               # bottom fan
for k in range(len(out_rings) - 1):
    band(out_rings[k], out_rings[k + 1])

# Inner shell (reversed winding)
cap_fan(in_bot, in_rings[0], cw=True)
for k in range(len(in_rings) - 1):
    band(in_rings[k], in_rings[k + 1], flip=True)

# Bottom annular cap (connecting inner and outer at the closed end)
band(in_rings[0], out_rings[0], flip=True)

# Rim — annular ring at x=0 (equatorial opening, facing +x)
out_eq = out_rings[-1]   # phi=π/2, outer surface
in_eq  = in_rings[-1]    # phi=π/2, inner surface
# Normal should face +x (outward from opening)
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
    fp.write(f"# Ball centre offset from flange: (0, 0, {Z_C*1000:.1f} mm)\n\n")
    fp.write("o cradle_halfdome_perp\n\n")
    for x, y, z in verts:
        fp.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
    fp.write("\n")
    for face in faces:
        fp.write("f " + " ".join(str(i) for i in face) + "\n")

print(f"Wrote  {obj_path}  ({len(verts)} verts, {len(faces)} faces)")
print(f"\nBall centre from flange: (0, 0, {Z_C*1000:.1f} mm) — same as upright cradle")
print(f"BALL_IN_FLANGE = (0.0, 0.0, {Z_C:.4f})  [no change needed in code]")
