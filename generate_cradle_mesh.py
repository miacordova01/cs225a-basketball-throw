#!/usr/bin/env python3
"""
generate_cradle_mesh.py
Half-dome basketball cradle end-effector for Flexiv Rizon 4s

Ball:      AppleRound PSB5  — 5.00 in / 127.0 mm diameter, radius 63.5 mm
Interface: ISO 9409-1-50-4-M6
             OD 50 mm | BCD 40 mm | 4x M6 | pilot Ø25 mm × 3 mm deep

Geometry (all in metres, flange frame: +z away from robot):
  Adapter plate   r = 35 mm, h = 10 mm  (z: 0 → 10 mm)
  Bowl inner R    = 64.5 mm  (ball R 63.5 + 1.0 mm clearance)
  Bowl outer R    = 69.5 mm  (5 mm wall)
  Bowl type       full hemisphere (depth = R_in = 64.5 mm)
  Sphere centre   z_c = 74.5 mm  from flange face
  Ball centre     z   = 74.5 mm  (= 0.0745 m) — use in URDF / controller

Run:
  python3 generate_cradle_mesh.py
  → writes  meshes/cradle_halfdome.obj   (simulation / import into CAD)
  → writes  meshes/cradle_iso_pattern.txt (hole coordinates for drilling)
"""

import numpy as np
import os

# ─── Dimensions (metres) ─────────────────────────────────────────────────────
R_BALL    = 0.0635          # ball radius  63.5 mm
CLEARANCE = 0.0010          # radial fit   1.0 mm  (snug, allows clean release)
R_IN      = R_BALL + CLEARANCE   # bowl inner  64.5 mm
WALL      = 0.0050          # shell wall   5.0 mm
R_OUT     = R_IN + WALL          # bowl outer  69.5 mm
PLATE_R   = 0.0350          # adapter OD   70.0 mm (35 mm radius)
PLATE_H   = 0.0100          # plate thick  10.0 mm
Z_C       = PLATE_H + R_IN  # sphere ctr   74.5 mm from flange

# ISO 9409-1-50-4-M6 hole pattern (on robot-facing bottom face, z = 0)
BCD       = 0.0400          # bolt circle  40.0 mm dia
PILOT_D   = 0.0250          # pilot bore   25.0 mm dia (female)
PILOT_H   = 0.0030          # pilot depth   3.0 mm
M6_D      = 0.0065          # M6 clearance hole Ø6.5 mm

# Mesh resolution
N_THETA = 64    # circumferential divisions
N_PHI   = 32    # latitudinal divisions (bottom → equator)

# ─── Vertex / face buffers ────────────────────────────────────────────────────
verts = []
faces = []

def v(x, y, z):
    verts.append((float(x), float(y), float(z)))
    return len(verts)          # 1-based index for OBJ

def f(*idx):
    faces.append(tuple(idx))

def circ_ring(r, z, n=N_THETA):
    """Return list of vertex indices for a horizontal ring."""
    idxs = []
    for i in range(n):
        a = 2 * np.pi * i / n
        idxs.append(v(r * np.cos(a), r * np.sin(a), z))
    return idxs

def cap_fan(centre_idx, ring, cw=False):
    """Triangle fan from centre to ring."""
    n = len(ring)
    for i in range(n):
        j = (i + 1) % n
        if cw:
            f(centre_idx, ring[j], ring[i])
        else:
            f(centre_idx, ring[i], ring[j])

def band(lo_ring, hi_ring, flip=False):
    """Quad strip between two rings of equal length."""
    n = len(lo_ring)
    for i in range(n):
        j = (i + 1) % n
        a, b = lo_ring[i], lo_ring[j]
        c, d = hi_ring[j], hi_ring[i]
        if flip:
            f(a, d, c, b)
        else:
            f(a, b, c, d)

# ─────────────────────────────────────────────────────────────────────────────
# 1. ADAPTER PLATE  — solid cylinder, r=PLATE_R, z=0..PLATE_H
# ─────────────────────────────────────────────────────────────────────────────
bot_c  = v(0, 0, 0)
bot_rg = circ_ring(PLATE_R, 0)
top_rg = circ_ring(PLATE_R, PLATE_H)

cap_fan(bot_c, bot_rg, cw=True)          # bottom face  (normal –z)
band(bot_rg, top_rg)                      # side wall    (normal +r)

# Top annular face: from bowl-base radius to PLATE_R at z=PLATE_H
# Bowl outer surface at z=PLATE_H:
#   (Z_C - PLATE_H) / R_OUT = 64.5 / 69.5  → phi_base
phi_base  = np.arccos((Z_C - PLATE_H) / R_OUT)
r_base    = R_OUT * np.sin(phi_base)          # ≈ 25.9 mm
bowl_base = circ_ring(r_base, PLATE_H)        # where bowl meets plate top
band(bowl_base, top_rg)                        # annular top of plate (normal +z)

# ─────────────────────────────────────────────────────────────────────────────
# 2. BOWL SHELL — hollow hemisphere
#    phi = 0  → bottom point  (z = Z_C − R)
#    phi = π/2→ equator/rim   (z = Z_C,  r = R)
#    z(phi) = Z_C − R·cos(phi)
#    r(phi) = R·sin(phi)
# ─────────────────────────────────────────────────────────────────────────────
# We truncate the bottom to z=PLATE_H (plate top); phi from phi_base to π/2.
# The inner hemisphere starts from a near-apex at z=PLATE_H (r_in ≈ 0).
phi_in_base = np.arccos((Z_C - PLATE_H) / R_IN)   # ≈ 90° — nearly at apex

phis_out = np.linspace(phi_base,    np.pi / 2, N_PHI + 1)
phis_in  = np.linspace(phi_in_base, np.pi / 2, N_PHI + 1)

out_rings = []
in_rings  = []
for p in phis_out:
    out_rings.append(circ_ring(R_OUT * np.sin(p), Z_C - R_OUT * np.cos(p)))
for p in phis_in:
    in_rings.append(circ_ring(R_IN * np.sin(p), Z_C - R_IN * np.cos(p)))

# Outer shell — outward normals
band(bowl_base, out_rings[0])           # connect plate-top bowl base to first outer ring
for k in range(len(out_rings) - 1):
    band(out_rings[k], out_rings[k + 1])

# Inner shell — inward normals (reversed winding)
# First ring of inner is tiny (near-apex); connect it to the bottom cap centre
in_bot_c = v(0, 0, PLATE_H)            # inner hemisphere apex = plate-top centre
cap_fan(in_bot_c, in_rings[0], cw=True)
for k in range(len(in_rings) - 1):
    band(in_rings[k], in_rings[k + 1], flip=True)

# Bottom cap at z=PLATE_H — annular disk between in_rings[0] and bowl_base
band(in_rings[0], bowl_base, flip=True)

# Rim — annular ring at equator (z=Z_C), connecting inner to outer edges
out_eq = out_rings[-1]
in_eq  = in_rings[-1]
band(out_eq, in_eq, flip=True)         # normal +z (upward, closing the rim)

# ─────────────────────────────────────────────────────────────────────────────
# 3. WRITE OBJ
# ─────────────────────────────────────────────────────────────────────────────
os.makedirs("meshes", exist_ok=True)
obj_path = "meshes/cradle_halfdome.obj"
with open(obj_path, "w") as fp:
    fp.write("# Half-dome cradle — AppleRound PSB5 (127 mm / 5 in ball)\n")
    fp.write("# Interface: ISO 9409-1-50-4-M6\n")
    fp.write(f"# Ball centre offset from flange: z = {Z_C*1000:.1f} mm\n\n")
    fp.write("o cradle_halfdome\n\n")
    for x, y, z in verts:
        fp.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
    fp.write("\n")
    for face in faces:
        fp.write("f " + " ".join(str(i) for i in face) + "\n")
print(f"Wrote  {obj_path}  ({len(verts)} verts, {len(faces)} faces)")

# ─────────────────────────────────────────────────────────────────────────────
# 4. ISO HOLE PATTERN — coordinates for machining / verifying in CAD
# ─────────────────────────────────────────────────────────────────────────────
txt_path = "meshes/cradle_iso_pattern.txt"
with open(txt_path, "w") as fp:
    fp.write("ISO 9409-1-50-4-M6  hole pattern (robot-facing face, z = 0)\n")
    fp.write("=" * 60 + "\n\n")
    fp.write(f"Pilot bore     : Ø{PILOT_D*1000:.1f} mm  depth {PILOT_H*1000:.1f} mm  (H7 fit)\n")
    fp.write(f"Bolt circle    : Ø{BCD*1000:.1f} mm  (4× M6 clearance holes Ø{M6_D*1000:.1f} mm through)\n")
    fp.write(f"Adapter plate  : Ø{PLATE_R*2000:.1f} mm OD  ×  {PLATE_H*1000:.1f} mm thick\n\n")
    fp.write("M6 hole centres (x, y)  [mm]\n")
    for i in range(4):
        a = np.pi / 4 + i * np.pi / 2      # 45°, 135°, 225°, 315°
        x = BCD / 2 * np.cos(a) * 1000
        y = BCD / 2 * np.sin(a) * 1000
        fp.write(f"  Hole {i+1}: ({x:+6.2f}, {y:+6.2f})\n")
    fp.write("\nLocating pin   : Ø5 mm at 0° on BCD (x=+20.0, y=0.0)\n")
    fp.write("\n--- Bowl geometry ---\n")
    fp.write(f"Bowl inner R   : {R_IN*1000:.1f} mm  (ball R {R_BALL*1000:.1f} + {CLEARANCE*1000:.1f} mm clearance)\n")
    fp.write(f"Bowl outer R   : {R_OUT*1000:.1f} mm  ({WALL*1000:.0f} mm wall)\n")
    fp.write(f"Bowl depth     : {R_IN*1000:.1f} mm  (full hemisphere)\n")
    fp.write(f"Opening Ø      : {R_IN*2000:.1f} mm  at equator\n")
    fp.write(f"Sphere centre  : {Z_C*1000:.1f} mm from flange face\n")
    fp.write(f"Ball centre    : {Z_C*1000:.1f} mm from flange  →  BALL_IN_FLANGE = (0, 0, {Z_C:.4f})\n")
print(f"Wrote  {txt_path}")

print(f"\n{'─'*50}")
print(f"Ball centre from flange:  z = {Z_C*1000:.1f} mm = {Z_C:.4f} m")
print(f"Update in simviz.cpp  and controller.cpp:")
print(f"  BALL_IN_FLANGE = (0.0, 0.0, {Z_C:.4f})")
