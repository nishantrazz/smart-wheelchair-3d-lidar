#!/usr/bin/env python3
"""Generates the v2 'hospital' world (Gazebo SDF) and the matching occupancy map.

Run:  python3 scripts/generate_env.py
Writes: worlds/hospital_v2.world, maps/hospital_v2.pgm, maps/hospital_v2.yaml

Only PERMANENT things go into the saved map (walls, pillars, beds, crates, cart).
NEW / unmapped things (people, low boxes, overhanging tables) exist only in the
world, so the 3D LiDAR + depth camera must detect them live.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)

models = []          # SDF text
mapped = []          # ('rect', x0, x1, y0, y1) or ('circ', cx, cy, r)


def box(name, x, y, sx, sy, h, color, in_map, z0=0.0):
    models.append(f"""    <model name="{name}"><static>true</static><pose>{x} {y} {z0 + h/2} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} {h}</size></box></geometry>
          <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>
      </link></model>""")
    if in_map:
        mapped.append(('rect', x - sx/2, x + sx/2, y - sy/2, y + sy/2))


def cyl(name, x, y, r, h, color, in_map):
    models.append(f"""    <model name="{name}"><static>true</static><pose>{x} {y} {h/2} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>
      </link></model>""")
    if in_map:
        mapped.append(('circ', x, y, r))


def wall_v(name, x, y0, y1):   # vertical wall, thickness 0.2
    box(name, x, (y0 + y1) / 2, 0.2, y1 - y0, 2.0, "0.85 0.85 0.85", True)


def wall_h(name, y, x0, x1):   # horizontal wall
    box(name, (x0 + x1) / 2, y, x1 - x0, 0.2, 2.0, "0.85 0.85 0.85", True)


def table_overhang(name, x, y, w, d, top_z=0.75):
    """Table: top plate at 0.75 m on 4 thin legs. A 2D LiDAR at 0.3 m only sees the legs;
    the chair cannot pass under it. NOT in the saved map."""
    box(name + "_top", x, y, w, d, 0.05, "0.6 0.45 0.3", False, z0=top_z - 0.05)
    for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        box(f"{name}_leg{i}", x + dx * (w/2 - 0.05), y + dy * (d/2 - 0.05),
            0.05, 0.05, top_z - 0.05, "0.4 0.3 0.2", False)


# ---------------- outer walls (inner room x:+-12, y:+-8) ----------------
wall_h("wall_north", 8.1, -12.2, 12.2)
wall_h("wall_south", -8.1, -12.2, 12.2)
wall_v("wall_east", 12.1, -8.0, 8.0)
wall_v("wall_west", -12.1, -8.0, 8.0)

# ---------------- inner walls with 1.3 m doors ----------------
wall_v("w1_a", -4.0, -8.0, -0.65); wall_v("w1_b", -4.0, 0.65, 8.0)      # door y=0
wall_v("w2_a", 2.0, -8.0, -4.65);  wall_v("w2_b", 2.0, -3.35, 8.0)      # door y=-4
wall_h("w3_a", 0.0, 2.0, 7.35);    wall_h("w3_b", 0.0, 8.65, 12.0)      # door x=8

# ---------------- PERMANENT furniture (in the map) ----------------
box("bed_A", -10.5, 5.5, 2.0, 0.9, 0.6, "0.9 0.9 1.0", True)
cyl("pillar_hall", -1.0, 3.0, 0.3, 2.0, "0.7 0.7 0.7", True)
box("crate_hall", 0.0, -2.0, 0.6, 0.6, 0.6, "0.6 0.5 0.3", True)
box("cart_hall", -2.5, -5.5, 0.8, 0.5, 0.9, "0.5 0.6 0.7", True)
box("crate_B2", 4.0, -6.5, 0.8, 0.8, 0.8, "0.6 0.5 0.3", True)
box("bed_B1", 10.5, 6.5, 2.0, 0.9, 0.6, "0.9 0.9 1.0", True)
cyl("pillar_B1", 6.0, 4.0, 0.3, 2.0, "0.7 0.7 0.7", True)

# ---------------- NEW / UNMAPPED things (live detection only) ----------------
box("low_table_A", -8.0, -2.0, 0.8, 0.8, 0.35, "0.3 0.6 0.3", False)       # camera only
table_overhang("overhang_A", -6.0, 3.0, 1.4, 0.7)                          # 3D LiDAR / camera
cyl("person_A", -7.0, -5.5, 0.22, 1.7, "0.9 0.5 0.4", False)
cyl("person_hall", -1.0, -0.5, 0.22, 1.7, "0.9 0.5 0.4", False)
box("low_box_B2", 5.0, -3.0, 0.5, 0.5, 0.25, "0.3 0.6 0.3", False)         # camera only
cyl("person_B2", 10.0, -5.0, 0.22, 1.7, "0.9 0.5 0.4", False)
table_overhang("overhang_B2", 7.0, -6.5, 1.4, 0.7)
cyl("person_B1", 4.5, 6.5, 0.22, 1.7, "0.9 0.5 0.4", False)
box("low_box_B1", 9.0, 3.0, 0.5, 0.5, 0.30, "0.3 0.6 0.3", False)

# ---------------- write world ----------------
world = """<?xml version="1.0"?>
<sdf version="1.6">
  <world name="hospital_v2">
    <physics type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
    </physics>
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
""" + "\n".join(models) + """
  </world>
</sdf>
"""
os.makedirs(os.path.join(PKG, 'worlds'), exist_ok=True)
open(os.path.join(PKG, 'worlds', 'hospital_v2.world'), 'w').write(world)

# ---------------- write map ----------------
res = 0.05
ox, oy = -12.5, -8.5
W, H = 500, 340
img = [[205] * W for _ in range(H)]          # 205 = unknown


def fill(x0, x1, y0, y1, v):
    c0 = max(0, int(round((x0 - ox) / res))); c1 = min(W, int(round((x1 - ox) / res)))
    r0 = max(0, H - int(round((y1 - oy) / res))); r1 = min(H, H - int(round((y0 - oy) / res)))
    for r in range(r0, r1):
        row = img[r]
        for c in range(c0, c1):
            row[c] = v


def circ(cx, cy, rad, v):
    for r in range(H):
        y = oy + (H - 1 - r + 0.5) * res
        if abs(y - cy) > rad:
            continue
        for c in range(W):
            x = ox + (c + 0.5) * res
            if (x - cx) ** 2 + (y - cy) ** 2 <= rad * rad:
                img[r][c] = v


fill(-12.0, 12.0, -8.0, 8.0, 254)            # free interior
for m in mapped:
    if m[0] == 'rect':
        fill(m[1], m[2], m[3], m[4], 0)      # walls, beds, crates
    else:
        circ(m[1], m[2], m[3], 0)            # pillars

os.makedirs(os.path.join(PKG, 'maps'), exist_ok=True)
with open(os.path.join(PKG, 'maps', 'hospital_v2.pgm'), 'wb') as f:
    f.write(f"P5\n{W} {H}\n255\n".encode())
    for row in img:
        f.write(bytes(row))
open(os.path.join(PKG, 'maps', 'hospital_v2.yaml'), 'w').write(
    "image: hospital_v2.pgm\nmode: trinary\nresolution: 0.05\n"
    "origin: [-12.5, -8.5, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
print("world models:", len(models), "| mapped items:", len(mapped))
