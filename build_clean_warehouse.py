import os
import re
import glob
import json
import shutil

WS_PKG = os.path.expanduser("~/rover_ws/src/rover_sim")
MAP_DIR = os.path.join(WS_PKG, "maps")
ZONES_PATH = os.path.expanduser("~/rover_ws/zones.json")

# Locate existing warehouse.sdf (preserve world name so sim.launch.py keeps working)
sdf_matches = glob.glob(os.path.join(WS_PKG, "**", "*warehouse*.sdf"), recursive=True)
SDF_PATH = sdf_matches[0] if sdf_matches else os.path.join(WS_PKG, "worlds", "warehouse.sdf")
os.makedirs(os.path.dirname(SDF_PATH), exist_ok=True)
os.makedirs(MAP_DIR, exist_ok=True)

world_name = "warehouse"
if os.path.exists(SDF_PATH):
    with open(SDF_PATH, "r") as f:
        m = re.search(r'<world\s+name="([^"]+)"', f.read())
        if m:
            world_name = m.group(1)
    shutil.copy2(SDF_PATH, SDF_PATH + ".bak")
    print(f"Backed up old SDF -> {SDF_PATH}.bak (world name: '{world_name}')")

# Geometry: (name, cx, cy, sx, sy, sz, rgba, on_map)
# Warehouse interior: X in [-6, 6], Y in [-4, 8]
BOXES = [
    # Outer Perimeter Walls
    ("wall_north",      0.0,   8.0, 12.2, 0.2, 2.5, "0.75 0.75 0.75 1", True),
    ("wall_south",      0.0,  -4.0, 12.2, 0.2, 2.5, "0.75 0.75 0.75 1", True),
    ("wall_west",      -6.0,   2.0,  0.2,12.2, 2.5, "0.75 0.75 0.75 1", True),
    ("wall_east",       6.0,   2.0,  0.2,12.2, 2.5, "0.75 0.75 0.75 1", True),

    # West Room (X: -6 to -1.5, Y: 0.5 to 5.5) with 2.4m doorway at Y in [1.8, 4.2]
    ("west_rm_south",  -3.75,  0.5,  4.5, 0.2, 2.5, "0.65 0.65 0.68 1", True),
    ("west_rm_north",  -3.75,  5.5,  4.5, 0.2, 2.5, "0.65 0.65 0.68 1", True),
    ("west_rm_door_s", -1.5,  1.15,  0.2, 1.3, 2.5, "0.65 0.65 0.68 1", True),
    ("west_rm_door_n", -1.5,  4.85,  0.2, 1.3, 2.5, "0.65 0.65 0.68 1", True),

    # East Room (X: 1.5 to 6, Y: 0.5 to 5.5) with 2.4m doorway at Y in [1.8, 4.2]
    ("east_rm_south",   3.75,  0.5,  4.5, 0.2, 2.5, "0.65 0.65 0.68 1", True),
    ("east_rm_north",   3.75,  5.5,  4.5, 0.2, 2.5, "0.65 0.65 0.68 1", True),
    ("east_rm_door_s",  1.5,  1.15,  0.2, 1.3, 2.5, "0.65 0.65 0.68 1", True),
    ("east_rm_door_n",  1.5,  4.85,  0.2, 1.3, 2.5, "0.65 0.65 0.68 1", True),

    # Warehouse Objects (Color-coded for Gemini VLM)
    ("fire_exit_door",  0.0,  7.82,  1.8, 0.12, 2.1, "0.1 0.8 0.2 1",   True),
    ("fire_exit_sign",  0.0,  7.75,  1.2, 0.10, 0.35,"0.9 0.1 0.1 1",   False),
    ("storage_rack_a", -5.2,  3.0,   0.8, 2.6,  1.8, "0.15 0.4 0.85 1", True),
    ("storage_rack_b",  5.2,  3.0,   0.8, 2.6,  1.8, "0.9 0.5 0.1 1",   True),
    ("caution_crate",   3.8,  4.5,   0.6, 0.6,  0.6, "0.95 0.85 0.1 1", True),
]

# 1. Write Gazebo Harmonic SDF
models_xml = []
for name, cx, cy, sx, sy, sz, rgba, _ in BOXES:
    cz = 2.25 if name == "fire_exit_sign" else sz / 2.0
    models_xml.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx} {cy} {cz} 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
        <visual name="vis">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
      </link>
    </model>""")

sdf_content = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{world_name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
        <visual name="vis">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.85 0.85 0.85 1</ambient><diffuse>0.85 0.85 0.85 1</diffuse></material>
        </visual>
      </link>
    </model>
    {''.join(models_xml)}
  </world>
</sdf>
"""

with open(SDF_PATH, "w") as f:
    f.write(sdf_content)
print(f"Created clean Gazebo world -> {SDF_PATH}")

# 2. Generate pixel-perfect, zero-noise PGM + YAML map
res = 0.05
x_min, x_max = -7.0, 7.0
y_min, y_max = -5.0, 9.0
w = int(round((x_max - x_min) / res))
h = int(round((y_max - y_min) / res))

# Fill with unknown (205)
grid = bytearray([205] * (w * h))

def fill_rect(x0, y0, x1, y1, val):
    c0 = max(0, int((x0 - x_min) / res))
    c1 = min(w - 1, int((x1 - x_min) / res))
    r0 = max(0, h - 1 - int((y1 - y_min) / res))
    r1 = min(h - 1, h - 1 - int((y0 - y_min) / res))
    for r in range(r0, r1 + 1):
        row_off = r * w
        for c in range(c0, c1 + 1):
            grid[row_off + c] = val

# Interior floor = pure white (254)
fill_rect(-6.0, -4.0, 6.0, 8.0, 254)

# Walls & obstacles = pure black (0)
for _, cx, cy, sx, sy, _, _, on_map in BOXES:
    if on_map:
        fill_rect(cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0, 0)

pgm_path = os.path.join(MAP_DIR, "warehouse_map.pgm")
yaml_path = os.path.join(MAP_DIR, "warehouse_map.yaml")
if os.path.exists(pgm_path):
    shutil.copy2(pgm_path, pgm_path + ".bak")
if os.path.exists(yaml_path):
    shutil.copy2(yaml_path, yaml_path + ".bak")

with open(pgm_path, "wb") as f:
    f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
    f.write(grid)

yaml_content = f"""image: warehouse_map.pgm
mode: trinary
resolution: {res}
origin: [{x_min}, {y_min}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
"""
with open(yaml_path, "w") as f:
    f.write(yaml_content)
print(f"Created noise-free map -> {pgm_path} & {yaml_path}")

# 3. Write pre-calibrated zones.json for hybrid_inspector.py
zones = {
    "home":           [0.0,  0.0, 1.57],
    "fire_exit":      [0.0,  6.0, 1.57],
    "storage_rack_a": [-3.2, 3.0, 3.14],
    "storage_rack_b": [3.2,  3.0, 0.0],
}
with open(ZONES_PATH, "w") as f:
    json.dump(zones, f, indent=2)
print(f"Saved calibrated zones -> {ZONES_PATH}")
