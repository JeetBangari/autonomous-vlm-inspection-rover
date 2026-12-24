import os
import shutil
import yaml

PARAMS_PATH = os.path.expanduser("~/rover_ws/src/rover_sim/config/nav2_params.yaml")
shutil.copy2(PARAMS_PATH, PARAMS_PATH + ".bak")

with open(PARAMS_PATH, "r") as f:
    data = yaml.safe_load(f)

# 1. Global costmap: clean static map + tight body perimeter (no live LiDAR drift)
gc = data.get("global_costmap", {}).get("global_costmap", {}).get("ros__parameters", {})
if gc:
    gc["robot_radius"] = 0.18
    gc["plugins"] = ["static_layer", "inflation_layer"]
    if "inflation_layer" in gc:
        gc["inflation_layer"]["inflation_radius"] = 0.20
        gc["inflation_layer"]["cost_scaling_factor"] = 10.0

# 2. Local costmap: close-range body-perimeter checking only
lc = data.get("local_costmap", {}).get("local_costmap", {}).get("ros__parameters", {})
if lc:
    lc["robot_radius"] = 0.18
    lc["width"] = 2
    lc["height"] = 2
    if "inflation_layer" in lc:
        lc["inflation_layer"]["inflation_radius"] = 0.20
        lc["inflation_layer"]["cost_scaling_factor"] = 10.0
    for layer_name in ("voxel_layer", "obstacle_layer"):
        if layer_name in lc and "scan" in lc[layer_name]:
            lc[layer_name]["scan"]["obstacle_min_range"] = 0.20
            lc[layer_name]["scan"]["obstacle_max_range"] = 0.75
            lc[layer_name]["scan"]["raytrace_min_range"] = 0.20
            lc[layer_name]["scan"]["raytrace_max_range"] = 1.0

# 3. Controller progress checker: allow smooth turns without early aborts
cs = data.get("controller_server", {}).get("ros__parameters", {})
if cs and "progress_checker" in cs:
    cs["progress_checker"]["required_movement_radius"] = 0.2
    cs["progress_checker"]["movement_time_allowance"] = 25.0

with open(PARAMS_PATH, "w") as f:
    yaml.safe_dump(data, f, sort_keys=False)

print("Updated nav2_params.yaml for body-perimeter-only avoidance.")
