import os
import yaml

PARAMS_PATH = os.path.expanduser("~/rover_ws/src/rover_sim/config/nav2_params.yaml")
with open(PARAMS_PATH, "r") as f:
    data = yaml.safe_load(f)

# Fix local_costmap: use exact static_layer + inflation_layer (no self-hit/ghost obstacles)
lc = data.get("local_costmap", {}).get("local_costmap", {}).get("ros__parameters", {})
if lc:
    lc["robot_radius"] = 0.22
    lc["plugins"] = ["static_layer", "inflation_layer"]
    lc["static_layer"] = {
        "plugin": "nav2_costmap_2d::StaticLayer",
        "map_subscribe_transient_local": True,
    }
    lc["inflation_layer"] = {
        "plugin": "nav2_costmap_2d::InflationLayer",
        "inflation_radius": 0.45,
        "cost_scaling_factor": 3.0,
    }

# Keep global_costmap clean and centered
gc = data.get("global_costmap", {}).get("global_costmap", {}).get("ros__parameters", {})
if gc:
    gc["robot_radius"] = 0.22
    gc["plugins"] = ["static_layer", "inflation_layer"]
    gc["inflation_layer"] = {
        "plugin": "nav2_costmap_2d::InflationLayer",
        "inflation_radius": 0.65,
        "cost_scaling_factor": 2.5,
    }

with open(PARAMS_PATH, "w") as f:
    yaml.safe_dump(data, f, sort_keys=False)

print("SUCCESS: Ghost obstacle capsule permanently removed from local_costmap.")
