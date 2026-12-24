# Autonomous VLM Warehouse Inspection Rover

An autonomous warehouse inspection and fire-exit verification rover built with **ROS 2 Jazzy**, **Gazebo Harmonic**, **Nav2**, and **Google Gemini Vision-Language Models (VLM)**. The rover accepts hands-free voice commands, autonomously navigates multi-room environments, performs 360° panoramic visual inspections, and delivers spoken status reports via Text-to-Speech.

## Demo Video

[![VLM Autonomous Rover Demo](https://img.youtube.com/vi/FKCOdDGXvDI/hqdefault.jpg)](https://youtu.be/FKCOdDGXvDI)

Watch the full demo on YouTube: [https://youtu.be/FKCOdDGXvDI](https://youtu.be/FKCOdDGXvDI)

---

## Key Features
* **Autonomous Navigation (Nav2 + AMCL):** Reliable cross-room path planning and localization in a custom Gazebo Harmonic warehouse environment with 0-recovery execution.
* **360° Panoramic VLM Inspection:** Captures 4 directional camera views (0°, 90°, 180°, 270°) at each waypoint and analyzes them with Gemini to detect floor obstacles, storage racks, and blocked exits.
* **Fire-Exit Verification & Multi-Waypoint Patrol:** Dynamically plans ordered multi-room patrols from natural language instructions and generates a Final Facility Safety & Evacuation Summary.
* **Dynamic Voice Control:** Records commands via microphone with automatic silence detection (2s auto-stop) and manual `Enter` key override.
* **Voice Feedback (TTS):** Announces planned routes, reads room inspection reports, and speaks final patrol summaries using `gTTS` and `mpg123`.
* **Hybrid Control:** Supports voice missions, typed natural language commands, and direct RViz2 `Publish Point` clicks with persistent custom zone saving (`zones.json`).

---

## Tech Stack
* **OS & Robotics:** Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic, Nav2 (`nav2_simple_commander`), RViz2
* **AI & Vision:** Google Gemini API (`google-genai`), OpenCV (`cv_bridge`), Pillow
* **Audio & Speech:** `sounddevice`, `scipy`, `numpy`, `gTTS`, `mpg123`

---

## Prerequisites
1. **ROS 2 Jazzy**, **Gazebo Harmonic**, and **Nav2** installed on Ubuntu 24.04.
2. **System & Python dependencies:**
   ```bash
   sudo apt-get update && sudo apt-get install -y libportaudio2 mpg123
   pip install --break-system-packages -r requirements.txt
   ```
3. **Build the ROS 2 workspace:**
   ```bash
   cd ~/rover_ws
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   ```
4. **Set your Gemini API key:**
   ```bash
   export GEMINI_API_KEY="your_api_key_here"
   ```

---

## Running the Simulation (4 Terminals)

### Terminal 1 — Gazebo Simulation
```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
ros2 launch rover_sim sim.launch.py
```

### Terminal 2 — Nav2 Navigation Stack
*(Wait 5–10 seconds for Gazebo to finish spawning before launching.)*
```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=True \
  use_composition:=False \
  map:=$HOME/rover_ws/src/rover_sim/maps/warehouse_map.yaml \
  params_file:=$HOME/rover_ws/src/rover_sim/config/nav2_params.yaml
```

### Terminal 3 — RViz2 Visualizer
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True
```

### Terminal 4 — Hybrid VLM + Voice Controller
```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
python3 ~/rover_ws/hybrid_inspector.py
```

### Example Commands
* Type `v` + **Enter** and say: *"Go to storage B and check if there are any crates on the floor."*
* Type: `Patrol all rooms and verify the fire exit is clear.`
* Click **Publish Point** in RViz2 for an instant 360° inspection at any coordinate, then type `save <zone_name>` to store it.
