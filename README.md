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
