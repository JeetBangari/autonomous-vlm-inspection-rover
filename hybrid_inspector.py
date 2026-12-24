import os
import json
import math
import time
import queue
import re
import subprocess
import threading
from gtts import gTTS
import numpy as np
import sounddevice as sd
from scipy.io.wavfile import write as wav_write
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from cv_bridge import CvBridge
from PIL import Image as PILImage
from google import genai
from google.genai import types

ZONES_FILE = os.path.expanduser("~/rover_ws/zones.json")
DEFAULT_ZONES = {
    "home":           [0.0,  0.0, 1.57],
    "fire_exit":      [0.0,  6.0, 1.57],
    "storage_rack_a": [-3.2, 3.0, 3.14],
    "storage_rack_b": [3.2,  3.0, 0.0],
}

SIM_LEGEND = (
    "Simulation visual legend: "
    "Yellow blocks/boxes on the floor = crates/floor obstacles; "
    "Brown/orange or blue rectangular blocks = storage racks; "
    "Green door with a red bar above it = fire exit; "
    "Grey surfaces = warehouse walls; White surface = floor."
)

recording_active = threading.Event()
stop_recording_event = threading.Event()


def speak(text):
    """Convert text to speech and play it through the default audio output."""
    clean = re.sub(r"[*_`#]+", "", text).strip()
    if not clean:
        return
    try:
        mp3_path = "/tmp/rover_tts.mp3"
        gTTS(clean, lang="en").save(mp3_path)
        subprocess.run(["mpg123", "-q", mp3_path], check=False)
    except Exception as e:
        print(f"[TTS] Warning: could not play audio ({e})")

def load_zones():
    if os.path.exists(ZONES_FILE):
        with open(ZONES_FILE, "r") as f:
            return json.load(f)
    return dict(DEFAULT_ZONES)

def save_zones(zones):
    with open(ZONES_FILE, "w") as f:
        json.dump(zones, f, indent=2)

class HybridRover(Node):
    def __init__(self, task_queue):
        super().__init__('hybrid_vlm_inspector')
        self.bridge = CvBridge()
        self.latest_frame = None
        self.last_clicked = None
        self.busy = False
        self.task_queue = task_queue

        self.create_subscription(Image, '/camera/image_raw', self.cam_cb, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.click_cb, 10)

    def cam_cb(self, msg):
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        self.latest_frame = PILImage.fromarray(cv_img)

    def click_cb(self, msg):
        self.last_clicked = (round(msg.point.x, 2), round(msg.point.y, 2))
        if self.busy:
            print(f"\n[RViz2] Saved last click {self.last_clicked}, but rover is busy.")
            return
        self.task_queue.put(("click", self.last_clicked))

def input_worker(task_queue):
    while True:
        try:
            cmd = input().strip()
            if recording_active.is_set():
                stop_recording_event.set()
                continue
            if cmd:
                task_queue.put(("text", cmd))
        except EOFError:
            break

def make_pose(x, y, yaw=1.57):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose

def capture_fresh_frame(node, timeout=5.0):
    node.latest_frame = None
    start = time.time()
    while time.time() - start < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.latest_frame is not None:
            return node.latest_frame.copy()
    return None

def capture_360_panorama(navigator, node, tag="scan"):
    frames = []
    for i, angle in enumerate([0, 90, 180, 270]):
        if i > 0:
            print(f"[Scan] Rotating to {angle}°...")
            navigator.spin(spin_dist=math.pi / 2.0, time_allowance=15)
            while not navigator.isTaskComplete():
                rclpy.spin_once(node, timeout_sec=0.1)

        frame = capture_fresh_frame(node)
        if frame is not None:
            path = f"/tmp/rover_{tag}_{angle}.jpg"
            frame.save(path)
            frames.append(frame)
            print(f"[Camera] Captured {angle}° view -> {path}")
        else:
            print(f"[Camera] Warning: missed frame at {angle}°.")
    return frames

def record_and_transcribe(client, sample_rate=16000, silence_threshold=500, silence_duration=2.0, max_duration=30.0):
    wav_path = "/tmp/rover_voice_cmd.wav"
    chunk_duration = 0.1
    blocksize = int(sample_rate * chunk_duration)
    max_silent_chunks = int(silence_duration / chunk_duration)
    max_chunks = int(max_duration / chunk_duration)

    stop_recording_event.clear()
    recording_active.set()

    frames = []
    speech_started = False
    silent_chunks = 0

    print("\n[Voice] Listening... Speak your command (auto-stops after 2s silence, or press ENTER to stop now).")

    try:
        with sd.InputStream(samplerate=sample_rate, channels=1, dtype="int16", blocksize=blocksize) as stream:
            for _ in range(max_chunks):
                if stop_recording_event.is_set():
                    print("[Voice] Manual stop (ENTER) triggered.")
                    break

                chunk, _ = stream.read(blocksize)
                frames.append(chunk.copy())
                peak = int(np.max(np.abs(chunk)))

                if peak > silence_threshold:
                    if not speech_started:
                        print("[Voice] Speech detected...")
                    speech_started = True
                    silent_chunks = 0
                elif speech_started:
                    silent_chunks += 1
                    if silent_chunks >= max_silent_chunks:
                        print("[Voice] Silence detected — finishing command.")
                        break
    finally:
        recording_active.clear()
        stop_recording_event.clear()

    if not frames:
        return ""

    audio = np.concatenate(frames, axis=0)
    wav_write(wav_path, sample_rate, audio)
    print("[Voice] Transcribing command...")

    with open(wav_path, "rb") as f:
        audio_bytes = f.read()

    resp = client.models.generate_content(
        model="gemini-3.5-flash-lite",
        contents=[
            "Transcribe this spoken robot command accurately. Reply with ONLY the transcribed text, nothing else.",
            types.Part.from_bytes(data=audio_bytes, mime_type="audio/wav"),
        ],
    )
    transcript = resp.text.strip()
    print(f"[Voice] Heard: '{transcript}'")
    return transcript

def plan_waypoints(client, zones, mission):
    prompt = (
        f"Available warehouse zones: {list(zones.keys())}. "
        f"Operator mission: '{mission}'. "
        "Return a JSON array of zone names to visit in order. "
        "If the operator asks to patrol/check all rooms or the whole warehouse, "
        "include ['storage_rack_a', 'storage_rack_b', 'fire_exit']. "
        "Reply with ONLY a valid JSON array of strings, no markdown."
    )
    raw = client.models.generate_content(
        model="gemini-3.5-flash-lite",
        contents=prompt
    ).text.strip()
    raw = raw.replace("```json", "").replace("```", "").strip()
    try:
        planned = json.loads(raw)
        return [z for z in planned if z in zones]
    except Exception:
        return []

def inspect_zone(client, navigator, node, zone_name, coords, mission_text):
    x, y, yaw = coords
    print(f"\n[Nav2] Navigating to '{zone_name}' ({x}, {y})...")
    navigator.goToPose(make_pose(x, y, yaw))
    while not navigator.isTaskComplete():
        rclpy.spin_once(node, timeout_sec=0.2)

    if navigator.getResult() != TaskResult.SUCCEEDED:
        print(f"[Nav2] Failed to reach '{zone_name}'.")
        speak(f"Navigation failed. Could not reach {zone_name.replace('_', ' ')}.")
        return f"{zone_name}: NAVIGATION FAILED"

    print(f"[Nav2] Arrived at '{zone_name}'! Starting 360° scan...")
    frames = capture_360_panorama(navigator, node, tag=zone_name)
    if not frames:
        return f"{zone_name}: NO CAMERA IMAGES"

    extra_rule = ""
    if "fire" in zone_name:
        extra_rule = " Explicitly state whether the fire exit (green door with red bar) is CLEAR or BLOCKED."

    inspect_prompt = (
        f"You are an autonomous warehouse inspection rover currently at '{zone_name}'. "
        f"{SIM_LEGEND} "
        f"Operator request: '{mission_text}'. "
        f"These {len(frames)} images are a 360-degree scan (0°, 90°, 180°, 270°). "
        "Give a concise 2-sentence status report identifying any yellow crates on the floor, "
        f"storage racks, or exits.{extra_rule}"
    )
    report = client.models.generate_content(
        model="gemini-3.5-flash-lite",
        contents=[inspect_prompt, *frames]
    ).text.strip()

    print(f"\n[{zone_name.upper()} REPORT]\n{report}\n")
    speak(report)
    return f"{zone_name}: {report}"

def main():
    if not os.environ.get("GEMINI_API_KEY"):
        print("ERROR: GEMINI_API_KEY is not set.")
        return

    zones = load_zones()
    client = genai.Client()
    task_queue = queue.Queue()

    rclpy.init()
    navigator = BasicNavigator()
    node = HybridRover(task_queue)
    threading.Thread(target=input_worker, args=(task_queue,), daemon=True).start()

    print("\n=== Hybrid Autonomous Inspection Rover (360° + Patrol + Dynamic Voice) ===")
    print(f"Saved zones: {list(zones.keys())}")
    print("1) Click 'Publish Point' in RViz2 for an instant 360° inspection.")
    print("2) Type a single or multi-room mission (e.g. 'Patrol all rooms and verify the fire exit is clear').")
    print("3) Type 'save <zone_name>' to save your last clicked point permanently.")
    print("4) Type 'v' and press Enter to speak a voice command (auto-stops on silence, or press Enter to stop).")
    print("5) Type 'quit' to exit.\n")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if task_queue.empty():
                continue

            source, payload = task_queue.get()

            if source == "text":
                if payload.lower() in ("quit", "exit"):
                    break
                if payload.lower() in ("v", "voice"):
                    transcript = record_and_transcribe(client)
                    if not transcript:
                        print("[Voice] Did not catch that. Try again.")
                        continue
                    payload = transcript

                if payload.lower().startswith("save "):
                    name = payload[5:].strip().lower().replace(" ", "_")
                    if not node.last_clicked:
                        print("[Zones] Click a point in RViz2 first, then type 'save <name>'.")
                        continue
                    zones[name] = [node.last_clicked[0], node.last_clicked[1], 1.57]
                    save_zones(zones)
                    print(f"[Zones] Saved '{name}' at {node.last_clicked}.")
                    continue

                waypoints = plan_waypoints(client, zones, payload)
                if not waypoints:
                    print(f"[AI] Could not match any zones for '{payload}'. Known: {list(zones.keys())}")
                    continue

                print(f"\n[AI] Planned patrol route: {waypoints}")
                speak("Starting mission for " + ", ".join(z.replace("_", " ") for z in waypoints))
                node.busy = True
                zone_reports = []
                for z in waypoints:
                    rep = inspect_zone(client, navigator, node, z, zones[z], payload)
                    zone_reports.append(rep)

                if len(zone_reports) > 1:
                    summary_prompt = (
                        f"Operator mission: '{payload}'.\n"
                        "Zone inspection reports:\n" + "\n".join(zone_reports) + "\n\n"
                        "Provide a concise 3-bullet Final Facility Safety & Evacuation Summary."
                    )
                    summary = client.models.generate_content(
                        model="gemini-3.5-flash-lite",
                        contents=summary_prompt
                    ).text.strip()
                    print(f"\n=== FINAL PATROL SUMMARY ===\n{summary}\n")
                    speak("Final patrol summary. " + summary)
                node.busy = False

            else:
                x, y = payload
                node.busy = True
                inspect_zone(
                    client, navigator, node,
                    "clicked_point", [x, y, 1.57],
                    "Inspect the surroundings for yellow crates, racks, or hazards."
                )
                node.busy = False

    except KeyboardInterrupt:
        print("\nShutting down.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
