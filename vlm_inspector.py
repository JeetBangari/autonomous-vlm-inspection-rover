import os
import time
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from cv_bridge import CvBridge
from PIL import Image as PILImage
from google import genai

# Map coordinates (x, y, yaw_rad) — adjust if your saved SLAM map origin differs
ZONES = {
    "fire_exit": (-0.66, -5.50, 1.57),
    "storage_rack_a": (1.8,  4.5,  0.0),
    "storage_rack_b": (-1.8, 2.0,  3.14),
    "home":           (0.0,  0.0,  1.57),
}

class CameraGrabber(Node):
    def __init__(self):
        super().__init__('vlm_camera_grabber')
        self.bridge = CvBridge()
        self.latest_frame = None
        self.sub = self.create_subscription(Image, '/camera/image_raw', self.cb, 10)

    def cb(self, msg):
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        self.latest_frame = PILImage.fromarray(cv_img)

def make_pose(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    # pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose

def main():
    if not os.environ.get("GEMINI_API_KEY"):
        print("ERROR: GEMINI_API_KEY is not set.")
        return

    client = genai.Client()
    rclpy.init()
    navigator = BasicNavigator()
    cam = CameraGrabber()

    print("\n=== VLM Autonomous Inspection Rover Ready ===")
    print(f"Known zones: {list(ZONES.keys())}")
    print("Type 'quit' to exit.\n")

    try:
        while True:
            mission = input("Enter mission > ").strip()
            if mission.lower() in ('quit', 'exit'):
                break
            if not mission:
                continue

            # 1. Ask Gemini which zone matches the user's natural-language mission
            route_prompt = (
                f"Available warehouse zones: {list(ZONES.keys())}. "
                f"User mission: '{mission}'. "
                "Reply with ONLY the single best matching zone name from the list, nothing else."
            )
            zone = client.models.generate_content(
                model="gemini-3.5-flash-lite",
                contents=route_prompt
            ).text.strip().lower()

            if zone not in ZONES:
                print(f"[AI] Could not match a known zone (got '{zone}'). Try mentioning fire exit, rack A, rack B, or home.")
                continue

            x, y, yaw = ZONES[zone]
            print(f"[AI] Mission routed to '{zone}' -> navigating to ({x}, {y})...")

            # 2. Send autonomous navigation goal to Nav2
            navigator.goToPose(make_pose(navigator, x, y, yaw))
            while not navigator.isTaskComplete():
                rclpy.spin_once(cam, timeout_sec=0.2)

            result = navigator.getResult()
            if result != TaskResult.SUCCEEDED:
                print("[Nav2] Navigation did not succeed. Skipping inspection.")
                continue

            print("[Nav2] Arrived! Capturing camera frame...")
            for _ in range(10):
                rclpy.spin_once(cam, timeout_sec=0.2)

            if cam.latest_frame is None:
                print("[Camera] No image received from /camera/image_raw.")
                continue

            cam.latest_frame.save("/tmp/rover_view.jpg")

            # 3. Ask Gemini VLM to inspect the captured image
            inspect_prompt = (
                f"You are an autonomous warehouse inspection rover. "
                f"The operator asked: '{mission}'. "
                "Inspect this live camera image and give a concise 2-sentence status report."
            )
            report = client.models.generate_content(
                model="gemini-3.5-flash-lite",
                contents=[inspect_prompt, cam.latest_frame]
            ).text.strip()

            print(f"\n[INSPECTION REPORT]\n{report}\n")
    finally:
        cam.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
