import os
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from cv_bridge import CvBridge
from PIL import Image as PILImage
from google import genai

class ClickInspector(Node):
    def __init__(self):
        super().__init__('vlm_click_inspector')
        self.bridge = CvBridge()
        self.latest_frame = None
        self.pending_point = None
        self.busy = False

        self.cam_sub = self.create_subscription(
            Image, '/camera/image_raw', self.cam_cb, 10
        )
        self.click_sub = self.create_subscription(
            PointStamped, '/clicked_point', self.click_cb, 10
        )

    def cam_cb(self, msg):
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        self.latest_frame = PILImage.fromarray(cv_img)

    def click_cb(self, msg):
        if self.busy:
            print("[Rover] Busy on current mission — ignoring click until arrival.")
            return
        self.pending_point = (msg.point.x, msg.point.y)
        print(f"\n[RViz2] New target received: ({msg.point.x:.2f}, {msg.point.y:.2f})")

def make_pose(x, y, yaw=1.57):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    # Leave header.stamp unset so Nav2 uses current simulation time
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
    node = ClickInspector()

    print("\n=== Point-and-Click VLM Inspection Rover Ready ===")
    print("Click 'Publish Point' in RViz2 on any open white floor spot.")
    print("Press Ctrl+C to exit.\n")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            if node.pending_point is None:
                continue

            x, y = node.pending_point
            node.pending_point = None
            node.busy = True

            print(f"[Nav2] Navigating to ({x:.2f}, {y:.2f})...")
            navigator.goToPose(make_pose(x, y))

            while not navigator.isTaskComplete():
                rclpy.spin_once(node, timeout_sec=0.2)

            result = navigator.getResult()
            if result != TaskResult.SUCCEEDED:
                print("[Nav2] Navigation did not succeed. Click another open white spot.\n")
                node.busy = False
                continue

            print("[Nav2] Arrived! Capturing live camera frame...")
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.1)

            if node.latest_frame is None:
                print("[Camera] No image received from /camera/image_raw.\n")
                node.busy = False
                continue

            node.latest_frame.save("/tmp/rover_view.jpg")

            prompt = (
                "You are an autonomous warehouse inspection rover. "
                "Inspect this live camera image of your current surroundings and give "
                "a concise 2-sentence status report noting any obstacles, walls, or clear paths."
            )
            report = client.models.generate_content(
                model="gemini-3.5-flash-lite",
                contents=[prompt, node.latest_frame]
            ).text.strip()

            print(f"\n[INSPECTION REPORT @ ({x:.2f}, {y:.2f})]\n{report}\n")
            print("Ready for next 'Publish Point' click in RViz2...")
            node.busy = False

    except KeyboardInterrupt:
        print("\nShutting down Click Inspector.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
