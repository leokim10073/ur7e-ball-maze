"""Write the board region of every /camera/image_raw frame of the MuJoCo sim to an mp4, with each frame's
stamp in a csv, and the board pose and camera intrinsics in a second csv (for drawing the route later).
Started by record_sim_runs.sh next to batch_sim, at low priority; stop it with SIGINT. Kept light on
purpose: a full-frame recorder took enough CPU that the MPC missed its solve deadline."""
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image

# Board region of the sim camera image (sim.yaml camera, 1280 x 720): x, y, width, height.
CROP = (430, 300, 416, 320)


class Recorder(Node):
    def __init__(self, mp4, csv, pose_csv):
        super().__init__("website_sim_recorder")
        self.mp4, self.writer = mp4, None
        self.csv = open(csv, "w")
        self.csv.write("frame,stamp\n")
        self.n = 0
        self.pose = open(pose_csv, "w")
        self.pose.write("stamp,tx,ty,tz,qx,qy,qz,qw\n")
        self.K = None
        self.create_subscription(Image, "/camera/image_raw", self.cb, QoSProfile(depth=200))
        self.create_subscription(PoseStamped, "/perception/board_pose", self.pose_cb, QoSProfile(depth=200))
        self.create_subscription(CameraInfo, "/camera/camera_info", self.info_cb, QoSProfile(depth=5))

    def pose_cb(self, m):
        p, q = m.pose.position, m.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pose.write(f"{t:.6f},{p.x},{p.y},{p.z},{q.x},{q.y},{q.z},{q.w}\n")

    def info_cb(self, m):
        if self.K is None:
            self.K = list(m.k)
            with open(self.mp4 + ".camera.txt", "w") as f:
                f.write(f"crop {CROP}\nK {self.K}\nD {list(m.d)}\n")

    def cb(self, msg):
        x, y, w, h = CROP
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[y:y + h, x:x + w]
        if msg.encoding.lower().startswith("rgb"):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        if self.writer is None:
            self.writer = cv2.VideoWriter(self.mp4, cv2.VideoWriter_fourcc(*"mp4v"), 60, (w, h))
        self.writer.write(np.ascontiguousarray(img[:, :, :3]))
        self.csv.write(f"{self.n},{msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9:.6f}\n")
        self.n += 1

    def close(self):
        if self.writer is not None:
            self.writer.release()
        self.csv.close()
        self.pose.close()


def main():
    rclpy.init()
    node = Recorder(sys.argv[1], sys.argv[2], sys.argv[3])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.close()
        print(f"recorded {node.n} frames", flush=True)


if __name__ == "__main__":
    main()
