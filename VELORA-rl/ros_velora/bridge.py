"""Publica los sensores de PyBullet y aplica un Twist por ciclo de simulación."""

import argparse
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from sim.maze_env import MazeEnv


class PyBulletBridge(Node):
    def __init__(self, args):
        super().__init__("velora_pybullet")
        self.env = MazeEnv(level=args.level, split=args.split, gui=args.gui, maze_size=args.maze_size)
        options = {} if args.seed is None else {"maze_seed": args.seed}
        _, self.info = self.env.reset(options=options)
        self.scan_pub = self.create_publisher(LaserScan, "scan", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "goal_pose", 10)
        self.status_pub = self.create_publisher(String, "velora/status", 10)
        self.cmd_sub = self.create_subscription(Twist, "cmd_vel", self.receive, 10)
        self.transforms = TransformBroadcaster(self)
        self.static_transforms = StaticTransformBroadcaster(self)
        self.started = False
        self.finished = False
        self.pending = None
        self.frame_time_ns = -1
        self.last_frame_sent = 0.0
        self.last_command = time.monotonic()
        self.timeout = args.command_timeout
        self.timer = self.create_timer(self.env.dt / args.speed, self.tick)
        self.publish_lidar_transform()

    def publish_lidar_transform(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = "lidar_link"
        lidar = self.env.robot_cfg["lidar"]
        transform.transform.translation.x = float(lidar["offset_x"])
        transform.transform.translation.y = float(lidar["offset_y"])
        transform.transform.translation.z = float(lidar["height"])
        transform.transform.rotation.w = 1.0
        self.static_transforms.sendTransform(transform)

    def receive(self, message):
        if not self.started or self.finished:
            return
        v, w = message.linear.x, message.angular.z
        if math.isfinite(v) and math.isfinite(w):
            self.pending = np.clip([v / self.env.max_v, w / self.env.max_w], -1.0, 1.0)
            self.last_command = time.monotonic()

    def publish_frame(self, *, retry=False):
        if not retry:
            now_ns = self.get_clock().now().nanoseconds
            self.frame_time_ns = max(now_ns, self.frame_time_ns + 1)
        stamp = Time(nanoseconds=self.frame_time_ns).to_msg()
        lidar = self.env.lidar
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "lidar_link"
        scan.angle_increment = 2 * math.pi / lidar.n_rays
        scan.angle_max = (lidar.n_rays - 1) * scan.angle_increment
        scan.scan_time = self.env.dt
        scan.range_min = lidar.min_range
        scan.range_max = lidar.max_range
        ranges = self.env.latest_scan
        scan.ranges = np.where(ranges < lidar.max_range, ranges, np.inf).tolist()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        x, y, yaw = self.info["odom_pose"]
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.orientation.z = math.sin(yaw / 2)
        odom.pose.pose.orientation.w = math.cos(yaw / 2)
        v, w = self.info["applied_action"]
        odom.twist.twist.linear.x = float(v)
        odom.twist.twist.angular.z = float(w)

        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = float(x)
        transform.transform.translation.y = float(y)
        transform.transform.rotation = odom.pose.pose.orientation
        self.transforms.sendTransform(transform)

        goal = PoseStamped()
        goal.header = odom.header
        gx, gy = self.env.maze.cell_center(*self.env.maze.goal)
        goal.pose.position.x = float(gx)
        goal.pose.position.y = float(gy)
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)
        self.odom_pub.publish(odom)
        self.scan_pub.publish(scan)
        self.last_frame_sent = time.monotonic()

    def finish(self, reason):
        self.finished = True
        self.timer.cancel()
        result = {
            "reason": reason, "level": self.info["level"], "seed": self.info["maze_seed"],
            "rows": self.env.maze.rows, "cols": self.env.maze.cols,
            "steps": self.info["steps"], "success": self.info["success"],
            "collision": self.info["collision"], "timeout": self.info["timeout"],
        }
        payload = json.dumps(result)
        self.status_pub.publish(String(data=payload))
        self.status_pub.wait_for_all_acked(Duration(seconds=0.25))
        self.get_logger().info(f"VELORA_RESULT {payload}")
        self.reason = reason

    def tick(self):
        if time.monotonic() - self.last_command > self.timeout:
            self.finish("missing_command")
            return
        if not self.started:
            publishers = (self.scan_pub, self.odom_pub, self.goal_pub)
            if all(pub.get_subscription_count() for pub in publishers) and self.cmd_sub.get_publisher_count():
                self.started = True
                self.publish_frame()
            return
        if self.pending is None:
            if time.monotonic() - self.last_frame_sent >= 0.75:
                self.publish_frame(retry=True)
            return
        command, self.pending = self.pending, None
        _, _, done, truncated, self.info = self.env.step(command)
        if done or truncated:
            self.finish("episode_finished")
        else:
            self.publish_frame()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--level", type=int, choices=range(1, 6), default=5)
    parser.add_argument("--maze-size", type=int, help="tamaño de una cuadrícula procedural")
    parser.add_argument("--split", choices=("train", "val", "test"), default="val")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--command-timeout", type=float, default=15.0)
    args, ros_args = parser.parse_known_args()
    if args.maze_size is not None and (args.level not in (4, 5) or args.maze_size < 2):
        parser.error("--maze-size requiere un nivel procedural (4 o 5) y un tamaño de al menos 2")
    if any(not math.isfinite(value) or value <= 0 for value in (args.speed, args.command_timeout)):
        parser.error("--speed y --command-timeout deben ser positivos y finitos")
    rclpy.init(args=ros_args)
    node = None
    try:
        node = PyBulletBridge(args)
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.25)
        return int(node.finished and node.reason != "episode_finished")
    except KeyboardInterrupt:
        return 130
    finally:
        if node is not None:
            node.env.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
