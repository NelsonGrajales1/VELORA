"""Convierte /scan, /odom y /goal_pose en comandos de velocidad para VELORA."""

import argparse
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from eval.grid_navigation import GridNavigator
from sim.load_config import DEFAULT_ENV_CFG, load_robot_config, load_yaml
from sim.maze_generator import make_level
from sim.preprocess import build_observation, lidar_to_bins, wrap_angle


class RosController(Node):
    def __init__(self, args):
        super().__init__("velora_controller")
        robot = load_robot_config()
        config = load_yaml(DEFAULT_ENV_CFG)
        level = config["curriculum"]["levels"][args.level]
        if args.maze_size is not None:
            level = {**level, "rows": args.maze_size, "cols": args.maze_size}
        self.lidar = robot["lidar"]
        self.dt = robot["control"]["dt"]
        self.max_v = robot["robot"]["max_linear_vel"]
        self.max_w = robot["robot"]["max_angular_vel"]
        pitch = config["maze"]["cell_size"]
        self.ray_angles = np.linspace(0.0, math.tau, self.lidar["n_rays"], endpoint=False)
        self.frames = {}
        self.last_stamp = (-1, -1)
        self.last_command = None
        self.previous_action = np.zeros(2, dtype=np.float32)
        self.observation_history = deque(maxlen=config["lidar_env"]["stack_frames"])
        self.navigator = None
        self.normalizer = None
        self.initialized = False
        self.published_command = False
        if args.model:
            from stable_baselines3 import PPO
            from stable_baselines3.common.vec_env import VecNormalize

            from export.dummy_env import make_dummy_vecenv

            self.model = PPO.load(args.model, device="cpu")
            self.normalizer = VecNormalize.load(args.vecnormalize, make_dummy_vecenv())
            self.normalizer.training = False
            self.normalizer.norm_reward = False
            if level["kind"] == "corridor":
                layout = make_level(level, seed=0, cell_size=pitch)
                self.goal_scale = math.hypot(layout.rows, layout.cols) * pitch
            else:
                self.goal_scale = math.hypot(level["rows"], level["cols"]) * pitch
        else:
            self.navigator = GridNavigator(
                level["rows"], pitch, config["maze"]["wall_thickness"], self.ray_angles,
                self.lidar["max_range"], self.dt, self.max_v, self.max_w,
            )
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(LaserScan, "scan", self.receive_scan, 10)
        self.create_subscription(Odometry, "odom", self.receive_odom, 10)
        self.create_subscription(PoseStamped, "goal_pose", self.receive_goal, 10)

    def receive_scan(self, message):
        self.receive("scan", message)

    def receive_odom(self, message):
        self.receive("odom", message)

    def receive_goal(self, message):
        self.receive("goal", message)

    def receive(self, name, message):
        stamp = message.header.stamp
        key = (stamp.sec, stamp.nanosec)
        if key == self.last_stamp and name == "scan" and self.last_command is not None:
            self.cmd_pub.publish(self.last_command)
        if key <= self.last_stamp:
            return
        self.frames.setdefault(key, {})[name] = message
        while len(self.frames) > 16:
            del self.frames[min(self.frames)]
        frame = self.frames.get(key, {})
        if len(frame) != 3:
            return
        self.last_stamp = key
        self.last_command = None
        self.frames = {candidate: data for candidate, data in self.frames.items() if candidate > key}
        self.control(frame["scan"], frame["odom"], frame["goal"])

    def control(self, scan, odom, goal):
        if not scan.ranges or goal.header.frame_id != odom.header.frame_id:
            self.get_logger().error("El LiDAR está vacío o la meta y la odometría usan marcos distintos.")
            return
        position = odom.pose.pose.position
        q = odom.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        dx = goal.pose.position.x - position.x
        dy = goal.pose.position.y - position.y
        distance = math.hypot(dx, dy)
        angle = wrap_angle(math.atan2(dy, dx) - yaw)
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        max_range = self.lidar["max_range"]
        ranges = np.where(
            np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max),
            ranges, max_range,
        )
        canonical = (
            len(ranges) == len(self.ray_angles) and math.isclose(scan.angle_min, 0.0, abs_tol=1e-6)
            and math.isclose(scan.angle_increment, math.tau / len(ranges), rel_tol=1e-6)
        )
        if self.navigator is not None:
            if not canonical:
                self.get_logger().error("El navegador requiere el barrido circular del puente PyBullet.")
                return
            pose = (position.x, position.y, yaw)
            if not self.initialized:
                self.navigator.reset(pose, distance, angle)
                self.initialized = True
            action = self.navigator.act(ranges, pose)
        else:
            angles = self.ray_angles if canonical else scan.angle_min + scan.angle_increment * np.arange(len(ranges))
            sectors = lidar_to_bins(
                ranges, sectors=self.lidar["sectors"], min_range=self.lidar["min_range"],
                max_range=max_range, angles_rad=angles,
                beam_offset_rad=math.radians(self.lidar["beam_offset_deg"]),
            )
            if not self.observation_history:
                self.observation_history.extend([sectors] * self.observation_history.maxlen)
            self.observation_history.append(sectors)
            obs = build_observation(
                np.stack(self.observation_history), distance / self.goal_scale,
                angle, *self.previous_action,
            )
            action, _ = self.model.predict(self.normalizer.normalize_obs(obs), deterministic=True)
        action = np.clip(action, -1.0, 1.0)
        self.previous_action = action
        command = Twist()
        command.linear.x = float(action[0]) * self.max_v
        command.angular.z = float(action[1]) * self.max_w
        self.cmd_pub.publish(command)
        self.last_command = command
        if not self.published_command:
            self.get_logger().info("Primer comando publicado en cmd_vel.")
            self.published_command = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--level", type=int, choices=range(1, 6), default=5)
    parser.add_argument("--maze-size", type=int, help="tamaño de una cuadrícula procedural")
    parser.add_argument("--model")
    parser.add_argument("--vecnormalize")
    args, ros_args = parser.parse_known_args()
    if bool(args.model) != bool(args.vecnormalize):
        parser.error("--model y --vecnormalize se requieren juntos")
    if args.maze_size is not None and (args.level not in (4, 5) or args.maze_size < 2):
        parser.error("--maze-size requiere un nivel procedural (4 o 5) y un tamaño de al menos 2")
    if not args.model and args.level not in (4, 5):
        parser.error("El navegador requiere nivel 4 o 5. Para los otros niveles carga un modelo PPO.")
    rclpy.init(args=ros_args)
    node = None
    try:
        node = RosController(args)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node.normalizer is not None:
                node.normalizer.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
