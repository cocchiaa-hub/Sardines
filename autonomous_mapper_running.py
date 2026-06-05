#!/usr/bin/env python3
"""
autonomous_mapper.py
====================
TurtleBot3 autonomous mapping node for ROS2 + slam_toolbox.

This node drives the robot around the environment while slam_toolbox
builds the map in the background. Obstacle avoidance is based on the
existing AvoidObstacles logic in avoid_obstacles.py.

Prerequisites
-------------
  ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
  ros2 launch slam_toolbox online_async_launch.py   # or online_sync

Then run this node:
  ros2 run data_reader autonomous_mapper

Save the finished map:
  ros2 run nav2_map_server map_saver_cli -f ~/my_map
"""

import rclpy
import math
import time
import numpy as np

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from data_reader.robot_helper_functions import (
    euler_from_quaternion,
    normalize_angle,
)


# ---------------------------------------------------------------------------
# Tuning constants
# ---------------------------------------------------------------------------
OBSTACLE_STOP_DIST   = 0.45   # metres – stop when front is closer than this
OBSTACLE_SLOW_DIST   = 0.80   # metres – start slowing below this distance
MAX_SPEED            = 0.22   # m/s  (TurtleBot3 Burger max ≈ 0.22)
MIN_SPEED            = 0.05   # m/s
TURN_SPEED           = 0.5    # rad/s
ANGLE_TOLERANCE      = 0.04   # rad  (~2.3°)
SPIN_INTERVAL        = 30.0   # seconds between full 360° survey spins
FRONT_WEDGE_HALF     = 15     # laser indices either side of 0° for front cone
LEFT_SECTOR_START    = 50
LEFT_SECTOR_END      = 130
RIGHT_SECTOR_START   = 230
RIGHT_SECTOR_END     = 310


class AutonomousMapper(Node):
    """
    Wanders the environment, avoids obstacles, and lets slam_toolbox
    build a map from the /scan topic automatically.
    """

    def __init__(self):
        super().__init__('autonomous_mapper')

        # ------------------------------------------------------------------
        # Publishers
        # ------------------------------------------------------------------
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ------------------------------------------------------------------
        # Subscribers
        # ------------------------------------------------------------------
        laser_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10,
        )
        self.create_subscription(LaserScan, '/scan',  self.laser_cb,  laser_qos)
        self.create_subscription(Odometry,  '/odom',  self.odom_cb,   10)

        # ------------------------------------------------------------------
        # State
        # ------------------------------------------------------------------
        self.front       : float | None = None   # min dist in front wedge
        self.left_space  : float | None = None   # mean dist to the left
        self.right_space : float | None = None   # mean dist to the right
        self.yaw         : float        = 0.0
        self.ready       : bool         = False  # True once first scan arrives
        self._last_spin  : float        = 0.0    # timestamp of last survey spin

        self.get_logger().info(
            "AutonomousMapper started – waiting for first laser scan …"
        )

    # -----------------------------------------------------------------------
    # Callbacks
    # -----------------------------------------------------------------------

    def laser_cb(self, msg: LaserScan):
        ranges = np.array(msg.ranges, dtype=float)

        # --- front wedge (indices 0..N and N-k..N wrap around) -------------
        fl = ranges[:FRONT_WEDGE_HALF]
        fr = ranges[-FRONT_WEDGE_HALF:]
        wedge = np.concatenate((fl, fr))
        wedge = wedge[np.isfinite(wedge)]
        if wedge.size:
            self.front = float(np.min(wedge))

        # --- left sector ---------------------------------------------------
        left = ranges[LEFT_SECTOR_START:LEFT_SECTOR_END]
        left = left[np.isfinite(left)]
        if left.size:
            self.left_space = float(np.mean(left))

        # --- right sector --------------------------------------------------
        right = ranges[RIGHT_SECTOR_START:RIGHT_SECTOR_END]
        right = right[np.isfinite(right)]
        if right.size:
            self.right_space = float(np.mean(right))

        if not self.ready and self.front is not None:
            self.ready = True

        print(f"[SCAN]    front={self.front:.2f}m  left={self.left_space:.2f}m  right={self.right_space:.2f}m"
              if self.front and self.left_space and self.right_space else
              f"[SCAN]    front={self.front}")

    def odom_cb(self, msg: Odometry):
        q = msg.pose.pose.orientation
        _, _, self.yaw = euler_from_quaternion(q)
        print(f"[ODOM]    yaw={math.degrees(self.yaw):.1f}°")

    # -----------------------------------------------------------------------
    # Motion primitives
    # -----------------------------------------------------------------------

    def _publish(self, linear: float, angular: float):
        msg = Twist()
        msg.linear.x  = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)
        print(f"[CMD_VEL] linear.x={linear:.3f}  angular.z={angular:.3f}")

    def stop(self):
        self._publish(0.0, 0.0)

    def drive(self, speed: float):
        """Drive straight at *speed* (m/s)."""
        self._publish(speed, 0.0)

    def rotate_to(self, target_yaw: float):
        """
        Rotate in-place until the robot's yaw matches *target_yaw* (rad).
        Uses proportional control and reads odometry via spin_once.
        """
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            error = normalize_angle(target_yaw - self.yaw)
            if abs(error) < ANGLE_TOLERANCE:
                break
            sign = 1.0 if error > 0 else -1.0
            # Proportional – clamp between a minimum and TURN_SPEED
            speed = max(0.15, min(TURN_SPEED, abs(error) * 1.5)) * sign
            self._publish(0.0, speed)
        self.stop()

    def rotate_degrees(self, degrees: float, direction: float = 0.0):
        """
        Rotate by *degrees* relative to current heading.
        *direction*: +1 = left/CCW, -1 = right/CW, 0 = choose by free space.
        """
        if direction == 0.0:
            ls = self.left_space  or 0.0
            rs = self.right_space or 0.0
            direction = 1.0 if ls >= rs else -1.0
            side = "LEFT" if direction > 0 else "RIGHT"
            self.get_logger().info(
                f"Choosing to turn {side} "
                f"(left={ls:.2f} m, right={rs:.2f} m)"
            )

        target = normalize_angle(self.yaw + direction * math.radians(degrees))
        self.rotate_to(target)

    def survey_spin(self):
        """Do a full 360° rotation so slam_toolbox sees the whole room."""
        self.get_logger().info("hello",1)
        self.get_logger().info("Performing 360° survey spin … please change")
        self.get_logger().info("hello",2)
        target = normalize_angle(self.yaw + 2 * math.pi)
        print("past")
        # We cannot simply rotate_to target_yaw + 2π (it normalises back),
        # so we step in 45° increments instead.
        for i in range(8):
            self.rotate_degrees(45, direction=1.0)
            rclpy.spin_once(self, timeout_sec=0.1)
            i = i+1;
            print(i)
        self.get_logger().info("Survey spin complete.")

    # -----------------------------------------------------------------------
    # Main exploration loop
    # -----------------------------------------------------------------------

    def run(self):
        # Wait for the first laser reading
        self.get_logger().info("Waiting for sensor data …")
        while rclpy.ok() and not self.ready:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("Sensors ready – starting autonomous mapping HEEEEEEEEEEEEEEEEELP.")
        print("START SPIN")
        self._last_spin = time.time()

        while rclpy.ok():
            print("IN WHILE")
            rclpy.spin_once(self, timeout_sec=0.05)

            if self.front is None:
                continue

            # ----------------------------------------------------------------
            # Periodic survey spin to improve map coverage
            # ----------------------------------------------------------------
            if time.time() - self._last_spin > SPIN_INTERVAL:
                ("[DECISION] Trigger survey spin")
                self.stop()
                self.survey_spin()
                self._last_spin = time.time()
                continue

            # ----------------------------------------------------------------
            # Obstacle handling
            # ----------------------------------------------------------------
            if self.front < OBSTACLE_STOP_DIST:
                self.get_logger().info(
                    f"Obstacle at {self.front:.2f} m – stopping and turning."
                )
                print(f"[DECISION] OBSTACLE detected at {self.front:.2f}m — stopping and turning")
                self.stop()
                # Choose turn angle based on how tight the space is
                turn_angle = 90 if self.front < 0.25 else 45
                print(f"[DECISION] Turning {turn_angle}°")
                self.rotate_degrees(turn_angle)

            # ----------------------------------------------------------------
            # Free path – drive forward with proportional speed
            # ----------------------------------------------------------------
            else:
                # Scale speed: slow near obstacles, fast when clear
                if self.front < OBSTACLE_SLOW_DIST:
                    t = (self.front - OBSTACLE_STOP_DIST) / (
                        OBSTACLE_SLOW_DIST - OBSTACLE_STOP_DIST
                    )
                    speed = MIN_SPEED + t * (MAX_SPEED - MIN_SPEED)
                    print(f"[DECISION] SLOWING — front={self.front:.2f}m  speed={speed:.3f}m/s")
                else:
                    speed = MAX_SPEED
                    print(f"[DECISION] DRIVING — front={self.front:.2f}m  speed={speed:.3f}m/s")
                self.drive(speed)

        self.stop()
        self.get_logger().info("Mapping node shut down.")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = AutonomousMapper()
    try:
        node.run()
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt – stopping robot.")
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
