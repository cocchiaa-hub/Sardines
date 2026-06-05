#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped, Pose2D

import numpy as np
import math
import yaml
import os
import cv2


class SardinesDriver(Node):

    def __init__(self):

        super().__init__('sardines_driver')

        # Subscriptions: Map, Detector, and Odometry

        self.vision_sub = self.create_subscription(
            Pose2D,
            '/cube_detection_status',
            self.vision_callback,
            10)

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10)

        # Publish command to control turtlebot

        self.velocity_publisher = self.create_publisher(
            TwistStamped,
            '/cmd_vel',
            10)

        # Parameter

        self.x_wall_distance = 0.5
        self.y_step_distance = 1.0

        # Sensor/Tracking Variables

        self.detected_cube = False
        self.cube_x_error = 0.0

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0

        # Waypoint/Map tracking

        self.search_waypoints = []
        self.current_waypoint_idx = 0

        self.load_map_from_desktop()

        # Non-blocking brain loop (20Hz)

        self.get_logger().info("Creating timer")
        self.timer = self.create_timer(
            0.05,
            self.control_loop)
        self.get_logger().info("Timer Created")

        self.get_logger().info(
            'Direct Search Active. Scanning Outside Perimeter...')

    def publish_move(self, lin_x, ang_z):

        out = TwistStamped()

        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "base_link"

        out.twist = Twist()

        out.twist.linear.x = float(lin_x)
        out.twist.angular.z = float(ang_z)

        self.velocity_publisher.publish(out)

    def load_map_from_desktop(self):

        # Reads the yaml and pgm files on the desktop
        # to build coordinate grid

        desktop_path = os.path.expanduser('~/Desktop')

        yaml_path = os.path.join(
            desktop_path,
            'cube_detection_map.yaml')

        if not os.path.exists(yaml_path):

            self.get_logger().error(
                f"Could not find map file at: {yaml_path}")

            return

        # Read map configuration parameters
        # from the YAML file

        with open(yaml_path, 'r') as file:

            map_config = yaml.safe_load(file)

        # Extract resolution and grid origin metrics

        resolution = map_config['resolution']
        origin_x = map_config['origin'][0]
        origin_y = map_config['origin'][1]

        # Load associated black-and-white PGM map image

        image_name = map_config['image']

        pgm_path = os.path.join(
            desktop_path,
            image_name)

        map_image = cv2.imread(
            pgm_path,
            cv2.IMREAD_GRAYSCALE)

        if map_image is None:

            self.get_logger().error(
                f"Could not load image at: {pgm_path}")

            return

        # Extract black pixels

        wall_pixels = np.argwhere(map_image < 50)

        if len(wall_pixels) > 0:

            min_row, min_col = np.min(
                wall_pixels,
                axis=0)

            max_row, max_col = np.max(
                wall_pixels,
                axis=0)

            # Flip coordinates matching ROS origin

            height = map_image.shape[0]

            ros_min_row = height - max_row
            ros_max_row = height - min_row

            # Convert pixel coordinates into meters

            min_x = min_col * resolution + origin_x
            max_x = max_col * resolution + origin_x

            min_y = ros_min_row * resolution + origin_y
            max_y = ros_max_row * resolution + origin_y

            # Apply safety buffer from walls

            search_min_x = min_x + self.x_wall_distance
            search_max_x = max_x - self.x_wall_distance

            search_min_y = min_y + self.x_wall_distance
            search_max_y = max_y - self.x_wall_distance

            # Bottom edge

            for x in np.arange(
                    search_min_x,
                    search_max_x,
                    self.y_step_distance):

                self.search_waypoints.append(
                    (x, search_min_y))

            # Right edge

            for y in np.arange(
                    search_min_y,
                    search_max_y,
                    self.y_step_distance):

                self.search_waypoints.append(
                    (search_max_x, y))

            # Top edge

            for x in np.arange(
                    search_max_x,
                    search_min_x,
                    -self.y_step_distance):

                self.search_waypoints.append(
                    (x, search_max_y))

            # Left edge

            for y in np.arange(
                    search_max_y,
                    search_min_y,
                    -self.y_step_distance):

                self.search_waypoints.append(
                    (search_min_x, y))

            self.get_logger().info(
                f"Successfully generated "
                f"{len(self.search_waypoints)} path goals "
                f"from Desktop file.")

    def vision_callback(self, msg):
        self.get_logger().info(
            f"Cube msg: x={msg.x}, y={msg.y}"
        )
        # Intercepts tracking data from FastDDS

        self.cube_x_error = msg.x

        if msg.y == 1.0:
            self.detected_cube = True
        else:
            self.detected_cube = False

    def odom_callback(self, msg):

        self.get_logger().info(
            f"Odom: x={self.robot_x:.2f}, "
            f"y={self.robot_y:.2f}, "
            f"theta={self.robot_theta:.2f}"
        )
        # Tracks where the robot is located

        pos = msg.pose.pose.position

        self.robot_x = pos.x
        self.robot_y = pos.y

        # Quaternion to Yaw Heading Angle

        q = msg.pose.pose.orientation

        siny_cosp = 2 * (
            q.w * q.z +
            q.x * q.y)

        cosy_cosp = 1 - 2 * (
            q.y * q.y +
            q.z * q.z)

        self.robot_theta = math.atan2(
            siny_cosp,
            cosy_cosp)

    def control_loop(self):
        self.get_logger().info("Control loop running")
        linear_speed = 0.0
        angular_speed = 0.0

        # ============================================================
        # PRIORITY 1: RED CUBE DETECTED
        # ============================================================

        if self.detected_cube:

            if abs(self.cube_x_error) < 15:

                self.get_logger().info(
                    '!!! HIDDEN !!! Object reached successfully via map search.')

                self.publish_move(0.0, 0.0)

            else:

                self.get_logger().warn(
                    'Vision tracking override! Steering toward red cube.')

                angular_speed = (
                    float(self.cube_x_error) * 0.003)

                linear_speed = 0.12

                self.publish_move(
                    linear_speed,
                    angular_speed)

            return

        # Wait until desktop extraction completes

        if not self.search_waypoints:
            return

        # ============================================================
        # PRIORITY 2: DRIVE PATH STEPS GENERATED FROM MAP
        # ============================================================

        if self.current_waypoint_idx < len(self.search_waypoints):

            goal_x, goal_y = self.search_waypoints[
                self.current_waypoint_idx]

            distance_to_goal = math.sqrt(
                (goal_x - self.robot_x) ** 2 +
                (goal_y - self.robot_y) ** 2)

            desired_angle = math.atan2(
                goal_y - self.robot_y,
                goal_x - self.robot_x)

            angle_error = (
                desired_angle -
                self.robot_theta)

            angle_error = math.atan2(
                math.sin(angle_error),
                math.cos(angle_error))

            self.get_logger().info(
                f"Goal=({goal_x:.2f},{goal_y:.2f}) "
                f"Robot=({self.robot_x:.2f},{self.robot_y:.2f}) "
                f"Dist={distance_to_goal:.2f} "
                f"AngleErr={angle_error:.2f}"
            )

            if distance_to_goal > 0.2:

                if abs(angle_error) > 0.4:

                    # Point toward waypoint

                    angular_speed = (
                        0.4 if angle_error > 0
                        else -0.4)

                    linear_speed = 0.0

                else:

                    # Move forward while tracking heading

                    linear_speed = 0.15
                    angular_speed = angle_error * 0.5

            else:

                self.get_logger().info(
                    f'Map step checkpoint '
                    f'{self.current_waypoint_idx} cleared.')

                self.current_waypoint_idx += 1

        # ============================================================
        # PRIORITY 3: SPIRAL SEARCH
        # ============================================================

        else:

            self.get_logger().info(
                'Outside map cleared. Shifting search focus INSIDE...')

            linear_speed = 0.12
            angular_speed = 0.2

        self.publish_move(
            linear_speed,
            angular_speed)


def main(args=None):

    rclpy.init(args=args)

    node = SardinesDriver()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':

    main()
