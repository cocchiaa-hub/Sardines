#!/usr/bin/env python3

import rclpy
import math
import numpy as np

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from data_reader.robot_helper_functions import (
    euler_from_quaternion,
    normalize_angle
)


class AvoidObstacles(Node):

    def __init__(self):

        super().__init__('avoid_obstacles')

        # Publisher for robot velocity
        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        #
        # QoS REQUIRED for real turtlebot laser scan
        #
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # Laser subscriber
        self.laser_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.laser_callback,
            qos_profile
        )

        # Odometry subscriber
        self.odom_subscriber = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # Movement message
        self.msg = Twist()

        #
        # Instance variables
        #

        # Front distance
        self.front = None

        # Left and right space
        self.left_space = None
        self.right_space = None

        # Robot orientation
        self.yaw = 0.0

        # Initialization flag
        self.init = False

    #
    # LASER CALLBACK
    #
    def laser_callback(self, msg):

        ranges = np.array(msg.ranges)

        #
        # FRONT WEDGE
        # Using multiple laser values is better than one point
        #

        front_left = ranges[0:10]
        front_right = ranges[-10:]

        front_wedge = np.concatenate((front_left, front_right))

        # Remove invalid readings
        front_wedge = front_wedge[np.isfinite(front_wedge)]

        if len(front_wedge) > 0:
            self.front = np.min(front_wedge)

        #
        # LEFT SPACE
        #
        left = ranges[60:120]
        left = left[np.isfinite(left)]

        if len(left) > 0:
            self.left_space = np.mean(left)

        #
        # RIGHT SPACE
        #
        right = ranges[240:300]
        right = right[np.isfinite(right)]

        if len(right) > 0:
            self.right_space = np.mean(right)

    #
    # ODOM CALLBACK
    #
    def odom_callback(self, msg):

        quaternion = msg.pose.pose.orientation

        (roll, pitch, yaw) = euler_from_quaternion(quaternion)

        self.yaw = yaw

    #
    # STOP ROBOT
    #
    def stop_robot(self):

        self.msg.linear.x = 0.0
        self.msg.angular.z = 0.0

        self.publisher.publish(self.msg)

    #
    # DRIVE FORWARD
    #
    def drive_forward(self, speed=0.1):

        self.msg.linear.x = speed
        self.msg.angular.z = 0.0

        self.publisher.publish(self.msg)

    #
    # ROTATE ROBOT USING ODOMETRY
    #
    def rotate_robot(self, angle_deg):

        #
        # Decide best direction based on free space
        #

        if self.left_space > self.right_space:
            direction = 1.0
            self.get_logger().info("Turning LEFT")
        else:
            direction = -1.0
            self.get_logger().info("Turning RIGHT")

        angle_rad = math.radians(angle_deg)

        #
        # Calculate target orientation
        #

        target_yaw = normalize_angle(
            self.yaw + direction * angle_rad
        )

        #
        # Rotate until target reached
        #

        while rclpy.ok():

            angle_error = normalize_angle(
                target_yaw - self.yaw
            )

            #
            # Stop when close enough
            #

            if abs(angle_error) < 0.05:
                break

            #
            # Proportional turning speed
            #

            self.msg.linear.x = 0.0
            self.msg.angular.z = 0.5 * direction

            self.publisher.publish(self.msg)

            rclpy.spin_once(self)

        self.stop_robot()

    #
    # MAIN CONTROL LOOP
    #
    def run(self):

        #
        # WAIT FOR REAL SENSOR VALUES
        #

        while rclpy.ok() and self.init is False:

            rclpy.spin_once(self)

            if self.front is not None:
                self.init = True

        self.get_logger().info("Robot initialized")

        #
        # MAIN LOOP
        #

        while rclpy.ok():

            rclpy.spin_once(self)

            #
            # Move forward if path is clear
            #

            if self.front > 0.5:

                #
                # Proportional speed control
                # Faster when more space ahead
                #

                speed = min(0.25, 0.1 + self.front * 0.1)

                self.drive_forward(speed)

            else:

                #
                # Obstacle detected
                #

                self.get_logger().info(
                    f"Obstacle detected at {self.front:.2f} meters"
                )

                self.stop_robot()

                #
                # Rotate 45 degrees
                #

                self.rotate_robot(45)

        self.stop_robot()


def main(args=None):

    rclpy.init(args=args)

    robot = AvoidObstacles()

    robot.run()

    robot.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()