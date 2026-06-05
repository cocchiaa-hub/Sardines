#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist, Pose2D
from cv_bridge import CvBridge
import cv2
import numpy as np

class RedCubeDetector(Node):
    def __init__(self):
        super().__init__('red_cube_detector')

        # Subscribe to 'image_tools cam2image'
        self.subscription = self.create_subscription(
            Image,
            '/image',
            self.image_callback,
            10)

        # Publish tracking for driver node
        self.status_publisher = self.create_publisher(
            Pose2D,
            '/cube_detection_status',
            10)

        self.bridge = CvBridge()
        self.get_logger().info('Cube Detector initialized. Listening to /image..')

    def image_callback(self, msg):
        # Convert ROS2 Image matrix to OpenCV BGR format
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        height, width, _ = cv_image.shape
        screen_center = width // 2

        # Convert/Filter HSV
        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # HSV band boundaries for Red
        lower_red1 = np.array([0, 120, 70])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 120, 70])
        upper_red2 = np.array([180, 255, 255])

        # Combine frequency bands
        mask1 = cv2.inRange(hsv_image, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv_image, lower_red2, upper_red2)
        red_mask = mask1 + mask2

        # Filter out noise
        kernel = np.ones((5, 5), np.uint8)
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)

        # Extract everything matching red filters
        contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

	# Setup message for communication
        status_msg = Pose2D()
        status_msg.x = 0.0      # Holds cube_x_error
        status_msg.y = 0.0      # Holds detection boolean (0.0 = False, 1.0 = True)



        for contour in contours:
            # Ignore background red pixels
            if cv2.contourArea(contour) < 800:
                continue

            # Count corners of shape
            perimeter = cv2.arcLength(contour, True)
            approx = cv2.approxPolyDP(contour, 0.04 * perimeter, True)

            # Determine whether shape is square
            if len(approx) == 4:
                status_msg.y = 1.0
                M = cv2.moments(contour)
                if M["m00"] != 0:
                    cX = int(M["m10"] / M["m00"])
                    status_msg.x = float(screen_center - cX) # Compute offset error

                # Visual feedback on the desktop frame
                cv2.drawContours(cv_image, [approx], -1, (0, 255, 0), 3)

                self.get_logger().info('Target Identified: Red Square Detected!')
                break

        # Send the tracking data packet over FastDDS to driver node
        self.status_publisher.publish(status_msg)

        cv2.imshow("TurtleBot Vision Test Pipeline", cv_image)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = RedCubeDetector()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
