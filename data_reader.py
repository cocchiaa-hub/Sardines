import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class DataReader(Node):
    def __init__(self):
        # Initialize the node with the name 'dataReader'
        super().__init__('dataReader')

        # Subscribe to the '/scan' topic
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        self.subscription  # Prevent unused variable warning

    def scan_callback(self, msg):
        """
        Callback function that executes every time a LaserScan message is received.
        It prints the laser data at FOUR specific locations.
        """
        ranges = msg.ranges
        num_readings = len(ranges)

        # Ensure we actually have data to read
        if num_readings >= 4:
            # Dynamically calculate indices for 0, 90, 180, and 270 degrees.
            # This works regardless of the specific LiDAR's resolution.
            idx_front = 0
            idx_left = int(num_readings * 0.25)
            idx_back = int(num_readings * 0.50)
            idx_right = int(num_readings * 0.75)

            # Extract the distance values at those locations
            front_dist = ranges[idx_front]
            left_dist = ranges[idx_left]
            back_dist = ranges[idx_back]
            right_dist = ranges[idx_right]

            # Print the data
            self.get_logger().info(
                f'\n--- Laser Data ---\n'
                f'Front (0°):   {front_dist:.2f} m\n'
                f'Left  (90°):  {left_dist:.2f} m\n'
                f'Back  (180°): {back_dist:.2f} m\n'
                f'Right (270°): {right_dist:.2f} m'
            )


def main(args=None):
    rclpy.init(args=args)

    # Instantiate the node
    data_reader_node = DataReader()

    # Spin the node so the callback function is called
    rclpy.spin(data_reader_node)

    # Clean up and shutdown
    data_reader_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()