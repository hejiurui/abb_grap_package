#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from abbsort_msgs.msg import DetectedParcel


class FakeRegionPublisher(Node):
    def __init__(self):
        super().__init__("fake_region_publisher")
        self.declare_parameter("region_id", "山东")
        self.declare_parameter("code_id", "SD")
        self.declare_parameter("color_id", "red")
        self.declare_parameter("rate_hz", 1.0)

        self.publisher = self.create_publisher(DetectedParcel, "/sorting/region", 10)
        period = 1.0 / float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(period, self.publish_region)
        self.get_logger().info(
            f"fake_region_publisher: {self.get_parameter('region_id').value}"
        )

    def publish_region(self):
        msg = DetectedParcel()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.region_id = self.get_parameter("region_id").value
        msg.code_id = self.get_parameter("code_id").value
        msg.color_id = self.get_parameter("color_id").value
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = FakeRegionPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
