"""Receive-only CAN frame statistics, with no SDK or control subscriptions."""

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .feedback_health import FRAME_IDS, FeedbackHealth


class PiperCanObserver(Node):
    def __init__(self):
        super().__init__('piper_can_observer')
        self.can_name = self.declare_parameter('can_name', 'can1').value
        self.publisher = self.create_publisher(String, '/piper/can_feedback_health', 1)
        self.create_timer(1.0, self.publish_health)
        self.monitor = FeedbackHealth(self.can_name)

    def publish_health(self):
        self.publisher.publish(String(data=json.dumps({
            'channel': self.can_name,
            'listener_healthy': self.monitor.is_healthy(),
            'frames': self.monitor.diagnostics(FRAME_IDS),
        })))

    def destroy_node(self):
        self.monitor.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PiperCanObserver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
