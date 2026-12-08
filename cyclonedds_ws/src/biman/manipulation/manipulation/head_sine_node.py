import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from biman_msgs.msg import AngleState

from manipulation.lowlevel_cmd_node import STAND_POSE
from manipulation.r1_joints import HEAD_PITCH
from manipulation.unitree_crc import NUM_MOTORS


class HeadSine(Node):
    """Nod the head: publish head pitch = stand pitch + amplitude * sin(2 pi f t) on /desired_angles.

    The amplitude eases in over one period so the motion starts gently. When this
    node stops, low_level_cmd keeps holding the last angle it received.
    """

    def __init__(self):
        super().__init__("head_sine")

        topic = self.declare_parameter("desired_angles_topic", "/desired_angles").value
        self.joint_ = self.declare_parameter("joint", HEAD_PITCH).value
        self.amplitude_ = self.declare_parameter("amplitude", 0.2).value  # rad
        self.frequency_ = self.declare_parameter("frequency", 0.2).value  # Hz
        self.center_ = self.declare_parameter("center", STAND_POSE[self.joint_]).value
        rate_hz = self.declare_parameter("rate_hz", 50.0).value

        self.pub_ = self.create_publisher(AngleState, topic, 10)
        self.start_time_ = self.get_clock().now()
        self.timer_ = self.create_timer(1.0 / rate_hz, self.timer_callback)

        self.get_logger().info(
            f"Motor {self.joint_}: {self.center_:+.3f} +/- {self.amplitude_:.3f} rad at "
            f"{self.frequency_:.2f} Hz on {topic}")

    def timer_callback(self):
        t = (self.get_clock().now() - self.start_time_).nanoseconds * 1e-9
        ramp = min(t * self.frequency_, 1.0) if self.frequency_ > 0 else 1.0
        angle = self.center_ + ramp * self.amplitude_ * math.sin(2.0 * math.pi * self.frequency_ * t)

        msg = AngleState()
        msg.is_active = [False] * NUM_MOTORS
        msg.values = [0.0] * NUM_MOTORS
        msg.is_active[self.joint_] = True
        msg.values[self.joint_] = angle
        self.pub_.publish(msg)


def main(args=None):
    try:
        rclpy.init(args=args)
        node = HeadSine()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
