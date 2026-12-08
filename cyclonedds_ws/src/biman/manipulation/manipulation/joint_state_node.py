import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy

from sensor_msgs.msg import JointState
from unitree_hg.msg import LowState

from manipulation.r1_joints import MOTOR_JOINTS


class LowStateToJointStates(Node):
    """Republish the R1's /lowstate motor readings as sensor_msgs/JointState.

    robot_state_publisher turns /joint_states plus the URDF into TF for every link.
    /lowstate arrives at ~500 Hz; this publishes the latest reading at publish_rate.
    """

    def __init__(self):
        super().__init__("lowstate_to_joint_states")

        low_state_topic = self.declare_parameter("low_state_topic", "/lowstate").value
        joint_states_topic = self.declare_parameter("joint_states_topic", "/joint_states").value
        publish_rate = self.declare_parameter("publish_rate", 100.0).value

        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_ = self.create_subscription(LowState, low_state_topic, self.low_state_callback, state_qos)
        self.pub_ = self.create_publisher(JointState, joint_states_topic, 10)

        self.motors_ = list(MOTOR_JOINTS)
        self.names_ = [MOTOR_JOINTS[i] for i in self.motors_]
        self.state_ = None
        self.timer_ = self.create_timer(1.0 / publish_rate, self.timer_callback)
        self.get_logger().info(f"{low_state_topic} -> {joint_states_topic} at {publish_rate:.0f} Hz")

    def low_state_callback(self, msg):
        self.state_ = msg

    def timer_callback(self):
        state = self.state_
        if state is None:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names_
        msg.position = [float(state.motor_state[i].q) for i in self.motors_]
        msg.velocity = [float(state.motor_state[i].dq) for i in self.motors_]
        msg.effort = [float(state.motor_state[i].tau_est) for i in self.motors_]
        self.pub_.publish(msg)


def main(args=None):
    try:
        rclpy.init(args=args)
        node = LowStateToJointStates()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
