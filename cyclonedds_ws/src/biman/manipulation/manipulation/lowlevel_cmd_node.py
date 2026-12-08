import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy

from unitree_hg.msg import LowCmd, LowState

from manipulation.r1_joints import load_joint_limits, MOTOR_JOINTS
from manipulation.unitree_crc import lowcmd_crc, NUM_MOTORS

from biman_msgs.msg import AngleState

# Joint positions (rad) read from /lowstate while the R1 was in its standing mode.
# Only these 26 motors exist (mode=1 in LowState); the other slots read mode=0 and stay off.
STAND_POSE = {
    # left leg: hip pitch, hip roll, hip yaw, knee, ankle pitch, ankle roll
    0: -0.2989, 1: 0.0361, 2: -0.1391, 3: 0.4032, 4: -0.1261, 5: -0.0582,
    # right leg
    6: -0.3015, 7: -0.0358, 8: 0.1391, 9: 0.4018, 10: -0.1365, 11: 0.0571,
    # waist: roll, yaw
    12: -0.0005, 13: 0.0009,
    # left arm (5 joints; 18 is the elbow)
    15: 0.1943, 16: 0.1826, 17: -0.0037, 18: 0.8082, 19: -0.0020,
    # right arm
    22: 0.1904, 23: -0.1811, 24: 0.0021, 25: 0.8094, 26: 0.0056,
    # head: pitch, yaw
    29: 0.0105, 30: 0.0020,
}

LEG_JOINTS = set(range(0, 12))
HEAD_JOINTS = {29, 30}

MODE_PR = 0  # mode_pr: 0 = pitch/roll joint mode (vs 1 = A/B motor mode for ankles/waist)
MOTOR_ENABLE = 1
MOTOR_DISABLE = 0


def ease(t, duration):
    """0 -> 1 over duration seconds with zero slope at both ends."""
    s = min(t / duration, 1.0) if duration > 0 else 1.0
    return 0.5 - 0.5 * math.cos(math.pi * s)


class LowLevelCommand(Node):
    """Stand in the recorded pose, then track per-joint angles from /desired_angles.

    This is a stiff position hold, not a balance controller: nothing reacts to the
    IMU, so the robot stays up only while its weight is over its feet.

    On the first /lowstate the current joint positions are recorded. Over stand_time
    the targets ease from there to STAND_POSE while stiffness ramps from 0 to full.
    After that every joint follows STAND_POSE, overridden by the active entries of
    the latest AngleState (indexed by motor number). Each desired angle is clamped to
    that joint's URDF limits shrunk by limit_margin, and approached at no more than
    max_velocity, so a jump in the input never becomes a jump in the joint.
    Put the robot in damping mode (and on its gantry) before starting this.
    """

    def __init__(self):
        super().__init__("low_level_command")

        self.desired_angles_topic_ = self.declare_parameter("desired_angles_topic", "/desired_angles").value
        self.low_state_topic_ = self.declare_parameter("low_state_topic", "/lowstate").value
        self.low_cmd_topic_ = self.declare_parameter("low_cmd_topic", "/lowcmd").value
        rate_hz = self.declare_parameter("rate_hz", 200.0).value
        self.stand_time_ = self.declare_parameter("stand_time", 3.0).value
        self.leg_kp_ = self.declare_parameter("leg_kp", 100.0).value
        self.leg_kd_ = self.declare_parameter("leg_kd", 2.0).value
        self.body_kp_ = self.declare_parameter("body_kp", 50.0).value  # waist and arms
        self.body_kd_ = self.declare_parameter("body_kd", 1.0).value
        self.head_kp_ = self.declare_parameter("head_kp", 20.0).value
        self.head_kd_ = self.declare_parameter("head_kd", 1.0).value
        self.max_velocity_ = self.declare_parameter("max_velocity", 1.0).value  # rad/s
        # rad kept clear of each URDF limit (capped at a quarter of the joint's range)
        limit_margin = self.declare_parameter("limit_margin", 0.1).value
        urdf_path = self.declare_parameter("urdf_path", "").value  # "" = r1_description's R1.urdf

        assert set(MOTOR_JOINTS) == set(STAND_POSE)
        self.limits_ = {}
        for i, (lower, upper) in load_joint_limits(urdf_path or None).items():
            margin = min(limit_margin, 0.25 * (upper - lower))
            self.limits_[i] = (lower + margin, upper - margin)
            if not self.limits_[i][0] <= STAND_POSE[i] <= self.limits_[i][1]:
                raise ValueError(f"STAND_POSE for {MOTOR_JOINTS[i]} ({STAND_POSE[i]}) is outside "
                                 f"its limits {self.limits_[i]}")

        self.gains_ = {}
        for i in STAND_POSE:
            if i in LEG_JOINTS:
                self.gains_[i] = (self.leg_kp_, self.leg_kd_)
            elif i in HEAD_JOINTS:
                self.gains_[i] = (self.head_kp_, self.head_kd_)
            else:
                self.gains_[i] = (self.body_kp_, self.body_kd_)

        self.desired_angles_sub_ = self.create_subscription(
            AngleState, self.desired_angles_topic_, self.desired_angles_callback, 10)

        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.low_state_sub_ = self.create_subscription(
            LowState, self.low_state_topic_, self.low_state_callback, state_qos)
        self.low_cmd_pub_ = self.create_publisher(LowCmd, self.low_cmd_topic_, 10)

        self.state_ = None
        self.desired_angles_ = {}
        self.start_q_ = None  # joint positions captured on the first state
        self.start_time_ = None
        self.targets_ = None  # last commanded positions
        self.last_tick_ = None

        self.cmd_ = LowCmd()
        self.timer_ = self.create_timer(1.0 / rate_hz, self.control_callback)

        self.get_logger().info(f"Waiting for {self.low_state_topic_}...")

    def low_state_callback(self, msg):
        self.state_ = msg

    def desired_angles_callback(self, msg):
        if len(msg.is_active) == 0:
            self.desired_angles_ = STAND_POSE
            return

        desired = {}
        for i, (active, angle) in enumerate(zip(msg.is_active, msg.values)):
            if not active:
                continue
            if i not in STAND_POSE:
                self.get_logger().warn(f"Ignoring desired angle for motor {i}: not a joint on this robot",
                                       throttle_duration_sec=2.0)
                continue
            lo, hi = self.limits_[i]
            if not lo <= angle <= hi:
                self.get_logger().warn(
                    f"Motor {i} ({MOTOR_JOINTS[i]}): desired {angle:+.3f} clamped to [{lo:+.3f}, {hi:+.3f}]",
                    throttle_duration_sec=2.0)
            desired[i] = min(max(angle, lo), hi)
        self.desired_angles_ = desired

    def control_callback(self):
        state = self.state_
        if state is None:
            return

        now = self.get_clock().now()
        if self.start_time_ is None:
            self.start_q_ = {i: float(state.motor_state[i].q) for i in STAND_POSE}
            self.start_time_ = now
            self.last_tick_ = now
            dist = max(abs(STAND_POSE[i] - q) for i, q in self.start_q_.items())
            self.get_logger().info(
                f"Got state (mode_machine {state.mode_machine}). Moving to the standing pose "
                f"over {self.stand_time_:.1f} s (largest joint move {dist:.2f} rad). Ctrl+C to stop.")

        t = (now - self.start_time_).nanoseconds * 1e-9
        dt = (now - self.last_tick_).nanoseconds * 1e-9
        self.last_tick_ = now
        s = ease(t, self.stand_time_)  # blends both the targets and the stiffness

        if s < 1.0:
            # Standing up: desired angles are ignored until the pose is reached
            self.targets_ = {i: q0 + s * (STAND_POSE[i] - q0) for i, q0 in self.start_q_.items()}
        else:
            step = self.max_velocity_ * dt
            for i, q in self.targets_.items():
                goal = self.desired_angles_.get(i, STAND_POSE[i])
                self.targets_[i] = q + min(max(goal - q, -step), step)
        targets = self.targets_

        cmd = self.cmd_
        cmd.mode_pr = MODE_PR
        cmd.mode_machine = state.mode_machine
        for i, m in enumerate(cmd.motor_cmd):
            m.dq = 0.0
            m.tau = 0.0
            if i in targets:
                kp, kd = self.gains_[i]
                m.mode = MOTOR_ENABLE
                m.q = targets[i]
                m.kp = s * kp
                m.kd = kd
            else:
                m.mode = MOTOR_DISABLE
                m.q = 0.0
                m.kp = 0.0
                m.kd = 0.0

        cmd.crc = lowcmd_crc(cmd)
        self.low_cmd_pub_.publish(cmd)


assert len(LowCmd().motor_cmd) == NUM_MOTORS


def main(args=None):
    # Ctrl+C both shuts rclpy down (ExternalShutdownException out of spin) and raises a
    # KeyboardInterrupt that can land anywhere after it, so cover the whole lifecycle
    try:
        rclpy.init(args=args)
        node = LowLevelCommand()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
