import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from biman_msgs.msg import AngleState, JointMoveArray

from manipulation.lowlevel_cmd_node import (
    STAND_POSE, ease)
from manipulation.unitree_crc import NUM_MOTORS

# Motor indices (see r1_joints.MOTOR_JOINTS for the URDF joint names)
LEFT_HIP_PITCH = 0
LEFT_HIP_ROLL = 1
LEFT_HIP_YAW = 2
LEFT_KNEE = 3
LEFT_ANKLE_PITCH = 4
LEFT_ANKLE_ROLL = 5
RIGHT_HIP_PITCH = 6
RIGHT_HIP_ROLL = 7
RIGHT_HIP_YAW = 8
RIGHT_KNEE = 9
RIGHT_ANKLE_PITCH = 10
RIGHT_ANKLE_ROLL = 11
WAIST_ROLL = 12
WAIST_YAW = 13
LEFT_SHOULDER_PITCH = 15
LEFT_SHOULDER_ROLL = 16
LEFT_SHOULDER_YAW = 17
LEFT_ELBOW = 18
LEFT_WRIST_ROLL = 19
RIGHT_SHOULDER_PITCH = 22
RIGHT_SHOULDER_ROLL = 23
RIGHT_SHOULDER_YAW = 24
RIGHT_ELBOW = 25
RIGHT_WRIST_ROLL = 26
HEAD_PITCH = 29
HEAD_YAW = 30


class JointMove(Node):
    """Run sequences of joint moves from /input_moves on /desired_angles.

    Each JointMove in a JointMoveArray is a list of motor indices (joint_idx), a
    matching list of goal angles in degrees (joint_angle, converted to rad on
    receipt), a move time and a pause time
    (s). The joints in one move ease together from where they currently are to their
    goals over the move time, with zero velocity at both ends, and the next move
    starts after the pause time.

    Every joint this node has ever moved keeps being published at its last angle,
    because low_level_cmd sends any joint missing from the latest AngleState back to
    STAND_POSE. A joint's first move starts from STAND_POSE. A new JointMoveArray
    replaces the running sequence, starting from the angles commanded at that moment,
    so nothing jumps. An empty JointMoveArray eases every joint this node has moved
    back to STAND_POSE over stand_move_time. An invalid JointMoveArray is rejected
    as a whole and the current sequence carries on. Nothing is published before the
    first sequence.

    Nothing here balances the robot, so run it with the robot on its gantry.
    """

    def __init__(self):
        super().__init__("joint_move_node")

        desired_angles_topic = self.declare_parameter("desired_angles_topic", "/desired_angles").value
        input_moves_topic = self.declare_parameter("input_moves_topic", "/input_moves").value
        rate_hz = self.declare_parameter("rate_hz", 50.0).value
        # s to ease back to STAND_POSE when an empty JointMoveArray arrives
        self.stand_move_time_ = self.declare_parameter("stand_move_time", 3.0).value
        if not self.stand_move_time_ >= 0.0:
            raise ValueError(f"stand_move_time must be >= 0, got {self.stand_move_time_}")

        # Pose the running sequence starts from: every joint this node has commanded
        self.held_ = {}
        # Running sequence as (start time, move time, joints, start rad, goal rad);
        # empty once it's done
        self.moves_ = []
        self.seq_start_ = None
        self.done_time_ = 0.0
        self.current_step_ = -1

        self.pub_ = self.create_publisher(AngleState, desired_angles_topic, 10)
        self.sub_ = self.create_subscription(
            JointMoveArray, input_moves_topic, self.input_moves_callback, 10)
        self.timer_ = self.create_timer(1.0 / rate_hz, self.timer_callback)

        self.get_logger().info(f"Waiting for moves on {input_moves_topic}, publishing {desired_angles_topic}")

    def elapsed(self):
        return (self.get_clock().now() - self.seq_start_).nanoseconds * 1e-9

    def angles_at(self, t):
        """Commanded angles t seconds into the running sequence, and how many moves have started."""
        # Apply the moves that have started, in order, so a later move of a joint
        # overrides an earlier one
        angles = dict(self.held_)
        step = 0
        for t0, move_time, joints, starts, goals in self.moves_:
            if t < t0:
                break
            step += 1
            s = ease(t - t0, move_time)
            for j, start, goal in zip(joints, starts, goals):
                angles[j] = start + s * (goal - start)
        return angles, step

    def input_moves_callback(self, msg):
        moves = []
        for k, move in enumerate(msg.moves):
            joints = [int(j) for j in move.joint_idxs]
            goals_deg = [float(a) for a in move.joint_angles]
            goals = [math.radians(a) for a in goals_deg]
            error = None
            if not joints:
                error = "has no joints"
            elif len(joints) != len(goals):
                error = f"has {len(joints)} joints but {len(goals)} angles"
            elif len(set(joints)) != len(joints):
                error = f"lists a joint twice: {joints}"
            elif any(j not in STAND_POSE for j in joints):
                error = f"has joints that aren't on this robot: {[j for j in joints if j not in STAND_POSE]}"
            elif not all(math.isfinite(a) for a in goals):
                error = f"has a non-finite angle: {goals_deg} deg"
            elif not (move.move_time >= 0.0 and move.pause_time >= 0.0):
                error = f"has move time {move.move_time} and pause time {move.pause_time}; both must be >= 0"
            if error:
                self.get_logger().error(f"Rejected JointMoveArray: move {k} {error}")
                return
            moves.append((joints, goals, float(move.move_time), float(move.pause_time)))
        if not moves:
            # Empty array: ease every joint this node has moved back to STAND_POSE
            if not self.held_:
                self.get_logger().info("Empty JointMoveArray: nothing has moved, already in the standing pose")
                return
            joints = list(self.held_)
            moves = [(joints, [STAND_POSE[j] for j in joints], self.stand_move_time_, 0.0)]
            self.get_logger().info(
                f"Empty JointMoveArray: returning {len(joints)} joints to the standing pose "
                f"over {self.stand_move_time_:.1f} s")

        # Start from what's being commanded right now, mid-move or not
        if self.moves_:
            self.held_, _ = self.angles_at(self.elapsed())
        for joints, _, _, _ in moves:
            for j in joints:
                self.held_.setdefault(j, STAND_POSE[j])

        # Resolve each move's start angles: wherever the moves before it left the joint
        pose = dict(self.held_)
        t0 = 0.0
        self.moves_ = []
        for joints, goals, move_time, pause_time in moves:
            starts = [pose[j] for j in joints]
            self.moves_.append((t0, move_time, joints, starts, goals))
            pose.update(zip(joints, goals))
            t0 += move_time + pause_time
        last_t0, last_move_time = self.moves_[-1][:2]
        self.done_time_ = last_t0 + last_move_time  # the last move's pause doesn't matter
        self.seq_start_ = self.get_clock().now()
        self.current_step_ = -1

        self.get_logger().info(f"New sequence of {len(self.moves_)} moves")
        for k, (t0, move_time, joints, starts, goals) in enumerate(self.moves_):
            for j, start, goal in zip(joints, starts, goals):
                self.get_logger().info(
                    f"  Move {k} at {t0:.1f} s over {move_time:.1f} s, motor {j}: "
                    f"{start:+.4f} -> {goal:+.4f} rad "
                    f"({math.degrees(start):+.2f} -> {math.degrees(goal):+.2f} deg)")

    def timer_callback(self):
        if not self.held_:
            return  # no sequence yet

        if self.moves_:
            t = self.elapsed()
            angles, step = self.angles_at(t)
            if t >= self.done_time_:
                # Done: hold the final pose from now on
                self.held_ = angles
                self.moves_ = []
                self.get_logger().info("Sequence done; holding the pose.")
            elif step != self.current_step_:
                self.current_step_ = step
                _, _, joints, _, goals = self.moves_[step - 1]
                targets = ", ".join(f"motor {j} -> {math.degrees(g):+.2f} deg" for j, g in zip(joints, goals))
                self.get_logger().info(f"Move {step - 1}: {targets}")
        else:
            angles = self.held_

        msg = AngleState()
        msg.is_active = [False] * NUM_MOTORS
        msg.values = [0.0] * NUM_MOTORS
        for j, angle in angles.items():
            msg.is_active[j] = True
            msg.values[j] = angle
        self.pub_.publish(msg)


def main(args=None):
    try:
        rclpy.init(args=args)
        node = JointMove()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
