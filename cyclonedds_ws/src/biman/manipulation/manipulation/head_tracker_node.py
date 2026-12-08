import bisect
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from rclpy.time import Time
from apriltag_msgs.msg import AprilTagDetectionArray
from tf2_ros import Buffer, TransformListener, TransformException

from biman_msgs.msg import AngleState
from unitree_hg.msg import LowState

from manipulation.lowlevel_cmd_node import HEAD_PITCH, HEAD_YAW
from manipulation.r1_joints import load_joint_limits
from manipulation.unitree_crc import NUM_MOTORS

HISTORY_SECONDS = 1.0  # how much head-angle history to keep for matching images


class HeadTracker(Node):
    """Point the head (pitch and yaw) at an AprilTag by publishing /desired_angles.

    On each detection the tag's direction from the camera's centre line is split into
    a horizontal and a vertical angle and added (times `gain`) to where the head was
    when that image was taken. The image is older than the latest joint reading, so
    head angles from /lowstate are kept for the last second and the one closest to the
    image's stamp (minus stamp_latency) is used; adding the error to the current angle
    instead would overshoot while the head is moving.

    Targets are clamped to the URDF joint limits minus limit_margin. While the tag is
    centred (inside deadband) or out of view, nothing new is sent and low_level_cmd
    holds the last target. Run low_level_cmd and apriltag.launch.py alongside this.
    """

    def __init__(self):
        super().__init__("head_tracker")

        # Must match the namespace apriltag.launch.py runs apriltag_node in
        self.detections_topic_ = self.declare_parameter(
            "detections_topic", "/front_camera_optical_frame/detections").value
        self.camera_frame_ = self.declare_parameter("camera_frame", "front_camera_optical_frame").value
        self.apriltag_id_ = self.declare_parameter("apriltag_id", 3).value
        self.apriltag_family_ = self.declare_parameter("apriltag_family", "tag36h11").value
        self.apriltag_frame_ = f"{self.apriltag_family_}:{self.apriltag_id_}"

        desired_angles_topic = self.declare_parameter("desired_angles_topic", "/desired_angles").value
        low_state_topic = self.declare_parameter("low_state_topic", "/lowstate").value
        # Fraction of the error corrected per detection
        self.gain_ = self.declare_parameter("gain", 0.8).value
        # Delay (s) from the camera capturing a frame to image_translating_node stamping it
        # (robot-side encoding + network), which the stamp doesn't include
        self.stamp_latency_ns_ = int(self.declare_parameter("stamp_latency", 0.0).value * 1e9)
        self.deadband_ = self.declare_parameter("deadband", 0.03).value  # rad (~1.7 deg)
        limit_margin = self.declare_parameter("limit_margin", 0.1).value  # rad inside the URDF limits

        limits = load_joint_limits()
        self.limits_ = {}
        for i in (HEAD_PITCH, HEAD_YAW):
            lower, upper = limits[i]
            margin = min(limit_margin, 0.25 * (upper - lower))
            self.limits_[i] = (lower + margin, upper - margin)

        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self)

        # (receive time ns, {motor: angle}), oldest first
        self.history_times_ = deque()
        self.history_angles_ = deque()

        best_effort = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.low_state_sub_ = self.create_subscription(
            LowState, low_state_topic, self.low_state_callback, best_effort)
        self.detections_sub_ = self.create_subscription(
            AprilTagDetectionArray, self.detections_topic_, self.detections_callback, best_effort)
        self.pub_ = self.create_publisher(AngleState, desired_angles_topic, 10)

        self.frames_ = 0
        self.create_timer(5.0, self.check_detections)

        self.get_logger().info(
            f"Tracking {self.apriltag_frame_}; pitch limits {self.limits_[HEAD_PITCH]}, "
            f"yaw limits {self.limits_[HEAD_YAW]}")

    def low_state_callback(self, msg):
        # Stamped with this machine's clock, the same clock the images are stamped with
        now = self.get_clock().now().nanoseconds
        self.history_times_.append(now)
        self.history_angles_.append({i: float(msg.motor_state[i].q) for i in (HEAD_PITCH, HEAD_YAW)})
        while self.history_times_[0] < now - HISTORY_SECONDS * 1e9:
            self.history_times_.popleft()
            self.history_angles_.popleft()

    def head_at(self, t_ns):
        """Head angles from the reading closest to t_ns, or None if there's no history."""
        if not self.history_times_:
            return None
        k = bisect.bisect_left(self.history_times_, t_ns)
        if k == len(self.history_times_) or (
                k > 0 and t_ns - self.history_times_[k - 1] < self.history_times_[k] - t_ns):
            k -= 1
        if abs(self.history_times_[k] - t_ns) > 0.1e9:
            self.get_logger().warning(
                "Image time is outside the head-angle history; using the nearest reading",
                throttle_duration_sec=2.0)
        return self.history_angles_[k]

    def detections_callback(self, msg):
        self.frames_ += 1
        if not any(d.id == self.apriltag_id_ and d.family == self.apriltag_family_ for d in msg.detections):
            self.get_logger().info(f"{self.apriltag_frame_} not in view, holding head", throttle_duration_sec=2.0)
            return

        image_time = Time.from_msg(msg.header.stamp).nanoseconds - self.stamp_latency_ns_
        head_q = self.head_at(image_time)
        if head_q is None:
            self.get_logger().warning("No /lowstate yet, can't tell where the head is", throttle_duration_sec=2.0)
            return

        try:
            t = self.tf_buffer_.lookup_transform(self.camera_frame_, self.apriltag_frame_, rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().debug(f"Could not transform {self.apriltag_frame_} to {self.camera_frame_}: {ex}")
            return

        # Optical frame: x right, y down, z forward
        pos = t.transform.translation
        if pos.z <= 0.0:
            return
        # head_yaw turns left for +, head_pitch looks down for + (URDF axes z and y),
        # so tag to the left (-x) needs +yaw and tag below centre (+y) needs +pitch
        errors = {HEAD_YAW: math.atan2(-pos.x, pos.z), HEAD_PITCH: math.atan2(pos.y, pos.z)}

        if all(abs(e) < self.deadband_ for e in errors.values()):
            return  # centred: keep the last target rather than re-basing on a sagging reading

        targets = {}
        for i, err in errors.items():
            lower, upper = self.limits_[i]
            targets[i] = min(max(head_q[i] + self.gain_ * err, lower), upper)

        out = AngleState()
        out.is_active = [False] * NUM_MOTORS
        out.values = [0.0] * NUM_MOTORS
        for i, q in targets.items():
            out.is_active[i] = True
            out.values[i] = q
        self.pub_.publish(out)

        at_limit = [name for i, name in ((HEAD_PITCH, "pitch"), (HEAD_YAW, "yaw"))
                    if targets[i] in self.limits_[i]]
        self.get_logger().info(
            f"tag at {pos.z:.2f} m, off-centre yaw {errors[HEAD_YAW]:+.3f} pitch {errors[HEAD_PITCH]:+.3f} rad "
            f"-> head yaw {targets[HEAD_YAW]:+.3f} pitch {targets[HEAD_PITCH]:+.3f}"
            + (f" (at {'/'.join(at_limit)} limit)" if at_limit else ""),
            throttle_duration_sec=0.5)

    def check_detections(self):
        if self.frames_ == 0:
            self.get_logger().warning(
                f"No detection messages in the last 5 s; is apriltag_node publishing on {self.detections_topic_}?")
        self.frames_ = 0


def main(args=None):
    try:
        rclpy.init(args=args)
        node = HeadTracker()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
