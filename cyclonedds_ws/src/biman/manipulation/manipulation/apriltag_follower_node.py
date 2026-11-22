import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from apriltag_msgs.msg import AprilTagDetectionArray
from tf2_ros import Buffer, TransformListener, TransformException

import math
import time
from manipulation.loco_client import LocoClient

# Robot holds each velocity command for this long, so it stops by itself if
# commands stop arriving (node crash, lost link)
COMMAND_DURATION = 1.0
# Resend an unchanged command this often to keep it alive (well under COMMAND_DURATION)
REFRESH_PERIOD = 0.3
# Never send faster than this, however fast detections arrive
MIN_SEND_PERIOD = 0.1
# Send early if any one velocity component (m/s or rad/s) changes by more than this
MOVE_CHANGE_THRESHOLD = 0.05

class AprilTagFollower(Node):
    def __init__(self):
        super().__init__("april_tag_follower")

        self.client_ = LocoClient(self, timeout=2.0)

        # Must match the namespace apriltag.launch.py runs apriltag_node in
        self.detections_topic_ = self.declare_parameter("detections_topic", "/front_camera_optical_frame/detections").value

        self.camera_frame_ = self.declare_parameter("camera_frame", "front_camera_optical_frame").value

        self.apriltag_id_ = self.declare_parameter("apriltag_id", 3).value
        self.apriltag_family_ = self.declare_parameter("apriltag_family", "tag36h11").value

        self.apriltag_frame_ = f"{self.apriltag_family_}:{self.apriltag_id_}"

        ### Yaw Parameters ###
        self.start_turn_angle_ = self.declare_parameter("start_turn_angle", 0.20).value  # rad (~11 deg)
        self.stop_turn_angle_ = self.declare_parameter("stop_turn_angle", 0.08).value    # rad (~4.6 deg)   
        self.min_vyaw_ = self.declare_parameter("min_vyaw", 1.0).value    # rad/s, slowest that steps
        self.max_vyaw_ = self.declare_parameter("max_vyaw", 1.2).value    # rad/s

        ### X Parameters ###
        # Stop band is about what the robot travels after a stop is sent (min speed
        # x detection + reply latency), so it settles instead of hunting
        self.start_x_dist_ = self.declare_parameter("start_x_dist", 0.12).value  # m
        self.stop_x_dist_ = self.declare_parameter("stop_x_dist", 0.06).value    # m
        self.min_pos_vx_ = self.declare_parameter("min_pos_vx", 0.35).value    # m/s, slowest that steps forward
        self.min_neg_vx_ = self.declare_parameter("min_neg_vx", 0.375).value # m/s, slowest that steps backward
        self.max_vx_ = self.declare_parameter("max_vx", 0.5).value    # m/s

        ### Desired Parameters (robot body frame: x forward, yaw CCW) ###
        # Direction of the tag from the camera's centre line (0 = pointing straight at it, + = tag to the left)
        self.desired_yaw_ = self.declare_parameter("desired_yaw", 0.0).value  # rad
        # How far in front of the tag to stop
        self.desired_x_ = self.declare_parameter("desired_x", 0.15).value      # m

        ### PID Gain Parameters [kP, kD, kI] (only kP is used so far) ###
        self.yaw_gains_ = self.declare_parameter("yaw_gains", [0.5, 0.0, 0.0]).value
        self.x_gains_ = self.declare_parameter("x_gains", [0.25, 0.0, 0.0]).value

        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self)

        # Last command sent, to rate-limit and to send "stop" only once
        self.moving_ = False
        self.last_move_ = [0.0, 0.0, 0.0]
        self.last_send_time_ = 0.0
        # Per-axis "currently correcting" flags, for the start/stop hysteresis
        self.axis_active_ = {"x": False, "yaw": False}

        # Command feedback, logged every few seconds
        self.stats_ = {"frames": 0, "tag_frames": 0, "sent": 0, "ok": 0, "failed": 0, "timeout": 0,
                       "rtt_sum": 0.0, "rtt_max": 0.0}
        self.create_timer(5.0, self.log_stats)

        # Depth 1, best effort: only ever act on the newest detection, never a
        # backlog of old ones (and best effort matches any publisher)
        detections_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.apriltag_detection_sub = self.create_subscription(
            AprilTagDetectionArray,
            self.detections_topic_,
            self.apriltag_detections_callback,
            detections_qos
        )

        self.get_logger().info("Ready...")

    def apriltag_detections_callback(self, msg):
        tag_seen = any(d.id == self.apriltag_id_ and d.family == self.apriltag_family_
                       for d in msg.detections)
        self.stats_["frames"] += 1
        self.stats_["tag_frames"] += tag_seen
        if not tag_seen:
            self.moving_ = False
            self.axis_active_ = dict.fromkeys(self.axis_active_, False)
            if any(self.last_move_):
                self.get_logger().warning("AprilTag lost, sending Stop command")
                self.send_move([0.0,0.0,0.0], force=True)
            return

        try:
            # Look up the latest available transform
            t = self.tf_buffer_.lookup_transform(
                self.camera_frame_,
                self.apriltag_frame_,
                rclpy.time.Time()
            )
        except TransformException as ex:
            self.get_logger().debug(f'Could not transform {self.apriltag_frame_} to {self.camera_frame_}: {ex}')
            return

        # The TF is in the camera's optical frame: x right, y down, z forward.
        # The robot body frame is x forward, y left, so:
        #   tag distance ahead      = pos.z
        #   tag offset to the left  = -pos.x
        # (pos.y is the tag's height, which the robot can't change by walking)
        pos = t.transform.translation

        # Direction of the tag from the camera's centre line (+ = tag to the left)
        bearing = math.atan2(-pos.x, pos.z)

        # Each error is signed so that a positive command reduces it
        # (walking forward shrinks z, turning left shrinks a leftward bearing)
        x_err = pos.z - self.desired_x_          # + -> too far, walk forward
        yaw_err = bearing - self.desired_yaw_    # + -> turn left

        was_moving = self.moving_
        vx = self.axis_command("x", x_err, self.start_x_dist_, self.stop_x_dist_,
                               self.x_gains_[0], self.min_pos_vx_ if x_err > 0 else self.min_neg_vx_, self.max_vx_)
        vyaw = self.axis_command("yaw", yaw_err, self.start_turn_angle_, self.stop_turn_angle_,
                                 self.yaw_gains_[0], self.min_vyaw_, self.max_vyaw_)

        # Correct one axis at a time: yaw first, so the tag stays in frame, then x.
        # Both are still computed above so each keeps its start/stop state; x waits
        # until yaw is inside its deadband, and yaw takes over again as soon as its
        # error passes start_turn_angle.
        if vyaw:
            move, active = [0.0, 0.0, vyaw], "yaw"
        elif vx:
            move, active = [vx, 0.0, 0.0], "x"
        else:
            move, active = [0.0, 0.0, 0.0], "none"
        self.moving_ = any(move)

        self.get_logger().info(
            f'Tag in camera frame x: {pos.x:.3f}, y: {pos.y:.3f}, z: {pos.z:.3f}; '
            f'x error {x_err:.3f} m -> vx {vx:.2f}, '
            f'yaw error {yaw_err:.3f} rad -> vyaw {vyaw:.2f}; '
            f'sending {active}: {move[0]:.2f}, {move[2]:.2f}'
            )
        # Starting or stopping goes out immediately, not held back by the rate limit
        self.send_move(move, force=self.moving_ != was_moving)

    def axis_command(self, axis, err, start, stop, gain, min_v, max_v):
        """P control for one axis with a deadband. The axis starts correcting once
        |err| exceeds `start` and keeps going until |err| is within `stop`
        (hysteresis, so it doesn't chatter at the edge). Inside the deadband it
        commands 0; outside, the speed is gain * |err| clamped to [min_v, max_v]."""
        limit = stop if self.axis_active_[axis] else start
        self.axis_active_[axis] = abs(err) > limit
        if not self.axis_active_[axis]:
            return 0.0
        return math.copysign(min(max_v, max(min_v, gain * abs(err))), err)

    def send_move(self, move_arr, force=False):
        now = time.monotonic()
        since_last = now - self.last_send_time_
        # Compare per component: a reversal (+1 -> -1) is a big change even
        # though the overall magnitude stays the same
        changed = max(abs(a - b) for a, b in zip(move_arr, self.last_move_)) > MOVE_CHANGE_THRESHOLD
        if not force and (since_last < MIN_SEND_PERIOD or (not changed and since_last < REFRESH_PERIOD)):
            return
        # Nothing to refresh while stopped; the last command already ran out
        if not force and not any(move_arr) and not any(self.last_move_):
            return

        # Non-blocking: the robot's reply is reported to on_command_result
        if self.client_.MoveAsync(*move_arr, duration=COMMAND_DURATION,
                                  callback=self.on_command_result) is None:
            self.get_logger().warning("Robot's sport service not connected yet; command not sent",
                                      throttle_duration_sec=2.0)
            return
        self.stats_["sent"] += 1
        self.last_move_ = list(move_arr)
        self.last_send_time_ = now

    def on_command_result(self, code, _data, rtt):
        # R1 answers SetVelocity with 127 even though it runs the command
        # (seen 2026-11-21: robot turned on every 127 reply), so 127 is success here
        if code in (0, 127):
            self.stats_["ok"] += 1
            self.stats_["rtt_sum"] += rtt
            self.stats_["rtt_max"] = max(self.stats_["rtt_max"], rtt)
            self.get_logger().debug(f"Command acknowledged in {rtt * 1000:.0f} ms")
        elif code == 3104:
            self.stats_["timeout"] += 1
            self.get_logger().warning(f"No reply to command after {rtt:.1f} s (it may or may not have run)")
        else:
            self.stats_["failed"] += 1
            self.get_logger().error(f"Robot rejected command: code {code}")

    def log_stats(self):
        s = self.stats_
        if s["frames"] == 0:
            self.get_logger().warning(
                f"No detection messages in the last 5 s; is apriltag_node publishing on "
                f"{self.apriltag_detection_sub.topic_name}?")
        else:
            avg = f"{s['rtt_sum'] / s['ok'] * 1000:.0f}" if s["ok"] else "-"
            self.get_logger().info(
                f"Last 5 s: {s['frames']} frames, tag {self.apriltag_frame_} in {s['tag_frames']}; "
                f"commands sent {s['sent']}, ok {s['ok']}, rejected {s['failed']}, "
                f"no reply {s['timeout']}; round trip avg {avg} ms, max {s['rtt_max'] * 1000:.0f} ms")
        self.stats_ = {k: 0 if isinstance(v, int) else 0.0 for k, v in s.items()}


def main(args=None):
    # Ctrl+C both shuts rclpy down (ExternalShutdownException out of spin) and raises a
    # KeyboardInterrupt that can land anywhere after it, so cover the whole lifecycle
    try:
        rclpy.init(args=args)
        node = AprilTagFollower()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
