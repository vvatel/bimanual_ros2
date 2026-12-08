import os

import rclpy
import av
import cv2
import yaml
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory

from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from unitree_go.msg import Go2FrontVideoData
from sensor_msgs.msg import Image, CompressedImage, CameraInfo


NAL_TYPE_SPS = 7
SOURCE_HEIGHT = 720
JPEG_QUALITY = 80


def load_camera_info(path):
    """Read a camera_calibration YAML file (as saved by cameracalibrator) into a CameraInfo."""
    with open(path) as f:
        calib = yaml.safe_load(f)

    info = CameraInfo()
    info.width = calib["image_width"]
    info.height = calib["image_height"]
    info.distortion_model = calib["distortion_model"]
    info.k = calib["camera_matrix"]["data"]
    info.d = calib["distortion_coefficients"]["data"]
    info.r = calib["rectification_matrix"]["data"]
    info.p = calib["projection_matrix"]["data"]
    return info


class ImageTranslatingNode(Node):
    def __init__(self):
        super().__init__("image_translating_node")

        self.bridge_ = CvBridge()
        self.decoder_ = av.CodecContext.create("h264", "r")
        self.waiting_for_keyframe_ = True

        # Resolution scale applied to both published topics (1.0 = full 1280x720,
        # 0.5 = 640x360). Camera calibration is only valid at the resolution it was done at,
        # so calibrate and run AprilTag detection with the same value
        self.scale_ = self.declare_parameter("scale", 1.0).value

        # Max rate (Hz) for the raw image topic; 0 = every frame. Lower this for consumers
        # that only need a few frames/s (e.g. camera_calibration)
        raw_max_rate = self.declare_parameter("raw_max_rate", 0.0).value
        self.raw_min_period_ns_ = int(1e9 / raw_max_rate) if raw_max_rate > 0 else 0
        self.last_raw_publish_ns_ = 0

        # TF frame the images and camera info are stamped with
        self.frame_id_ = self.declare_parameter("frame_id", "front_camera_optical_frame").value

        # Calibration published as camera_info alongside every frame; must match the published
        # resolution (i.e. the scale parameter), otherwise camera_info isn't published.
        # Defaults to the installed calibration for the scaled height, e.g. calibration_720.yaml
        default_calibration = os.path.join(
            get_package_share_directory("image_processing"), "calibration",
            f"calibration_{round(SOURCE_HEIGHT * self.scale_)}.yaml")
        calibration_file = self.declare_parameter("calibration_file", default_calibration).value
        try:
            self.camera_info_ = load_camera_info(calibration_file)
            self.camera_info_.header.frame_id = self.frame_id_
        except (OSError, KeyError, yaml.YAMLError) as e:
            self.camera_info_ = None
            self.get_logger().warn(f"Not publishing camera_info, couldn't load {calibration_file}: {e}")

        subscription_qos = QoSProfile(
            # Only keep the most recent frame in the queue
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            
            # Retransmit lost frames; a missing H.264 frame corrupts the image until the next keyframe
            reliability=ReliabilityPolicy.RELIABLE,
            
            # Do not save or send old frames to new subscribers
            durability=DurabilityPolicy.VOLATILE
        )

        publisher_qos = QoSProfile(
            # Only keep the most recent frame in the queue
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            
            # Drop frames if network congestion occurs (low latency)
            reliability=ReliabilityPolicy.BEST_EFFORT,
            
            # Do not save or send old frames to new subscribers
            durability=DurabilityPolicy.VOLATILE
        )

        self.image_subscription_ = self.create_subscription(
            Go2FrontVideoData,
            # Absolute so that namespacing the node only moves the output topics
            "/frontvideostream",
            self.image_callback,
            subscription_qos
        )

        self.image_publisher_ = self.create_publisher(
            Image,
            "translated_img",
            publisher_qos
        )

        # Color JPEG version of translated_img; image_transport's "compressed" naming,
        # so rqt_image_view and other image_transport subscribers can use it
        self.compressed_publisher_ = self.create_publisher(
            CompressedImage,
            "translated_img/compressed",
            publisher_qos
        )

        # image_transport convention: camera_info sits in the same namespace as the image topic
        self.camera_info_publisher_ = self.create_publisher(
            CameraInfo,
            "camera_info",
            publisher_qos
        )

    def image_callback(self, msg):
        time_frame = msg.time_frame
        h264_frame = bytes(msg.video720p)

        if len(h264_frame) < 5:
            self.get_logger().error(f"Truncated frame at time frame: {time_frame}")
            return

        # The decoder can't start mid-stream, so skip frames until a keyframe (starts with an SPS)
        if self.waiting_for_keyframe_:
            if h264_frame[4] & 0x1F != NAL_TYPE_SPS:
                return
            self.waiting_for_keyframe_ = False

        # Decode the H.264 frame; each sample holds one complete frame
        try:
            frames = self.decoder_.decode(av.Packet(h264_frame))
        except av.error.FFmpegError as e:
            self.get_logger().error(f"Error decoding frame at time frame {time_frame}: {e}")
            return

        # Publish the frame as a grayscale sensor_msgs/msg/Image and/or a color CompressedImage,
        # skipping whichever has no subscribers to save the conversion cost
        for frame in frames:
            bgr_frame = frame.to_ndarray(format="bgr24")
            if self.scale_ != 1.0:
                bgr_frame = cv2.resize(bgr_frame, None, fx=self.scale_, fy=self.scale_,
                                       interpolation=cv2.INTER_AREA)
            now = self.get_clock().now()
            stamp = now.to_msg()

            # camera_info gets the same stamp as the images so subscribers can pair them up exactly
            if self.camera_info_ is not None:
                height, width = bgr_frame.shape[:2]
                if (width, height) == (self.camera_info_.width, self.camera_info_.height):
                    self.camera_info_.header.stamp = stamp
                    self.camera_info_publisher_.publish(self.camera_info_)
                else:
                    self.get_logger().error(
                        f"Image is {width}x{height} but calibration is "
                        f"{self.camera_info_.width}x{self.camera_info_.height}; not publishing "
                        f"camera_info (check the scale parameter)", throttle_duration_sec=5.0)

            # Grayscale is enough for calibration and AprilTag detection, at 1/3 the size of BGR
            if (self.image_publisher_.get_subscription_count() > 0
                    and now.nanoseconds - self.last_raw_publish_ns_ >= self.raw_min_period_ns_):
                gray_frame = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2GRAY)
                img_msg = self.bridge_.cv2_to_imgmsg(gray_frame, encoding="mono8")
                img_msg.header.stamp = stamp
                img_msg.header.frame_id = self.frame_id_
                self.image_publisher_.publish(img_msg)
                self.last_raw_publish_ns_ = now.nanoseconds

            if self.compressed_publisher_.get_subscription_count() > 0:
                ok, jpeg = cv2.imencode(".jpg", bgr_frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                if ok:
                    compressed_msg = CompressedImage()
                    compressed_msg.header.stamp = stamp
                    compressed_msg.header.frame_id = self.frame_id_
                    compressed_msg.format = "bgr8; jpeg compressed bgr8"
                    compressed_msg.data = jpeg.tobytes()
                    self.compressed_publisher_.publish(compressed_msg)

            self.get_logger().info(f"Publishing frames, latest time frame: {time_frame}", throttle_duration_sec=5.0)


def main(args=None):
    # Ctrl+C both shuts rclpy down (ExternalShutdownException out of spin) and raises a
    # KeyboardInterrupt that can land anywhere after it, so cover the whole lifecycle
    try:
        rclpy.init(args=args)
        node = ImageTranslatingNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
