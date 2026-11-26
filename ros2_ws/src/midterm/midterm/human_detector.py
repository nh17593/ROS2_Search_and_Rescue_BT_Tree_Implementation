"""
ROS node: find the human in the camera feed.

Subscribes (relative name, resolves under the team namespace):
    camera/image_raw     sensor_msgs/Image
    camera/camera_info   sensor_msgs/CameraInfo

Publishes:
    victim_detection    project_status/VictimReport once (transient local)
    person_marker        visualization_msgs/Marker

Person detection: YOLOX from OpenCV Zoo (Apache-2.0), run with cv2.dnn.
"""

import os

import cv2
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import Marker
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PointStamped
from tf2_geometry_msgs import do_transform_point
from project_status.msg import VictimReport

from .bt.algorithms import transform_fallback_allowed

INPUT_SIZE = 640
CONF_THRESHOLD = 0.5
NMS_THRESHOLD = 0.45
CONFIRM_FRAMES = 5


class HumanDetector(Node):
    def __init__(self):
        super().__init__("human_detector")
        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.strides = [8, 16, 32]

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        default_model = os.path.join(
            get_package_share_directory("midterm"),
            "models",
            "object_detection_yolox_2022nov.onnx",
        )
        model_path = self.declare_parameter("model_path", default_model).value
        self.net = cv2.dnn.readNet(model_path)

        self.show = self.declare_parameter("show", False).value
        self.robot_id = self.declare_parameter("robot_id", "robot1").value
        self.mission_id = self.declare_parameter("mission_id", "house_search_001").value
        self.global_frame = self.declare_parameter("global_frame", "map").value
        self.camera_frame = self.declare_parameter(
            "camera_frame", f"{self.robot_id}/camera_rgb_optical_frame"
        ).value
        image_topic = self.declare_parameter("image_topic", "camera/image_raw").value
        info_topic = self.declare_parameter("camera_info_topic", "camera/camera_info").value
        self.confidence_threshold = float(
            self.declare_parameter("confidence_threshold", CONF_THRESHOLD).value
        )
        self.confirm_frames = int(self.declare_parameter("confirm_frames", CONFIRM_FRAMES).value)
        self.consistency_radius = float(self.declare_parameter("consistency_radius", 0.6).value)
        self.max_inference_hz = float(self.declare_parameter("max_inference_hz", 5.0).value)
        self.max_transform_fallback_age = float(
            self.declare_parameter("max_transform_fallback_age", 1.0).value
        )
        self.last_inference_stamp_ns = None

        self.create_subscription(
            Image, image_topic, self.image_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            CameraInfo,
            info_topic,
            self.info_callback,
            qos_profile_sensor_data,
        )

        self.marker_pub = self.create_publisher(Marker, "person_marker", 10)

        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.location_pub = self.create_publisher(VictimReport, "victim_detection", latched)
        self.recent = []
        self.found = False

        self.grids = []
        self.expanded_strides = []
        sizes = [INPUT_SIZE // stride for stride in self.strides]
        for size, stride in zip(sizes, self.strides):
            xv, yv = np.meshgrid(np.arange(size), np.arange(size))
            grid = np.stack((xv, yv), 2).reshape(-1, 2)
            self.grids.append(grid)
            self.expanded_strides.append(np.full((size * size, 1), stride))

        self.grids = np.concatenate(self.grids)
        self.expanded_strides = np.concatenate(self.expanded_strides)

    def image_callback(self, msg):
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        min_period_ns = int(1_000_000_000 / self.max_inference_hz) if self.max_inference_hz > 0 else 0
        if self.last_inference_stamp_ns is not None:
            elapsed_ns = stamp_ns - self.last_inference_stamp_ns
            if 0 <= elapsed_ns < min_period_ns:
                return
        self.last_inference_stamp_ns = stamp_ns
        # Capture the latest common pose before YOLOX runs. If SLAM's map->odom
        # update is just behind the camera stamp, this remains a safe fallback;
        # a pose acquired after inference can be metres too late while moving.
        fallback_tf = self.snapshot_camera_transform()
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        people = self.detect_people(img)
        located = None
        located_score = 0.0

        for (x, y, w, h), score in people:
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(
                img,
                f"person {score:.2f}",
                (x, y - 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
            )

            box = (x, y, w, h)
            loc = self.locate_person(box, msg.header.stamp, fallback_tf)

            if loc is not None and score >= located_score:
                located = loc
                located_score = score

                marker = Marker()
                marker.header.frame_id = self.global_frame
                marker.header.stamp = msg.header.stamp
                marker.ns = f"{self.robot_id}_victim"
                marker.id = 0
                marker.type = Marker.CYLINDER
                marker.action = Marker.ADD

                marker.pose.position.x = loc[0]
                marker.pose.position.y = loc[1]
                marker.pose.position.z = 0.85
                marker.pose.orientation.w = 1.0

                marker.scale.x = 0.3
                marker.scale.y = 0.3
                marker.scale.z = 1.7

                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
                marker.color.a = 1.0

                self.marker_pub.publish(marker)

        self.confirm(located, located_score, msg.header.stamp)

        if self.show:
            cv2.imshow("camera", img)
            cv2.waitKey(1)

    def confirm(self, loc, confidence, stamp):
        if self.found:
            return
        if loc is None:
            self.recent.clear()
            return

        # A detection must agree with the current cluster. An outlier starts a new
        # cluster instead of contaminating the average.
        if self.recent:
            center = np.mean(self.recent, axis=0)
            if np.linalg.norm(np.asarray(loc) - center) > self.consistency_radius:
                self.recent.clear()
        self.recent.append(loc)
        self.recent = self.recent[-self.confirm_frames :]
        if len(self.recent) < self.confirm_frames:
            return

        x, y = np.mean(self.recent, axis=0)
        report = VictimReport()
        report.header.frame_id = self.global_frame
        report.header.stamp = stamp
        report.mission_id = self.mission_id
        report.reporter_id = self.robot_id
        report.position.x, report.position.y = float(x), float(y)
        report.confidence = float(confidence)
        self.location_pub.publish(report)
        self.found = True
        self.get_logger().info(f"human found at ({x:.2f}, {y:.2f})")

    def info_callback(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)
        self.D = np.array(msg.d)

    def detect_people(self, img):
        blob, ratio = self.letterbox(img)

        self.net.setInput(blob)
        output = self.net.forward()[0]

        dets = output
        dets[:, :2] = (dets[:, :2] + self.grids) * self.expanded_strides
        dets[:, 2:4] = np.exp(dets[:, 2:4]) * self.expanded_strides

        scores = dets[:, 4] * dets[:, 5]

        boxes = dets[:, :4]
        boxes_xywh = np.ones_like(boxes)
        boxes_xywh[:, 0] = boxes[:, 0] - boxes[:, 2] / 2.0
        boxes_xywh[:, 1] = boxes[:, 1] - boxes[:, 3] / 2.0
        boxes_xywh[:, 2] = boxes[:, 2]
        boxes_xywh[:, 3] = boxes[:, 3]

        keep = cv2.dnn.NMSBoxes(
            boxes_xywh.tolist(),
            scores.tolist(),
            self.confidence_threshold,
            NMS_THRESHOLD,
        )
        if len(keep) == 0:
            return []

        keep = np.array(keep).flatten()
        kept = self.unletterbox(boxes_xywh[keep], ratio).astype(int)
        return [
            (tuple(int(v) for v in box), float(score))
            for box, score in zip(kept, scores[keep])
        ]

    def letterbox(self, img):
        h, w = img.shape[:2]
        ratio = min(INPUT_SIZE / h, INPUT_SIZE / w)
        w_new = int(w * ratio)
        h_new = int(h * ratio)

        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (w_new, h_new))
        padded = np.full((INPUT_SIZE, INPUT_SIZE, 3), 114, dtype=np.float32)
        padded[:h_new, :w_new] = resized

        blob = np.transpose(padded, (2, 0, 1))[np.newaxis]
        return blob, ratio

    def unletterbox(self, bbox, letterbox_scale):
        return bbox / letterbox_scale

    @staticmethod
    def stamp_nanoseconds(stamp):
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def snapshot_camera_transform(self):
        try:
            return self.tf_buffer.lookup_transform(
                self.global_frame,
                self.camera_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException:
            # Startup can briefly lack a connected tree. The exact lookup after
            # inference still gets a chance, so this is not yet an error.
            return None

    def locate_person(self, box, image_stamp, fallback_tf=None):
        if self.K is None:
            return None

        x, y, w, h = box

        u = x + w / 2
        v = y + h

        ray = (
            (u - self.K[0, 2]) / self.K[0, 0],
            (v - self.K[1, 2]) / self.K[1, 1],
            1.0,
        )

        try:
            tf = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.camera_frame,
                Time.from_msg(image_stamp),
                timeout=Duration(seconds=0.1),
            )
        except TransformException as e:
            image_ns = self.stamp_nanoseconds(image_stamp)
            fallback_ns = (
                self.stamp_nanoseconds(fallback_tf.header.stamp)
                if fallback_tf is not None else 0
            )
            if not transform_fallback_allowed(
                image_ns, fallback_ns, self.max_transform_fallback_age
            ):
                self.get_logger().warn(
                    f"no sufficiently recent transform for victim image: {e}",
                    throttle_duration_sec=2.0,
                )
                return None
            tf = fallback_tf
            age = abs(image_ns - fallback_ns) / 1_000_000_000.0
            self.get_logger().warn(
                f"exact image transform unavailable ({e}); using pre-inference "
                f"snapshot {age:.3f} s from image time",
                throttle_duration_sec=2.0,
            )

        point_a = PointStamped()
        point_b = PointStamped()

        point_b.point.x = ray[0]
        point_b.point.y = ray[1]
        point_b.point.z = ray[2]

        a_transform = do_transform_point(point_a, tf)
        b_transform = do_transform_point(point_b, tf)

        cam_pos = np.array(
            [a_transform.point.x, a_transform.point.y, a_transform.point.z]
        )
        ray_dir = np.array(
            [b_transform.point.x, b_transform.point.y, b_transform.point.z]
        )

        direction = ray_dir - cam_pos

        if direction[2] >= 0:
            return None

        t = -cam_pos[2] / direction[2]
        hit = cam_pos + t * direction

        if np.linalg.norm(hit[:2] - cam_pos[:2]) > 8:
            return None

        return float(hit[0]), float(hit[1])


def main(args=None):
    rclpy.init(args=args)
    node = HumanDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
