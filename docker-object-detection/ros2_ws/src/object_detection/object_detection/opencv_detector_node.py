from math import isfinite

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import Point as RosPoint
from geometry_msgs.msg import TransformStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from numpy import ndarray
import rclpy
from cv_bridge import CvBridge
import cv2
from scipy.spatial.transform import Rotation
from object_detection_interfaces.msg import ObjectCentroids
from object_detection_interfaces.srv import GetObjectDetections

Point = tuple[float, float, float]


class OpenCVDetectorNode(Node):
    def __init__(self):
        super().__init__("opencv_detector")
        self.bridge = CvBridge()
        self.intrinsics: tuple[float, float, float, float] | None = None
        self.extrinsics: TransformStamped | None = None
        self.latest_detections: ObjectCentroids | None = None
        self.camera_info_subscription = self.create_subscription(
            CameraInfo,
            "/mj/camera/camera_info",
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        self.camera_extrinsics_subscribtio = self.create_subscription(
            TransformStamped,
            "mj/camera/extrinsics",
            self.camera_extrinsics_callback,
            10,
        )
        self.rgb_subscription = Subscriber(
            self, Image, "/mj/camera/rgb", qos_profile=10
        )
        self.depth_subscription = Subscriber(
            self, Image, "/mj/camera/depth", qos_profile=10
        )
        self.image_sync = ApproximateTimeSynchronizer(
            [self.rgb_subscription, self.depth_subscription], queue_size=10, slop=0.015
        )
        self.image_sync.registerCallback(self.rgbd_callback)

        self.detection_service = self.create_service(
            GetObjectDetections, "/od/get_object_detections", self.on_get_object_detections
        )

    def on_get_object_detections(
        self, _request: GetObjectDetections.Request, response: GetObjectDetections.Response
    ) -> GetObjectDetections.Response:
        detections = self.latest_detections
        if detections is not None:
            response.ready = True
            response.detections = detections
        return response

    def camera_info_callback(self, msg: CameraInfo):
        fx, fy = msg.k[0], msg.k[4]
        cx, cy = msg.k[2], msg.k[5]
        self.intrinsics = (fx, fy, cx, cy)

    def camera_extrinsics_callback(self, msg: TransformStamped):
        self.extrinsics = msg

    def calculate_world_coordinates(self, p: Point) -> Point:
        assert self.extrinsics is not None
        q = self.extrinsics.transform.rotation
        R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        translation = self.extrinsics.transform.translation
        t = [translation.x, translation.y, translation.z]

        x, y, z = R @ p + t

        return x, y, z

    def calculate_camera_coordinates(
        self, u: float, v: float, depth_m: float
    ) -> Point | None:
        if self.intrinsics is None or not isfinite(depth_m) or depth_m <= 0:
            return None

        fx, fy, cx, cy = self.intrinsics
        if not (fx > 0 and fy > 0):
            return None

        x = (u - cx) * depth_m / fx
        y = (v - cy) * depth_m / fy
        return x, y, depth_m

    def rgbd_callback(self, rgb: Image, depth: Image):
        image = self.bridge.imgmsg_to_cv2(rgb, desired_encoding="bgr8")
        depth_image = self.bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
        red_points, blue_points = self.process_images(image, depth_image)

        if self.intrinsics is None or self.extrinsics is None:
            return

        red_points = [self.calculate_world_coordinates(p) for p in red_points]

        blue_points = [self.calculate_world_coordinates(p) for p in blue_points]

        msg = ObjectCentroids()
        msg.header.stamp = rgb.header.stamp
        msg.header.frame_id = "world"

        msg.red_points = [
            RosPoint(x=float(x), y=float(y), z=float(z)) for x, y, z in red_points
        ]
        msg.blue_points = [
            RosPoint(x=float(x), y=float(y), z=float(z)) for x, y, z in blue_points
        ]

        self.latest_detections = msg

        self.get_logger().info(
            f"Camera frame: {len(red_points)} red and {len(blue_points)} blue points",
            throttle_duration_sec=2.0,
        )

    def process_images(
        self, image: ndarray, depth_image: ndarray
    ) -> tuple[list[Point], list[Point]]:
        hsv_image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        red_mask_low = cv2.inRange(hsv_image, (0, 150, 150), (10, 255, 255))
        red_mask_high = cv2.inRange(hsv_image, (170, 150, 150), (179, 255, 255))

        red_mask = cv2.bitwise_or(red_mask_low, red_mask_high)

        blue_mask = cv2.inRange(hsv_image, (100, 150, 150), (130, 255, 255))

        red_preview, red_points = self.project_mask(red_mask, depth_image)
        blue_preview, blue_points = self.project_mask(blue_mask, depth_image)
        cv2.imshow("Red mask", red_preview)
        cv2.imshow("Blue mask", blue_preview)
        cv2.waitKey(1)
        return red_points, blue_points

    def project_mask(
        self, mask: ndarray, depth_image: ndarray
    ) -> tuple[ndarray, list[Point]]:
        _, _, _, centroids = cv2.connectedComponentsWithStats(mask)
        preview = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        points: list[Point] = []
        height, width = depth_image.shape

        for u, v in centroids[1:]:
            row, col = round(v), round(u)
            cv2.circle(preview, (col, row), 4, (0, 255, 0), thickness=-1)

            if 0 <= row < height and 0 <= col < width:
                point = self.calculate_camera_coordinates(
                    float(u), float(v), float(depth_image[row, col])
                )
                if point is not None:
                    points.append(point)

        return preview, points


def main():

    rclpy.init()
    rclpy.spin(OpenCVDetectorNode())
    rclpy.shutdown()
