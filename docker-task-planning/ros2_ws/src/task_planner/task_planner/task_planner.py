from dataclasses import dataclass
from enum import Enum, auto
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.task import Future
from object_detection_interfaces.msg import ObjectCentroids
from object_detection_interfaces.srv import GetObjectDetections
from geometry_msgs.msg import Point, PoseStamped
from mujoco_sim_msgs.srv import MoveGripper
from mujoco_sim_msgs.action import MoveToPose
from rclpy.action import ActionClient


class State(Enum):
    WAITING = auto()
    APPROACHING = auto()
    DESCENDING = auto()
    GRASPING = auto()
    LIFTING = auto()
    MOVING_TO_BIN = auto()
    RELEASING = auto()
    RETREATING = auto()


BIN_CENTERS = {
    "blue": (0.4, 0.45),
    "red": (-0.4, 0.45),
}
HOME_POSITION = Point(x=-0.134, y=0.25, z=0.4)


@dataclass
class Pick:
    position: Point
    color: str


class TaskPlanner(Node):
    def __init__(self):
        super().__init__("task_planner")

        self.detection_request: (
            tuple[Future[GetObjectDetections.Response], float] | None
        ) = None
        self.active_pick: Pick | None = None
        self.released_at: Time | None = None
        self.travel_z = 0.25  # Absolute travel height in world, in metres.
        self.z_offset = 0.025  # Descend this far below the detected surface.
        self.state: State = State.WAITING
        self.home_goal_pending = False
        self.at_home = False

        self.timer = self.create_timer(0.2, self.on_tick_callback)

        self.object_detection_client = self.create_client(
            GetObjectDetections, "/od/get_object_detections"
        )
        self.pose_client = ActionClient(self, MoveToPose, "/mj/move_to_pose")

        self.gripper_client = self.create_client(MoveGripper, "/mj/move_gripper")

        self.target_sent = False

    def on_tick_callback(self):
        if self.state != State.WAITING or self.home_goal_pending:
            return

        if self.detection_request is None:
            if self.object_detection_client.service_is_ready():
                future = self.object_detection_client.call_async(
                    GetObjectDetections.Request()
                )
                self.detection_request = (future, monotonic() + 2.0)
            return

        future, deadline = self.detection_request
        if not future.done():
            if monotonic() >= deadline:
                self.object_detection_client.remove_pending_request(future)
                future.cancel()
                self.detection_request = None
                self.get_logger().warning("Object detection request timed out")
            return

        self.detection_request = None
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().warning(f"Object detection request failed: {error}")
            return

        if response is not None and response.ready:
            self.on_object_detection(response.detections)

    def on_object_detection(self, detections: ObjectCentroids):
        if self.released_at is not None:
            captured_at = Time.from_msg(
                detections.header.stamp, clock_type=self.released_at.clock_type
            )
            if captured_at <= self.released_at:
                return

        for color, points in (
            ("blue", detections.blue_points),
            ("red", detections.red_points),
        ):
            for point in points:
                # Pick between the bins, with the grasp target above the table.
                if -0.25 < point.x < 0.25 and self.z_offset < point.z < self.travel_z:
                    self.active_pick = Pick(position=point, color=color)
                    self.at_home = False
                    self.state = State.APPROACHING
                    self.move_to_pose(Point(x=point.x, y=point.y, z=self.travel_z))
                    return

        if not self.at_home and self.pose_client.server_is_ready():
            self.home_goal_pending = True
            self.move_to_pose(HOME_POSITION)

    def move_to_pose(self, pose: Point):
        target = PoseStamped()
        target.header.frame_id = "world"
        target.header.stamp = self.get_clock().now().to_msg()

        target.pose.position.x = pose.x
        target.pose.position.y = pose.y
        target.pose.position.z = pose.z

        # Point the gripper down toward the table.
        target.pose.orientation.x = 1.0
        target.pose.orientation.w = 0.0

        goal = MoveToPose.Goal(target_pose=target)
        future = self.pose_client.send_goal_async(goal)
        future.add_done_callback(self.on_pose_callback)

    def on_pose_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.home_goal_pending = False
            self.get_logger().warning("Move goal rejected")
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_pose_success)

    def on_pose_success(self, future):
        result = future.result().result
        if self.home_goal_pending:
            self.home_goal_pending = False
            self.at_home = result.success

        if result.success:
            if self.state == State.APPROACHING and self.active_pick is not None:
                point = self.active_pick.position
                self.state = State.DESCENDING
                self.move_to_pose(
                    Point(x=point.x, y=point.y, z=point.z - self.z_offset)
                )
            elif self.state == State.DESCENDING:
                self.state = State.GRASPING
                self.close_gripper()
            elif self.state == State.LIFTING and self.active_pick is not None:
                bin_x, bin_y = BIN_CENTERS[self.active_pick.color]
                self.state = State.MOVING_TO_BIN
                self.move_to_pose(Point(x=bin_x, y=bin_y, z=self.travel_z))
            elif self.state == State.MOVING_TO_BIN:
                self.state = State.RELEASING
                self.open_gripper()
        else:
            self.get_logger().warning(f"Move failed: {result.message}")

    def close_gripper(self):
        if not self.gripper_client.service_is_ready():
            self.get_logger().warning("Gripper service is unavailable")
            return

        request = MoveGripper.Request(width=0.0)
        future = self.gripper_client.call_async(request)
        future.add_done_callback(self.on_gripper_closed)

    def on_gripper_closed(self, future):

        response = future.result()
        if response.success and response.object_grasped:
            self.get_logger().info(f"Object grasped at {response.width:.3f} m")
            if self.active_pick is not None:
                point = self.active_pick.position
                self.state = State.LIFTING
                self.move_to_pose(Point(x=point.x, y=point.y, z=self.travel_z))
        else:
            self.get_logger().warning(f"Grasp unsuccessful: {response.message}")

    def open_gripper(self):
        if not self.gripper_client.service_is_ready():
            self.get_logger().warning("Gripper service is unavailable")
            return

        request = MoveGripper.Request(width=0.085)
        future = self.gripper_client.call_async(request)
        future.add_done_callback(self.on_gripper_opened)

    def on_gripper_opened(self, future):
        response = future.result()
        if not response.success:
            self.get_logger().warning(f"Gripper opening failed: {response.message}")
            return

        self.released_at = self.get_clock().now()
        self.active_pick = None
        self.state = State.WAITING


def main():
    rclpy.init()
    rclpy.spin(TaskPlanner())
    rclpy.shutdown()
