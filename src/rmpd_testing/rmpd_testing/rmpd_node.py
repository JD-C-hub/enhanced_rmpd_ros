#!/usr/bin/env python3

### ROS ###
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Pose, PoseWithCovarianceStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, LookupException

### Python ###
import time

### 3rd Party ###
import numpy as np
from numpy.typing import ArrayLike

### Custom ###
from enhanced_rmpd_planners import RMPDPlanner
from rmpd_msgs.msg import PlannerResult


class RMPDPlannerNode(Node, RMPDPlanner):
    def __init__(self):
        Node.__init__(self, "rmpd_planner")
        RMPDPlanner.__init__(self, 100, None)

        ### Parameters ###
        self.declare_parameter("algorithm", "rmpd")
        self.declare_parameter("K", 1.0)
        self.declare_parameter("max_recursion_depth", 100)
        self.declare_parameter("max_samples", 1000)
        self.declare_parameter("sample_color", [0.0, 0.0, 0.0])
        self.declare_parameter("listen_globally", True)
        self.declare_parameter("get_transforms", False)

        # Handle parameters
        self.algorithm_string = self.get_parameter("algorithm").value
        self.K = self.get_parameter("K").value
        self.max_recursion_depth = self.get_parameter("max_recursion_depth").value
        self.max_sampling_attempts = self.get_parameter("max_samples").value
        self.get_transforms = self.get_parameter("get_transforms").value

        # The planner name is used for compiling results and setting a namespace for markers of samples in RViz.
        self.planner_name = self.get_namespace().lstrip(r"/")

        if self.planner_name == "":
            self.planner_name = self.algorithm_string

        self.get_logger().info(
            f"--- Starting RMPDPlannerNode ---\n"
            f"Algorithm: {self.algorithm_string}\n"
            f"K: {self.K}\n"
            f"Planner name: {self.planner_name}\n"
            f"Get transforms: {self.get_transforms}"
        )

        # Subscriber to get the global map
        map_qos = QoSProfile(depth=10)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.map_callback, map_qos)

        # Subscriber to receive goal poses
        self.pose_sub = self.create_subscription(PoseStamped, "goal_pose", self.goal_callback, 10)

        if self.get_parameter("listen_globally").get_parameter_value().bool_value:
            self.global_pose_sub = self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)

        # Subscriber to receive starting pose
        if not self.get_transforms:
            self.start_sub = self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.start_pose_callback, 10)

        # Publisher of the planned path
        self.path_pub = self.create_publisher(Path, "path", 10)

        # Publisher for statistical results
        self.result_pub = self.create_publisher(PlannerResult, "/planner_results", 10)
        self.sample_pub = self.create_publisher(MarkerArray, "samples", 10)

        self.tf_buffer = None
        self.tf_listener = None

        # Handle transforms if necessary.
        self.tf_buffer = None
        if self.get_transforms:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.map_ = None

        self.start_pose: Pose | None = None
        self.sampled_points = []

        # Stats
        self.collision_checks: int = 0

    def start_pose_callback(self, start_msg: PoseWithCovarianceStamped):
        self.start_pose = start_msg.pose.pose

    def map_callback(self, map_msg: OccupancyGrid):
        """
        Reset our map.
        """
        self.map_ = map_msg
        self.map_shape = (map_msg.info.height, map_msg.info.width)

    def goal_callback(self, goal_pose: PoseStamped):
        # If we have not received a map, then log an error and return.
        if self.map_ is None:
            self.get_logger().error("No map received prior to goal_callback().")
            return

        if self.get_transforms:
            try:
                map_to_base_tf = self.tf_buffer.lookup_transform(self.map_.header.frame_id, "base_footprint", rclpy.time.Time())
            except LookupException:
                self.get_logger().error("Could not transform from map to base_footprint")
                return
    
            # Quickly convert the transform to a pose.
            map_to_base_pose = Pose()
            map_to_base_pose.position.x = map_to_base_tf.transform.translation.x
            map_to_base_pose.position.y = map_to_base_tf.transform.translation.y
            map_to_base_pose.orientation = map_to_base_tf.transform.rotation
            self.start_pose = map_to_base_pose

        if self.start_pose is None:
            self.get_logger().error("No starting pose sent.")
            return

        # Plan the path with our starting pose and the goal pose.
        # Note: PoseStamped -> Pose: access PoseStamped.pose, as in the case of `goal_pose.pose`.
        path = self.plan_route(self.start_pose, goal_pose.pose)

        # Publish sampled points after planning.
        self.publish_sampled_points()

        if path.poses:
            self.get_logger().info("Shortest path found")
            self.get_logger().info(f"Number of sampled points: {len(self.sampled_points)}")
        else:
            self.get_logger().warn("No path found to the goal.")
            self.get_logger().info(f"Number of sampled points: {len(self.sampled_points)}")
        self.path_pub.publish(path)

    ### For RMPD ###
    def GaussianFreeStateSampler(self, center, std_dev):
        attempts = 0
        while True:
            if self.max_sampling_attempts is not None:
                # Count our attempts if required.
                if attempts >= self.max_sampling_attempts:
                    return None
                attempts += 1

            current_point = np.array(self.rng.normal(center, std_dev))
            self.sampled_points.append(current_point)   # This line is why we are overriding the method of the base class RMPDPlanner.
            if not self.in_collision(current_point):
                return current_point

    def in_collision(self, point: ArrayLike) -> bool:
        self.collision_checks += 1
        return not (self.point_is_on_map(point) and (self.map_.data[self.point_to_map_cell(point)] == 0))

    def plan_route(self, start: Pose, goal: Pose) -> Path:
        # Reset our sampled points
        self.sampled_points = []

        # Reset stats
        self.collision_checks = 0

        ps = self.pose_to_point(start)
        pg = self.pose_to_point(goal)

        # Plan
        plan_start_time = time.monotonic()
        planned_path = self.plan(ps, pg, self.algorithm_string)
        planning_time = time.monotonic() - plan_start_time

        if planned_path is None:
            planned_path = []

        ### Construction of Path for ROS/Nav2 ###
        path = Path()
        path.header.frame_id = self.map_.header.frame_id

        for point in planned_path:
            current_pose = self.point_to_pose(point)
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = self.map_.header.frame_id
            pose_stamped.pose = current_pose

            path.poses.append(pose_stamped)

        # Compile our results and publish them.
        result = PlannerResult()
        result.name = self.planner_name
        result.time = planning_time
        result.collision_checks = self.collision_checks
        result.path_length = self.rmpd_path_length(planned_path)
        result.success = not (len(planned_path) == 0)
        self.result_pub.publish(result)

        return path

    def rmpd_path_length(self, path: list[np.ndarray]):
        if len(path) < 2:
            return 0.0

        cumulative_distance = 0.0
        for i in range(1, len(path)):
            point_1 = path[i - 1]
            point_2 = path[i]
            dist = np.linalg.norm(point_1 - point_2)
            cumulative_distance += dist

        return cumulative_distance

    def pose_to_point(self, pose: Pose):
        y = (pose.position.y - self.map_.info.origin.position.y) / self.map_.info.resolution
        x = (pose.position.x - self.map_.info.origin.position.x) / self.map_.info.resolution
        return np.array([y, x])
        
    def point_to_pose(self, point) -> Pose:
        pose = Pose()
        pose.position.y = float((point[0] * self.map_.info.resolution) + self.map_.info.origin.position.y)
        pose.position.x = float((point[1] * self.map_.info.resolution) + self.map_.info.origin.position.x)
        return pose

    def point_to_map_cell(self, point: ArrayLike):
        y, x = self.point_to_yx(point)
        return y * self.map_.info.width + x

    def point_to_yx(self, point: ArrayLike):
        y = int(np.floor(point[0]))
        x = int(np.floor(point[1]))
        return y, x
    
    def point_is_on_map(self, point: ArrayLike):
        y, x = self.point_to_yx(point)
        return (0 <= x < self.map_.info.width) and (0 <= y < self.map_.info.height)

    def publish_sampled_points(self):
        ma = MarkerArray()

        initial_marker = Marker()   # Initial marker to delete all others.
        initial_marker.id = 0
        initial_marker.action = Marker.DELETEALL
        ma.markers.append(initial_marker)

        for n, point in enumerate(self.sampled_points):
            marker = self.get_default_marker()
            marker.id = n
            marker.pose = self.point_to_pose(point)
            ma.markers.append(marker)

        self.sample_pub.publish(ma)

    def get_default_marker(self):
        marker = Marker()
        marker.header.frame_id = self.map_.header.frame_id
        marker.ns = f"{self.planner_name}_samples"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 0.0
        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.scale.z = 0.1
        marker.color.a = 1.0

        color = self.get_parameter("sample_color").value
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        return marker


def main():
    rclpy.init()
    node = RMPDPlannerNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
    