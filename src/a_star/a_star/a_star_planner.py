#!/usr/bin/env python3

"""
This file adapted from the original by Antonio Brandi. See README.md for more information.
"""

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Pose, PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener, LookupException

from queue import PriorityQueue

import time
import math
from rmpd_msgs.msg import PlannerResult


class GraphNode:
    def __init__(self, x, y, cost=0, heuristic=0, parent=None):
        self.x = x
        self.y = y
        self.cost = cost
        self.heuristic = heuristic
        self.parent = parent
        
    def __lt__(self, other):
        return self.cost + self.heuristic < other.cost + other.heuristic

    def __eq__(self, other):
        return self.x == other.x and self.y == other.y

    def __hash__(self):
        return hash(self.x + self.y)

    def __add__(self, other):
        return GraphNode(self.x + other[0], self.y + other[1])


class AStarPlanner(Node):
    def __init__(self):
        super().__init__("a_star")

        ### Parameters ###
        self.declare_parameter("get_transforms", False)
        self.declare_parameter("listen_globally", True)

        # Handle parameters
        self.get_transforms = self.get_parameter("get_transforms").value
        
        self.planner_name = self.get_namespace().lstrip(r"/")
        if self.planner_name == "":
            self.planner_name = "a_star"

        ### Publishers and Subscribers ###
        # Subscriber to the map
        map_qos = QoSProfile(depth=10)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.map_callback, map_qos)

        # Starting and Goal poses
        self.start_s = self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.starting_pose_callback, 10)
        self.a_star_pose_sub = self.create_subscription(PoseStamped, f"goal_pose", self.goal_callback, 10)

        if self.get_parameter("listen_globally").value:
            self.pose_sub = self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)

        # Final planned path
        self.path_pub = self.create_publisher(Path, f"path", 10)
        
        # Visualization of planning process
        self.visited_map_pub = self.create_publisher(OccupancyGrid, f"visited_map", 10)

        # Results
        self.result_pub = self.create_publisher(PlannerResult, "/planner_results", 10)

        self.map = None
        self.visited_map = OccupancyGrid()

        self.start_pose: Pose | None = None

        # Handle transforms if requested.
        self.tf_buffer: Buffer | None = None
        if self.get_transforms:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

    def map_callback(self, map_msg: OccupancyGrid):
        """
        Reset our maps, which include our reference (`self.map_`) and 
        the spaces that we have visited (`self.vizited_map_`).
        """
        self.map = map_msg
        self.visited_map.header.frame_id = map_msg.header.frame_id
        self.visited_map.info = map_msg.info
        self.visited_map.data = [-1] * (map_msg.info.height * map_msg.info.width)

    def starting_pose_callback(self, start_msg: PoseWithCovarianceStamped):
        self.start_pose = start_msg.pose.pose

    def goal_callback(self, goal_pose: PoseStamped):
        """
        When we receive a new goal to which to navigate, reset our data
        on what we have visited, determine the location of the robot's 
        footprint, and then invoke our planner with the received goal 
        (`goal_pose`).
        """
        if self.start_pose is None:
            self.get_logger().error("No start pose received prior to goal_callback().")
            return
        if self.map is None:
            self.get_logger().error("No map received prior to goal_callback().")
            return

        self.visited_map.data = [-1] * (self.map.info.height * self.map.info.width)

        if self.get_transforms:
            try:
                map_to_base_tf = self.tf_buffer.lookup_transform(self.map.header.frame_id, "base_footprint", rclpy.time.Time())
            except LookupException:
                self.get_logger().error("Could not transform from map to base_footprint")
                return

            # Quickly convert the transform to a pose.
            map_to_base_pose = Pose()
            map_to_base_pose.position.x = map_to_base_tf.transform.translation.x
            map_to_base_pose.position.y = map_to_base_tf.transform.translation.y
            map_to_base_pose.orientation = map_to_base_tf.transform.rotation

        else:
            map_to_base_pose = self.start_pose

        # Plan the path with our starting pose and the goal pose.
        # Note: PoseStamped -> Pose: access PoseStamped.pose, as in the case of `goal_pose.pose`.
        path = self.plan(map_to_base_pose, goal_pose.pose)

        if path.poses:  # If `path.poses` is not empty
            self.get_logger().info("Shortest path found")
            self.path_pub.publish(path)
        else:
            self.get_logger().warn("No path found to the goal.")

    def plan(self, start: Pose, goal: Pose) -> Path:
        # Reset stats
        collision_checks = 0

        ### A* Algorithm ###
        explore_directions = [(-1, 0), (1, 0), (0, 1), (0, -1)] # These are differential x-y coordinates: We want to explore in 4 directions: left (-1, 0), right (1, 0), up, and down.

        pending_nodes = PriorityQueue()     # Nodes that have yet to be expanded/explored
        visited_nodes = set()

        # Convert the start pose to a node in the graph and add it to our priority queue.
        start_node = self.pose_to_graph_node(start)
        goal_node = self.pose_to_graph_node(goal)

        start_node.heuristic = self.manhattan_distance(start_node, goal_node)
        pending_nodes.put(start_node)

        start_time = time.monotonic()   # Start the stopwatch.
        success = False

        # While we still have more nodes to explore and ROS is running properly...
        # execute the A* algorithm.
        while not pending_nodes.empty() and rclpy.ok():
            active_node = pending_nodes.get()

            if active_node == goal_node:
                success = True
                break   # We have found the goal

            for dir_x, dir_y in explore_directions:
                new_node: GraphNode = active_node + (dir_x, dir_y)

                collision_checks += 1
                # If the new node is not visited, in the map, and free (not an obstacle), then add it to our priority queue.
                if new_node not in visited_nodes and self.pose_is_on_map(new_node) and self.map.data[self.node_to_map_cell(new_node)] == 0:
                    new_node.cost = active_node.cost + 1
                    new_node.heuristic = self.manhattan_distance(new_node, goal_node)
                    new_node.parent = active_node
                    pending_nodes.put(new_node)
                    visited_nodes.add(new_node)

            self.visited_map.data[self.node_to_map_cell(active_node)] = -106     # This corresponds to an orage color in RViz
            self.visited_map_pub.publish(self.visited_map)

        ### End A* Algorithm ###
        ### Construction of Path for ROS/Nav2 ###

        planning_time = time.monotonic() - start_time   # Stop the stopwatch.

        path = Path()
        path.header.frame_id = self.map.header.frame_id

        # Only populate a path if successful.
        if success:
            # While we have a reference to a node (`active_node`) and that 
            # node has a parent (and ROS is still running), construct the
            # path that we just found as a set of poses within a message 
            # of type `Path`.
            while active_node and active_node.parent and rclpy.ok():
                last_pose: Pose = self.graph_node_to_pose(active_node)

                # Convert the pose to the type `PoseStamped`.
                last_pose_stamped = PoseStamped()
                last_pose_stamped.header.frame_id = self.map.header.frame_id
                last_pose_stamped.pose = last_pose
                path.poses.append(last_pose_stamped)
                active_node = active_node.parent

        # We started at the back and went to the front. Reverse so that
        # the path starts at the beginning.
        path.poses.reverse()

        # Calculate the results.
        result = PlannerResult()
        result.name             = self.planner_name
        result.time             = planning_time
        result.collision_checks = collision_checks
        result.path_length      = self.calculate_path_length(path)
        result.success          = success
        self.result_pub.publish(result)

        return path

    def calculate_path_length(self, path: Path):
        if len(path.poses) < 2:
            return 0.0

        cumulative_distance = 0.0
        for i in range(1, len(path.poses)):
            node_1 = self.pose_to_graph_node(path.poses[i - 1].pose)
            node_2 = self.pose_to_graph_node(path.poses[i].pose)
            dist = math.sqrt(((node_1.x - node_2.x) ** 2) + ((node_1.y - node_2.y) ** 2))
            cumulative_distance += dist

        return cumulative_distance

    def manhattan_distance(self, current_node: GraphNode, goal_node: GraphNode):
        return abs(goal_node.x - current_node.x) + abs(goal_node.y - current_node.y)

    def graph_node_to_pose(self, node: GraphNode) -> Pose:
        pose = Pose()
        pose.position.x = (node.x * self.map.info.resolution) + self.map.info.origin.position.x
        pose.position.y = (node.y * self.map.info.resolution) + self.map.info.origin.position.y
        return pose

    def pose_to_graph_node(self, pose: Pose) -> GraphNode:
        """
        Convert a pose in our world to a node in our grid/graph
        """
        # Start by defining our x-y coordinates as distances from the origin of the map.
        # Normalize with respect to the resolution of the map that we have.
        # self.get_logger().info(f"Pose in: {pose}, Map info origin: {self.map_.info.origin}")
        grid_x = int((pose.position.x - self.map.info.origin.position.x) / self.map.info.resolution)
        grid_y = int((pose.position.y - self.map.info.origin.position.y) / self.map.info.resolution)
        return GraphNode(grid_x, grid_y)

    def pose_is_on_map(self, node: GraphNode):
        return 0 <= node.x < self.map.info.width and 0 <= node.y < self.map.info.height

    def node_to_map_cell(self, node: GraphNode):
        r"""
        This returns the location in the long vector of the map that 
        corresponds to the given node.
        
        the index in the vector of map data (`self.map_.data`) is equal
        to y times the width + x. 

        For example, in a case where we have a grid with three rows and
        four columns, the index at the location at x=3 and y=2 is:

            index = (2 * 4) + 3 = 11

        \ x --->
        y    0, 1, 2,  3
        | 0 [0, 1, 2,  3,]
        | 1 [4, 5, 6,  7,]
        v 2 [8, 9, 10, 11]

        (As indicated previously, the map's data is stored as a vector.
        In this case, it would be [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11].)

        """
        return node.y * self.map.info.width + node.x


def main():
    rclpy.init()
    node = AStarPlanner()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
    