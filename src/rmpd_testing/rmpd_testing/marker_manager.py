#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from visualization_msgs.msg import Marker


class RMPDDemoNode(Node):

    def __init__(self):
        super().__init__("marker_manager")

        # Parameters to handle the case when a user wants this node to
        # publish an initial starting position and goal.
        self.declare_parameter("publish_initial_data", False)
        self.declare_parameter("start_position", [0.0, 0.0, 0.0])
        self.declare_parameter("goal_position", [10.0, 0.0, 0.0])

        publish_on_start = self.get_parameter("publish_initial_data").value
        self.starting_position = self.get_parameter("start_position").value
        self.goal_position = self.get_parameter("goal_position").value

        # Automatically publish a marker at new start poses.
        self.start_marker_p = self.create_publisher(Marker, f"{self.get_name()}/start_marker", 10)
        self.start_s = self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.publish_starting_marker, 10)

        # Automatically publish a marker at new goal poses.
        self.goal_marker_p = self.create_publisher(Marker, f"{self.get_name()}/goal_marker", 10)
        self.goal_sub = self.create_subscription(PoseStamped, "/goal_pose", self.publish_goal_marker, 10)   

        if publish_on_start:
            self.publish_initial_data()

    def publish_initial_data(self):
        start_pose_initial = PoseWithCovarianceStamped()
        start_pose_initial.header.frame_id = "map"
        start_pose_initial.pose.pose.position.x = self.starting_position[0]
        start_pose_initial.pose.pose.position.y = self.starting_position[1]
        start_pose_initial.pose.pose.position.z = self.starting_position[2]

        goal_pose_initial = PoseStamped()
        goal_pose_initial.header.frame_id = "map"
        goal_pose_initial.pose.position.x = self.goal_position[0]
        goal_pose_initial.pose.position.y = self.goal_position[1]
        goal_pose_initial.pose.position.z = self.goal_position[2]

        init_start_p = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10) # Used to publish the initial starting pose to all listening nodes.
        init_goal_p = self.create_publisher(PoseStamped, "/goal_pose", 10)

        self.get_logger().info("Starting demo sequence...")
        time.sleep(1)
        
        # Publish starting pose.
        self.get_logger().info("Publishing starting pose...")
        init_start_p.publish(start_pose_initial)
        self.publish_starting_marker(start_pose_initial)
        time.sleep(1)

        self.get_logger().info("Publishing goal pose...")
        
        # Publish the goal. This will automatically trigger the placement 
        # of a marker through our subscritpion to "/goal_pose".
        init_goal_p.publish(self.goal_pose_initial)

    def publish_starting_marker(self, start_msg: PoseWithCovarianceStamped):
        # Publish a marker at the starting position.
        start_marker = Marker()
        start_marker.header.frame_id = "map"
        start_marker.ns = self.get_name()
        start_marker.id = 0  # This marker will be replaced automatically by other markers with an ID of 0.
        start_marker.type = Marker.SPHERE
        start_marker.action = Marker.ADD
        start_marker.pose = start_msg.pose.pose
        start_marker.scale.x = 0.1
        start_marker.scale.y = 0.1
        start_marker.scale.z = 0.1
        start_marker.color.a = 1.0
        start_marker.color.r = 0.0
        start_marker.color.g = 1.0
        start_marker.color.b = 0.0
        self.start_marker_p.publish(start_marker)

    def publish_goal_marker(self, goal_msg: PoseStamped):
        # Publish a marker at the goal
        goal_marker = Marker()
        goal_marker.header.frame_id = "map"
        goal_marker.ns = self.get_name()
        goal_marker.id = 1  # This marker will be replaced automatically by other markers with an ID of 1.
        goal_marker.type = Marker.SPHERE
        goal_marker.action = Marker.ADD
        goal_marker.pose = goal_msg.pose
        goal_marker.scale.x = 0.1
        goal_marker.scale.y = 0.1
        goal_marker.scale.z = 0.1
        goal_marker.color.a = 1.0
        goal_marker.color.r = 1.0
        goal_marker.color.g = 0.0
        goal_marker.color.b = 0.0
        self.goal_marker_p.publish(goal_marker)


def main():
    rclpy.init()

    simple_publisher = RMPDDemoNode()
    rclpy.spin(simple_publisher)
    
    simple_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    