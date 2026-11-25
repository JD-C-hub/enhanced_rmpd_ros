import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped

import os
import csv
import time
import numpy as np

from rmpd_msgs.msg import PlannerResult


class ManagedPlanner:
    def __init__(self, name, publisher):
        self.name = name
        self.publisher = publisher
        self.iterations = 0
        self.times: list[float] = []
        self.checks: list[int] = []
        self.lengths: list[float] = []
        self.successes: list[bool] = []
        self.results = {}
        self.result_string = ""
        self.finished = False

    def store_result(self, result: PlannerResult):
        self.iterations += 1
        self.successes.append(result.success)

        if result.success:
            self.times.append(result.time)
            self.checks.append(result.collision_checks)
            self.lengths.append(result.path_length)

    def crunch_results(self):
        self.results["name"] = self.name
        self.results["iterations"] = self.iterations
        self.results["average_time"] = np.average(self.times)
        self.results["std_dev_time"] = np.std(self.times)
        self.results["average_checks"] = np.average(self.checks)
        self.results["std_dev_checks"] = np.std(self.checks)
        self.results["average_length"] = np.average(self.lengths)
        self.results["average_successes"] = np.average(self.successes)

        self.result_string = f"--- {self.name} ---\n"\
                             f"Total Iterations: {self.iterations}\n"\
                             f"Avg. Time: {self.results['average_time']}\n"\
                             f"Std. Dev. Time: {self.results['std_dev_time']}\n"\
                             f"Avg. Checks: {self.results['average_checks']}\n"\
                             f"Std. Dev. Checks: {self.results['std_dev_checks']}\n"\
                             f"Avg. Length: {self.results['average_length']}\n"\
                             f"Success Rate: {self.results['average_successes']}"

        return self.result_string


class TestManager(Node):
    """
    This node manages planners by setting them running for a given 
    number of iterations and compiling their results. 
    
    The planners used, the number of iterations to make for each 
    planner, and the directory to dump results are given through the 
    following ROS parameters:

    - `planners`
    - `iterations`
    - `results_directory`

    Other parameters:
    - `test_name`: The name of the test to prepend to files containing
    results that will be generated
    - `start_position`: The position that the planners should regard 
    the starting point
    - `goal_position`: The position of the goal
    """

    def __init__(self):
        super().__init__("test_manager")

        ### Parameters ###
        # Planners; this list should match the namespaces of the planners that are listening.
        # Each planner should listen on the topic /<planner_name>/goal_pose
        self.declare_parameter("planners", ['rmpd', 'enhanced_rmpd'])
        self.declare_parameter("iterations", 30)
        self.declare_parameter("test_name", '')
        self.declare_parameter("start_position", [0.0, 0.0])
        self.declare_parameter("goal_position", [10.0, 0.0])
        self.declare_parameter("results_directory", os.getcwd())    # Default location for results is the working directory.

        ### Member Variables ###
        # Statistics
        self.results = {}

        # Handle parameters
        planner_names = self.get_parameter("planners").value
        self.iteration_target = self.get_parameter("iterations").value
        self.test_name = self.get_parameter("test_name").value
        self.results_directory = self.get_parameter("results_directory").value

        self.get_logger().info(f"Planners: {planner_names}")

        # Publishers for each planner
        self.planners = {}
        for planner in planner_names:
            pub = self.create_publisher(PoseStamped, f"/{planner}/goal_pose", 10)
            self.planners[planner] = ManagedPlanner(planner, pub)

        # Subscriber to results
        self.results_sub = self.create_subscription(PlannerResult, "/planner_results", self.on_result, 10)

        # Start pose
        x_start, y_start = self.get_parameter("start_position").value
        self.start_pose_initial = PoseWithCovarianceStamped()
        self.start_pose_initial.header.frame_id = "map"
        self.start_pose_initial.pose.pose.position.x = x_start
        self.start_pose_initial.pose.pose.position.y = y_start
        self.start_pose_initial.pose.pose.position.z = 0.0

        # Goal pose
        x_goal, y_goal = self.get_parameter("goal_position").value
        self.goal_pose_initial = PoseStamped()
        self.goal_pose_initial.header.frame_id = "map"
        self.goal_pose_initial.pose.position.x = x_goal 
        self.goal_pose_initial.pose.position.y = y_goal
        self.goal_pose_initial.pose.position.z = 0.0

        # Publish the starting point
        self.init_start_p = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        time.sleep(1)
        self.init_start_p.publish(self.start_pose_initial)
        time.sleep(1)

        # Start the planners running.
        for planner_name in self.planners:
            self.planners[planner_name].publisher.publish(self.goal_pose_initial)


    def on_result(self, result: PlannerResult):
        if not (result.name in self.planners.keys()):
            return
        
        planner_object: ManagedPlanner = self.planners[result.name]

        # Store the result object.
        planner_object.store_result(result)

        # If the planner has not completed the required number of 
        # iterations set it running again. Otherwise, compile the results.
        if planner_object.iterations < self.iteration_target:
            planner_object.publisher.publish(self.goal_pose_initial)
        else:
            result_string = planner_object.crunch_results()

            results_filename = f"{planner_object.name}_results.txt"
            if self.test_name != "":
                results_filename = f"{self.test_name}_{results_filename}"

            # Make the directory for the results if it does not exist.
            os.makedirs(self.results_directory, exist_ok=True)
            
            results_file = os.path.join(self.results_directory, results_filename)
            with open(results_file, 'w') as f:
                f.write(result_string)

            self.get_logger().info(f"Planner finished: {result.name} Results:\n{result_string}")
            planner_object.finished = True

            # If all planners have finished, compile results.
            for planner_name in self.planners:
                if not self.planners[planner_name].finished:
                    return
            self.compile_all_results()


    def compile_all_results(self):
        field_names = []
        data = []

        for planner_name in self.planners:
            # If we have not populated `field_names`, do it with the
            # results from the first planner.
            if not field_names:
                for key in self.planners[planner_name].results:
                    field_names.append(key)

            # Add the resuls of the current planner to our list.
            # Each entry will be written as a row in the CSV file.
            data.append(self.planners[planner_name].results)

        # Write the CSV file.
        filename = "compiled.csv"
        if self.test_name != "":
            filename = f"{self.test_name}_{filename}"

        compiled_results_file = os.path.join(self.results_directory, filename)

        with open(compiled_results_file, 'w') as f:
            writer = csv.DictWriter(f, fieldnames=field_names)
            writer.writeheader()
            writer.writerows(data)


def main():
    rclpy.init()

    test_manager = TestManager()
    rclpy.spin(test_manager)
    
    test_manager.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
