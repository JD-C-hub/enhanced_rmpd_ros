from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    test_name = LaunchConfiguration("test_name")
    test_name_arg = DeclareLaunchArgument(
        "test_name",
        default_value="test_simple"
    )

    manager_params = PathJoinSubstitution([
        get_package_share_directory("rmpd_bringup"),
        "config",
        [test_name, ".yaml"]
    ])

    # Include the planners.
    planner_core = IncludeLaunchDescription(
        PathJoinSubstitution([
            get_package_share_directory("rmpd_bringup"),
            "launch",
            "planners.launch.py"
        ])
    )

    # Test manager
    test_manager = Node(
        package="rmpd_testing",
        executable="test_manager",
        name="test_manager",
        parameters=[manager_params],
        output="screen"
    )

    # LAUNCH!
    return LaunchDescription([
        test_name_arg,
        planner_core,
        test_manager
    ])
