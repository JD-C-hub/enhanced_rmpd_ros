from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    ### Params ###

    """
    New Architecture:
    1. rviz files, map directories, and top-level test param files should have the same base names. 
    This base name should be used as a parameter to select the appropriate test.
    This should be handled in the top-level test launch file; NOT this one.

    2. Try to use as few other packages as possible.

    3. See if there is a way to bring up the same node multiple times based on the contents of a list;
    this could be a list of names for the planners to bring up...
    """

    test_name = LaunchConfiguration("test_name")
    use_sim_time = True
    # use_sim_time = LaunchConfiguration("use_sim_time")
    lifecycle_nodes = ["map_server"]

    test_name_arg = DeclareLaunchArgument(
        "test_name",
        default_value="test_simple"
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true"
    )

    map_path = PathJoinSubstitution([
        get_package_share_directory("rmpd_bringup"),
        "maps",
        test_name,
        "map.yaml"
    ])

    planner_params = PathJoinSubstitution([
        get_package_share_directory("rmpd_bringup"),
        "config",
        "planners.yaml"
    ])

    # rrt_params = os.path.join(get_package_share_directory("rmpd_bringup"), "config", "rrt.yaml")

    ### Nodes ### 
    # Map server
    nav2_map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            {"yaml_filename": map_path},
            {"use_sim_time": use_sim_time}
        ],
    )

    # Lifecycle manager
    nav2_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {"node_names": lifecycle_nodes},
            {"use_sim_time": use_sim_time},
            {"autostart": True}
        ],
    )

    rviz_config = PathJoinSubstitution([
        get_package_share_directory("rmpd_bringup"),
        "rviz",
        [test_name, ".rviz"]
    ])
    
    # RViz
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    marker_manager = Node(
        package="rmpd_testing",
        executable="marker_manager",
        output="screen"
    )

    rrt_node = Node(
        package="multidim_rrt_planner",
        executable="rrt2D",
        name="rrt_2d_node",
        namespace="rrt",
        output="screen",
        parameters=[planner_params],
        remappings=[("/rrt/occupancy_grid", "/map")]
    )

    a_star_node = Node(
        package="a_star",
        executable="a_star",
        name="a_star",
        namespace="a_star",
        parameters=[planner_params],
        output="screen"
    )

    rmpd_planner = Node(
        package="rmpd_testing",
        executable="rmpd",
        name="rmpd_planner",
        namespace="rmpd",
        parameters=[planner_params],
        output="screen"
    )

    enhanced_planner = Node(
        package="rmpd_testing",
        executable="rmpd",
        name="rmpd_planner",
        namespace="enhanced_rmpd",
        parameters=[planner_params],
        output="screen"
    )

    enhanced_planner_2 = Node(
        package="rmpd_testing",
        executable="rmpd",
        name="rmpd_planner",
        namespace="enhanced_rmpd_2",
        parameters=[planner_params],
        output="screen"
    )

    enhanced_planner_3 = Node(
        package="rmpd_testing",
        executable="rmpd",
        # name="rmpd_planner",
        namespace="enhanced_rmpd_3",
        parameters=[planner_params],
        output="screen"
    )

    ### LAUNCH! ###
    return LaunchDescription([
        test_name_arg,
        use_sim_time_arg,
        nav2_map_server,
        nav2_lifecycle_manager,
        rviz,
        marker_manager,
        rrt_node,
        a_star_node,
        rmpd_planner,
        enhanced_planner,
        enhanced_planner_2,
        enhanced_planner_3
    ])
