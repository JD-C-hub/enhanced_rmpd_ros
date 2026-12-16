from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    ### Params ###
    test_name = 'simple_vertical'
    use_sim_time = True
    lifecycle_nodes = ["map_server"]

    rviz_config = PathJoinSubstitution([
        get_package_share_directory("rmpd_bringup"),
        "rviz",
        ["test_", test_name, ".rviz"]
    ])

    map_path = PathJoinSubstitution([
        get_package_share_directory("rmpd_bringup"),
        "maps",
        ["test_", test_name],
        "map.yaml"
    ])

    params = PathJoinSubstitution([
        get_package_share_directory("rmpd_bringup"),
        "config",
        ["rrt_", test_name, ".yaml"]
    ])

    ### Nodes ### 
    # Map server
    nav2_map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        namespace=f"rrt_{test_name}",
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
        namespace=f"rrt_{test_name}",
        output="screen",
        parameters=[
            {"node_names": lifecycle_nodes},
            {"use_sim_time": use_sim_time},
            {"autostart": True}
        ],
    )

    # RViz
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        namespace=f"rrt_{test_name}",
        arguments=["-d", rviz_config],
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        remappings=[
            ("/map", f"/rrt_{test_name}/map"),
            ("/rrt/rrt_path", f"/rrt_{test_name}/rrt_path"),
            ("/rrt/rrt_markers", f"/rrt_{test_name}/rrt_markers")
        ]
    )

    rrt_node = Node(
        package="multidim_rrt_planner",
        executable="rrt2D",
        name="rrt_2d_node",
        namespace=f"rrt_{test_name}",
        output="screen",
        parameters=[params],
        remappings=[(f"/rrt_{test_name}/occupancy_grid", f"/rrt_{test_name}/map")]
    )

    # Test manager
    test_manager = Node(
        package="rmpd_testing",
        executable="test_manager",
        namespace=f"rrt_{test_name}",
        name="test_manager",
        parameters=[params],
        output="screen"
    )

    ### LAUNCH! ###
    return LaunchDescription([
        nav2_map_server,
        nav2_lifecycle_manager,
        rviz,
        rrt_node,
        test_manager
    ])
