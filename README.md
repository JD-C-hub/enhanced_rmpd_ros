# Enhanced RMPD ROS #
### Cloning this Repository ###
When cloning this repository, remember to recurse submodules: 

    git clone --recurse-submodules https://github.com/JD-C-hub/enhanced_rmpd_ros.git

## Introduction ##
This is a workspace for ROS 2 Humble to test various autonomous
path-planning algorithms for research. Primarily, this project is for
evaluating the performance of Recursive Midpoint Displacement (RMPD, 
proposed in 
[this paper](https://engineering.purdue.edu/RVL/Publications/LiManerikarKak_RMPD_PathPlanning_2018.pdf))
and four enhancements to it. This project also includes implementations
of the [A* algorithm](https://theory.stanford.edu/~amitp/GameProgramming/AStarComparison.html) 
(derived from [this implementation](https://github.com/AntoBrandi/Self-Driving-and-ROS-2-Learn-by-Doing-Plan-Navigation/blob/jazzy/Section4_Path_Planning/bumperbot_ws/src/bumperbot_planning/bumperbot_planning/a_star_planner.py)) 
and 
[Rapidly-Exploring Random Trees](https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf)
(RRT). 
(See the appropriate packages/submodules in the `./src` directory for readmes
and other information.)

Code that implements ROS nodes for running automated tests is placed in
the package `rmpd_testing`. The package `rmpd_bringup` contains launch 
files and configurations to run an interactive demo and automated tests.

## Quick Setup ##
Because this project is prepared for use with ROS 2 Humble, this setup
guide assumes that you already have ROS 2 installed and properly 
sourced (e.g. `source /opt/ros/humble/setup.bash`). For implementations 
of RMPD or its derivatives that are _independent of ROS_, see 
[this repository](https://github.com/JD-C-hub/enhanced_rmpd_planners/).

To start using this project, you can get set up quickly by running the 
following commands.

```bash
git clone --recurse-submodules https://github.com/JD-C-hub/enhanced_rmpd_ros.git    # Clone the repository and the submodules.
cd enhanced_rmpd_ros                        # Set the working directory to the repository's root.
colcon build                                # Build the project.
source install/setup.bash                   # Source the environment. See documentation on ROS for other types of scripts.
ros2 launch rmpd_bringup planners.launch.py # Start the interactive demo.
```

You can mess around with the interactive demo by first selecting an 
initial pose estimate and then a goal pose in RViz's interface.

## Testing ##
All launch files are placed in `./src/rmpd_bringup/launch/`. 
The file `planners.launch.py` launches all of the planners for this 
project as well as other ROS nodes to provide a vizualization for the 
planners and allow them to work. The map that is used can be changed 
with the launch parameter `test_name`. A list of valid maps (or test 
cases) is given in [Available Test Cases](#available-test-cases). Parameters for 
each planner (including maximum recursion depth, node limits, etc.) are
primarily given in `./src/rmpd_bringup/config/planners.yaml`. 
(Parameters for RRT are repeated elsewhere for reasons that are 
discussed later.)

Automated testing has also been implemented and can be used through 
other launch files. Each automated test measures the performance of 
given planners over a given number of iterations. The parameters of 
each test, including what planners to test, the number of iterations to
make, where to store the results, etc. are found in each of the 
numerous other parameter files in `./src/rmpd_bringup/config/`. A fully 
annotated example of a parameter file for a typical automated test is 
placed in [Example Test Parameters](#example-test-parameters).

The data to define an automated test is contained in three components 
in `./src/rmpd_bringup`, all bearing the same test name (but with 
different extensions). These three components are a parameter file 
(ending in `.yaml`), an RViz file (`.rivz`), and a map (`map.yaml` and 
`map.pgm` placed in the appropriate directory). For example, the test 
`test_simple` uses the following files (in `./src/rmpd_bringup/`):

- `config/test_simple.yaml`
- `rviz/test_simple.rviz`
- `maps/test_simple/map.yaml`
- `maps/test_simple/map.pgm`


### Starting an Automated Test ###
To start an automated test, simply use the launch file 
`rapid_test.launch.py` and pass the appropriate test name like so:

    ros2 launch rmpd_bringup rapid_test.launch.py test_name:=test_corridor

As each planner completes its specified number of iterations, 
measurements of its performance will be placed in the specified 
directory (which, for the tests that are currently written, will be 
`./results/`).

Because RRT takes a very long time to complete, it has been included 
only in special tests that can run in parallel. Each of 
these tests is defined by a special launch file (`rrt_*.launch.py`) and 
a special set of parameters (`rrt_*.yaml`). These tests also use the 
maps and RViz files of the corresponding basic tests. (The name of the 
basic test is constructed in the launch file of each special test.) To 
initiate one of these tests (which can run in parallel with any other 
special test for RRT), simply use the appropriate launch file. For 
example: 

    ros2 launch rmpd_bringup rrt_simple.launch.py

### Available Basic Test Cases ###
- `test_simple` (default)
- `test_simple_vertical`
- `test_corridor`
- `test_complex`
- `test_crescent`
- `test_crescent_left`

### Available Launch Files for Testing RRT ###
- `rrt_simple.launch.py`
- `rrt_simple_vertical.launch.py`
- `rrt_corridor.launch.py`
- `rrt_complex.launch.py`
- `rrt_crescent.launch.py`
- `rrt_crescent_left.launch.py`

### Example Test Parameters ###
```yaml
/test_manager:
  ros__parameters:  # Parameters for the ROS node `/test_manager`
    iterations: 100         # Number of iterations that each planner must complete
    test_name: "complex"    # Test name (with which the result files will be named and annotated)
    planners:               # List of planners (must match the each node's namespace)
      - "rmpd"
      - "enhanced_rmpd"
      - "enhanced_rmpd_2"
      - "enhanced_rmpd_3"
      - "enhanced_rmpd_4"
      - "a_star"
    start_position: [0.0, 0.0]              # Starting position (x, y)
    goal_position: [20.0, 8.0]              # Goal position (x, y)
    results_directory: "./results/complex/" # Results output directory
```
