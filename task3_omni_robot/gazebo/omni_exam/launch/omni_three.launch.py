"""ros2 launch omni_exam omni_three.launch.py   -> circle, rectangle, zig-zag robots side by side"""
# order: 1) kill any old sim  2) Gazebo + 1 bridge for all 3 robots + aim the camera
#        3) after 5 s one trajectory node per robot
# closing the Gazebo window stops everything
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler,
                            SetEnvironmentVariable, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOTS = ['circle', 'rectangle', 'zigzag']   # model name = topic prefix = path name


def generate_launch_description():
    world = os.path.join(get_package_share_directory("omni_exam"), "worlds", "omni_three.sdf")

    cleanup = ExecuteProcess(
        cmd=["bash", "-c", 'pkill -f "[g]z-sim"; pkill -f "[p]arameter_bridge"; pkill -f "[o]mni_traj"; sleep 1; true'])

    gz = ExecuteProcess(cmd=["gz", "sim", "-r", "--render-engine", LaunchConfiguration("render_engine"), world],
                        output="screen", on_exit=Shutdown())

    # one bridge, 2 topics per robot: cmd_vel (ROS -> Gazebo), odometry (Gazebo -> ROS)
    args = []
    remaps = []
    for r in ROBOTS:
        args.append("/model/" + r + "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist")
        args.append("/model/" + r + "/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry")
        remaps.append(("/model/" + r + "/cmd_vel", "/" + r + "/cmd_vel"))
        remaps.append(("/model/" + r + "/odometry", "/" + r + "/odom"))
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  arguments=args, remappings=remaps)

    # camera: in front + above the 3 robots, looking down ~45 deg at all of them and the legend
    camera = ExecuteProcess(cmd=[
        "gz", "service", "-s", "/gui/move_to/pose", "--reqtype", "gz.msgs.GUICamera",
        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req",
        "pose: {position: {x: 2.4, y: -3.4, z: 2.9}, "
        "orientation: {x: -0.2688, y: 0.2688, z: 0.6540, w: 0.6540}}"])

    nodes = []
    for r in ROBOTS:
        nodes.append(Node(package="omni_exam", executable="omni_traj", name=r + "_trajectory",
                          output="screen", parameters=[{"trajectory": r, "robot": r,
                                                        "loop": LaunchConfiguration("loop")}]))

    return LaunchDescription([
        DeclareLaunchArgument("render_engine", default_value="ogre"),   # ogre = no flicker in the VM
        DeclareLaunchArgument("loop", default_value="true"),            # true = drive until stopped
        SetEnvironmentVariable("QT_QPA_PLATFORM", "xcb"),               # Wayland VM -> X11 for Gazebo
        cleanup,
        RegisterEventHandler(OnProcessExit(target_action=cleanup, on_exit=[
            gz, bridge,
            TimerAction(period=4.0, actions=[camera]),
            TimerAction(period=6.0, actions=nodes),
        ])),
    ])
