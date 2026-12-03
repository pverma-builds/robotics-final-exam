"""ros2 launch omni_exam omni_gazebo.launch.py trajectory:=circle|rectangle|zigzag"""
# order: 1) kill any old sim  2) Gazebo + bridge  3) after 5 s the trajectory node
# closing the Gazebo window stops everything (no leftover bridge/node)
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler,
                            SetEnvironmentVariable, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world = os.path.join(get_package_share_directory("omni_exam"), "worlds", "omni_world.sdf")

    # 1) old sims left running = two robots on the same topics -> robot jumps around
    #    ([g] trick: pkill does not match this bash line itself)
    cleanup = ExecuteProcess(
        cmd=["bash", "-c", 'pkill -f "[g]z-sim"; pkill -f "[p]arameter_bridge"; pkill -f "[o]mni_traj"; sleep 1; true'])

    # 2) Gazebo (window closed -> Shutdown = stop the whole launch)
    #    render engine: ogre (old, simple) = no flicker in the VMware VM; ogre2 = Gazebo default
    gz = ExecuteProcess(cmd=["gz", "sim", "-r", "--render-engine", LaunchConfiguration("render_engine"), world],
                        output="screen", on_exit=Shutdown())
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=["/model/omni/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                   "/model/omni/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"],
        remappings=[("/model/omni/cmd_vel", "/omni/cmd_vel"), ("/model/omni/odometry", "/omni/odom")])

    # 3) my node (IK -> FK -> twist)
    traj = Node(package="omni_exam", executable="omni_traj", output="screen",
                parameters=[{"trajectory": LaunchConfiguration("trajectory"),
                             "loop": LaunchConfiguration("loop")}])

    return LaunchDescription([
        DeclareLaunchArgument("trajectory", default_value="circle"),
        DeclareLaunchArgument("render_engine", default_value="ogre"),
        DeclareLaunchArgument("loop", default_value="true"),     # true = drive until stopped
        # VM runs Wayland; Gazebo's 3D view needs X11 (xcb) or it crashes
        SetEnvironmentVariable("QT_QPA_PLATFORM", "xcb"),
        cleanup,
        RegisterEventHandler(OnProcessExit(target_action=cleanup, on_exit=[
            gz, bridge,
            TimerAction(period=5.0, actions=[traj]),   # give Gazebo time to start
        ])),
    ])
