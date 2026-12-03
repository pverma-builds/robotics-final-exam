# Task 3 in Gazebo - ROS 2 node
# every 0.05 s: path -> robot velocity -> IK (wheel speeds) -> FK -> send twist to Gazebo
# small correction with Gazebo odometry so it does not drift
# run: ros2 launch omni_exam omni_gazebo.launch.py trajectory:=circle   (rectangle / zigzag)
#      ros2 launch omni_exam omni_three.launch.py                      (all 3 robots side by side)
# parameter 'robot' = topic prefix -> /<robot>/cmd_vel, /<robot>/odom, /<robot>/wheel_speeds
# parameter 'loop'  = True -> repeat the path until Ctrl+C / Gazebo closed

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray

from omni_exam.kinematics import ik, fk, rot, wrap, circle, rectangle, zigzag, DT, TURN_RATE

K = 1.5   # correction gain


def spin(pose, angle):
    # turn on the spot by 'angle' (same turn speed as the corners)
    n = max(1, int(abs(angle) / (TURN_RATE * DT)))
    out = []
    for i in range(n):
        out.append([pose[0], pose[1], pose[2] + angle * i / n])
    return np.array(out)


def make_loop(p):
    # one lap that ends exactly where it starts, so it can repeat forever
    if np.hypot(p[-1, 0] - p[0, 0], p[-1, 1] - p[0, 1]) > 0.01:
        # open path (zig-zag): turn round, drive back (still facing forward), turn round
        back = p[::-1].copy()
        back[:, 2] = back[:, 2] + np.pi
        return np.vstack([p, spin(p[-1], np.pi), back, spin(back[-1], np.pi)])
    # closed path (circle, rectangle): just turn to the start heading
    return np.vstack([p, spin(p[-1], wrap(p[0, 2] - p[-1, 2]))])


class OmniTrajectory(Node):
    def __init__(self):
        super().__init__('omni_trajectory')
        name = self.declare_parameter('trajectory', 'circle').value
        robot = self.declare_parameter('robot', 'omni').value
        if name == 'rectangle':
            self.path = rectangle()
        elif name == 'zigzag':
            self.path = zigzag()
        else:
            self.path = circle()
        self.loop = self.declare_parameter('loop', False).value   # True = repeat until stopped
        if self.loop:
            self.path = make_loop(self.path)
        self.lap = 1
        self.placed = False   # path gets moved to where the robot stands (first odometry)
        self.finished = False
        self.k = 0
        self.pose = None   # from Gazebo odometry
        self.pub_cmd = self.create_publisher(Twist, '/' + robot + '/cmd_vel', 10)
        self.pub_wheels = self.create_publisher(Float64MultiArray, '/' + robot + '/wheel_speeds', 10)
        self.create_subscription(Odometry, '/' + robot + '/odom', self.on_odom, 10)
        self.timer = self.create_timer(DT, self.step)
        self.get_logger().info(robot + ' driving ' + name + (' (looping)' if self.loop else ''))

    def place_path(self):
        # move + turn the whole path so its start = where the robot is now
        dth = wrap(self.pose[2] - self.path[0, 2])
        c = math.cos(dth)
        s = math.sin(dth)
        x = self.path[:, 0] - self.path[0, 0]
        y = self.path[:, 1] - self.path[0, 1]
        self.path[:, 0] = c * x - s * y + self.pose[0]
        self.path[:, 1] = s * x + c * y + self.pose[1]
        self.path[:, 2] = self.path[:, 2] + dth
        self.placed = True

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = np.array([p.x, p.y, yaw])

    def step(self):
        if self.pose is None:                      # wait for first Gazebo odometry
            return
        if not self.placed:
            self.place_path()
        if self.loop and self.k >= len(self.path):       # end of lap -> start again
            self.k = 0
            self.lap = self.lap + 1
            self.get_logger().info('lap ' + str(self.lap))
        if not self.loop and self.k >= len(self.path) - 1:   # path done -> stop
            self.pub_cmd.publish(Twist())
            self.timer.cancel()
            self.get_logger().info('done')
            self.finished = True
            return
        now = self.path[self.k]
        nxt = self.path[(self.k + 1) % len(self.path)]   # % : after the last pose comes the first
        vel = (nxt - now) / DT                     # world velocity from the path
        vel[2] = wrap(nxt[2] - now[2]) / DT
        err = now - self.pose                      # correction: push back towards the path
        err[2] = wrap(err[2])
        vel = vel + K * err
        th = self.pose[2]                          # real heading from Gazebo
        body = rot(th).T @ vel                     # world -> robot frame
        wheels = ik(body[0], body[1], body[2])     # IK
        v = fk(wheels[0], wheels[1], wheels[2])    # FK
        cmd = Twist()
        cmd.linear.x = float(v[0])
        cmd.linear.y = float(v[1])
        cmd.angular.z = float(v[2])
        self.pub_cmd.publish(cmd)
        self.pub_wheels.publish(Float64MultiArray(data=[float(w) for w in wheels]))
        self.k = self.k + 1


def main():
    rclpy.init()
    node = OmniTrajectory()
    try:
        while rclpy.ok() and not node.finished:   # stop by itself when the path is done
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                      # Ctrl+C -> quiet exit
    node.destroy_node()
    rclpy.try_shutdown()
