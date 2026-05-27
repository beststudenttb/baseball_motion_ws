import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from interfaces.action import RunCommand
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

ACTION = "/run_command"
POINTS = [("origin", 0, 0), ("A_point", 14, 0), ("B_point", 9.8, 10.8), ("C_point", 0, 14)]
SPEED, SLOW, STOP = 0.5, 3.0, 0.05
WEBOTS = "/opt/ros/humble/share/webots_ros2_driver/scripts/webots-controller"
WORKSPACE_ROOT = "/home/tb/baseball_motion_ws"
WORKSPACE_SETUP = f"{WORKSPACE_ROOT}/install/setup.bash"
CONFIG = f"{WORKSPACE_ROOT}/config/mecanum_driver.yaml"
WORLD = f"{WORKSPACE_ROOT}/world/world_test.wbt"

class MotionNode(Node):
    def __init__(self):
        super().__init__("motion")
        self.processes = []
        self.get_logger().info(f"workspace root: {WORKSPACE_ROOT}")
        self.get_logger().info(f"world file: {WORLD}")
        self.start_chassis_nodes()
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(PoseStamped, "/tracker_pose", self.pose_callback, 10)
        self.x = self.y = 0.0
        self.cur = self.target = self.steps = 0
        self.busy = False
        self.running = False
        self.result = ""
        self.feedback = "wait"
        ActionServer(self, RunCommand, ACTION, execute_callback=self.execute, goal_callback=self.on_goal)
        self.create_timer(1.0, self.check_chassis_nodes)

    def start_chassis_nodes(self):
        setup = (
            "source /home/tb/anaconda3/etc/profile.d/conda.sh; "
            "conda activate rospy; "
            "source /opt/ros/humble/setup.bash; "
            f"source {WORKSPACE_SETUP}; "
            "export WEBOTS_HOME=/usr/local/webots; "
            "export PYTHONPATH=/usr/local/webots/lib/controller/python:"
            "/opt/ros/humble/lib/python3.10/site-packages:"
            "/opt/ros/humble/local/lib/python3.10/dist-packages:$PYTHONPATH; "
            "export LD_LIBRARY_PATH=/usr/local/webots/lib/controller:/opt/ros/humble/lib:$LD_LIBRARY_PATH; "
        )
        cmds = [
            f"{WEBOTS} --robot-name=tracker /opt/ros/humble/bin/ros2 run driver mecanum_driver "
            f"--ros-args --params-file {CONFIG}",
            f"{WEBOTS} --robot-name=super /opt/ros/humble/bin/ros2 run perception perception",
        ]
        for cmd in cmds:
            proc = subprocess.Popen(["bash", "-lc", setup + cmd], cwd=WORKSPACE_ROOT, start_new_session=True)
            self.processes.append(proc)
            self.get_logger().info(f"started chassis pid={proc.pid}")

    def check_chassis_nodes(self):
        for proc in self.processes:
            code = proc.poll()
            if code is not None:
                self.get_logger().warn(f"chassis process exited pid={proc.pid} code={code}")

    def stop_chassis_nodes(self):
        for proc in reversed(self.processes):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGTERM)
        for proc in reversed(self.processes):
            if proc.poll() is None:
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
        self.processes.clear()

    def pose_callback(self, msg):
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        if self.running:
            self.move()

    def on_goal(self, request):
        if self.busy:
            self.get_logger().warn(f"reject run_command={request.run_command}, motion is running")
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def execute(self, handle):
        self.result = ""
        self.steps = int(handle.request.run_command)
        self.get_logger().info(f"run_command={self.steps}")
        self.next_target()
        self.running = True
        feedback = RunCommand.Feedback()
        while rclpy.ok() and self.result == "":
            feedback.run_process = self.feedback
            handle.publish_feedback(feedback)
            time.sleep(1.0)
        handle.succeed()
        result = RunCommand.Result()
        result.run_answer = self.result
        self.busy = False
        return result

    def next_target(self):
        self.target = 0 if self.cur == 3 else self.cur + 1

    def move(self):
        cmd = Twist()
        name, tx, ty = POINTS[self.target]
        ex, ey = tx - self.x, ty - self.y
        dist = math.hypot(ex, ey)
        self.feedback = f"moving target={name} distance={dist:.3f}"
        if dist <= STOP:
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            self.cmd_pub.publish(cmd)
            self.arrive(name)
            return
        side = max(abs(ex), abs(ey))
        speed = SPEED if dist > SLOW else SPEED * 0.25 + SPEED * 0.75 * dist / SLOW
        cmd.linear.x = math.copysign(speed * abs(ex) / side, ex)
        cmd.linear.y = math.copysign(speed * abs(ey) / side, ey)
        self.cmd_pub.publish(cmd)

    def arrive(self, name):
        self.stop()
        self.cur = self.target
        self.steps = 0 if self.cur == 0 else self.steps - 1
        if self.steps > 0:
            self.next_target()
            return
        self.running = False
        if name == "origin":
            self.result = "game_finished"
            threading.Timer(0.5, self.shutdown_control).start()
        else:
            self.result = f"arrived target={name} distance=0.000"
        self.feedback = self.result
        self.get_logger().info(self.result)

    def stop(self):
        if rclpy.ok():
            self.cmd_pub.publish(Twist())

    def shutdown_control(self):
        self.get_logger().info("game finished, shutdown all nodes")
        self.stop()
        self.stop_chassis_nodes()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    rclpy.init()
    node = MotionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.stop_chassis_nodes()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
