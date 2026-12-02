"""ROS2 (rclpy) communication helpers"""
import os
import signal
import subprocess
import threading
import time

import numpy as np
from termcolor import colored
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

from utils.math_tools import euler_from_quaternion

# QoS equivalent to a ROS1 "latched" topic: late subscribers immediately get the last message
LATCHED_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


_wait_counter = 0


def wait_for_message(node, msg_type, topic, timeout=5.0, qos=1):
    """
    Wait for a single message on topic (equivalent of rospy.wait_for_message). Returns the message or None on timeout.
    It uses a temporary node with its own executor, so it is safe to call also when `node` is already being spun
    by an executor in another thread (destroying a subscription while another executor waits on it can deadlock).
    """
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    global _wait_counter
    _wait_counter += 1
    tmp_node = rclpy.create_node(f"_wait_for_message_{os.getpid()}_{_wait_counter}", context=node.context)
    result = {}
    tmp_node.create_subscription(msg_type, topic, lambda msg: result.setdefault('msg', msg), qos)
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(tmp_node)
    try:
        start = time.time()
        while 'msg' not in result and time.time() - start < timeout and rclpy.ok(context=node.context):
            executor.spin_once(timeout_sec=0.05)
    finally:
        executor.shutdown()
        tmp_node.destroy_node()
    return result.get('msg')


def getInitialStateFromOdom(node, robot_name=None, timeout=5.0, max_retries=3):
    assert robot_name, "robot_name must be provided"
    topic = f"/{robot_name}/odom"
    for attempt in range(1, max_retries + 1):
        node.get_logger().info(f"Waiting for {topic} (attempt {attempt}/{max_retries})")
        odom0 = wait_for_message(node, Odometry, topic, timeout=timeout)
        if odom0 is not None:
            p0 = odom0.pose.pose.position
            q0 = odom0.pose.pose.orientation
            yaw0 = euler_from_quaternion([q0.x, q0.y, q0.z, q0.w])[2]
            print(colored(f"{robot_name}: Init. desired state from first /odom: x0: {p0.x}, y0: {p0.y}, yaw0: {yaw0}",
                          "red"))
            return p0.x, p0.y, yaw0
        node.get_logger().warn(f"Timed out waiting for {topic} (attempt {attempt})")

    node.get_logger().error(f"Failed to get {topic} after {max_retries} attempts")
    raise RuntimeError(f"Could not get initial odom for {robot_name}")


def getInitialStateFromJoints(node, robot_name=None, joint_names=None):
    msg = wait_for_message(node, JointState, "/" + robot_name + "/joint_states", timeout=10.0)
    if msg is None:
        node.get_logger().error(f"Timed out waiting for /{robot_name}/joint_states")
        return
    q0 = np.zeros(len(joint_names))
    for msg_idx in range(len(msg.name)):
        for joint_idx in range(len(joint_names)):
            if joint_names[joint_idx] == msg.name[msg_idx]:
                q0[joint_idx] = msg.position[msg_idx]
    print(colored(f"{robot_name}: Init. desired joints state: q0: {q0}", "red"))
    return q0


def checkRosMaster():
    """Kept for backward compatibility: ROS2 has no master"""
    pass


def kill_simulation_processes():
    """Kill Gazebo / RViz2 / ros2 launch processes left running by a previous simulation"""
    for name in ["gzserver", "gzclient", "rviz2", "ros2 launch loco_planning"]:
        os.system(f"pkill -f '{name}'")
    time.sleep(1.0)


def launchFileNode(package, launch_file, additional_args=None):
    """Start `ros2 launch package launch_file args...` as a child process (killed at exit with the process group)"""
    cmd = ["ros2", "launch", package, launch_file]
    if additional_args is not None:
        cmd.extend(additional_args)
    print(colored(f"Starting: {' '.join(cmd)}", "blue"))
    process = subprocess.Popen(cmd, start_new_session=True)

    import atexit

    def _cleanup():
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    atexit.register(_cleanup)
    return process


def launchFileGeneric(launch_file):
    return subprocess.Popen(["ros2", "launch", launch_file], start_new_session=True)


def startNode(package, executable, args=''):
    cmd = ["ros2", "run", package, executable] + (args.split() if args else [])
    return subprocess.Popen(cmd, start_new_session=True)
