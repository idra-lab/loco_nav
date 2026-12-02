#!/usr/bin/env python3
"""Publishes ground-truth odometry (and odom->base_link TF) of a robot from Gazebo's model states.
Requires the gazebo_ros_state plugin in the world (publishes /model_states)."""
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class GroundTruthOdom(Node):
    def __init__(self):
        super().__init__('ground_truth_odom')
        self.br = TransformBroadcaster(self)
        self.ROBOT_NAME = self.declare_parameter('robot_name', 'turtlebot3_burger').value
        self.tf_rate = self.declare_parameter('rate', 30.0).value
        model_states_topic = self.declare_parameter('model_states_topic', '/model_states').value
        self.odom_pub = self.create_publisher(Odometry, self.ROBOT_NAME + '/odom', 1)
        self.create_subscription(ModelStates, model_states_topic, self.callback, 1)

        self.publish_period = Duration(seconds=1.0 / self.tf_rate)
        self.last_pub = Time(seconds=0, clock_type=self.get_clock().clock_type)
        self.last_stamp = Time(seconds=0, clock_type=self.get_clock().clock_type)

    def callback(self, msg):
        try:
            idx = msg.name.index(self.ROBOT_NAME)
        except ValueError:
            self.get_logger().warn(f"Robot model {self.ROBOT_NAME} not found in model_states", throttle_duration_sec=5.0)
            return

        now = self.get_clock().now()
        # throttle
        if now - self.last_pub < self.publish_period:
            return
        self.last_pub = now
        # enforce monotonic stamps (handles sim-time repeats)
        if now <= self.last_stamp:
            now = self.last_stamp + Duration(nanoseconds=100000)
        self.last_stamp = now

        pose = msg.pose[idx]
        twist = msg.twist[idx]

        odom_msg = Odometry()
        odom_msg.header.stamp = now.to_msg()
        odom_msg.header.frame_id = f"{self.ROBOT_NAME}/odom"
        odom_msg.child_frame_id = f"{self.ROBOT_NAME}/base_link"
        odom_msg.pose.pose = pose
        odom_msg.twist.twist = twist
        self.odom_pub.publish(odom_msg)

        t = TransformStamped()
        t.header = odom_msg.header
        t.child_frame_id = odom_msg.child_frame_id
        t.transform.translation.x = pose.position.x
        t.transform.translation.y = pose.position.y
        t.transform.translation.z = pose.position.z
        t.transform.rotation = pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    node = GroundTruthOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
