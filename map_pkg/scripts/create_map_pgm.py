#!/usr/bin/env python3
"""
Creates an occupancy map (PGM + YAML, map_server format) from the published /map_borders and /obstacles
and publishes it on /map (nav_msgs/OccupancyGrid, transient local, like a map_server would do).
"""
import os
import math

import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Polygon, Point32
from nav_msgs.msg import OccupancyGrid
from obstacles_msgs.msg import ObstacleArrayMsg
from termcolor import colored

LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class CreateMap(Node):
    def __init__(self):
        super().__init__('create_map_pgm')
        self.padding = 5
        self.resolution = 0.005
        self.borders_done = False
        self.obstacles_done = False

        default_maps_dir = os.path.join(get_package_share_directory('map_pkg'), 'maps')
        self.maps_dir = self.declare_parameter('maps_dir', default_maps_dir).value
        os.makedirs(self.maps_dir, exist_ok=True)
        for fname in ['dynamic_map.png', 'dynamic_map.pgm', 'dynamic_map.yaml']:
            fpath = os.path.join(self.maps_dir, fname)
            if os.path.lexists(fpath):
                os.remove(fpath)

        self.map_pub = self.create_publisher(OccupancyGrid, '/map', LATCHED_QOS)
        self.get_logger().info("Create map node started!")
        self.borders_sub = self.create_subscription(Polygon, '/map_borders', self.listen_borders, LATCHED_QOS)
        self.obstacles_sub = None

    def __create_map(self, msg):
        self.max_x = math.ceil(max(p.x for p in msg.points))
        self.min_x = math.floor(min(p.x for p in msg.points))
        self.max_y = math.ceil(max(p.y for p in msg.points))
        self.min_y = math.floor(min(p.y for p in msg.points))

        height = int((self.max_x - self.min_x + self.padding) / self.resolution)
        width = int((self.max_y - self.min_y + self.padding) / self.resolution)

        self.img = np.zeros((height, width), dtype=np.uint8)

        pts = np.array([self.__comp_point_wrt_map(p) for p in msg.points], dtype=np.int32)
        cv2.polylines(self.img, [pts], isClosed=True, color=255, thickness=20)

    def __comp_point_wrt_map(self, point):
        return [
            int((self.max_y - point.y + self.padding / 2) / self.resolution),
            int((self.max_x - point.x + self.padding / 2) / self.resolution)
        ]

    def listen_borders(self, msg):
        if self.borders_done:
            return
        self.borders_done = True

        if len(msg.points) not in [4, 6]:
            raise Exception(f"Invalid number of points ({len(msg.points)}) for the map borders")

        self.get_logger().info(f"Creating map with {len(msg.points)} points...")
        self.__create_map(msg)

        print(colored("create_map_pgm.py: Initial map borders drawn. Waiting for obstacles", "blue"))
        self.obstacles_sub = self.create_subscription(ObstacleArrayMsg, '/obstacles', self.listen_obstacles, LATCHED_QOS)

    def listen_obstacles(self, msg):
        if self.obstacles_done:
            return
        self.obstacles_done = True
        self.get_logger().info("Receiving obstacles...")

        for obs in msg.obstacles:
            if len(obs.polygon.points) == 1:
                # Cylinder obstacle
                radius = obs.radius
                center = obs.polygon.points[0]
                pts_tmp = [[center.x + radius * np.cos(theta), center.y + radius * np.sin(theta)]
                           for theta in np.linspace(0, 2 * np.pi, 360)]
                pts = np.array([self.__comp_point_wrt_map(Point32(x=float(pt[0]), y=float(pt[1]))) for pt in pts_tmp],
                               dtype=np.int32)
            else:
                pts = np.array([self.__comp_point_wrt_map(p) for p in obs.polygon.points], dtype=np.int32)
            cv2.fillPoly(self.img, [pts], 255)

        self.img = np.ascontiguousarray(np.rot90(self.img, k=-1))
        cv2.imwrite(os.path.join(self.maps_dir, "dynamic_map.png"), self.img)
        cv2.imwrite(os.path.join(self.maps_dir, "dynamic_map.pgm"), self.img)

        origin_x = -((self.max_x - self.min_x + self.padding) / 2)
        origin_y = -((self.max_y - self.min_y + self.padding) / 2)
        yaml_data = {
            'image': 'dynamic_map.pgm',
            'resolution': self.resolution,
            'origin': [origin_x, origin_y, 0.0],
            'negate': 1,
            'occupied_thresh': 0.65,
            'free_thresh': 0.196
        }
        with open(os.path.join(self.maps_dir, "dynamic_map.yaml"), "w") as f:
            yaml.dump(yaml_data, f)
        print(colored(f"create_map_pgm.py:  Map and YAML saved to: {self.maps_dir}", "red"))

        # publish the map (replaces the map_server of ROS1)
        self.publish_map(origin_x, origin_y)

    def publish_map(self, origin_x, origin_y):
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = float(self.resolution)
        grid.info.height, grid.info.width = self.img.shape
        grid.info.origin.position.x = float(origin_x)
        grid.info.origin.position.y = float(origin_y)
        grid.info.origin.orientation.w = 1.0
        # image row 0 is the top of the map, OccupancyGrid row 0 is the bottom (origin). negate=1: white = occupied
        occ = np.flipud(self.img).astype(np.float32) / 255.0
        data = np.where(occ > 0.65, 100, np.where(occ < 0.196, 0, -1)).astype(np.int8)
        grid.data = data.flatten().tolist()
        self.map_pub.publish(grid)
        self.get_logger().info("Published /map")


def main():
    rclpy.init()
    node = CreateMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
