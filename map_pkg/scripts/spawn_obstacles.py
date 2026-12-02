#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os, yaml, random
import numpy as np
from pathlib import Path
import rclpy
from rclpy.node import Node

from geo_utility import *
from gazebo_spawn import read_params_file, write_tmp_sdf, spawn_entity


def spawn_obstacles(gen_map_params_file, elements_models_path, logger=None):
    params = read_params_file(gen_map_params_file)
    obstacles = params["/**/send_obstacles"]['ros__parameters']

    box_model_path = os.path.join(elements_models_path, 'box', 'model.sdf')
    cylinder_model_path = os.path.join(elements_models_path, 'cylinder', 'model.sdf')

    # Check that all vectors have the same number of obstacles
    assert len(obstacles['vect_x']) == len(obstacles['vect_y']) == \
           len(obstacles['vect_yaw']) == len(obstacles["vect_type"]) == \
           len(obstacles['vect_dim_x']) == len(obstacles["vect_dim_y"]), \
        "The number of obstacles in the conf file is wrong. The script for generating the configuration made a mistake."

    commands = []
    for obs in range(len(obstacles['vect_x'])):
        # If x and y are 0, then the gate is random

        if obstacles['vect_type'][obs] == "box":
            obs_polygon = rectangle(obstacles['vect_x'][obs], obstacles['vect_y'][obs],
                                    obstacles['vect_dim_x'][obs], obstacles['vect_dim_y'][obs],
                                    obstacles['vect_yaw'][obs])
            with open(box_model_path, 'r') as in_file:
                obs_model = in_file.read().replace(
                    "<size>1 1 1</size>",
                    f"<size>{obstacles['vect_dim_x'][obs]} {obstacles['vect_dim_y'][obs]} 1</size>"
                )

        elif obstacles['vect_type'][obs] == "cylinder":
            obs_polygon = circle(obstacles['vect_x'][obs], obstacles['vect_y'][obs],
                                 obstacles['vect_dim_x'][obs])
            with open(cylinder_model_path, 'r') as in_file:
                obs_model = in_file.read().replace(
                    "<radius>0.5</radius>",
                    f"<radius>{obstacles['vect_dim_x'][obs]}</radius>"
                )
        else:
            raise Exception(f"The obstacle type {obstacles['vect_type'][obs]} is not supported")
        center = [obs_polygon.centroid.x, obs_polygon.centroid.y]
        #center = [centroid(obs_polygon).coords[0][0], centroid(obs_polygon).coords[0][1]]
        print("Spawning obstacle in ", center, abs(center[0]), abs(center[1]))
        if abs(center[0]) < 1e-8:
            center[0] = 0
        if abs(center[1]) < 1e-8:
            center[1] = 0

        path = write_tmp_sdf(obs_model, f"obs{obs}")
        cmd = (path, f'obstacles{obs}', center[0], center[1], 0.0001, obstacles["vect_yaw"][obs])
        spawn_entity(*cmd, logger=logger)

        commands.append(cmd)

    return commands


def main():
    rclpy.init()
    node = Node('spawn_obstacles')
    gen_map_params_file = node.declare_parameter('gen_map_params_file', '').value
    elements_models_path = node.declare_parameter('elements_models_path', '').value
    spawn_obstacles(gen_map_params_file, elements_models_path, node.get_logger())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
