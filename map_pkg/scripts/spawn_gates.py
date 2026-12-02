#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os, yaml, random
import numpy as np
import rclpy
from rclpy.node import Node
from termcolor import colored
from geo_utility import *
from gazebo_spawn import read_params_file, spawn_entity


L = 1.0  # Default size for gate
DELTA = L / 2.0 + 0.1  # 0.1 is half the border width + something


def spawn_gates(gen_map_params_file, elements_models_path, logger=None):
    params = read_params_file(gen_map_params_file)
    gates = params["/**/send_gates"]['ros__parameters']

    gate_model_path = os.path.join(elements_models_path, 'gate', 'model.sdf')

    # Check that all vectors have the same number of gates
    assert len(gates['x']) == len(gates['y']) == len(gates['yaw']), \
        "The number of gates in the conf file is wrong. The script for generating the configuration made a mistake."

    print(colored(f"spawn_gates.py Spawing gates",'blue'))
    commands = []
    for gate in range(len(gates['x'])):
        print(f"spawn_gates.py: Spawning gate in {gates['x'][gate]}, {gates['y'][gate]} with yaw {gates['yaw'][gate]}")
        # If x and y are 0, then the gate is random
        yaw = gates['yaw'][gate]
        gate_polygon = square(gates['x'][gate], gates['y'][gate], L, gates['yaw'][gate])

        center = center = gate_polygon.centroid.coords[0]

        cmd = (gate_model_path, f"gates{gate}", center[0], center[1], 0.0001, yaw)
        spawn_entity(*cmd, logger=logger)

        commands.append(cmd)

    return commands


def main():
    rclpy.init()
    node = Node('spawn_gates')
    gen_map_params_file = node.declare_parameter('gen_map_params_file', '').value
    elements_models_path = node.declare_parameter('elements_models_path', '').value
    spawn_gates(gen_map_params_file, elements_models_path, node.get_logger())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
