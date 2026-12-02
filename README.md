# Loco-nav

Michele Focchi, Enrico Saccon, Marco Camurri

This repository is a reduced version of [Locosim](https://github.com/mfocchi/locosim) ([preprint](https://arxiv.org/abs/2305.02107)) and it is intended for reproducing simulations and experiments for the [*Robot Planning and its applications*](https://unitn.coursecatalogue.cineca.it/insegnamenti/2025/50880_650738_94680/2025/50880/10883?annoOrdinamento=2025) course, taught at the University of Trento.



> [!NOTE]
> This is the **ROS2 Humble** version of loco_nav (branch `ros2`): Gazebo Classic 11, Nav2, slam_toolbox and PlanSys2 are included in the docker image. The ROS1 Noetic version is on `master`.

# Installing `loco_nav`

We strongly suggest to install a docker image to avoid compatibility issues. 
To see how to install the docker image, please follow the instructions below for your favourite operating system:

- 🐧 [Linux](https://github.com/mfocchi/loco_nav/tree/master/install_docker_linux.md)
- 🍏 [MacOS](https://github.com/mfocchi/loco_nav/tree/master/install_docker_mac.md)
- 🪟 [Windows](https://github.com/mfocchi/loco_nav/tree/master/install_docker_windows.md).

## Installing the code on the robot

To install the code and prepare the setup to use the real robot, please follow these [instructions](https://github.com/mfocchi/loco_nav/tree/master/install_real_robot.md).

# Running the Code in Simulation

## Closed loop simulation

> [!IMPORTANT]
> to run simulation be sure you have commented `bash export ROS_IP=$HOST_COMPUTER_IP` in  `HOSTCOMPUTER`'s `$HOME/trento_lab_home/.bashrc`

1. In a new terminal, start a docker image by running the alias **lab_planning**

```
lab_planning
```

2. To start a simulation with 2 LIMO in the hexagon arena

```
ros2 launch loco_planning multiple_robots.launch.py
```

3. Open another docker terminal with the alias **dock-other** attached to the same image:

```
dock-other 
```

4. To send a specific reference for the first robot:

```
ros2 topic pub --once /limo0/ref loco_planning/msg/Reference "{x_d: 0.4, y_d: 0.0, theta_d: 0.0, v_d: 0.01, omega_d: 0.0}"
```

5. To test an RRT planner (alternative to 4.) (first do point 2. or set StartSimulation=True)

```
python3 -i $LOCONAV_DIR/loco_planning/scripts/planner_base.py
```

### Alternative Options

1. To run the code in debug mode (2 robots follow a predefined chicane trajectory):

```
ros2 launch loco_planning multiple_robots.launch.py start_controller:=true debug:=true
```

2. To generate always the same map (stored in `ros2_ws/install/map_pkg/share/map_pkg/config/full_config.yaml`): 

```
ros2 launch loco_planning multiple_robots.launch.py start_controller:=true generate_new_config:=false
```

### Acquire a Map of a Labyrinth

1.  launch the simulation with the Labyrinth, the `slam_toolbox` package (gmapping is not available in ROS2) and the LIDAR sensor enabled (teleop_twist_keyboard opens in an xterm): 

```
ros2 launch loco_planning labyrinth_slam_toolbox.launch.py
```

2. Move around with the keyboard till you have acquired the whole map, the control is done by the teleop package which sets desired speeds.
3. Finally, store the map inside map_pkg/maps folder

```
ros2 run nav2_map_server map_saver_cli -f $LOCONAV_DIR/map_pkg/maps/labyrinth --ros-args -p use_sim_time:=true
```

4. Note that the map_server stores absolute path for the image location in labyrinth.yaml so you need to manually make it relative 

```
cd $LOCONAV_DIR/map_pkg/maps
gedit labyrinth.yaml
```

5.  changes to:

```
image: labyrinth.pgm
```

6. As an alternative to 3., 4. and 5 (which was the standard way of doing it),  you can run directly the customized script that will fix this for you

```
ros2 run map_pkg save_map.py labyrinth
```



### Navigate the Labyrinth with Nav2

1. launch the simulation with the Labyrinth, `slam_toolbox` and Nav2 (NavFn global planner + DWB local planner, replacing move_base/TEB), then send a goal with the **2D Goal Pose** tool of RViz2:

```
ros2 launch loco_planning labyrinth_navigation.launch.py
```

### Localize in the Labyrinth

1.  launch the simulation with the Labyrinth, the **amcl** localization package and the LIDAR sensor enabled: 

```
ros2 launch loco_planning labyrinth_amcl.launch.py
```



# Running the code on the real robot

> [!WARNING]
> The `ros2` branch ports only the simulation. The real-robot bringup (`limo_hardware_interface`, `start_robot.launch`, `limo_control.py`, `rosbag_recorder.py`) is still ROS1: use the `master` branch for the real robot.

Be sure you have setup the hostcomputer and the LIMO robot computer appropriately following these [instructions](https://https://github.com/idra-lab/loco_nav/blob/master/install_real_robot.md). 

1. Run docker on LIMO canning this in a HOSTCOMPUTER terminal:

```
connect_limo
```

2. In a new terminal in HOSTCOMPUTER start docker with the alias 

```
lab_planning
```

3. In the same terminal in HOSTCOMPUTER (inside docker) run the alias 

```
real_robot
```

4. run (without lidar)

```
roslaunch limo_description start_robot.launch real_robot:=true
```

5. setting these flags is possible to set:

```
odometry:=false => use optitrack node
sensors:=true => activate LIDAR
teleop_control:=true => start a teleop_keyboard node to issue velocity commands
```

N.B. if you want to switch back to sim run the alias **sim**

6. To test a predefined chicane trajectory run the code:

```
python3 -i limo_control.py
```

you can use this code both for simulation and real robot, just set the parameter real_robot: False/True in **params.yaml**. If you use limo_control.py he will take care of calling the alias real_robot and sim automatically, you do not have to do it.

7. to acquire a map with the real robot run

```
roslaunch limo_description start_robot.launch real_robot:=true sensors:=true mapping:=true teleop_control:=true
```

8. move around the robot till you acquired the whole map then save with 

```
rosrun map_pkg save_map.py real_arena
```

this will save in ros_ws/install/share/map_pkg/maps/real_arena.yaml 

9. To use the acquired map just run 

```
roslaunch limo_description start_robot.launch real_robot:=true sensors:=true
```

this will publish the discretized map as points in the topic /obstacles that you can use for your planner.



# Pycharm IDE

We recommend to use an IDE to run and edit the Python files, like Pycharm community. To install it,  you just need to download and unzip the program:

https://download.jetbrains.com/Python/pycharm-community-2021.1.1.tar.gz

 and unzip it  *inside* the home directory. 

To be able to keep the plots **alive** at the end of the program and to have access to variables,  you need to "Edit Configurations..." and tick "Run with Python Console". Otherwise the plot will immediately close. 

You can run separately the controllers for debugging, by running

```
ros2_ws/src/loco_nav/loco_planning/scripts/spawn_controllers.py
```
