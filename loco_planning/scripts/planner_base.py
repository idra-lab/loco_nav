#!/usr/bin/env python3
import matplotlib

import os
matplotlib.use('TkAgg' if os.environ.get('DISPLAY') else 'Agg')  # Agg when running headless
import matplotlib.pyplot as plt
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
import time
import math
from geometry_msgs.msg import Polygon, PoseArray
from obstacles_msgs.msg import ObstacleArrayMsg
from loco_planning.msg import Reference   # <-- your custom message
from planners.rrt import RRT
from planners.rrt_star import RRTStar
import params as conf
from termcolor import  colored
import sys
import threading
from utils.communication_utils import getInitialStateFromOdom, launchFileNode, kill_simulation_processes, LATCHED_QOS
import numpy as np
from planners.dubins import dubins_shortest_path, get_discretized_path_from_dubins, plotdubins
from planners.dp import DP
import os

class PlannerParamsBase:
    def __init__(self, robot_radius=0.2, v_max=0.1, curvature_max=1.):
        self.robot_radius = robot_radius
        self.v_max = v_max  # desired linear velocity
        self.Kmax = curvature_max

class PlannerBase:
    def __init__(self, robot_radius=0.2, v_max=0.1, curvature_max=3., robot_name="limo0", debug = False):
        self.robot_radius = robot_radius
        self.robot_name = robot_name

        self.params = PlannerParamsBase(robot_radius, v_max, curvature_max)
        self.dt = conf.robot_params[self.robot_name]['dt']     # time step for discretization
        self.REFERENCE_TYPE = 'DUBINS_MULTIPOINT' #'PIECE_WISE', 'DUBINS' , 'DUBINS_MULTIPOINT'
        self.DEBUG = debug

        self.obstacle_list = []
        self.obstacles_ready = False
        self.map_ready = False
        self.goal_ready = False
        self.computed_path = False

    def ros_init(self, start_simulation=False, regenerate_map=True, launch_file=None, custom_args=[]):
        if start_simulation:
            self.startSimulation(regenerate_map=regenerate_map, launch_file=launch_file, custom_args=custom_args)
        if not rclpy.ok():
            rclpy.init()
        self.node = Node("planner_node", parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        # spin callbacks in a background thread, so that the main thread (and matplotlib) stays free
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        self.publish_thread = None

        # ROS interfaces
        # check if controller node is running (node discovery can take a few seconds)
        node_name = f"/{self.robot_name}/controller"
        controller_found = False
        for _ in range(100):
            nodes = [ns.rstrip('/') + '/' + name for name, ns in self.node.get_node_names_and_namespaces()]
            if node_name in nodes:
                controller_found = True
                break
            time.sleep(0.1)
        if controller_found:
            print(f"Node {node_name} exists!")
            p0_x, p0_y, yaw0 = getInitialStateFromOdom(self.node, self.robot_name, timeout=10.0)
            self.start = [p0_x, p0_y, yaw0]
        else:
            print(colored(f"Node {node_name} not found. Please make sure you started the controller", "red"))
            sys.exit()

        # map publishers are "latched" (transient local)
        self.node.create_subscription(Polygon, "/map_borders", self.map_borders_cb, LATCHED_QOS)
        self.node.create_subscription(ObstacleArrayMsg, "/obstacles", self.obstacles_cb, LATCHED_QOS)
        self.node.create_subscription(PoseArray, "/gates", self.goal_cb, LATCHED_QOS)
        self.ref_pub = self.node.create_publisher(Reference, "/" + self.robot_name + "/ref", 10)
        self.rate = self.node.create_rate(1 / self.dt)  # 100Hz loop (sim time)
        self.loginfo("Planner initialized. Waiting for map, obstacles, and goal...")

    # ---------- Logging helpers ----------
    def loginfo(self, msg):
        self.node.get_logger().info(msg)

    def logwarn(self, msg):
        self.node.get_logger().warn(msg)

    def logdebug(self, msg):
        self.node.get_logger().debug(msg)

    # ---------- Callbacks ----------
    def map_borders_cb(self, msg):
        if self.map_ready:
            return
        border_points = self.discretize_border(msg, discretization_point=20, radius=0.25)
        self.obstacle_list.extend(border_points)
        self.map_ready = True
        self.loginfo(f"Discretized border added with {len(border_points)} points")

    def obstacles_cb(self, msg):
        if self.obstacles_ready:
            return
        for obstacle in msg.obstacles:
            #already cylinder
            if len(obstacle.polygon.points) == 1:
                cx = obstacle.polygon.points[0].x
                cy = obstacle.polygon.points[0].y
                radius = obstacle.radius
            else:#find outscribed circle to polygon
                xs = [p.x for p in obstacle.polygon.points]
                ys = [p.y for p in obstacle.polygon.points]
                cx = sum(xs) / len(xs)
                cy = sum(ys) / len(ys)
                #find outscribed circle
                radius = max(math.hypot(p.x - cx, p.y - cy) for p in obstacle.polygon.points)
            self.obstacle_list.append((cx, cy, radius))
            self.loginfo(f"Added polygon obstacle at ({cx:.2f}, {cy:.2f}), r={radius:.2f}")
        self.obstacles_ready = True

    def goal_cb(self, msg):
        if self.goal_ready:
            return
        for goal in msg.poses:
            #extracting yaw orientation from quaternion as arctan2(2(wz+xy),1−2(y2+z2))
            gate_t0 = 2.0 * (goal.orientation.w * goal.orientation.z + goal.orientation.x * goal.orientation.y)
            gate_t1 = 1.0 - 2.0 * (goal.orientation.y * goal.orientation.y + goal.orientation.z * goal.orientation.z)
            gate_yaw = math.atan2(gate_t0, gate_t1)
            self.goal = (goal.position.x, goal.position.y, gate_yaw)
            self.goal_ready = True
            self.loginfo(f"Goal set: {self.goal}")

    # ---------- Helpers ----------
    def discretize_border(self, polygon_msg, discretization_point=20, radius=0.01):
        points = []
        pts = polygon_msg.points
        for i in range(len(pts)):
            start = pts[i]
            end = pts[(i + 1) % len(pts)]
            for j in range(discretization_point):
                x = start.x + (end.x - start.x) * float(j) / discretization_point
                y = start.y + (end.y - start.y) * float(j) / discretization_point
                points.append((x, y, radius))
        return points

    def plan_path(self):
        self.loginfo("Running RRT...")
        xs = [ox for (ox, _, _) in self.obstacle_list]
        ys = [oy for (_, oy, _) in self.obstacle_list]
        self.rand_area = [min(xs), max(xs)]

        rrt = RRT(
            start=self.start,
            goal=self.goal,
            obstacle_list=self.obstacle_list,
            expand_dis=3./self.params.Kmax, # it should be 3 times turning radius to avoid strange loops
            path_resolution=0.25,
            max_iter= 1000,
            rand_area=self.rand_area,
            robot_radius=self.params.robot_radius,
            seed=0   # to have always the same solution
        )
        path = rrt.planning(animation=True)
        # Reverse path to start->goal order
        path = path[::-1]
        return path

    def send_path(self, path):
        if path is None:
            self.logwarn("No path found.")
        else:

            self.loginfo(f"Path found with {len(path)} waypoints.")

            # ---- Plot first (non-blocking) ----
            plt.plot([x for (x, y) in path],
                     [y for (x, y) in path], '-r')
            plt.grid(True)
            # draw immediately
            plt.draw()
            plt.pause(0.01)
            plt.show(block=False)


            # remove consecutive duplicated waypoints (e.g. goal added twice by RRT): Dubins needs distinct points
            path = [q for i, q in enumerate(path) if i == 0 or math.hypot(q[0] - path[i-1][0], q[1] - path[i-1][1]) > 1e-6]
            # compute reference from path
            self.reference = self.computeReferenceFromPath(path)
            if self.DEBUG:
                plt.plot(self.reference[:, 0], self.reference[:, 1], "+k")
            self.publish_thread = threading.Thread(target=self.publish_reference, args=(self.reference,), daemon=True)
            self.publish_thread.start()
        return True

    def computeReferenceFromPath(self, path):
        """
        Discretize path with velocity self.params.v_max and dt
        """
        if self.REFERENCE_TYPE == 'PIECE_WISE':
            theta0 = self.start[2]
            reference = []
            ds = self.params.v_max * self.dt
            for i in range(len(path) - 1):
                x0, y0 = path[i]
                x1, y1 = path[i + 1]
                dx = x1 - x0
                dy = y1 - y0
                seg_len = math.hypot(dx, dy)
                theta1 = math.atan2(dy, dx)
                # lnear interpolation
                n_points = max(1, int(seg_len / ds))
                for j in range(n_points):
                    t = float(j) / n_points
                    x_d = x0 + t * dx
                    y_d = y0 + t * dy
                    theta_d = theta0 + t * (theta1 - theta0)
                    reference.append(np.array([x_d, y_d, theta_d, self.params.v_max, 0]))
                theta0 = theta1

            if len(reference) > 1:
                reference = np.vstack(reference)
            else:
                print(colored("you are already in target","red"))
                sys.exit()

        elif self.REFERENCE_TYPE == 'DUBINS':
            curve,curvatures, lengths  = dubins_shortest_path(self.start[0], self.start[1], self.start[2], self.goal[0], self.goal[1], self.goal[2], self.params.Kmax)
            plotdubins(curve, color1='r', color2='g', color3='b')
            x_ref, y_ref, theta_ref, v_ref, omega_ref, time = get_discretized_path_from_dubins(self.start, self.params.v_max, curve,lengths, self.dt)
            reference = np.vstack([x_ref, y_ref, theta_ref, v_ref, omega_ref, time]).T

        elif self.REFERENCE_TYPE == 'DUBINS_MULTIPOINT':
            self.logdebug("Computing Dubins multipoint reference...")
            points = path
            def_thetas = [self.start[2]] + [0.0]*(len(points)-2) + [self.goal[2]]
            fixed_angles = [True] + [False]*(len(points)-2) + [True]
            k_max = self.params.Kmax
            
            dp_instance = DP(points, fixed_angles, k_max, discretizations=90, refinements=0, def_thetas=def_thetas)
            opt_angles = dp_instance.solve_dp()

            for i in range(len(points)-1):
                p_start = points[i]
                p_end = points[i+1]
                start_theta = opt_angles[i]
                end_theta = opt_angles[i+1]
                curve, curvatures, lengths  = dubins_shortest_path(p_start[0], p_start[1], start_theta, p_end[0], p_end[1], end_theta, 3)
                plotdubins(curve, color1='r', color2='g', color3='b', show=False)
                x_ref, y_ref, theta_ref, v_ref, omega_ref, time = get_discretized_path_from_dubins((p_start[0], p_start[1], start_theta), self.params.v_max, curve,lengths, self.dt)
                if i==0:
                    reference = np.vstack([x_ref, y_ref, theta_ref, v_ref, omega_ref, time]).T
                else:
                    reference = np.vstack([reference, np.vstack([x_ref, y_ref, theta_ref, v_ref, omega_ref, time]).T])
            plt.show(block=False)
           
            self.logdebug(f"Dubins multipoint reference computed with {reference.shape[0]} points.")


        else:
            print(colored("Wrong ref. type","red"))
        return reference

    def publish_reference(self, reference):
        """
         publish Reference messages
        """
        self.loginfo("Publishing reference trajectory...")
        ref = Reference()
        try:
            for sample in range(len(reference)):
                ref = Reference()
                ref.x_d = float(reference[sample,0])
                ref.y_d = float(reference[sample,1])
                ref.theta_d = float(reference[sample,2])
                ref.v_d = float(reference[sample,3])
                ref.omega_d = float(reference[sample,4])

                self.ref_pub.publish(ref)
                if self.DEBUG:
                    print(f"Reference: {ref.x_d}, {ref.y_d}, {ref.theta_d}")

                #TODO do it with timer rather than with threads
                if not rclpy.ok():
                    return
                self.rate.sleep()  # sleep per point
        finally:
            if rclpy.ok():
                self.loginfo("Reference trajectory published.")
                ref.plan_finished = True
                self.ref_pub.publish(ref)
            self.computed_path = True

    def wait_until_done(self):
        """Keep matplotlib figures responsive until the reference has been fully published (replaces rospy.spin())"""
        while self.publish_thread is not None and self.publish_thread.is_alive():
            plt.pause(0.1)

    def shutdown(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown()

    def startSimulation(self, regenerate_map=True, launch_file=None, custom_args=[]):
        kill_simulation_processes()
        additional_args=["start_controller:=true"]
        if not regenerate_map:
            additional_args.append("generate_new_config:=false")
        additional_args.extend(custom_args)

        if launch_file is None:
            launchFileNode(package="loco_planning", launch_file="multiple_robots.launch.py", additional_args=additional_args)
        else:
            launchFileNode(package="loco_planning", launch_file=launch_file, additional_args=additional_args)
        time.sleep(6.)


# ---------- Main ----------
if __name__ == "__main__":
    planner = PlannerBase(robot_radius=0.2, v_max=0.3, curvature_max=1/0.35, robot_name="limo0", debug=False)
    # to test RRT /RRTStar planner.ros_init(start_simulation=True, regenerate_map=False)
    planner.ros_init(start_simulation=True, regenerate_map=True)
    try:
        while rclpy.ok():
            # be sure you have received all messages
            if not planner.computed_path and planner.goal_ready and planner.map_ready and planner.obstacles_ready:
                planner.path = planner.plan_path()
                planning_done = planner.send_path(planner.path)
                planner.wait_until_done()  # keeps the process alive if you call it not in interactive mode
                if planning_done:
                    break
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        planner.shutdown()
