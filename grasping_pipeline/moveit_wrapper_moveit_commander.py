#!/usr/bin/env python
# -*- coding: utf-8 -*-
# Copyright (c) 2022 Hibikino-Musashi@Home
# All rights reserved.

# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:

#  * Redistributions of source code must retain the above copyright notice,
#  this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above copyright
#  notice, this list of conditions and the following disclaimer in the
#  documentation and/or other materials provided with the distribution.
#  * Neither the name of Hibikino-Musashi@Home nor the names of its
#  contributors may be used to endorse or promote products derived from
#  this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import copy
import time
from tracemalloc import start
from unittest import result
import moveit_commander
import xml.etree.ElementTree as ET

from moveit_commander.conversions import pose_to_list

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
import moveit_msgs
import trajectory_msgs
from moveit_msgs.msg import Constraints, OrientationConstraint, JointConstraint
from v4r_util.conversions import euler_to_quaternion
import numpy as np
from scipy.spatial.transform import Rotation as R

from moveit_msgs.msg import DisplayTrajectory, RobotState
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotTrajectory

from moveit_msgs.msg import PlanningScene, LinkPadding
from moveit_msgs.srv import ApplyPlanningScene

import math
import rclpy
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState


class MoveitWrapper:
    """Convenience Moveit Wrapper for Sasha."""

    def __init__(self, libtf, node:Node, planning_time=5.0):
        """
        Initializes the MoveitWrapper.

        Parameters
        ----------
        libtf : tf_wrapper
            Instance of the tf_wrapper class
        planning_time : float, optional
            The time to plan a trajectory, by default 5.0
        """
        self.lib = {"tf": libtf}
        self.node = node
        urdf = self.node.get_parameter("robot_description").value
        self.display_pub = self.node.create_publisher(DisplayTrajectory, '/display_planned_path', 10)
        self.whole_body, self.gripper, self.scene, self.robot = self.init_moveit(planning_time) 
        
        self.set_link_padding({l: 0.0 for l in [
            'hand_palm_link', 'hand_l_distal_link', 'hand_r_distal_link',
            'hand_l_spring_proximal_link', 'hand_r_spring_proximal_link',
            'wrist_roll_link', 'wrist_flex_link']})
    
    def init_moveit(self, planning_time):
        '''
        Initializes the moveit commander and returns the whole_body, gripper, scene and robot objects
        
        Parameters
        ----------
        planning_time : float
            The time to plan a trajectory
        
        Returns
        -------
        whole_body : moveit_commander.MoveGroupCommander
            The whole body move group commander
        gripper : moveit_commander.MoveGroupCommander
            The gripper move group commander
        scene : moveit_commander.PlanningSceneInterface
            The planning scene interface
        robot : moveit_commander.RobotCommander
            The robot commander
        '''
        # handle non default HSR topic name :)))))))
        # /joint_states lacks odom_x/y/t; /whole_body_moveit/joint_states (also used by
        # move_group) merges them in. Explicit args also stop sys.argv's __node:= remap
        # from renaming the commander's node.
        moveit_commander.roscpp_initialize(
            ["joint_states:=/whole_body_moveit/joint_states"],
            use_sim=self.node.get_parameter("use_sim_time").value)

        # Moveit commander
        timeout_sec = 30.0
        whole_body = moveit_commander.MoveGroupCommander("whole_body", wait_for_servers=timeout_sec)
        #gripper = moveit_commander.MoveGroupCommander("gripper", wait_for_servers=timeout_sec)
        #arm = moveit_commander.MoveGroupCommander("arm", wait_for_servers=timeout_sec)
        gripper = None
        scene = moveit_commander.PlanningSceneInterface()
        robot = moveit_commander.RobotCommander()

        whole_body.set_pose_reference_frame("odom")
        whole_body.set_end_effector_link("hand_palm_link") 
        # Moveit settings
        whole_body.allow_replanning(True)
        whole_body.set_workspace([-0.4, -0.4, 0.4, 0.4]) # limiting moveit from 12 x 12 to 1 x 1 m
        whole_body.set_num_planning_attempts(10)
        whole_body.set_planning_time(planning_time)
        whole_body.set_max_acceleration_scaling_factor(1.0)
        whole_body.set_max_velocity_scaling_factor(1.0)
        # gripper.set_max_acceleration_scaling_factor(1.0)
        # gripper.set_max_velocity_scaling_factor(1.0)
        
        return whole_body, gripper, scene, robot

    def set_link_padding(self, padding_by_link):
        """padding_by_link: {link_name: padding_m}. Overrides default_robot_padding per link."""
        client = self.node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        client.wait_for_service(timeout_sec=5.0)
        req = ApplyPlanningScene.Request()
        req.scene = PlanningScene(is_diff=True)
        req.scene.link_padding = [LinkPadding(link_name=l, padding=p) for l, p in padding_by_link.items()]
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        return future.result() is not None and future.result().success
    
    def move_eef_by_line(self, direction, distance, ref_frame="hand",
                     eef_step=0.01, min_fraction=0.95, velocity_scaling=0.2,
                     avoid_collisions=True):
        """
        Move the end effector in a straight line using MoveIt's Cartesian path.

        direction: (x, y, z) vector. Interpreted in the hand frame if
                ref_frame == "hand", otherwise in the planning frame.
        distance:  metres to travel along the direction.
        Returns the target Pose if the line was planned and executed, else None.
        """
        direction = np.asarray(direction, dtype=float)
        norm = np.linalg.norm(direction)
        if norm < 1e-9:
            return None
        direction /= norm

        # Make sure no stale start state (e.g. from whole_body_plan) is used
        self.whole_body.set_start_state_to_current_state()

        # Current hand pose from TF (odom = pose reference frame). Not taken from
        # whole_body.get_current_pose(): the commander's state monitor may lack odom_x/y/t
        # and would then report the hand as if the base stood at the odom origin.
        hand = PoseStamped()
        hand.header.frame_id = "hand_palm_link"
        hand.header.stamp = rclpy.time.Time().to_msg()
        hand.pose.orientation.w = 1.0
        current = self.lib["tf"].transform_pose(
            self.whole_body.get_pose_reference_frame(), hand).pose

        # Rotate a hand-frame direction into the planning frame
        if ref_frame == "hand":
            q = current.orientation
            rot = R.from_quat([q.x, q.y, q.z, q.w])
            direction = rot.apply(direction)

        target = copy.deepcopy(current)
        target.position.x += float(direction[0] * distance)
        target.position.y += float(direction[1] * distance)
        target.position.z += float(direction[2] * distance)

        # The start state is implicit (current state). Only the end waypoint is needed.
        plan, fraction = self.whole_body.compute_cartesian_path(
            [target], eef_step, 0.0, avoid_collisions)  # jump_threshold=0.0 disables jump checking
        self.node.get_logger().info(
            f"Linear move: fraction={fraction:.2f}, avoid_collisions={avoid_collisions}")

        if fraction < min_fraction:
            self.node.get_logger().warn(
                f"Linear move: only {fraction:.2f} of the path could be planned")
            return None

        # Cartesian paths come back without proper timing, so retime them
        plan = self.whole_body.retime_trajectory(
            self.robot.get_current_state(), plan,
            velocity_scaling_factor=velocity_scaling,
            acceleration_scaling_factor=velocity_scaling)

        ok = self.whole_body.execute(plan, wait=True)
        return target if ok else None
    
    def set_whole_body_vel(self, vel=1.0):
        """
        Set the maximum speed of the whole_body.

        Parameters
        ----------
        vel : float, optional
            Maximum speed value. The value must be between 0.0 and 1.0, by default 1.0
        """
        self.whole_body.set_max_velocity_scaling_factor(float(vel))
        return

    def set_whole_body_acc(self, acc=1.0):
        """
        Set the maximum acceleration of the whole_body.

        Parameters
        ----------
        acc : float, optional
            Maximum acceleration value. The value must be between 0.0 and 1.0, by default 1.0
        """
        self.whole_body.set_max_acceleration_scaling_factor(float(acc))
        return

    def all_close(self, goal, actual, pos_tolerance, ori_tolerance):
        """
        Judges whether the actual value is within the tolerance for the goal value.

        Parameters
        ----------
        goal : list[float], geometry_msgs/Pose, geometry_msgs/PoseStamped
            The goal value
        actual : list[float], geometry_msgs/Pose, geometry_msgs/PoseStamped
            The actual value
        pos_tolerance : float
            The tolerance for the positions
        ori_tolerance : float
            The tolerance for the orientations

        Returns
        -------
        bool
            True if the value is within the tolerance
        """

        # Bring both poses into the same frame if both carry one
        if isinstance(goal, PoseStamped) and isinstance(actual, PoseStamped) \
                and goal.header.frame_id != actual.header.frame_id:
            actual = self.lib["tf"].transform_pose(goal.header.frame_id, actual)

        def _to_list(p):
            if isinstance(p, PoseStamped):
                p = p.pose
            if isinstance(p, Pose):
                return pose_to_list(p)
            return list(p)

        g = np.asarray(_to_list(goal), dtype=float)
        a = np.asarray(_to_list(actual), dtype=float)

        # Position: euclidean distance
        pos_err = float(np.linalg.norm(g[:3] - a[:3]))

        # Orientation: rotation angle between the quaternions ([x, y, z, w]);
        # abs(dot) because q and -q are the same rotation
        qg = g[3:7] / np.linalg.norm(g[3:7])
        qa = a[3:7] / np.linalg.norm(a[3:7])
        ori_err = 2.0 * math.acos(min(1.0, abs(float(np.dot(qg, qa)))))

        close = pos_err <= pos_tolerance and ori_err <= ori_tolerance
        self.node.get_logger().debug(
            f"all_close={close}: pos_err={pos_err:.3f} m (tol {pos_tolerance}), "
            f"ori_err={ori_err:.3f} rad (tol {ori_tolerance})")
        return close

    def current_pose_close_to_target(self, target_pose, pos_tolerance=0.04, ori_tolerance=0.17):
        '''
        Checks if the current pose is close to the target pose
        
        Parameters
        ----------
        target_pose : geometry_msgs/Pose
            The target pose
        pos_tolerance : float, optional
            The tolerance for the positions, by default 0.04
        ori_tolerance : float, optional
            The tolerance for the orientations, by default 0.17
        
        Returns
        -------
        bool
            True if the current pose is close to the target pose
        '''
        return self._wait_until_close(target_pose, pos_tolerance, ori_tolerance)

    def _current_eef_pose_tf(self, frame=None, eef_link="hand_palm_link"):
        '''
        Current end effector pose from TF (latest available transform).

        Not taken from whole_body.get_current_pose(): the commander's state monitor may lack
        odom_x/y/t or lag behind (it waits max 1 s for a joint state newer than now() and
        otherwise returns its last/identity state), which makes the pose look wrong.
        '''
        if not frame:
            frame = self.whole_body.get_pose_reference_frame()
        eef = PoseStamped()
        eef.header.frame_id = eef_link
        eef.header.stamp = rclpy.time.Time().to_msg()
        eef.pose.orientation.w = 1.0
        return self.lib["tf"].transform_pose(frame, eef)

    def _wait_until_close(self, goal, pos_tolerance, ori_tolerance, timeout=2.0, period=0.1):
        '''
        Polls the TF eef pose until it is close to goal or timeout is reached.
        Gives joint_states/TF time to catch up after a trajectory finished executing.

        goal : geometry_msgs/Pose (planning frame) or geometry_msgs/PoseStamped
        '''
        if isinstance(goal, PoseStamped):
            frame, goal_pose = goal.header.frame_id, goal.pose
        else:
            frame, goal_pose = None, goal

        deadline = time.monotonic() + timeout
        while True:
            current = self._current_eef_pose_tf(frame).pose
            if self.all_close(goal_pose, current, pos_tolerance, ori_tolerance):
                return True
            if time.monotonic() >= deadline:
                g = np.array([goal_pose.position.x, goal_pose.position.y, goal_pose.position.z])
                c = np.array([current.position.x, current.position.y, current.position.z])
                self.node.get_logger().warn(
                    f"Pose not close to target after {timeout:.1f} s: "
                    f"pos_err={np.linalg.norm(g - c):.3f} m, goal={g.round(3).tolist()}, "
                    f"current={c.round(3).tolist()} (frame {frame or self.whole_body.get_pose_reference_frame()})")
                return False
            time.sleep(period)

    def attach_object(self, object_name, touch_links=[]):
        '''
        Attaches an object to the robot eef
        
        Parameters
        ----------
        object_name : str
            The name of the object to attach. Must be a known object in the planning scene.
        touch_links : list[str], optional
            The links that are allowed to touch the object (e.g. parts of the gripper), by default []
        '''
        self.whole_body.attach_object(object_name, touch_links=touch_links)

    def detach_all_objects(self):
        '''
        Detaches all objects from the robot eef
        
        Parameters
        ----------
        object_name : str
            The name of the object to detach. Must be a known object in the planning scene.
        '''
        self.whole_body.detach_object()

    def add_box(self, name, frame, pose, size):
        """
        Add a box to the planning scene.

        Parameters
        ----------
        name : str
            The name of the box
        frame : str
            The frame of the passed pose
        pose : geometry_msgs/Point, geometry_msgs/Pose
            Pose of the box relative to the frame. If geometry_msgs/Point is passed, the orientation
            is set to (0, 0, 0, 1), otherwise the orientation is set to the passed value.
        size : list[float]
            The size of the box as (x, y, z)
        """
        box_pose = PoseStamped()
        box_pose.header.frame_id = frame
        if isinstance(pose, Point):
            box_pose.pose = Pose(position=pose, orientation=Quaternion(0, 0, 0, 1))
        elif isinstance(pose, Pose):
            box_pose.pose = pose
        self.scene.add_box(name, box_pose, size=size)

        return

    def add_cylinder(self, name, frame, pose, height, radius):
        """
        Add a cylinder to the planning scene.

        Parameters
        ----------
        name : str
            The name of the cylinder
        frame : str
            The frame of the passed pose
        pose : geometry_msgs/Point, geometry_msgs/Pose
            Pose of the cylinder relative to the frame. If geometry_msgs/Point is passed, the 
            orientation is set to (0, 0, 0, 1), otherwise the orientation is set to the passed value
        height : float
            The height of the cylinder in meters
        radius : float
            The radius of the cylinder in meters
        """
        cylinder_pose = PoseStamped()
        cylinder_pose.header.frame_id = frame
        if isinstance(pose, Point):
            cylinder_pose.pose = Pose(position=pose, orientation=Quaternion(0, 0, 0, 1))
        elif isinstance(pose, Pose):
            cylinder_pose.pose = pose
        self.scene.add_cylinder(name, cylinder_pose, height, radius)

        return 

    def add_model_from_sdf(self, frame, point, euler, sdf):
        """
        Add a model from a sdf-file to the planning scene.

        Parameters
        ----------
        frame : str
            The name of the frame
        point : geometry_msgs/Point
            The coordinates to add the model
        euler : geometry_msgs/Point
            The euler angles of the model to be added
        sdf : str
            The path to the sdf file
        """
        tree = ET.parse(sdf)
        root = tree.getroot()
        frame_rot_cnt = 0
        for model in root:
            model_name = model.attrib["name"]
            for child in model:
                if child.tag != "link":
                    continue

                for collision in child:
                    if collision.tag != "collision":
                        continue

                    parts_name = collision.attrib["name"]
                    parts_pose = collision.find("pose").text.split(" ")

                    for geometry in collision:
                        if geometry.tag != "geometry":
                            continue
                        
                        for form in geometry:
                            q = euler_to_quaternion((
                                float(parts_pose[3]),
                                float(parts_pose[4]),
                                float(parts_pose[5])))

                            if euler != Point(0, 0, 0):
                                self.lib["tf"].send_transform(
                                    frame + "_rot_" + str(frame_rot_cnt),
                                    frame,
                                    Pose(Point(0, 0, 0),
                                         euler_to_quaternion(euler)))
                                frame = frame + "_rot_" + str(frame_rot_cnt)
                                frame_rot_cnt += 1
                                time.sleep(0.1)
                            
                            if form.tag == "box":
                                parts_size = form.find("size").text.split(" ")

                                self.addBox(
                                    model_name + "_" + parts_name,
                                    frame,
                                    Pose(
                                        Point(
                                            point.x + float(parts_pose[0]),
                                            point.y + float(parts_pose[1]),
                                            point.z + float(parts_pose[2])),
                                        q),
                                    (float(parts_size[0]), float(parts_size[1]), float(parts_size[2])))

                            elif form.tag == "cylinder":
                                parts_height = float(form.find("length").text)
                                parts_radius = float(form.find("radius").text)

                                self.addCylinder(
                                    model_name + "_" + parts_name,
                                    frame,
                                    Pose(
                                        Point(
                                            point.x + float(parts_pose[0]),
                                            point.y + float(parts_pose[1]),
                                            point.z + float(parts_pose[2])),
                                        q),
                                    parts_height,
                                    parts_radius)

        return

    def whole_body_IK(self, x, y, z, q, frame="odom", pos_tolerance=0.02, ori_tolerance=0.17):
        """
        Plans and executes a motion to the target pose.

        Parameters
        ----------
        x : float
            Target x-coordinate of the end-effector
        y : float
            Target y-coordinate of the end-effector
        z : float
            Target z-coordinate of the end-effector
        q : geometry_msgs/Quaternion
            Target orientation of the end-effector
        frame : str, optional
            The name of the reference frame, by default "odom"
        pos_tolerance : float, optional
            The tolerance for the positions, by default 0.02. Used to check if the IK was successful
        ori_tolerance : float, optional
            The tolerance for the orientations, by default 0.17. Used to check if the IK was successful

        Returns
        -------
        bool
            True if the IK was successful, False otherwise
        """
        p = PoseStamped()
        p.header.frame_id = frame
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.position.z = z
        p.pose.orientation = q

        self.whole_body.set_pose_target(p)
        self.whole_body.go(wait=True)
        self.whole_body.stop()
        self.whole_body.clear_pose_targets()
        self.whole_body.clear_path_constraints()

        return self._wait_until_close(p, pos_tolerance, ori_tolerance)

    def whole_body_IK_cartesian_plan(self, waypoints, is_avoid_obstacle, eef_step, fraction_th):
        '''
        Compute a sequence of waypoints that make the end-effector move in straight line segments 
        that follow the poses specified as waypoints.

        Configurations are computed for every eef_step meters.
        
        Parameters
        ----------
        waypoints : list[geometry_msgs/Pose]
            The waypoints to plan a path for. The frame of the poses should be the same as the 
            planning frame
        is_avoid_obstacle : bool
            Whether obstacles should be avoided
        eef_step : float
            The step size for the calculation
        fraction_th : float
           Threshold for the fraction of the path. The fraction itself indicates the percentage of
           how much of the path was followed. If the fraction of the plan is smaller than the value
           of the fraction threshold, the function does not return a plan.
        
        Returns
        -------
        moveit_commander.RobotTrajectory
            The computed plan 
        '''
        plan, fraction = self.whole_body.compute_cartesian_path(
            waypoints, eef_step, 0.0, is_avoid_obstacle)
        if fraction < fraction_th:
            self.whole_body.stop()
            self.whole_body.clear_pose_targets()
            self.whole_body.clear_path_constraints()
            return None
        return plan

    def whole_body_IK_cartesian(self, x, y, z, q,
                                is_avoid_obstacle=True, 
                                eef_step=0.01,
                                fraction_th=0.5,
                                pos_tolerance=0.04, 
                                ori_tolerance=0.17):
        """
        Plan and execute a motion to the target pose using inverse kinematics control of the whole body.
        
        Assumes the coordinates to be in the planning scene frame and uses Time.now() as a stamp.
    
        Parameters
        ----------
        x : float
            Target x-coordinate of the end-effector
        y : float
            Target y-coordinate of the end-effector
        z : float
            Target z-coordinate of the end-effector
        q : geometry_msgs/Quaternion
            Target orientation of the end-effector
        is_avoid_obstacle : bool, optional
            Whether obstacles should be avoided, by default True
        eef_step : float, optional
            The step size for the calculation, by default 0.01
        fraction_th : float, optional
            Threshold for the fraction of the path. The fraction itself indicates the percentage of
            how much of the path was followed. If the fraction of the plan is smaller than the value
            of the fraction threshold, the function does not return a plan, by default 0.5
        pos_tolerance : float, optional
            The tolerance for the positions, by default 0.04
        ori_tolerance : float, optional
            The tolerance for the orientations, by default 0.17
        
        Returns
        -------
        bool
            True if the IK was successfully planned and executed, False otherwise
        """
        p = Pose()
        waypoints = []
        for i in range(len(x)):
            p.position.x = x[i]
            p.position.y = y[i]
            p.position.z = z[i]
            p.orientation = q[i]
            waypoints.append(copy.deepcopy(p))
            
        plan = self.whole_body_IK_cartesian_plan(waypoints, is_avoid_obstacle, eef_step, fraction_th)
        if plan is None:
            return False

        time.sleep(0.1)
        self.whole_body.execute(plan)
        time.sleep(0.1)
        self.whole_body.stop()
        self.whole_body.clear_pose_targets()
        self.whole_body.clear_path_constraints()

        return self._wait_until_close(p, pos_tolerance, ori_tolerance)
        
        
    def whole_body_IK_cartesian_with_timeout(self, x, y, z, q, 
                                             is_avoid_obstacle=True, 
                                             eef_step=0.01,
                                             fraction_th=0.5,
                                             pos_tolerance=0.02, 
                                             ori_tolerance=0.17,
                                             timeout=5.0):
        """
        Plans and executes a motion to the target pose for multiple coordinates with a timeout.
        
        Parameters
        ----------
        x : float
            Target x-coordinate of the end-effector
        y : float
            Target y-coordinate of the end-effector
        z : float
            Target z-coordinate of the end-effector
        q : geometry_msgs/Quaternion
            Target orientation of the end-effector
        is_avoid_obstacle : bool, optional
            Whether obstacles should be avoided, by default True
        eef_step : float, optional
            The step size for the calculation, by default 0.01
        fraction_th : float, optional
            Threshold for the fraction of the path. The fraction itself indicates the percentage of
            how much of the path was followed. If the fraction of the plan is smaller than the value
            of the fraction threshold, the function does not return a plan, by default 0.5
        pos_tolerance : float, optional
            The tolerance for the positions, by default 0.02
        ori_tolerance : float, optional
            The tolerance for the orientations, by default 0.17
        timeout : float, optional
            The timeout in seconds, by default 5.0. If the timeout is reached, the function aborts.

        Returns
        -------
        bool
            True if the IK was successfully planned and executed, False otherwise
        """
        stats = False
        start = self.node.get_clock().now().to_msg()

        while not stats:
            if self.node.get_clock().now().to_msg() - start > rclpy.duration.Duration(seconds=timeout):
                self.node.get_logger().warn("[" + self.node.get_name() + "]: whole_body_IK_cartesian is terminated by timeout.")
                return False

            stats = self.whole_body_IK_cartesian(x, y, z, q,
                                                 is_avoid_obstacle, eef_step, fraction_th,
                                                 pos_tolerance, ori_tolerance)
        return True

    def whole_body_plan_and_go(self, pose_target):
        '''
        Plans and executes a motion to the target pose
        
        Parameters
        ----------
        pose_target : geometry_msgs/PoseStamped
            The target pose
        
        Returns
        -------
        bool
            True if the plan was found and executed, False otherwise'''
        self.whole_body.set_pose_target(pose_target)

        success, plan_result, planning_time, error_code = self.whole_body.plan()

        if success:
            trajectory = plan_result[0]
            self.whole_body.set_start_state_to_current_state()
            self.whole_body.execute(trajectory)
            return True

        return False
    
    def _extract_trajectory(self, result):
        """Digs a RobotTrajectory out of whatever plan() returned."""
        if isinstance(result, RobotTrajectory):
            return result
        if isinstance(result, (tuple, list)):
            for item in result:
                traj = self._extract_trajectory(item)
                if traj is not None:
                    return traj
        return None

    def _base_start_state(self):
        t = self.lib["tf"].get_transform_between_frames("base_footprint", "odom", rclpy.time.Time())
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        rs = RobotState()
        rs.joint_state = JointState(
            name=["odom_x", "odom_y", "odom_t"],
            position=[t.transform.translation.x, t.transform.translation.y, yaw])
        rs.is_diff = True
        return rs

    def _base_box_constraints(self, start_state, pose_target, margin):
        """Joint constraints keeping odom_x/odom_y inside the box spanned by the current
        base position and the target position, grown by `margin` on every side.

        set_workspace() does not bound the planar odom joints (their URDF limits are
        +-10 m), so without this OMPL samples base positions in a 20 x 20 m area and can
        return large detours. MoveIt samples joint path constraints directly inside the
        bounds (JointConstraintSampler), so this shrinks the search space instead of
        rejecting samples and should not increase planning time.
        """
        start = dict(zip(start_state.joint_state.name, start_state.joint_state.position))
        target = (pose_target.pose.position.x, pose_target.pose.position.y)
        constraints = Constraints()
        constraints.name = "base_box"
        for joint, s, t in (("odom_x", start["odom_x"], target[0]),
                            ("odom_y", start["odom_y"], target[1])):
            lo, hi = min(s, t) - margin, max(s, t) + margin
            jc = JointConstraint()
            jc.joint_name = joint
            jc.position = s  # tolerances are relative to position; the start must lie inside
            jc.tolerance_below = s - lo
            jc.tolerance_above = hi - s
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        return constraints

    def whole_body_plan(self, pose_target, base_margin=1.0):
        """Plans a whole body motion to pose_target (must be in the planning frame, odom).

        base_margin : float or None
            The base (odom_x/odom_y) may only move inside the box spanned by the current
            base position and the target, grown by base_margin metres on every side. It
            must exceed the arm's horizontal reach, otherwise no base pose can reach the
            target. None disables the limit.
        """
        start_state = self._base_start_state()
        self.whole_body.set_pose_target(pose_target)
        self.whole_body.set_start_state(start_state)
        if base_margin is not None:
            if pose_target.header.frame_id.lstrip("/") != "odom":
                self.node.get_logger().warn(
                    f"whole_body_plan: target in '{pose_target.header.frame_id}', expected odom; "
                    "base box limit skipped")
            else:
                self.whole_body.set_path_constraints(
                    self._base_box_constraints(start_state, pose_target, base_margin))
        try:
            result = self.whole_body.plan()
        finally:
            self.whole_body.clear_pose_targets()
            self.whole_body.clear_path_constraints()
            # set_start_state() is sticky in MoveGroupInterface: it snapshots the whole robot
            # state now and reuses it for every later plan()/compute_cartesian_path().
            self.whole_body.set_start_state_to_current_state()

        trajectory = self._extract_trajectory(result)
        if trajectory is None or not trajectory.joint_trajectory.points:
            return None   # planning failed or returned an empty plan
        self._log_base_path(trajectory, result)
        return trajectory

    def _log_base_path(self, trajectory, result):
        jt = trajectory.joint_trajectory
        if "odom_x" not in jt.joint_names or "odom_y" not in jt.joint_names:
            return
        ix, iy = jt.joint_names.index("odom_x"), jt.joint_names.index("odom_y")
        xy = np.array([[p.positions[ix], p.positions[iy]] for p in jt.points])
        path = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
        direct = float(np.linalg.norm(xy[-1] - xy[0]))
        planning_time = result[2] if isinstance(result, (tuple, list)) and len(result) > 2 else float("nan")
        self.node.get_logger().info(
            f"whole_body_plan: planning {planning_time:.2f} s, base path {path:.2f} m "
            f"(straight {direct:.2f} m), duration "
            f"{jt.points[-1].time_from_start.sec + jt.points[-1].time_from_start.nanosec * 1e-9:.1f} s")

    def show_plan(self, trajectory):
        msg = DisplayTrajectory()
        msg.model_id = "hsrb"
        msg.trajectory.append(trajectory)

        jt = trajectory.joint_trajectory
        start = RobotState()
        start.joint_state = JointState(
            name=list(jt.joint_names),
            position=list(jt.points[0].positions))
        start.is_diff = True          # other joints are taken from RViz's current state
        msg.trajectory_start = start

        self.display_pub.publish(msg)

    def execute_plan(self, trajectory):
        return self.whole_body.execute(trajectory, wait=True)


    def get_objects(self, object_names = []):
        '''
        Returns the objects in the planning scene
        
        Parameters
        ----------
        object_names : list[str], optional
            The names of the objects to return. If empty, all objects are returned, by default []
        
        Returns
        -------
        dict
            The objects in the planning scene. The keys are the object names and the values are the 
            objects (moveit_msgs/CollisionObject)'''
        return self.scene.get_objects(object_names)
    
    def get_object_poses(self, object_names):
        '''
        Returns the poses of the objects in the planning scene
        
        Parameters
        ----------
        object_names : list[str]
            The names of the objects to return
        
        Returns
        -------
        dict
            The poses of the objects in the planning scene. The keys are the object names and the 
            values are the poses (geometry_msgs/Pose). The frame of the poses is the planning frame.
        '''
        return self.scene.get_object_poses(object_names)

    def get_attached_objects(self, object_names = []):
        '''
        Returns the attached objects
        
        Parameters
        ----------
        object_names : list[str], optional
            The names of the objects to return. If empty, all attached objects are returned, by 
            default []
        
        Returns
        -------
        dict
            The attached objects. The keys are the object names and the values are the objects
            (moveit_msgs/AttachedCollisionObject)    
        '''
        return self.scene.get_attached_objects(object_names)

    def get_planning_frame(self, group="whole_body"):
        '''
        Returns the planning frame of the specified group
        
        Parameters
        ----------
        group : str, optional
            The name of the group, by default "whole_body"
        
        Returns
        -------
        str
            The planning frame of the specified group
        '''
        if group == "whole_body":
            return self.whole_body.get_planning_frame()
        else:
            raise NotImplementedError
    
    def gripper_open(self):
        '''
        Opens the gripper. The gripper is opened by moving the hand_motor_joint to 1.0'''
        t = moveit_msgs.msg.RobotTrajectory()
        t.joint_trajectory.joint_names = ["hand_motor_joint"]
        p = trajectory_msgs.msg.JointTrajectoryPoint()
        p.positions = [1.0]
        p.effort = [0.01]
        p.time_from_start = rclpy.duration.Duration(seconds=1.0)
        t.joint_trajectory.points.append(p)
        self.gripper.execute(t)

    def gripper_grasp(self):
        '''
        Closes the gripper to grasp an object.
        '''
        t = moveit_msgs.msg.RobotTrajectory()
        t.joint_trajectory.joint_names = ["hand_motor_joint"]
        p = trajectory_msgs.msg.JointTrajectoryPoint()
        p.positions = [0.0]
        p.effort = [-0.01]
        p.time_from_start = rclpy.duration.Duration(seconds=1.0)
        t.joint_trajectory.points.append(p)
        self.gripper.execute(t)
    
    def get_link_names(self, group = None):
        '''
        Returns the link names of the specified group
        
        Parameters
        ----------
        group : str, optional
            The name of the group, by default None
        
        Returns
        -------
        list[str]
            All link names of the specified group.
        '''
        return self.robot.get_link_names(group)
    
    def set_endeffector(self, eef):
        '''
        Sets which link should be used as the end effector
        
        Parameters
        ----------
        eef : str
            The name of the end effector link
        '''
        self.whole_body.set_end_effector_link(eef)
    
    def get_current_pose(self, frame):
        """
        Returns the current pose of the robot base in the specified frame
        
        Parameters
        ----------
        frame : str
            The frame to transform the base pose to
        
        Returns
        -------
        geometry_msgs/PoseStamped
            The current pose of the robot base in the specified frame
        """
        
        p = PoseStamped()
        p.header.frame_id = 'base_link'
        p.header.stamp = self.node.get_clock().now().to_msg()
        p.pose.orientation.w = 1.0
        base_pose = self.lib['tf'].transform_pose(frame, p)
        return base_pose
    
    def get_current_eef_pose(self, eef_link="hand_palm_link", reference_frame="map"):
        '''
        Returns the current pose of the end effector link in the specified frame
        
        Parameters
        ----------
        eef_link : str, optional
            The name of the end effector link, by default "hand_palm_link"
        reference_frame : str, optional
            The name of the reference frame to transform the eef pose to, by default "map"
        '''
        return self._current_eef_pose_tf(reference_frame, eef_link)
    
    def clear_path_constraints(self):
        '''
        Clears the path constraints of the whole body
        '''
        self.whole_body.clear_path_constraints()

    def add_orientation_constraint(self, reference_frame, end_effector_link, orientation, tolerances_xyz=[0.3, 0.3, 0.3]):
        '''
        Adds an orientation constraint to the whole body until it is cleared
        
        Parameters
        ----------
        reference_frame : str
            The name of the reference frame (i.e. the frame in which the orientation constrain is defined in)
        end_effector_link : str
            The name of the end effector link which should be constrained
        orientation : geometry_msgs/Quaternion
            The target orientation of the end effector link (i.e. the eef should have this orientation during the motion)
        tolerances_xyz : list[float], optional
            The tolerances for the orientation constraint, by default [0.3, 0.3, 0.3] (radians)
    '''
    
        orientation_constraint = OrientationConstraint()
        orientation_constraint.link_name = end_effector_link
        orientation_constraint.header.frame_id = reference_frame
        orientation_constraint.orientation = orientation

        # Set tolerances for the orientation constraint
        orientation_constraint.absolute_x_axis_tolerance = tolerances_xyz[0]
        orientation_constraint.absolute_y_axis_tolerance = tolerances_xyz[1]
        orientation_constraint.absolute_z_axis_tolerance = tolerances_xyz[2]

        # Weight the constraint such that it is strictly enforced
        orientation_constraint.weight = 1.0

        # Create a Constraints object and add the orientation constraint to it
        constraints = Constraints()
        constraints.orientation_constraints.append(orientation_constraint)

        # Apply the path constraints to the move group
        self.whole_body.set_path_constraints(constraints)
    
    def set_support_surface(self, surface_name):
        '''
        Sets the support surface for the whole body
        '''
        self.whole_body.set_support_surface_name(surface_name)
    
    def place(self, object, pose):
        '''
        Places an object at the specified pose
        
        Parameters
        ----------
        object : str
            The name of the object to place
        pose : geometry_msgs/Pose
            The pose to place the object at
        
        Returns
        -------
        not None if the object was placed successfully, None otherwise
        '''
        return self.whole_body.place(object, pose)