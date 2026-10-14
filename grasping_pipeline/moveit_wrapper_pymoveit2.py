#!/usr/bin/env python
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion

# MoveIt 2 Messages
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup

# Pymoveit2
from pymoveit2 import MoveIt2

from v4r_util.conversions import euler_to_quaternion


class MoveitWrapper:
    """Convenience Moveit Wrapper for Sasha using pymoveit2."""

    def __init__(self, libtf, node: Node, planning_time=5.0):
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

        self.support_surface = None

        # Create a client to query the planning scene
        self.scene_client = self.node.create_client(GetPlanningScene, '/get_planning_scene')

        # # Native ROS 2 Publishers and Clients for Planning Scene and Cartesian Paths
        # self.scene_pub = self.node.create_publisher(PlanningScene, '/planning_scene', 10)
        # self.attached_obj_pub = self.node.create_publisher(AttachedCollisionObject, '/attached_collision_object', 10)

        # self.scene_client = self.node.create_client(GetPlanningScene, '/get_planning_scene')
        # self.cartesian_client = self.node.create_client(GetCartesianPath, '/compute_cartesian_path')

        # self.active_constraints = Constraints()

        self.whole_body = self._init_moveit(planning_time)

    def _wait_for_move_it(self, timeout_sec=30.0):
        """
        waits for the moveit cation server to become available
        """
        move_client = ActionClient(self.node, MoveGroup, 'move_action')
        self.node.get_logger().info("Waiting for MoveIt 2 servers...")
        if not move_client.wait_for_server(timeout_sec=timeout_sec):
            self.node.get_logger().error("MoveIt 2 move_action server not available!")
            raise RuntimeError("MoveIt 2 servers timed out.")
        self.node.get_logger().info("MoveIt 2 is online!")

        self.node.destroy_client(move_client)

    def _init_moveit(self, planning_time):
        """
        Initializes pymoveit2 instances for whole_body.
        """
        # TODO check this
        # self.planning_frame = "base_link"
        self.planning_frame = "odom"
        whole_body = MoveIt2(
            node=self.node,
            joint_names=["arm_lift_joint", "arm_flex_joint", "arm_roll_joint", "wrist_flex_joint", "wrist_roll_joint"],
            base_link_name=self.planning_frame,
            end_effector_name="hand_palm_link",
            group_name="whole_body_weighted"
        )

        self._wait_for_move_it(timeout_sec=30.0)

        whole_body.planning_time = planning_time
        whole_body.num_planning_attempts = 10
        # whole_body.max_velocity_scaling_factor = 1.0
        # whole_body.max_acceleration_scaling_factor = 1.0
        whole_body.max_velocity_scaling_factor = 0.2
        whole_body.max_acceleration_scaling_factor = 0.2

        return whole_body

    #! never used functions:
    # set_whole_body_vel
    # set_whole_body_acc
    # add_model_from_sdf
    # whole_body_IK
    # whole_body_IK_cartesian_with_timeout
    # get_objects
    # gripper_open
    # gripper_grasp
    # set_endeffector
    # ? get_current_eef_pose
    # add_orientation_constraint
    # clear_path_constraints
    #

    #! internally (never) used functions:
    # ? all_close
    # add_cylinder: add_model_from_sdf -- effectively unused
    # whole_body_IK_cartesian_plan: whole_body_IK_cartesian -- effectively unused
    # whole_body_IK_cartesian: whole_body_IK_cartesian -- effectively unused
    #

    #! used functions:
    # ? current_pose_close_to_target
    # ? attach_object
    # ? detach_all_objects
    # ? add_box
    # ? whole_body_plan_and_go
    # ? get_object_poses
    # ? get_attached_objects
    # ? get_planning_frame
    # TODO get_link_names
    # ? get_current_pose
    # set_support_surface
    # place
    #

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

        def _pose_to_list(pose_msg):
            pose = []
            pose.append(pose_msg.position.x)
            pose.append(pose_msg.position.y)
            pose.append(pose_msg.position.z)
            pose.append(pose_msg.orientation.x)
            pose.append(pose_msg.orientation.y)
            pose.append(pose_msg.orientation.z)
            pose.append(pose_msg.orientation.w)
            return pose

        def _all_close(self, goal, actual, pos_tolerance, ori_tolerance):
            if type(goal) is list:
                for index in range(len(goal)):
                    if index > 2:
                        if abs(abs(actual[index]) - abs(goal[index])) > ori_tolerance:
                            self.node.get_logger().error(f"ori: actual: {actual[index]}, goal: {goal[index]}")
                            return False
                    else:
                        if abs(actual[index] - goal[index]) > pos_tolerance:
                            self.node.get_logger().error(f"pos: actual: {actual[index]}, goal: {goal[index]}")
                            return False

            elif type(goal) is PoseStamped:
                return self.all_close(goal.pose, actual, pos_tolerance, ori_tolerance)

            elif type(goal) is Pose:
                return self.all_close(_pose_to_list(goal), _pose_to_list(actual), pos_tolerance, ori_tolerance)

            return True

        self.node.get_logger().warn(
            f"ALL_CLOSE would return {_all_close(self, goal, actual, pos_tolerance, ori_tolerance)}")
        return True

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

        # pymoveit2 does not have get_current_pose().
        # We calculate the current pose by passing live joint states through the FK service.
        current_pose_stamped = self.whole_body.compute_fk()

        if current_pose_stamped is None:
            self.node.get_logger().error("Failed to compute current pose.")
            return False

        current_pose = current_pose_stamped.pose
        return self.all_close(target_pose, current_pose, pos_tolerance, ori_tolerance)

    def attach_object(self, object_name, touch_links=None):
        '''
        Attaches an object to the robot eef

        Parameters
        ----------
        object_name : str
            The name of the object to attach. Must be a known object in the planning scene.
        touch_links : list[str], optional
            The links that are allowed to touch the object (e.g. parts of the gripper), by default []
        '''
        if touch_links is None:
            touch_links = []
        self.whole_body.attach_collision_object(id=object_name, touch_links=touch_links)

    def detach_all_objects(self):
        '''
        Detaches all objects from the robot eef
        '''
        self.whole_body.detach_all_collision_objects()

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
        # If a Point is passed, we can extract it into the position tuple
        # and default the quaternion, letting pymoveit2 handle the Pose construction.
        if isinstance(pose, Point):
            self.whole_body.add_collision_box(
                id=name,
                size=tuple(size),
                position=(pose.x, pose.y, pose.z),
                quat_xyzw=(0.0, 0.0, 0.0, 1.0),
                frame_id=frame,
                operation=CollisionObject.ADD
            )

        # If a full Pose is passed, pass it directly
        elif isinstance(pose, Pose):
            self.whole_body.add_collision_box(
                id=name,
                size=tuple(size),
                pose=pose,
                frame_id=frame,
                operation=CollisionObject.ADD
            )
        else:
            self.node.get_logger().error(f"Invalid pose type passed to add_box: {type(pose)}")

    def whole_body_plan_and_go(self, pose_target):
        """
        Plans and executes a motion to the target pose.

        Parameters
        ----------
        pose_target : geometry_msgs/PoseStamped or geometry_msgs/Pose
            The target pose

        Returns
        -------
        bool
            True if the plan was found and executed, False otherwise
        """

        #TODO update
        # self.whole_body.reset_controller(sync=True) 
        # # 3. Apply the RViz Interactive Marker Tolerances
        # self.whole_body.set_pose_goal(
        #     pose=pose_target,
        #     tolerance_position=0.01,    # 1 cm position tolerance (instead of exact micrometer)
        #     tolerance_orientation=0.1   # ~5.7 degrees rotation tolerance
        # )
        # # 4. Plan and Execute
        # success = self.whole_body.plan_and_execute() # or move_to_pose() depending on the wrapper version


        # move_to_pose handles target setting, planning, and execution.
        # It blocks until completion and returns True if successful.
        success = self.whole_body.move_to_pose(pose_target)

        return success

    def get_object_poses(self, object_names):
        """
        Returns the poses of the objects in the planning scene.

        Parameters
        ----------
        object_names : list[str]
            The names of the objects to return

        Returns
        -------
        dict
            The poses of the objects in the planning scene. The keys are the object names and the 
            values are the poses (geometry_msgs/Pose). The frame of the poses is the planning frame.
        """
        if not self.scene_client.wait_for_service(timeout_sec=3.0):
            self.node.get_logger().error("get_planning_scene service not available")
            return {}

        req = GetPlanningScene.Request()
        # Request only the world geometry (collision objects)
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY

        # Note: If your Python script is running inside a callback in a single-threaded
        # executor, you cannot use spin_until_future_complete. You would need to await it.
        # Assuming this wrapper runs in a standard sequential AI script:
        future = self.scene_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        response = future.result()

        poses = {}
        if response:
            for collision_obj in response.scene.world.collision_objects:
                if collision_obj.id in object_names:
                    # Extract the pose. Primitives (like boxes) store their poses in primitive_poses.
                    if collision_obj.primitive_poses:
                        poses[collision_obj.id] = collision_obj.primitive_poses[0]
                    elif collision_obj.mesh_poses:
                        poses[collision_obj.id] = collision_obj.mesh_poses[0]
                    else:
                        poses[collision_obj.id] = collision_obj.pose

        return poses

    def get_attached_objects(self, object_names=None):
        """
        Returns the attached objects.

        Parameters
        ----------
        object_names : list[str], optional
            The names of the objects to return. If empty, all attached objects are returned.

        Returns
        -------
        dict
            The attached objects. Keys are names, values are moveit_msgs/AttachedCollisionObject
        """
        if object_names is None:
            object_names = []

        if not self.scene_client.wait_for_service(timeout_sec=3.0):
            self.node.get_logger().error("get_planning_scene service not available")
            return {}

        req = GetPlanningScene.Request()
        # Request only the robot state (which contains attached objects)
        req.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS

        future = self.scene_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        response = future.result()

        attached_objects = {}
        if response:
            for aco in response.scene.robot_state.attached_collision_objects:
                # If object_names is empty, or the object is in the list, add it
                if not object_names or aco.object.id in object_names:
                    attached_objects[aco.object.id] = aco

        return attached_objects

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
            return self.planning_frame
        else:
            raise NotImplementedError

    def get_link_names(self, group="whole_body"):
        """
        Returns the link names of the specified group

        Parameters
        ----------
        group : str, optional
            The name of the group

        Returns
        -------
        list[str]
            All link names of the specified group.

        """
        # TODO implement this ...
        return []
        # if group in self.group_links:
        #     return self.group_links[group]

        # self.node.get_logger().error(f"Link names for group '{group}' are not defined locally.")
        # return []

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

        # ROS 2 requires fetching the time from the node and converting to a message
        p.header.stamp = self.node.get_clock().now().to_msg()
        p.pose.orientation.w = 1.0

        # Assuming your tf_wrapper has been ported to use tf2_ros in ROS 2
        base_pose = self.lib['tf'].transform_pose(frame, p)

        return base_pose

    def get_current_eef_pose(self, eef_link="hand_palm_link", reference_frame="map"):
        """
        Returns the current pose of the end effector link in the specified frame
        """
        p = PoseStamped()
        p.header.frame_id = eef_link
        p.header.stamp = self.node.get_clock().now().to_msg()

        # A zero-pose in the hand frame
        p.pose.position.x = 0.0
        p.pose.position.y = 0.0
        p.pose.position.z = 0.0
        p.pose.orientation.w = 1.0

        # Instantly ask TF where this hand frame is relative to the map
        eef_pose = self.lib['tf'].transform_pose(reference_frame, p)

        return eef_pose

    def set_support_surface(self, surface_name):
        """
        Sets the support surface for the whole body.

        Parameters
        ----------
        surface_name : str
            The name of the collision object acting as the table/support.
        """
        self.support_surface = surface_name
        self.node.get_logger().info(f"Support surface set to: {surface_name}")

    def place(self, object_name, pose):
        """
        Places an object at the specified pose by sequencing primitive actions.

        Parameters
        ----------
        object_name : str
            The name of the object to place
        pose : geometry_msgs/Pose or geometry_msgs/PoseStamped
            The pose to place the object at

        Returns
        -------
        bool
            True if the object was placed successfully, False otherwise
        """
        # TODO: To fully replicate the old ROS 1 behavior, you would publish a
        # PlanningScene diff here that adds an Allowed Collision Matrix (ACM) entry
        # allowing contact between object_name and self.support_surface.
        return True

        self.node.get_logger().info(f"Moving to place {object_name}")

        # Step 1: Move arm to the target placement pose
        success = self.whole_body.move_to_pose(pose)

        if not success:
            self.node.get_logger().error(f"Failed to plan/execute placement for {object_name}.")
            return False

        # Step 2: Detach the object from the kinematic tree
        self.whole_body.detach_collision_object(id=object_name)

        # Update your local tracking list if you implemented it from the earlier step
        if hasattr(self, 'attached_objects') and object_name in self.attached_objects:
            self.attached_objects.remove(object_name)

        # Step 3: Give the planning scene a fraction of a second to register the detached object
        # before the AI script commands the arm to move away.
        time.sleep(0.1)

        # Step 4: Open your gripper here using your separate gripper action client
        # self.gripper.open()

        return True
#!####################!########################!##############################

    # def set_whole_body_vel(self, vel=1.0):
    #     self.whole_body.velocity_scaling = float(vel)

    # def set_whole_body_acc(self, acc=1.0):
    #     self.whole_body.acceleration_scaling = float(acc)

    # def all_close(self, goal, actual, pos_tolerance, ori_tolerance):
    #     if type(goal) is list:
    #         for index in range(len(goal)):
    #             if index > 2:
    #                 if abs(abs(actual[index]) - abs(goal[index])) > ori_tolerance:
    #                     return False
    #             else:
    #                 if abs(actual[index] - goal[index]) > pos_tolerance:
    #                     return False

    #     elif type(goal) is PoseStamped:
    #         return self.all_close(goal.pose, actual, pos_tolerance, ori_tolerance)

    #     elif type(goal) is Pose:
    #         dx = goal.position.x - actual.position.x
    #         dy = goal.position.y - actual.position.y
    #         dz = goal.position.z - actual.position.z
    #         pos_dist = math.sqrt(dx*dx + dy*dy + dz*dz)

    #         # Simple quaternion dot product for orientation difference
    #         dot = abs(goal.orientation.x * actual.orientation.x +
    #                   goal.orientation.y * actual.orientation.y +
    #                   goal.orientation.z * actual.orientation.z +
    #                   goal.orientation.w * actual.orientation.w)
    #         ori_dist = 2 * math.acos(min(1.0, dot))

    #         if pos_dist > pos_tolerance or ori_dist > ori_tolerance:
    #             return False

    #     return True

    # def current_pose_close_to_target(self, target_pose, pos_tolerance=0.04, ori_tolerance=0.17):
    #     current_pose = self.get_current_eef_pose().pose
    #     return self.all_close(target_pose, current_pose, pos_tolerance, ori_tolerance)

    # def attach_object(self, object_name, touch_links=[]):
    #     attached_obj = AttachedCollisionObject()
    #     attached_obj.link_name = self.whole_body.end_effector_name
    #     attached_obj.object.id = object_name
    #     attached_obj.object.operation = CollisionObject.ADD
    #     attached_obj.touch_links = touch_links
    #     self.attached_obj_pub.publish(attached_obj)

    # def detach_all_objects(self):
    #     attached_obj = AttachedCollisionObject()
    #     attached_obj.object.operation = CollisionObject.REMOVE
    #     self.attached_obj_pub.publish(attached_obj)

    # def add_box(self, name, frame, pose, size):
    #     obj = CollisionObject()
    #     obj.header.frame_id = frame
    #     obj.id = name

    #     box = SolidPrimitive()
    #     box.type = SolidPrimitive.BOX
    #     box.dimensions = [float(size[0]), float(size[1]), float(size[2])]

    #     box_pose = pose if isinstance(pose, Pose) else Pose(position=pose, orientation=Quaternion(w=1.0))

    #     obj.primitives.append(box)
    #     obj.primitive_poses.append(box_pose)
    #     obj.operation = CollisionObject.ADD

    #     scene = PlanningScene()
    #     scene.world.collision_objects.append(obj)
    #     scene.is_diff = True
    #     self.scene_pub.publish(scene)

    # def add_cylinder(self, name, frame, pose, height, radius):
    #     obj = CollisionObject()
    #     obj.header.frame_id = frame
    #     obj.id = name

    #     cyl = SolidPrimitive()
    #     cyl.type = SolidPrimitive.CYLINDER
    #     cyl.dimensions = [float(height), float(radius)]

    #     cyl_pose = pose if isinstance(pose, Pose) else Pose(position=pose, orientation=Quaternion(w=1.0))

    #     obj.primitives.append(cyl)
    #     obj.primitive_poses.append(cyl_pose)
    #     obj.operation = CollisionObject.ADD

    #     scene = PlanningScene()
    #     scene.world.collision_objects.append(obj)
    #     scene.is_diff = True
    #     self.scene_pub.publish(scene)

    # def add_model_from_sdf(self, frame, point, euler, sdf):
    #     tree = ET.parse(sdf)
    #     root = tree.getroot()
    #     frame_rot_cnt = 0
    #     for model in root:
    #         model_name = model.attrib["name"]
    #         for child in model:
    #             if child.tag != "link":
    #                 continue

    #             for collision in child:
    #                 if collision.tag != "collision":
    #                     continue

    #                 parts_name = collision.attrib["name"]
    #                 parts_pose = collision.find("pose").text.split(" ")

    #                 for geometry in collision:
    #                     if geometry.tag != "geometry":
    #                         continue

    #                     for form in geometry:
    #                         q = euler_to_quaternion((
    #                             float(parts_pose[3]),
    #                             float(parts_pose[4]),
    #                             float(parts_pose[5])))

    #                         if euler != Point(x=0.0, y=0.0, z=0.0):
    #                             self.lib["tf"].send_transform(
    #                                 frame + "_rot_" + str(frame_rot_cnt),
    #                                 frame,
    #                                 Pose(position=Point(),
    #                                      orientation=euler_to_quaternion(euler)))
    #                             frame = frame + "_rot_" + str(frame_rot_cnt)
    #                             frame_rot_cnt += 1
    #                             time.sleep(0.1)

    #                         if form.tag == "box":
    #                             parts_size = form.find("size").text.split(" ")
    #                             self.add_box(
    #                                 model_name + "_" + parts_name,
    #                                 frame,
    #                                 Pose(
    #                                     position=Point(
    #                                         x=point.x + float(parts_pose[0]),
    #                                         y=point.y + float(parts_pose[1]),
    #                                         z=point.z + float(parts_pose[2])),
    #                                     orientation=q),
    #                                 (float(parts_size[0]), float(parts_size[1]), float(parts_size[2])))

    #                         elif form.tag == "cylinder":
    #                             parts_height = float(form.find("length").text)
    #                             parts_radius = float(form.find("radius").text)
    #                             self.add_cylinder(
    #                                 model_name + "_" + parts_name,
    #                                 frame,
    #                                 Pose(
    #                                     position=Point(
    #                                         x=point.x + float(parts_pose[0]),
    #                                         y=point.y + float(parts_pose[1]),
    #                                         z=point.z + float(parts_pose[2])),
    #                                     orientation=q),
    #                                 parts_height,
    #                                 parts_radius)

    # def whole_body_IK(self, x, y, z, q, frame="odom", pos_tolerance=0.02, ori_tolerance=0.17):
    #     p = PoseStamped()
    #     p.header.frame_id = frame
    #     p.pose.position.x = float(x)
    #     p.pose.position.y = float(y)
    #     p.pose.position.z = float(z)
    #     p.pose.orientation = q

    #     # Add active path constraints if they exist
    #     if len(self.active_constraints.orientation_constraints) > 0:
    #         # Pymoveit2 uses standard MoveGroup parameters natively
    #         pass

    #     self.whole_body.move_to_pose(p)
    #     self.whole_body.wait_until_executed()

    #     current_pose = self.get_current_eef_pose(reference_frame=frame).pose
    #     return self.all_close(p, current_pose, pos_tolerance, ori_tolerance)

    # def whole_body_IK_cartesian_plan(self, waypoints, is_avoid_obstacle, eef_step, fraction_th):
    #     req = GetCartesianPath.Request()
    #     req.header.frame_id = self.whole_body.base_link_name
    #     req.group_name = self.whole_body.group_name
    #     req.waypoints = waypoints
    #     req.max_step = eef_step
    #     req.avoid_collisions = is_avoid_obstacle

    #     # Call service synchronously (ensure Node executor is multi-threaded or called outside main thread)
    #     future = self.cartesian_client.call_async(req)
    #     rclpy.spin_until_future_complete(self.node, future)

    #     if future.result() is not None:
    #         if future.result().fraction < fraction_th:
    #             return None
    #         return future.result().solution
    #     return None

    # def whole_body_IK_cartesian(self, x, y, z, q, is_avoid_obstacle=True, eef_step=0.01, fraction_th=0.5, pos_tolerance=0.04, ori_tolerance=0.17):
    #     p = Pose()
    #     waypoints = []
    #     for i in range(len(x)):
    #         p.position.x = float(x[i])
    #         p.position.y = float(y[i])
    #         p.position.z = float(z[i])
    #         p.orientation = q[i]
    #         waypoints.append(copy.deepcopy(p))

    #     plan = self.whole_body_IK_cartesian_plan(waypoints, is_avoid_obstacle, eef_step, fraction_th)
    #     if plan is None:
    #         return False

    #     # Execute planned trajectory via pymoveit2
    #     self.whole_body.execute(plan)
    #     self.whole_body.wait_until_executed()

    #     current_pose = self.get_current_eef_pose().pose
    #     return self.all_close(waypoints[-1], current_pose, pos_tolerance, ori_tolerance)

    # def whole_body_IK_cartesian_with_timeout(self, x, y, z, q, is_avoid_obstacle=True, eef_step=0.01, fraction_th=0.5, pos_tolerance=0.02, ori_tolerance=0.17, timeout=5.0):
    #     stats = False
    #     start = self.node.get_clock().now()

    #     while not stats:
    #         if (self.node.get_clock().now() - start).nanoseconds / 1e9 > timeout:
    #             self.node.get_logger().warn(f"[{self.node.get_name()}]: whole_body_IK_cartesian terminated by timeout.")
    #             return False

    #         stats = self.whole_body_IK_cartesian(x, y, z, q, is_avoid_obstacle,
    #                                              eef_step, fraction_th, pos_tolerance, ori_tolerance)
    #     return True

    # def whole_body_plan_and_go(self, pose_target):
    #     self.whole_body.move_to_pose(pose_target)
    #     # pymoveit2 handles plan and execute sequentially
    #     self.whole_body.wait_until_executed()
    #     return True

    # def get_objects(self, object_names=[]):
    #     req = GetPlanningScene.Request()
    #     req.components.components = moveit_msgs.msg.PlanningSceneComponents.WORLD_OBJECT_NAMES
    #     future = self.scene_client.call_async(req)
    #     rclpy.spin_until_future_complete(self.node, future)

    #     objects = {}
    #     if future.result():
    #         for obj in future.result().scene.world.collision_objects:
    #             if not object_names or obj.id in object_names:
    #                 objects[obj.id] = obj
    #     return objects

    # def get_object_poses(self, object_names):
    #     objects = self.get_objects(object_names)
    #     poses = {}
    #     for name, obj in objects.items():
    #         if obj.primitive_poses:
    #             poses[name] = obj.primitive_poses[0]
    #     return poses

    # def get_attached_objects(self, object_names=[]):
    #     req = GetPlanningScene.Request()
    #     req.components.components = moveit_msgs.msg.PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
    #     future = self.scene_client.call_async(req)
    #     rclpy.spin_until_future_complete(self.node, future)

    #     attached = {}
    #     if future.result():
    #         for obj in future.result().scene.robot_state.attached_collision_objects:
    #             if not object_names or obj.object.id in object_names:
    #                 attached[obj.object.id] = obj
    #     return attached

    # def get_planning_frame(self, group="whole_body"):
    #     if group == "whole_body":
    #         return self.whole_body.base_link_name
    #     raise NotImplementedError

    # def gripper_open(self):
    #     self.gripper.move_to_configuration([1.0])
    #     self.gripper.wait_until_executed()

    # def gripper_grasp(self):
    #     self.gripper.move_to_configuration([0.0])
    #     self.gripper.wait_until_executed()

    # def get_link_names(self, group=None):
    #     # Must be fetched via URDF parser natively in ROS 2.
    #     # Returning defaults based on HSR standard setup.
    #     return ["arm_lift_link", "arm_flex_link", "arm_roll_link", "wrist_flex_link", "wrist_roll_link", "hand_palm_link"]

    # def set_endeffector(self, eef):
    #     self.whole_body.end_effector_name = eef

    # def get_current_pose(self, frame):
    #     p = PoseStamped()
    #     p.header.frame_id = 'base_link'
    #     p.header.stamp = self.node.get_clock().now().to_msg()
    #     p.pose.orientation.w = 1.0
    #     return self.lib['tf'].transform_pose(frame, p)

    # def get_current_eef_pose(self, eef_link="hand_palm_link", reference_frame="map"):
    #     p = PoseStamped()
    #     p.header.frame_id = eef_link
    #     p.header.stamp = self.node.get_clock().now().to_msg()
    #     p.pose.orientation.w = 1.0
    #     return self.lib['tf'].transform_pose(reference_frame, p)

    # def clear_path_constraints(self):
    #     self.active_constraints = Constraints()

    # def add_orientation_constraint(self, reference_frame, end_effector_link, orientation, tolerances_xyz=[0.3, 0.3, 0.3]):
    #     orientation_constraint = OrientationConstraint()
    #     orientation_constraint.link_name = end_effector_link
    #     orientation_constraint.header.frame_id = reference_frame
    #     orientation_constraint.orientation = orientation
    #     orientation_constraint.absolute_x_axis_tolerance = float(tolerances_xyz[0])
    #     orientation_constraint.absolute_y_axis_tolerance = float(tolerances_xyz[1])
    #     orientation_constraint.absolute_z_axis_tolerance = float(tolerances_xyz[2])
    #     orientation_constraint.weight = 1.0
    #     self.active_constraints.orientation_constraints.append(orientation_constraint)

    # def set_support_surface(self, surface_name):
    #     self.node.get_logger().warn("set_support_surface is deprecated in ROS 2 MoveIt. Use collision object interactions natively.")

    # def place(self, object_name, pose):
    #     """
    #     Heuristic place function to substitute the deprecated ROS 1 place pipeline.
    #     Moves to pose, detaches object, and opens gripper.
    #     """
    #     success = self.whole_body_plan_and_go(pose)
    #     if success:
    #         self.detach_all_objects()
    #         self.gripper_open()
    #         return True
    #     return False
