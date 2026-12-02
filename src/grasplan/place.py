#!/usr/bin/env python3

# Copyright (c) 2024 DFKI GmbH
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

'''
example on how to place an object using grasplan and moveit
'''

import math
import sys
import time
import copy
import tf.transformations
import tf2_ros
import rospy
import actionlib
import moveit_commander
import traceback

from grasplan.tools.support_plane_tools import (
    obj_to_plane,
    wait_for_known_object,
    adjust_plane,
    gen_place_poses_from_plane,
    make_plane_marker_msg,
    OBJECT_HEIGHTS,
)
from grasplan.tools.common import separate_object_class_from_id, connect_move_groups, roscpp_initialize_named, robot_frame, robot_topic, supports_in_frame, object_list_frame, gripper_positions, padded_box_size
from grasplan.tools.scene_frames import objects_in_frame, tf_matrix
from grasplan import cable_detour
from grasplan.tools.moveit_errors import arm_stop_text, motion_failure_text, print_moveit_error, tried_text
from grasplan.tools.place_reach import order_by_reach, order_free_first
from grasplan.tools.topdown_grasps import depth_below_support_top, height_above_support_top, rests_on_other
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Empty, SetBool, Trigger
from object_pose_msgs.msg import ObjectList
import tf2_geometry_msgs
from geometry_msgs.msg import Vector3Stamped, PoseStamped, TransformStamped, PointStamped, Point, Transform, Vector3
from moveit_msgs.msg import (
    PlaceAction,
    PlaceGoal,
    PlaceLocation,
    GripperTranslation,
    PlanningOptions,
    Constraints,
    OrientationConstraint,
)
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from grasplan.msg import PlaceObjectAction, PlaceObjectResult
from moveit_msgs.msg import MoveItErrorCodes
from pose_selector.srv import GetPoses
from grasplan.tools.action_client_helper import ActionClientHelper
from grasplan.tools.stage_timing import action, timed, watch_server
from visualization_msgs.msg import Marker, MarkerArray
from typing import List
from std_msgs.msg import Header


def place_within_reach():
    '''~place_sample_within_reach: off by default; the sim launch profile switches it on'''
    return bool(rospy.get_param('~place_sample_within_reach', False))


def place_free_footprints_first():
    '''~place_free_footprints_first: off by default; the sim launch profile switches it on'''
    return bool(rospy.get_param('~place_free_footprints_first', False))


def drop_implausible_place_boxes():
    '''~place_drop_implausible_boxes: off by default; the sim launch profile switches it on'''
    return bool(rospy.get_param('~place_drop_implausible_boxes', False))


def detour_only_when_needed():
    '''~untangle_detour_only_when_needed (hack mode only): leave the untangle detour out of the first try and take it only
    after the cable guard rejected a plan. Careful flag, off in the code (the detour is always taken)'''
    return bool(rospy.get_param('~untangle_detour_only_when_needed', False))


class PlaceTools:
    def __init__(self, action_server_required=True):
        self.global_reference_frame = rospy.get_param('~global_reference_frame', 'map')
        self.arm_pose_with_objs_in_fov = rospy.get_param('~arm_pose_with_objs_in_fov', 'observe100cm_right')
        self.min_dist = rospy.get_param('~min_dist', 0.2)
        self.ignore_min_dist_list = rospy.get_param('~ignore_min_dist_list', ['foo_obj'])
        self.group_name = rospy.get_param('~group_name', 'arm')
        self.arm_name = rospy.get_param('~arm_name', 'ur5')
        self.gripper_joint_names = rospy.get_param('~gripper_joint_names')
        self.gripper_joint_efforts = rospy.get_param('~gripper_joint_efforts')
        self.gripper_release_distance = rospy.get_param('~gripper_release_distance', 0.1)
        self.planning_time = rospy.get_param('~planning_time', 20.0)
        # Open-set objects (no known height, grasped wherever AnyGrasp found a grasp) are placed
        # this far above the support surface: their grasps are often low, and put down exactly on
        # the surface the fingertips end up inside it. They also try yaws around the full circle,
        # since an angled grasp only fits some approach directions. Known objects are unchanged.
        self.open_set_place_clearance = rospy.get_param('~open_set_place_clearance', 0.02)
        self.open_set_place_yaw_steps = int(rospy.get_param('~open_set_place_yaw_steps', 12))
        # MoveIt's pickup/place action servers live in move_group, which on the real robot runs on the
        # robot PC; connecting to it from another machine can take seconds, so the client is created
        # once at startup (a missing server at startup is fatal) and reused for every request
        self.moveit_action_startup_timeout = rospy.get_param('~moveit_action_startup_timeout', 60.0)
        self.moveit_action_server_timeout = rospy.get_param('~moveit_action_server_timeout', 10.0)
        arm_goal_tolerance = rospy.get_param('~arm_goal_tolerance', 0.01)
        self.use_path_constraints = rospy.get_param('~use_path_constraints', False)
        self.disentangle_required = rospy.get_param('~disentangle_required', False)
        # By default the cable is untangled only when the goal asks to observe first; true also untangles
        # for goals without observe_before_place (the planner never asks for it, and the real robot's cable
        # caught on the arm while placing)
        self.disentangle_without_observe = rospy.get_param('~disentangle_without_observe', False)
        self.poses_to_go_before_place = rospy.get_param('~poses_to_go_before_place', [])
        self.max_batch_size = rospy.get_param('~max_batch_size', 20)
        self.clear_octomap_flag = rospy.get_param('~clear_octomap', False)
        # plan and execute place (and insert) with MoveIt Task Constructor (the default) instead of move_group's place action (false)
        self.use_mtc = rospy.get_param('~use_mtc', True)

        self.plane_vis_pub = rospy.Publisher('~support_plane_as_marker', Marker, queue_size=1, latch=True)
        self.place_poses_pub = rospy.Publisher('~place_poses', ObjectList, queue_size=50)
        self.marker_array_pub = rospy.Publisher(
            rospy.get_param('~place_poses_marker_topic', '/place_pose_selector_objects'), MarkerArray, queue_size=1
        )

        # service clients
        place_pose_selector_activate_srv_name = rospy.get_param(
            '~place_pose_selector_activate_srv_name', '/place_pose_selector_activate'
        )
        place_pose_selector_clear_srv_name = rospy.get_param(
            '~place_pose_selector_clear_srv_name', '/place_pose_selector_clear'
        )
        pick_pose_selector_activate_srv_name = rospy.get_param(
            '~pick_pose_selector_activate_srv_name', '/pick_pose_selector_activate'
        )
        pick_pose_selector_get_all_poses_srv_name = rospy.get_param(
            '~pick_pose_selector_get_all_poses_srv_name', '/pose_selector_get_all'
        )
        rospy.loginfo(
            f'waiting for pose selector services: {place_pose_selector_activate_srv_name},'
            f' {place_pose_selector_clear_srv_name} {pick_pose_selector_activate_srv_name},'
            f' {pick_pose_selector_get_all_poses_srv_name}'
        )
        rospy.wait_for_service(place_pose_selector_activate_srv_name, 30.0)
        rospy.wait_for_service(place_pose_selector_clear_srv_name, 30.0)
        rospy.wait_for_service(pick_pose_selector_activate_srv_name, 30.0)
        rospy.wait_for_service(pick_pose_selector_get_all_poses_srv_name, 30.0)
        try:
            self.activate_place_pose_selector_srv = rospy.ServiceProxy(place_pose_selector_activate_srv_name, SetBool)
            self.place_pose_selector_clear_srv = rospy.ServiceProxy(place_pose_selector_clear_srv_name, Trigger)
            self.activate_pick_pose_selector_srv = rospy.ServiceProxy(pick_pose_selector_activate_srv_name, SetBool)
            self.get_all_poses_pick_pose_selector_srv = rospy.ServiceProxy(
                pick_pose_selector_get_all_poses_srv_name, GetPoses
            )
            rospy.loginfo('found pose selector services')
        except rospy.exceptions.ROSException:
            rospy.logfatal(
                'grasplan place server could not find pose selector services in time, exiting! \n'
                + traceback.format_exc()
            )
            rospy.signal_shutdown('fatal error')

        # activate place pose selector to be ready to store the place poses
        self.activate_place_pose_selector_srv(True)

        # wait for moveit to become available, TODO: find a cleaner way to wait for moveit
        rospy.wait_for_service('move_group/planning_scene_monitor/set_parameters', 30.0)
        rospy.sleep(2.0)

        try:
            rospy.loginfo('waiting for move_group action server')
            roscpp_initialize_named(sys.argv)
            self.robot = moveit_commander.RobotCommander()
            connect_move_groups(self.robot, {'arm', self.group_name}, self.moveit_action_startup_timeout)
            self.robot.arm.set_planning_time(self.planning_time)
            self.robot.arm.set_goal_tolerance(arm_goal_tolerance)
            self.scene = moveit_commander.PlanningSceneInterface()
            rospy.loginfo('found move_group action server')
        except RuntimeError:
            rospy.logfatal(
                'grasplan place server could not connect to Moveit in time, exiting! \n' + traceback.format_exc()
            )
            rospy.signal_shutdown('fatal error')
            sys.exit(1)

        self.mtc = None
        if self.use_mtc:
            from grasplan.mtc_pick_place import MtcPickPlace

            self.mtc = MtcPickPlace(
                self.group_name,
                self.robot.get_group(self.group_name).get_end_effector_link(),
                self.robot.get_link_names(group=rospy.get_param('~gripper_group_name', 'gripper')),
                self.robot.get_planning_frame(),
                lambda: False,  # replaced by the requesting action server in run_place_goal
            )
            rospy.loginfo('place: place goals are planned and executed with MoveIt Task Constructor')
        self.place_action_client = actionlib.SimpleActionClient('place', PlaceAction)
        if not self.use_mtc:
            rospy.loginfo(f'waiting for {rospy.resolve_name("place")} action server')
            if not self.place_action_client.wait_for_server(rospy.Duration(self.moveit_action_startup_timeout)):
                rospy.logfatal(
                    f'MoveIt action server {rospy.resolve_name("place")} not found within '
                    f'{self.moveit_action_startup_timeout} s, grasplan place server exiting!'
                )
                rospy.signal_shutdown('fatal error')
                sys.exit(1)
            rospy.loginfo(f'found {rospy.resolve_name("place")} action server')

        # offer action lib server for object placing if needed
        if action_server_required:
            self.place_action_server = actionlib.SimpleActionServer(
                'place_object', PlaceObjectAction, self.place_obj_action_callback, False
            )
            watch_server(self.place_action_server)
            # prepare fallback option because moveit pickup action server ignores preemption requests
            # create joint controller cancellers for both arm and gripper
            ns = rospy.get_namespace().strip('/')  # programatically get robot namespace
            self.action_client_helper = ActionClientHelper(
                ns, self.place_action_server, controller_names=['arm', 'gripper']
            )
            self.place_action_server.start()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

    def clear_octomap(self, before='placing'):
        '''~clear_octomap: empty move_group's occupancy map before placing or inserting (InsertTools shares this switch)'''
        rospy.logwarn(f'Clearing octomap before {before}')
        rospy.ServiceProxy('clear_octomap', Empty)()

    def run_place_goal(self, goal, action_server, action_client_helper):
        '''
        execute a moveit_msgs/PlaceGoal with move_group's place action or, in MTC mode, with MoveIt Task
        Constructor. Returns the PlaceResult, or None when the goal was preempted or the action failed to run.
        '''
        if self.mtc is not None:
            self.mtc.is_preempt_requested = action_server.is_preempt_requested
            rospy.loginfo(f'planning place of {goal.attached_object_name} with MTC, {len(goal.place_locations)} poses')
            result = self.mtc.place(goal)
            if action_server.is_preempt_requested():
                return None
            return result
        if not action_client_helper.send_goal_to_rogue_server_and_wait(goal, self.place_action_client, patience_timeout=0.1):
            return None
        return self.place_action_client.get_result()

    def clear_place_poses_markers(self):
        marker_array_msg = MarkerArray()
        marker = Marker()
        marker.id = 0
        marker.ns = 'object'
        marker.action = Marker.DELETEALL
        marker_array_msg.markers.append(marker)
        self.marker_array_pub.publish(marker_array_msg)

    def publish_place_box_markers(self, poses, box_size, winning_id=None):
        """Show measured object boxes at candidate poses, or the chosen pose in green."""
        markers = MarkerArray()
        for obj in poses.objects:
            if winning_id is not None and str(obj.instance_id) != winning_id:
                continue
            marker = Marker()
            marker.header.frame_id = poses.header.frame_id
            marker.header.stamp = rospy.Time.now()
            marker.ns = 'place_object_boxes'
            marker.id = int(obj.instance_id)
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose = obj.pose
            marker.scale.x, marker.scale.y, marker.scale.z = box_size
            if winning_id is None:
                marker.color.r, marker.color.b, marker.color.a = 1.0, 1.0, 0.4
            else:
                marker.color.g, marker.color.a = 1.0, 0.85
            markers.markers.append(marker)
        if markers.markers:
            self.marker_array_pub.publish(markers)

    @timed('scene')
    def add_objs_to_planning_scene(self):
        # query all poses available in pose selector
        resp = self.get_all_poses_pick_pose_selector_srv()
        # ~place_drop_implausible_boxes: the pick's plausibility rules for perceived boxes, here too
        drop = drop_implausible_place_boxes()
        boxes = [(o.class_id + '_' + str(o.instance_id), o) for o in resp.poses.objects]
        supports = self.scene_support_boxes(exclude={name for name, _ in boxes}) if drop and boxes else {}
        if len(resp.poses.objects) > 0:
            for pose_selector_object in resp.poses.objects:
                # object name
                object_name = pose_selector_object.class_id + '_' + str(pose_selector_object.instance_id)
                pose_selector_object.instance_id
                # object pose
                pose_stamped_msg = PoseStamped()
                pose_stamped_msg.header.frame_id = object_list_frame(resp.poses, self.global_reference_frame)
                pose_stamped_msg.pose.position = pose_selector_object.pose.position
                pose_stamped_msg.pose.orientation = pose_selector_object.pose.orientation
                # bounding box
                object_bounding_box = []
                object_bounding_box.append(pose_selector_object.size.x)
                object_bounding_box.append(pose_selector_object.size.y)
                object_bounding_box.append(pose_selector_object.size.z)
                if drop and not self.plausible_box(
                    object_name, pose_selector_object, supports, boxes, pose_stamped_msg.header.frame_id
                ):
                    if object_name in self.scene.get_known_object_names():
                        self.scene.remove_world_object(object_name)
                    continue
                # add all perceived objects to planning scene (one at at time)
                # ~planning_scene_box_padding: a margin on every side of the perceived boxes (see the pick node)
                object_bounding_box = padded_box_size(object_bounding_box, rospy.get_param('~planning_scene_box_padding', 0.0))
                self.scene.add_box(object_name, pose_stamped_msg, object_bounding_box)

    def plausible_box(self, name, obj, supports, boxes, frame=None):
        '''
        whether a perceived box (pose selector object, in ``frame``, default ~global_reference_frame) may go into the place scene: not more than
        ~max_box_sink_into_support (default 0.09) inside its support, and not floating more than
        ~max_box_float_above_support (default 0.03) above it unless it rests on or in another perceived box (an object in
        a klt). The pick node leaves such boxes out of its scene already; in the place scene the false
        screwdriver_1 box of 2026-09-28 (13 cm above table_2) blocked the spots near the pick, the Pringles can went to
        the table corner and tipped off.
        '''
        p, o = obj.pose.position, obj.pose.orientation
        center, orientation, size = (p.x, p.y, p.z), (o.x, o.y, o.z, o.w), (obj.size.x, obj.size.y, obj.size.z)
        frame_supports = supports_in_frame(supports, frame or self.global_reference_frame)
        if not frame_supports:
            return True
        max_sink = rospy.get_param('~max_box_sink_into_support', 0.09)
        sink = depth_below_support_top(center, orientation, size, frame_supports)
        if max_sink > 0.0 and sink > max_sink:
            rospy.logwarn(f'{name}: box bottom {sink * 100:.1f} cm inside its support: implausible, left out of the '
                          f'place scene')
            return False
        max_float = rospy.get_param('~max_box_float_above_support', 0.03)
        height = height_above_support_top(center, orientation, size, frame_supports)
        if max_float > 0.0 and height is not None and height > max_float:
            others = [((b.pose.position.x, b.pose.position.y, b.pose.position.z),
                       (b.pose.orientation.x, b.pose.orientation.y, b.pose.orientation.z, b.pose.orientation.w),
                       (b.size.x, b.size.y, b.size.z)) for n, b in boxes if n != name]
            if not rests_on_other(center, orientation, size, others):
                rospy.logwarn(f'{name}: box floats {height * 100:.1f} cm above its support and rests on no other box: '
                              f'a false detection? Left out of the place scene')
                return False
        return True

    def place_reach_radii(self):
        '''the reach radii to draw place poses within, in order: [~place_max_reach, ~place_max_reach_fallback
        (default 0.9)] with ~place_sample_within_reach, else [~place_max_reach] (the old single draw)'''
        max_reach = rospy.get_param('~place_max_reach', 0.8)
        fallback = rospy.get_param('~place_max_reach_fallback', 0.9)
        if place_within_reach() and max_reach > 0.0 and fallback > max_reach:
            return [max_reach, fallback]
        return [max_reach]

    def reach_disk(self, support_object, max_reach=None):
        '''
        ~place_sample_within_reach (sim on / real off): (x, y, max_reach (default ~place_max_reach)) of
        ~place_reach_frame in the support object's frame, so the place poses are drawn where the reach ordering keeps them
        (sim 2026-09-29, table 3: 228 of 300 drawn poses were beyond reach, the 72 left all on the drill); None when off
        or unknown
        '''
        if max_reach is None:
            max_reach = rospy.get_param('~place_max_reach', 0.8)
        if not place_within_reach() or max_reach <= 0.0:
            return None
        reach_frame = self.place_reach_frame()
        try:
            base = self.tf_buffer.lookup_transform(support_object, reach_frame, rospy.Time(0),
                                                   rospy.Duration(1.0)).transform.translation
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as error:
            rospy.logwarn(f'place poses drawn over the whole plane, no transform to {reach_frame}: {error}')
            return None
        return (base.x, base.y, max_reach)

    def order_free_footprints_first(self, place_poses, held_name, support_name):
        '''
        ~place_free_footprints_first (sim on / real off): the place candidates whose held-object footprint (grown by
        ~place_footprint_margin, default 0.04 m, plus the gripper above it) clears every perceived object box on the
        support come first, the others after them in their order (MTC's collision check still decides)
        '''
        if not place_free_footprints_first() or not place_poses.objects:
            return None
        attached = self.scene.get_attached_objects([held_name]).get(held_name)
        if attached is None or not attached.object.primitives:
            return None
        boxes = self.scene_boxes(exclude={held_name, support_name}, table_sized=False).get(place_poses.header.frame_id, [])
        ordered, free = order_free_first(place_poses.objects, list(attached.object.primitives[0].dimensions)[:3], boxes,
                                         rospy.get_param('~place_footprint_margin', 0.04))
        place_poses.objects = ordered
        rospy.loginfo(f'place poses: {free} of {len(ordered)} with a free footprint first ({len(boxes)} object boxes on '
                      f'or near {support_name})')
        return free

    def scene_support_boxes(self, exclude=()):
        '''
        {frame: [(center, orientation, size)]} of the table-sized (>= 30 cm wide) boxes of the planning scene that are
        not perceived objects (as pick.py support_boxes, from the scene only: the tables are in move_group's scene)
        '''
        return self.scene_boxes(exclude, table_sized=True)

    def scene_objects(self):
        '''
        The planning scene's world objects, expressed in ~global_reference_frame: move_group returns them in its model
        frame (map), a robot in its own scene copy works in its own map frame (robot2/map), and the support checks look
        boxes up by frame (see grasplan.tools.scene_frames). With one robot nothing changes.
        '''
        return objects_in_frame(self.scene.get_objects(), getattr(self, 'global_reference_frame', ''), self.frame_matrix)

    def frame_matrix(self, target, source):
        '''4x4 matrix that maps points of source into target from tf, None if tf does not know it'''
        try:
            t = self.tf_buffer.lookup_transform(target, source, rospy.Time(0), rospy.Duration(0.5)).transform
        except tf2_ros.TransformException as error:
            rospy.logwarn(f'planning scene objects: no transform from {source} to {target}, kept in {source}: {error}')
            return None
        return tf_matrix((t.translation.x, t.translation.y, t.translation.z),
                         (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))

    def scene_boxes(self, exclude=(), table_sized=True):
        '''{frame: [(center, orientation, size)]} of the planning scene's boxes: table-sized ones (both horizontal sides
        >= 30 cm) or the others (the objects)'''
        boxes = {}
        for name, obj in self.scene_objects().items():
            if name in exclude:
                continue
            for primitive, pose in zip(obj.primitives, obj.primitive_poses):
                if primitive.type != SolidPrimitive.BOX or (min(primitive.dimensions[:2]) < 0.3) == table_sized:
                    continue
                p = obj.pose.position
                object_q, primitive_q = (
                    [q.x, q.y, q.z, q.w] if (q.x, q.y, q.z, q.w) != (0.0, 0.0, 0.0, 0.0) else [0.0, 0.0, 0.0, 1.0]
                    for q in (obj.pose.orientation, pose.orientation)
                )  # an unset quaternion (all 0) means identity
                rotation = tf.transformations.quaternion_matrix(object_q)[:3, :3]
                center = [p.x, p.y, p.z] + rotation @ [pose.position.x, pose.position.y, pose.position.z]
                orientation = tf.transformations.quaternion_multiply(object_q, primitive_q)
                boxes.setdefault(obj.header.frame_id, []).append((center, orientation, primitive.dimensions[:3]))
        return boxes

    def retract_after_failure(self, what):
        '''
        a failed place or insert that moved the arm leaves it over the table (Oscar 2026-09-28: "retract the arm, not
        leave the arm in the open"): back to ~retract_pose_after_failure (default transport, empty = stays) with the
        guarded named move
        '''
        self.retract_failure = ''
        pose = rospy.get_param('~retract_pose_after_failure', 'transport')
        if not pose:
            return
        rospy.loginfo(f'{what} failed after the arm moved: retracting the arm to {pose}')
        if not self.move_arm_to_posture(pose):
            why = getattr(self, 'arm_move_report', {}).get('reason') or 'the arm move failed'
            # failure_text() adds it, so the caller hears where the arm was left, not only why it failed
            self.retract_failure = (f'; retracting the arm to {pose} afterwards failed too ({why}): the arm stays where '
                                    f'the {what} stopped')
            rospy.logwarn(f'could not retract the arm to {pose} after the failed {what}: {why}')

    def picked_by_open_set_fallback(self, object_name):
        '''
        whether the held object_name was picked by the pick node's second try with the open-set grasp finder (its
        ~known_pick_open_set_fallback): that flag is on and its ~open_set_fallback_held names object_name, which is
        attached. Such an object is placed and inserted as an open-set one (measured height, no untangle detour, no
        resting roll of its class): its class is known, but it may lie in a pose the class tables do not mean. Flag
        off: False whatever the parameter holds
        '''
        if not rospy.get_param(robot_topic('pick_object_node/known_pick_open_set_fallback'), False):
            return False
        held = rospy.get_param(robot_topic('pick_object_node/open_set_fallback_held'), '')
        return bool(held) and held == object_name and object_name in self.scene.get_attached_objects([object_name])

    def forget_open_set_fallback_held(self):
        '''
        after a place or insert goal: the object the pick node's second try noted (~open_set_fallback_held) is no
        longer attached (let go), so its note goes; flag off: no parameter read beyond the flag, no delete
        '''
        if not rospy.get_param(robot_topic('pick_object_node/known_pick_open_set_fallback'), False):
            return
        name = robot_topic('pick_object_node/open_set_fallback_held')
        held = rospy.get_param(name, '')
        if held and held not in self.scene.get_attached_objects([held]):
            try:
                rospy.delete_param(name)
            except KeyError:
                pass

    def picked_open_set(self, object_name):
        '''
        whether object_name was picked open-set, decided like the pick node does: its class is not in the pick node's
        handcoded grasp catalog (rosparam ~pick_grasp_catalog_param, default
        /mobipick/pick_object_node/handcoded_grasp_planner_transforms), or the pick node's second try with the
        open-set grasp finder picked it (picked_by_open_set_fallback); False when that catalog cannot be read
        '''
        if self.picked_by_open_set_fallback(object_name):
            return True
        name = rospy.get_param('~pick_grasp_catalog_param', robot_topic('pick_object_node/handcoded_grasp_planner_transforms'))
        catalog = rospy.get_param(name, None) if name else None
        if not isinstance(catalog, (dict, list)):
            return False
        return separate_object_class_from_id(object_name)[0] not in catalog

    @timed('detour')
    def go_before_place(self, object_name, poses, plan_meanwhile=False):
        '''
        the arm poses before placing or inserting object_name: the closed-set untangle detour (poses, e.g.
        untangle_cable_guide_1/2_right, the battle-tested hack against cable entanglement), or for an object picked
        open-set only ~open_set_place_start_pose (default transport, empty = none), like the open-set pick (Oscar
        2026-09-28: the fast detour swings shook a picked Pringles can out of the gripper).
        ~open_set_skip_untangle_detour false keeps the detour for every object. In cable_aware mode
        (~cable_detour_mode) a closed-set object gets no untangle pose at all.
        plan_meanwhile (the place, not the insert): with ~plan_place_during_detour the closed-set detour runs as one
        background motion while MTC plans the place from its end (detour_while_planning).
        '''
        if rospy.get_param('~open_set_skip_untangle_detour', True) and self.picked_open_set(object_name):
            start = rospy.get_param('~open_set_place_start_pose', 'transport')
            rospy.loginfo(f'{object_name} was picked open-set: no untangle detour'
                          + (f', moving arm to {start} instead' if start else ''))
            if start:
                self.move_arm_to_posture(start)
            return
        if cable_detour.cable_aware(getattr(self, 'mtc', None), f'place of {object_name}'):
            rospy.loginfo(f'cable-aware mode: no untangle poses {poses} before the place of {object_name}')
            return
        # ~untangle_detour_only_when_needed: the first try plans the place from where the arm is, the MTC cable
        # guard checks it; the detour comes only when that try failed with the guard rejecting a plan
        # (detour_needed_after_first_try), and at most once per goal
        state = getattr(self, 'detour_state', '')
        if state == 'done':
            return
        if state != 'forced' and self.detour_deferrable():
            self.detour_state = 'deferred'
            rospy.loginfo(f'untangle detour {poses} skipped: taken only if the cable guard rejects the place without it')
            return
        if not (plan_meanwhile and self.detour_while_planning(poses)):
            for arm_pose in poses:
                rospy.loginfo(f'Going to intermediate arm pose {arm_pose} to disentangle cable')
                self.move_arm_to_posture(arm_pose)
        if state == 'forced':
            self.detour_state = 'done'

    def detour_while_planning(self, poses):
        '''
        (~plan_place_during_detour, careful, off in code): instead of moving through the untangle poses one by one
        before planning the place, plan and cable-check them all now, send them as one motion and let MTC plan the place
        meanwhile from their end (mtc_pick_place.StartMove, as the pick's start move). True when the motion runs; False
        (the old way) without MTC, without poses or when a pose cannot be planned and checked from the one before.
        '''
        from grasplan.mtc_pick_place import StartMove, plan_place_during_detour
        mtc = getattr(self, 'mtc', None)
        if not poses or not plan_place_during_detour() or mtc is None or mtc.start_move is not None:
            return False
        mtc.update_cable_guard()
        move = StartMove.plan(self.robot.arm, poses, mtc.cable_guard, what='place')
        if move is None:
            return False
        move.start(mtc.execute_client)
        mtc.start_move = move
        return True

    def finish_detour_move(self):
        '''wait for a detour the place did not use (the place goal did not run); no-op otherwise'''
        mtc = getattr(self, 'mtc', None)
        if getattr(mtc, 'start_move', None) is None:
            return
        arrived, why = mtc.finish_start_move()
        if not arrived:
            rospy.logwarn(f'detour: {why}')

    def detour_deferrable(self):
        '''whether go_before_place may leave the untangle detour out for now: switch on and an MTC cable guard to judge'''
        if not detour_only_when_needed() or getattr(self, 'mtc', None) is None:
            return False
        self.mtc.update_cable_guard()
        return self.mtc.cable_guard is not None

    def reset_detour(self):
        '''a new place or insert goal: no detour decision yet, no cable guard rejection counted'''
        self.detour_state = ''
        if getattr(self, 'mtc', None) is not None:
            self.mtc.cable_rejections = 0

    def detour_needed_after_first_try(self):
        '''
        after a failed first try whose untangle detour was left out: take it on the next try when the cable
        guard rejected a plan and the arm has not moved; otherwise it stays out
        '''
        if getattr(self, 'detour_state', '') != 'deferred' or getattr(self, 'mtc', None) is None or self.mtc.executed:
            return False
        rejections = getattr(self.mtc, 'cable_rejections', 0)
        if rejections <= 0:
            rospy.loginfo('first try failed without a cable guard rejection: the untangle detour stays out')
            return False
        rospy.loginfo(f'the cable guard rejected {rejections} plan(s) without the untangle detour: taking it now')
        self.detour_state = 'forced'
        return True

    @timed('named_move')
    def move_arm_to_posture(self, arm_posture_name):
        '''
        use moveit commander to send the arm to a predefined arm configuration
        defined in srdf
        '''
        rospy.loginfo(f'moving arm to {arm_posture_name}')
        # with the MTC cable guard on, the named-pose move is planned and cable-checked before it runs
        from grasplan.mtc_pick_place import guarded_named_move
        guard = None
        if getattr(self, 'mtc', None) is not None:
            self.mtc.update_cable_guard()
            guard = self.mtc.cable_guard
        # why the move was refused, for a caller's failure text (the guard fills 'reason'; no guard: empty)
        self.arm_move_report = {}
        return guarded_named_move(self.robot.arm, arm_posture_name, guard, report=self.arm_move_report)

    def fail(self, reason):
        '''Log why the place cannot go on and keep it for the action's status text; returns False'''
        rospy.logerr(reason)
        self.place_failure_reason = reason
        return False

    def note_failed_place_batch(self, code, count, support_object):
        '''a batch of count place poses failed with MoveIt error code: count them and word the failure, unless a better
        reason (a check before MTC, MTC's own) exists; this text itself is renewed with every batch, so it counts all'''
        tried = getattr(self, 'place_tried', None)
        if tried is not None:
            tried['poses'] += count
        if not self.failure_text() or self.place_failure_reason == getattr(self, 'planning_failure', None):
            self.planning_failure = motion_failure_text('the place', code, self.place_tried_text(support_object))
            self.fail(self.planning_failure)

    def nothing_attached_text(self, support_object, earlier=''):
        '''no attached object to place: say so, whether the arm is stopped, and why an earlier attempt of the same
        goal failed, as that attempt is often where the object was lost (real robot 2026-11-03: a protective stop
        during the first attempt dropped it, and the agent heard only "no object is attached")'''
        if 'no object is attached to the gripper' in earlier:
            return earlier   # a later attempt that finds the same: one sentence, not nested ones
        text = (f'cannot place on {support_object}: no object is attached to the gripper in the planning scene, so the '
                'place has nothing to plan with (the object may have been dropped, or the pick never attached it)')
        if 'the arm is in a' not in earlier:
            text += arm_stop_text()
        if earlier:
            text += f'; the attempt before this one failed: {earlier}'
        return text

    def support_in_scene(self, support_object, earlier=''):
        '''whether the support surface is in the planning scene, read again up to 3 times over about 1 s when it is
        missing: it can be missing for a moment while another node renews the scene (sim: once in 90 places, a place
        ordered 0.2 s after its pick ended with a raw exception); found again, the scene objects go into the tf buffer
        again (the support's frame came with it). Still missing: a clear failure text, no exception; earlier is why
        an earlier attempt of the same goal failed, kept in that text'''
        found, rereads, names = wait_for_known_object(support_object, self.scene)
        known = ', '.join(sorted(names)) or 'none'
        if found:
            if rereads:
                rospy.logwarn(f'{support_object} was missing from the planning scene for a moment (objects in it then: '
                              f'{known}); found it again at re-read {rereads}')
                # its frame was not in the scene when this try put the scene objects into the tf buffer: put them in
                # again, else the plane cannot be turned into place poses (no tf to the support on a fresh node)
                self.add_planning_scene_objects(self.scene)
            return True
        return self.fail(self.with_earlier(
            f'cannot place on {support_object}: {support_object} is not in the planning scene (still missing after '
            f'{rereads} more reads over about 1 s; objects in it: {known}), so the place has no surface to place on',
            earlier))

    @staticmethod
    def with_earlier(text, earlier):
        '''the failure text, and why an earlier attempt of the same goal failed (often where the trouble began)'''
        return f'{text}; the attempt before this one failed: {earlier}' if earlier else text

    def support_lost_text(self, support_object, error, earlier=''):
        '''the support surface went missing from the planning scene after the check (or is no box): say why instead of
        raising; error is the ValueError or KeyError of the scene lookup (a KeyError's message is only the key)'''
        if isinstance(error, KeyError):   # the dict lookup of the object: its message is only the key
            reason = f'{support_object} is no longer in the planning scene (gone since the check)'
        else:
            reason = str(error)
        return self.with_earlier(f'cannot place on {support_object}: {reason}', earlier)

    def place_tried_text(self, support_object):
        '''"80 place poses on table_3 tried in 3 attempts, 47.4 s; 0 of the last 50 had a free footprint": every
        place pose handed to MoveIt or MTC in this goal, and how many of the last drawn ones cleared the perceived
        objects (only with ~place_free_footprints_first), for the failure text'''
        tried = getattr(self, 'place_tried', None)
        if not tried:
            return ''
        text = tried_text(tried['poses'], 'place pose', f'on {support_object}', time.time() - tried['started'],
                          tried['attempts'])
        if text and tried['free'] is not None:
            free, drawn = tried['free']
            text += f'; {free} of the last {drawn} had a free footprint'
        return text

    def failure_text(self):
        '''Why the last place failed: a check before MTC, else MTC's reason, else empty'''
        reason = getattr(self, 'place_failure_reason', '')
        if not reason and getattr(self, 'mtc', None) is not None:
            reason = self.mtc.failure_reason
        return cable_detour.explain_refusal(reason) + (getattr(self, 'retract_failure', '') if reason else '')

    @action('place', lambda goal: goal.support_surface_name)
    def place_obj_action_callback(self, goal):
        success = False
        self.place_failure_reason = ''   # why a check before MTC stopped the place
        self.place_tried = {'poses': 0, 'attempts': 0, 'free': None, 'started': time.time()}   # for the failure text
        self.planning_failure = None   # the text below, renewed per batch while no better reason exists
        self.retract_failure = ''   # set by retract_after_failure when the arm could not go back
        if self.mtc is not None:
            self.mtc.failure_reason, self.mtc.executed = '', False  # nothing left over from the previous goal
        self.reset_detour()
        num_poses_list = [5, 25, 50]  # first try 5 poses, then 25, then 50
        override_disentangle_dont_doit = False
        override_observe_before_place_dont_doit = False
        for i, num_poses in enumerate(num_poses_list):
            if self.place_action_server.is_preempt_requested():
                break
            rospy.logwarn(f'place -> try number: {i + 1}')
            # disentangle cable only on first attempt
            if i == 0:
                override_disentangle_dont_doit = False
                override_observe_before_place_dont_doit = False
            else:
                # the detour left out of the first try only when the cable guard rejected a plan without it
                override_disentangle_dont_doit = not (i == 1 and self.detour_needed_after_first_try())
                override_observe_before_place_dont_doit = True
            # do not disentangle if we dont go to observe arm pose, unless configured to
            if not goal.observe_before_place and not self.disentangle_without_observe:
                override_disentangle_dont_doit = True
            if self.place_object(
                goal.support_surface_name,
                observe_before_place=goal.observe_before_place,
                number_of_poses=num_poses,
                max_batch_size=self.max_batch_size,
                override_disentangle_dont_doit=override_disentangle_dont_doit,
                override_observe_before_place_dont_doit=override_observe_before_place_dont_doit,
            ):
                success = True
                break
            else:
                if self.place_action_server.is_preempt_requested():
                    success = False
                    break
                if self.mtc is not None and self.mtc.executed:
                    break  # the arm moved: the caller decides about a retry
        if not success and self.mtc is not None and self.mtc.executed and not self.place_action_server.is_preempt_requested():
            self.retract_after_failure('place')
        self.forget_open_set_fallback_held()   # the second try's note goes with the object it named
        if success:
            self.place_action_server.set_succeeded(PlaceObjectResult(success=True))
        elif self.place_action_server.is_preempt_requested():
            rospy.logwarn("Preemption requested during place goal processing.")
            self.place_action_server.set_preempted()
        else:
            reason = self.failure_text()
            self.place_action_server.set_aborted(
                PlaceObjectResult(success=False), f'place failed: {reason}' if reason else 'place failed'
            )

    def place_sampling_options(self, object_class, support_object, open_set=False):
        '''
        the options of the place pose sampling that depend on the object class: an open-set object (no known height,
        or open_set: picked by the pick node's second try) is tried with yaws around the full circle and released
        ~open_set_place_clearance above the support; a known object keeps the sampler's default clearance (1 mm) unless
        ~place_height_offset (m) sets another, e.g. for a gripper that opens slowly above the surface
        '''
        if object_class in OBJECT_HEIGHTS and not open_set:
            height_offset = rospy.get_param('~place_height_offset', None)
            if height_offset is None:
                return {}
            try:
                return {'height_offset': float(height_offset)}
            except (TypeError, ValueError):
                raise ValueError(f'~place_height_offset must be a number (m), got {height_offset!r}') from None
        steps = max(1, self.open_set_place_yaw_steps)
        clearance = self.open_set_place_clearance
        rospy.loginfo(
            f'{object_class} is an open-set object: {steps} yaws around the full circle, '
            f'released {clearance * 100:.1f} cm above {support_object}'
        )
        return {
            'yaw_range': 2.0 * math.pi,
            'yaws': [2.0 * math.pi * step / steps for step in range(steps)],
            'height_offset': clearance,
        }

    def place_reach_frame(self):
        '''the frame whose origin the place poses are ordered and drawn around: ~place_reach_frame, by default the
        base link of the arm ~arm_name (ur5 on Mobipick) of this robot'''
        return rospy.get_param('~place_reach_frame', robot_frame(f"{rospy.get_param('~arm_name', 'ur5')}_base_link"))

    @timed('order_poses')
    def order_place_poses_by_reach(self, place_poses: ObjectList, max_reach=None):
        """
        ~place_prefer_near_arm: try the place poses nearest to the arm base (~place_reach_frame) first, as MTC
        and MoveIt try them in order; ~place_max_reach > 0 also drops those farther away (unless none is closer).
        """
        if not rospy.get_param('~place_prefer_near_arm', True) or not place_poses.objects:
            return
        reach_frame = self.place_reach_frame()
        try:
            base = self.tf_buffer.lookup_transform(
                place_poses.header.frame_id, reach_frame, rospy.Time(0), rospy.Duration(1.0)
            ).transform.translation
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as error:
            rospy.logwarn(f'place poses stay in random order, no transform to {reach_frame}: {error}')
            return
        if max_reach is None:
            max_reach = rospy.get_param('~place_max_reach', 0.8)
        ordered, dropped = order_by_reach(place_poses.objects, (base.x, base.y), max_reach)
        place_poses.objects = ordered
        nearest = math.hypot(ordered[0].pose.position.x - base.x, ordered[0].pose.position.y - base.y)
        farthest = math.hypot(ordered[-1].pose.position.x - base.x, ordered[-1].pose.position.y - base.y)
        rospy.loginfo(
            f'place poses ordered nearest to {reach_frame} first: {len(ordered)} poses, {nearest:.2f} to '
            f'{farthest:.2f} m' + (f', {dropped} beyond {max_reach:.2f} m (~place_max_reach) dropped' if dropped else '')
        )

    def transform_obj_list(self, obj_list: ObjectList, target_frame_id: str) -> ObjectList:
        """Transforms an object list from a source frame to a target frame."""
        if self.tf_buffer.can_transform(obj_list.header.frame_id, target_frame_id, rospy.Time(0)):
            for obj in obj_list.objects:
                source_pose = PoseStamped(header=obj_list.header, pose=obj.pose)
                tf = self.tf_buffer.lookup_transform(target_frame_id, obj_list.header.frame_id, rospy.Time(0))
                target_pose = tf2_geometry_msgs.do_transform_pose(source_pose, tf)
                obj.pose = target_pose.pose
        else:
            raise RuntimeError(
                f"Error while transformin obj_list, no tf from {target_frame_id} -> {obj_list.header.frame_id}"
            )
        obj_list.header.frame_id = target_frame_id
        return obj_list

    def transform_points(self, points: List[Point], target_frame_id: str, source_frame_id: str) -> List[Point]:
        """Transforms a list of points from a source frame to a target frame."""
        if self.tf_buffer.can_transform(target_frame_id, source_frame_id, rospy.Time(0)):
            transformed_points = []
            for point in points:
                source_point = PointStamped(header=Header(frame_id=source_frame_id), point=point)
                tf = self.tf_buffer.lookup_transform(target_frame_id, source_frame_id, rospy.Time(0))
                target_point = tf2_geometry_msgs.do_transform_point(source_point, tf)
                transformed_points.append(target_point.point)
        else:
            raise RuntimeError(f"Error while transforming points, no tf from {target_frame_id} -> {source_frame_id}")
        return transformed_points

    def add_planning_scene_objects(self, planning_scene) -> None:
        """Adds all objects in the planning scene to the local tf buffer as static transforms."""
        # One query for all objects: a query per object took about 1 s each over Wi-Fi to the real robot
        for obj_name, obj in objects_in_frame(planning_scene.get_objects(), self.global_reference_frame,
                                              self.frame_matrix).items():
            tf = TransformStamped(
                header=Header(frame_id=self.global_reference_frame),   # mobipick2/map for a second robot
                child_frame_id=obj_name,
                transform=Transform(
                    translation=Vector3(x=obj.pose.position.x, y=obj.pose.position.y, z=obj.pose.position.z),
                    rotation=obj.pose.orientation,
                ),
            )
            self.tf_buffer.set_transform_static(tf, "grasplan")

    def extract_batch(self, global_place_poses, start_index, max_batch_size):
        # Create a new ObjectList for the batch
        batch_poses = ObjectList()
        # Copy the header from the original object
        batch_poses.header = global_place_poses.header
        # Extract the subset of poses while preserving datatype
        batch_poses.objects = global_place_poses.objects[start_index : start_index + max_batch_size]
        return batch_poses

    def place_object(
        self,
        support_object,
        observe_before_place=False,
        number_of_poses=5,
        max_batch_size=20,
        override_disentangle_dont_doit=False,
        override_observe_before_place_dont_doit=False,
    ):
        '''
        Create action lib client and call MoveIt place action server in batches of max_batch_size poses.
        param: max_batch_size: split moveit place poses into small batches to give time in between to check
                               for preemption this is necessary because moveit ignores preemption requests.
        '''
        PLACE_OBJECT_SERVER_NAME = 'place'
        assert isinstance(observe_before_place, bool)
        rospy.loginfo(f'Received request to place object on {support_object}')
        earlier = self.failure_text()   # an earlier attempt of this goal: kept if this one cannot even start
        self.place_failure_reason = ''   # only this attempt's check counts

        if len(self.scene.get_attached_objects().keys()) == 0:
            return self.fail(self.nothing_attached_text(support_object, earlier))

        # deduce object_to_be_placed by querying which object the gripper currently has attached to its gripper
        object_to_be_placed = list(self.scene.get_attached_objects().keys())[0]
        rospy.loginfo(
            f'received request to place the object that the robot is currently holding : {object_to_be_placed}'
        )

        # TODO: find a better place for adding the static transforms, it shouldn't be done for each place
        self.add_planning_scene_objects(self.scene)

        # clear pose selector before starting to place in case some data is left over from previous runs
        self.place_pose_selector_clear_srv()
        self.clear_place_poses_markers()

        if not override_observe_before_place_dont_doit and observe_before_place:
            # optionally find free space in table: look at table, update planning scene
            self.move_arm_to_posture(self.arm_pose_with_objs_in_fov)
            # activate pick pose selector to observe table
            self.activate_pick_pose_selector_srv(True)
            rospy.sleep(5.0)  # give some time to observe
            self.activate_pick_pose_selector_srv(False)

        # in any case, add all known objects to planning scene before placing
        self.add_objs_to_planning_scene()

        action_client = self.place_action_client

        # generate plane from object surface
        if not self.support_in_scene(support_object, earlier):
            return False
        try:
            plane = obj_to_plane(support_object, self.scene)
        except (ValueError, KeyError) as e:   # gone again since the check (ValueError, or KeyError between the two
            return self.fail(self.support_lost_text(support_object, e, earlier))   # reads), or not a box

        # scale down plane to account for obj width and length
        plane = adjust_plane(plane, -0.15, -0.15)

        # publish plane as marker for visualization purposes
        self.plane_vis_pub.publish(
            make_plane_marker_msg(
                self.global_reference_frame, self.transform_points(plane, self.global_reference_frame, support_object)
            )
        )

        # generate random place poses within the plane
        object_class_tbp = separate_object_class_from_id(object_to_be_placed)[0]
        # picked by the pick node's second try: placed as an open-set object, whatever its class
        open_set = self.picked_by_open_set_fallback(object_to_be_placed)
        sampling_options = self.place_sampling_options(object_class_tbp, support_object, open_set=open_set)
        if open_set:
            sampling_options['open_set'] = True   # no resting roll of the class (gen_place_poses_from_plane)
        # drawn within ~place_max_reach; when none of them has a free footprint, drawn again within
        # ~place_max_reach_fallback (the comfortable re-pick distance is no hard limit, MTC decides the reach)
        radii = self.place_reach_radii()
        for k, radius in enumerate(radii):
            try:
                local_place_poses = gen_place_poses_from_plane(
                    self.place_action_server,
                    object_class_tbp,
                    support_object,
                    plane,
                    self.scene,
                    frame_id=support_object,
                    number_of_poses=number_of_poses,
                    min_dist=self.min_dist,
                    ignore_min_dist_list=self.ignore_min_dist_list,
                    within=self.reach_disk(support_object, radius),
                    **sampling_options,
                )
            except (ValueError, KeyError) as e:   # the support read again for its height: gone since the check
                return self.fail(self.support_lost_text(support_object, e, earlier))

            if self.place_action_server.is_preempt_requested():
                rospy.logwarn('Preemption requested. Cancelling goal.')
                action_client.cancel_goal()
                return False

            global_place_poses = self.transform_obj_list(local_place_poses, self.global_reference_frame)
            self.order_place_poses_by_reach(global_place_poses, radius)
            free = self.order_free_footprints_first(global_place_poses, object_to_be_placed, support_object)
            if free != 0 or k == len(radii) - 1:
                break
            rospy.logwarn(f'no place pose within {radius:.2f} m has a free footprint on {support_object}: drawing them '
                          f'within {radii[k + 1]:.2f} m')
        self.place_poses_pub.publish(global_place_poses)
        attached_object = self.scene.get_attached_objects([object_to_be_placed])[object_to_be_placed].object
        box_size = list(attached_object.primitives[0].dimensions)
        if open_set or object_class_tbp not in OBJECT_HEIGHTS:
            self.publish_place_box_markers(global_place_poses, box_size)

        # Keep the observed occupancy map by default so unknown objects remain
        # collision obstacles during placement.  Clearing is retained as an
        # opt-in diagnostic/workaround for deployments that explicitly need it.
        if self.clear_octomap_flag:
            self.clear_octomap('placing')

        if not self.use_mtc and not action_client.wait_for_server(
            timeout=rospy.Duration(self.moveit_action_server_timeout)
        ):
            rospy.logerr(
                f'Action server {rospy.resolve_name(PLACE_OBJECT_SERVER_NAME)} not available within '
                f'{self.moveit_action_server_timeout} s'
            )
            return False

        rospy.loginfo(f'Found {PLACE_OBJECT_SERVER_NAME} action server')

        tried = getattr(self, 'place_tried', None)
        if tried is not None:
            tried['attempts'] += 1
            tried['free'] = None if free is None else (free, len(global_place_poses.objects))
        for i in range(0, len(global_place_poses.objects), max_batch_size):
            # for 25 objs and max_batch_size of 10, "i" would be 0 in the first loop, 10 in the 2nd and 20 in the last
            if i and (open_set or object_class_tbp not in OBJECT_HEIGHTS):
                self.publish_place_box_markers(global_place_poses, box_size)
            batch_poses = self.extract_batch(global_place_poses, i, max_batch_size)
            goal = self.make_place_goal_msg(
                object_to_be_placed, support_object, batch_poses, use_path_constraints=self.use_path_constraints
            )

            # allow disentangle to happen only on first place attempt, no need to do it every time
            if not override_disentangle_dont_doit:
                # go to intermediate arm poses if needed to disentangle arm cable
                if self.disentangle_required:
                    self.go_before_place(object_to_be_placed, self.poses_to_go_before_place, plan_meanwhile=True)

            rospy.loginfo(
                f'Sending goal with batch of {len(batch_poses.objects)} poses to place, '
                f'total poses = {len(global_place_poses.objects)}, '
                f'batch {i // max_batch_size + 1}/'
                f'{(len(global_place_poses.objects) + max_batch_size - 1) // max_batch_size}, '
                f'{(i + len(batch_poses.objects)) * 100 // len(global_place_poses.objects)}% completed'
            )
            result = self.run_place_goal(goal, self.place_action_server, self.action_client_helper)
            self.finish_detour_move()   # never leave a detour motion running across goals
            if result is None:
                rospy.logerr('Failed to run the place goal')
                return False

            if self.place_action_server.is_preempt_requested():
                rospy.logwarn('Preemption requested. Cancelling goal.')
                action_client.cancel_goal()
                return False

            # rospy.loginfo(f'{PLACE_OBJECT_SERVER_NAME} is done with execution, resuĺt was = "{result}"')

            # # ------ result handling

            # # The result of the place attempt
            # MoveItErrorCodes error_code

            # # The full starting state of the robot at the start of the trajectory
            # RobotState trajectory_start

            # # The trajectory that moved group produced for execution
            # RobotTrajectory[] trajectory_stages

            # string[] trajectory_descriptions

            # # The successful place location, if any
            # PlaceLocation place_location

            # # The amount of time in seconds it took to complete the plan
            # float64 planning_time

            # ---

            # how to know if place was successful from result?
            # if result.success:
            # rospy.loginfo(f'Succesfully placed {object_to_be_placed}')
            # else:
            # rospy.logerr(f'Failed to place {object_to_be_placed}')

            # ---

            # handle moveit pick result

            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                rospy.loginfo('Successfully placed object')
                self.place_pose_selector_clear_srv()
                self.clear_place_poses_markers()
                winning_id = result.place_location.id
                self.publish_place_box_markers(global_place_poses, box_size, winning_id=winning_id)
                return True
            else:
                rospy.logerr('Place object failed')
                self.place_pose_selector_clear_srv()
                self.clear_place_poses_markers()
                print_moveit_error(result.error_code.val)
                self.note_failed_place_batch(result.error_code.val, len(batch_poses.objects), support_object)
                if self.mtc is not None and self.mtc.executed:
                    # the arm moved (maybe the gripper already opened): report instead of retrying from a changed state
                    return False

        rospy.logerr('All batches processed, but no successful placement')
        return False

    def make_constraints_msg(self):
        '''keep the end-effector link of the place group as it is now, seen from ~place_reach_frame'''
        constraints_msg = Constraints()
        constraints_msg.name = 'keep_object_upright'

        frame = self.place_reach_frame()
        link = self.robot.get_group(self.group_name).get_end_effector_link()
        now = rospy.Time.now()
        self.tf_listener.waitForTransform(frame, link, now, rospy.Duration(2.0))
        _, rot = self.tf_listener.lookupTransform(frame, link, now)

        orientation_constraint_msg = OrientationConstraint()
        orientation_constraint_msg.header.frame_id = frame
        orientation_constraint_msg.orientation.x = rot[0]
        orientation_constraint_msg.orientation.y = rot[1]
        orientation_constraint_msg.orientation.z = rot[2]
        orientation_constraint_msg.orientation.w = rot[3]
        orientation_constraint_msg.link_name = link
        orientation_constraint_msg.absolute_x_axis_tolerance = 6.28
        orientation_constraint_msg.absolute_y_axis_tolerance = 0.2
        orientation_constraint_msg.absolute_z_axis_tolerance = 6.28
        orientation_constraint_msg.parameterization = 0
        orientation_constraint_msg.weight = 1.0

        constraints_msg.orientation_constraints.append(orientation_constraint_msg)

        return constraints_msg

    def make_place_goal_msg(
        self, object_to_be_placed, support_object, place_poses_as_object_list_msg, use_path_constraints
    ):
        '''
        fill place action lib goal, see: https://github.com/ros-planning/moveit_msgs/blob/master/action/Place.action
        '''
        assert isinstance(object_to_be_placed, str)
        assert isinstance(support_object, str)

        goal = PlaceGoal()

        goal.group_name = self.group_name

        # the name of the attached object to place
        goal.attached_object_name = object_to_be_placed

        # a list of possible transformations for placing the object
        # NOTE: multiple place locations are possible to be defined, we just define 1 for now
        # ---
        place_locations = []
        frame_id = place_poses_as_object_list_msg.header.frame_id  # 'mobipick/base_link'
        # object_class = separate_object_class_from_id(object_to_be_placed)[0]
        # for obj in self.gen_place_poses(object_class, frame_id=frame_id).objects:
        for obj in place_poses_as_object_list_msg.objects:
            pose_stamped_msg = PoseStamped()
            pose_stamped_msg.header.frame_id = frame_id
            pose_stamped_msg.pose = obj.pose
            place_locations.append(self.make_place_location_msg(pose_stamped_msg, location_id=str(obj.instance_id)))

        # translation = [0.0, -0.9, 0.88] # works for simple pick n place demo
        # rotation = [-0.5, -0.5, 0.5, 0.5]
        goal.place_locations = place_locations

        # if the user prefers setting the eef pose (same as in pick) rather than
        # the location of the object, this flag should be set to true
        # bool place_eef
        goal.place_eef = False

        # the name that the support surface (e.g. table) has in the collision world
        # can be left empty if no name is available
        # string support_surface_name
        goal.support_surface_name = support_object

        # whether collisions between the gripper and the support surface should be acceptable
        # during move from pre-place to place and during retreat. Collisions when moving to the
        # pre-place location are still not allowed even if this is set to true.
        # bool allow_gripper_support_collision
        goal.allow_gripper_support_collision = False

        # Optional constraints to be imposed on every point in the motion plan
        # Constraints path_constraints
        if use_path_constraints:
            goal.path_constraints = self.make_constraints_msg()  # add orientation constraints

        # The name of the motion planner to use. If no name is specified,
        # a default motion planner will be used
        # string planner_id
        # goal.planner_id = 'RRTConnect'

        # an optional list of obstacles that we have semantic information about
        # and that can be touched/pushed/moved in the course of placing
        # string[] allowed_touch_objects
        goal.allowed_touch_objects = []

        # The maximum amount of time the motion planner is allowed to plan for
        # float64 allowed_planning_time
        goal.allowed_planning_time = self.planning_time

        # Planning options
        # PlanningOptions planning_options
        goal.planning_options = self.make_planning_options_msg()

        return goal

    def make_planning_options_msg(self):
        '''
        see: https://github.com/ros-planning/moveit_msgs/blob/master/msg/PlanningOptions.msg
        '''
        planning_options_msg = PlanningOptions()

        # The diff to consider for the planning scene (optional)
        # PlanningScene planning_scene_diff
        # planning_options_msg.planning_scene_diff =
        # NOTE: It's important to set is_diff = True, otherwise MoveIt will
        # overwrite its planning scene with this one (empty), thereby ignoring
        # collisions with e.g. the octomap
        planning_options_msg.planning_scene_diff.is_diff = True
        planning_options_msg.planning_scene_diff.robot_state.is_diff = True

        # If this flag is set to true, the action
        # returns an executable plan in the response but does not attempt execution
        # bool plan_only
        planning_options_msg.plan_only = False

        # If this flag is set to true, the action of planning &
        # executing is allowed to look around  (move sensors) if
        # it seems that not enough information is available about
        # the environment
        # bool look_around
        planning_options_msg.look_around = False

        # If this value is positive, the action of planning & executing
        # is allowed to look around for a maximum number of attempts;
        # If the value is left as 0, the default value is used, as set
        # with dynamic_reconfigure
        # int32 look_around_attempts
        planning_options_msg.look_around_attempts = 0

        # If set and if look_around is true, this value is used as
        # the maximum cost allowed for a path to be considered executable.
        # If the cost of a path is higher than this value, more sensing or
        # a new plan needed. If left as 0.0 but look_around is true, then
        # the default value set via dynamic_reconfigure is used
        # float64 max_safe_execution_cost
        planning_options_msg.max_safe_execution_cost = 0.0

        # If the plan becomes invalidated during execution, it is possible to have
        # that plan recomputed and execution restarted. This flag enables this
        # functionality
        # bool replan
        planning_options_msg.replan = False

        # The maximum number of replanning attempts
        # int32 replan_attempts
        planning_options_msg.replan_attempts = 0

        # The amount of time to wait in between replanning attempts (in seconds)
        # float64 replan_delay
        planning_options_msg.replan_delay = 2.0

        return planning_options_msg

    def make_place_location_msg(self, place_pose, allowed_touch_objects=None, location_id='1'):
        '''
        see: https://github.com/ros-planning/moveit_msgs/blob/master/msg/PlaceLocation.msg
        '''

        if allowed_touch_objects is None:
            allowed_touch_objects = []
        assert isinstance(place_pose, PoseStamped)
        assert isinstance(allowed_touch_objects, list)
        place_msg = PlaceLocation()

        # Identify the candidate so MoveIt's successful result can highlight it
        # string id
        place_msg.id = location_id

        # The internal posture of the hand for the grasp
        # positions and efforts are used
        # trajectory_msgs/JointTrajectory post_place_posture
        place_msg.post_place_posture = self.make_gripper_trajectory_msg(self.gripper_release_distance)
        # NOTE in simple pick n place demo this value is 0.1 m

        # The position of the end-effector for the grasp relative to a reference frame
        # (that is always specified elsewhere, not in this message)
        # geometry_msgs/PoseStamped place_pose
        place_msg.place_pose = place_pose

        # The estimated probability of success for this place, or some other
        # measure of how "good" it is.
        # float64 quality
        place_msg.quality = 1.0

        # The approach motion
        # GripperTranslation pre_place_approach
        # ~pre_place_approach: frame_id, axis, desired and min_dist; the default is straight down in the robot's
        # base_link, 20 cm
        place_msg.pre_place_approach = self.make_gripper_translation_from_param(
            '~pre_place_approach',
            {'frame_id': robot_frame('base_link'), 'axis': [0.0, 0.0, -1.0], 'desired': 0.2, 'min_dist': 0.1},
        )

        # The retreat motion
        # GripperTranslation post_place_retreat
        # ~post_place_retreat: the same keys; the default is 25 cm back along -x of the gripper_tcp
        place_msg.post_place_retreat = self.make_gripper_translation_from_param(
            '~post_place_retreat',
            {'frame_id': robot_frame('gripper_tcp'), 'axis': [-1.0, 0.0, 0.0], 'desired': 0.25, 'min_dist': 0.1},
        )

        # an optional list of obstacles that we have semantic information about
        # and that can be touched/pushed/moved in the course of grasping
        # string[] allowed_touch_objects
        place_msg.allowed_touch_objects = allowed_touch_objects

        return copy.deepcopy(place_msg)

    def make_gripper_trajectory_msg(self, gripper_actuation_distance):
        '''
        Set and return the gripper posture as a trajectory_msgs/JointTrajectory
        only one point is set which is the final gripper target

        Warning: Contrary to the definition of trajectory_msgs/JointTrajectory,
        the position is the gripper opening gap in meters, not the joint angle
        in radian, if MoveIt is configured with a control_msgs/GripperCommand
        controller (e.g., on Mobipick).
        '''
        trajectory = JointTrajectory()
        trajectory.joint_names = self.gripper_joint_names
        trajectory_point = JointTrajectoryPoint()
        trajectory_point.positions = gripper_positions(
            gripper_actuation_distance, self.gripper_joint_names, 'the gripper release posture (~gripper_release_distance)'
        )
        trajectory_point.effort = self.gripper_joint_efforts
        trajectory_point.time_from_start = rospy.Duration(1.0)  # NOTE in simple pick n place demo this value is 5 s
        trajectory.points.append(trajectory_point)
        return trajectory

    def make_gripper_translation_from_param(self, param_name, defaults):
        '''
        a GripperTranslation from the dictionary parameter ``param_name`` (frame_id, axis [x, y, z], desired, min_dist);
        every key missing there is taken from ``defaults``, an empty frame_id counts as missing
        '''
        given = rospy.get_param(param_name, {})
        if not isinstance(given, dict):
            raise ValueError(f'{param_name} must be a dictionary with frame_id, axis, desired and min_dist, got {given!r}')
        values = dict(defaults)
        values.update({key: value for key, value in given.items() if value not in ('', None)})
        try:
            x, y, z = (float(v) for v in values['axis'])
            desired, min_dist = float(values['desired']), float(values['min_dist'])
        except (TypeError, ValueError):
            raise ValueError(f'{param_name}: axis must be three numbers, desired and min_dist numbers (m), got {given!r}') from None
        return self.make_gripper_translation_msg(
            values['frame_id'], desired, vector_x=x, vector_y=y, vector_z=z, min_distance=min_dist
        )

    def make_gripper_translation_msg(
        self, frame_id, distance, vector_x=0.0, vector_y=0.0, vector_z=0.0, min_distance=0.1
    ):
        '''
        see: https://github.com/ros-planning/moveit_msgs/blob/master/msg/GripperTranslation.msg
        '''
        gripper_translation_msg = GripperTranslation()

        # defines a translation for the gripper, used in pickup or place tasks
        # for example for lifting an object off a table or approaching the table for placing

        # the direction of the translation
        # geometry_msgs/Vector3Stamped direction
        vs = Vector3Stamped()
        vs.header.frame_id = frame_id
        vs.vector.x = vector_x
        vs.vector.y = vector_y
        vs.vector.z = vector_z
        gripper_translation_msg.direction = vs

        # the desired translation distance
        # float32 desired_distance
        gripper_translation_msg.desired_distance = distance

        # the min distance that must be considered feasible before the
        # grasp is even attempted
        # float32 min_distance
        gripper_translation_msg.min_distance = min_distance

        return gripper_translation_msg

    def start_place_node(self):
        # wait for trigger action lib
        rospy.loginfo('ready to place objects')
        rospy.spin()
        # shutdown moveit cpp interface before exit
        # moveit_commander.roscpp_shutdown()


if __name__ == '__main__':
    rospy.init_node('place_object_node', anonymous=False)
    place = PlaceTools()
    place.start_place_node()
