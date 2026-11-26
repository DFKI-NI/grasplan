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
example on how to pick an object using grasplan and moveit
'''

import sys
import copy
import importlib
import json
import math
import re
import threading
import time
import traceback

import numpy as np
import rospy
import actionlib
import moveit_commander

from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import GripperCommandAction, GripperCommandGoal
from tf import TransformListener
import tf.transformations
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool
from pose_selector.srv import ClassQuery, PoseDelete, GetPoses
from geometry_msgs.msg import PoseStamped
from shape_msgs.msg import SolidPrimitive
from grasplan import cable_detour
from grasplan.tools.moveit_errors import motion_failure_text, print_moveit_error, tried_text
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    MoveItErrorCodes,
    PickupAction,
    PickupGoal,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, ApplyPlanningSceneRequest, GetPlanningScene, GetPlanningSceneRequest, GetPositionIK, GetPositionIKRequest
from grasplan.msg import (
    GenerateGraspsAction,
    GenerateGraspsGoal,
    GraspCandidate,
    PickObjectAction,
    PickObjectGoal,
    PickObjectResult,
)
from grasplan.srv import ViewObject
from grasplan.tools.common import objectToPick, connect_move_groups, roscpp_initialize_named, arm_joint_tag, robot_prefix, robot_frame, robot_topic, supports_in_frame, object_list_frame, padded_box_size
from grasplan.tools.scene_frames import boxes_in_robot_map, objects_in_frame, tf_matrix
from grasplan.tools.action_client_helper import ActionClientHelper
from grasplan.tools.stage_timing import TIMER, action, timed, watch_server
from grasplan.tools.gripper_envelope import fingertip_envelope, lowest_point_offset
from grasplan.tools.finger_series import closing_axis_tilt_deg
from grasplan.tools.pad_footprint import pinch_width, width_across_pads
from grasplan.tools.pad_gap import (
    box_extent_along,
    box_max_x_in_tcp,
    pad_gap,
    pad_tip_x,
    perceived_width,
    reads_open,
    regrasp_max_depth,
    theta_for_gap,
)
from grasplan.tools.topdown_grasps import (
    box_overlap_fraction,
    clamp_box_to_support,
    depth_below_support_top,
    height_above_support_top,
    lift_onto_support,
    pick_target_report,
    same_object_copy,
    topdown_grasps,
)
from grasplan.tools.backoff_rank import backoff_step_counts, order_by_backoff
from grasplan.tools.cable_rank import gate_chunks, joint_path, order_by_predicted_stretch
from grasplan import cable_shaping
from grasplan.tools import cable_path
from grasplan.grasp_scoring import (
    CYLINDER_MIN_ELONGATION,
    LOW_OBJECT_MAX_HEIGHT,
    LOW_OBJECT_MAX_TILT_DEG,
    SMALL_OBJECT_MAX_FOOTPRINT,
    STANDING_BAND_MAX_TILT_DEG,
    STANDING_BAND_MIN_TILT_DEG,
    box_height_and_footprint,
    closes_on_narrowest_side,
    complete_one_sided_box,
    in_tilt_band,
    is_compact_round,
    is_low_object,
    is_standing_elongated,
    jaw_alignment_turns,
    jaw_centring_shift,
    tilt_from_vertical_deg,
)
from grasplan.grasp_markers import delete_all_marker, funnel_step_markers
from grasplan.shape_grasp_choice import (
    AUTO,
    SIDE_MIN_HEIGHT,
    SIDE_SHORT_AXIS,
    SIDE_STANDING,
    SPHERE_TOP_MAX_HEIGHT,
    TOP_ONLY,
    choose_grasp_rule,
)
from grasplan.shape_message import features_from_message
from visualization_msgs.msg import Marker, MarkerArray

ACTION_STATES = {value: name for name, value in vars(GoalStatus).items() if name.isupper() and isinstance(value, int)}

# the name MoveIt gives the octomap inside the planning scene (planning_scene::PlanningScene::OCTOMAP_NS)
OCTOMAP_COLLISION_NAME = '<octomap>'
GRASP_VIEW_CANCELLED = 'pick was cancelled during the grasp view'   # a stop that came while the camera moved to the object


def external_grasp_ik_timeout():
    '''~external_grasp_ik_timeout (s): the compute_ik timeout per call of the open-set IK pre-filter. TRAC-IK in
    Distance mode always spends its whole timeout (then returns the solution closest to the seed), so 0.1 s x up to 2
    calls x ~46 grasps cost 3.4-5.3 s per pick (12.3 s for 66 grasps in the sim 2026-09-29).
    Default 0.1; the sim launch profile passes 0.01 (Oscar 2026-09-28)'''
    return max(0.001, float(rospy.get_param('~external_grasp_ik_timeout', 0.1)))


def pick_from_current_state():
    '''~open_set_pick_from_current_state: off by default; the sim launch profile switches it on
    (Oscar 2026-09-28)'''
    return bool(rospy.get_param('~open_set_pick_from_current_state', False))


def prefer_less_backoff_on():
    '''~open_set_prefer_less_backoff: off by default; the launch profile switches it on (PickTools.prefer_less_backoff)'''
    return bool(rospy.get_param('~open_set_prefer_less_backoff', False))


def anygrasp_default_names(prefix):
    '''Default names of the AnyGrasp pick / generate actions and of the grasp view service of the robot named prefix
    (a single robot: mobipick, as before; a second robot in the same sim: mobipick2).'''
    root = f'/{prefix}' if prefix else ''
    return {
        'grasp': f'{root}/grasp_object',
        'generate': f'{root}/generate_grasps',
        'view': f'{root}/grasp_view',
    }


MIN_STRIPPED_SIDE = 0.005   # m: a side never shrinks below this, however small the detection
ALIGN_JAW_SIDE_CLEARANCE = 0.01   # m between each open pad and a box face it is turned onto (align_jaws_to_box)
PINCH_RETRY_MAX = 2   # further grasps after a pinch verdict (~grasp_pinch_retry_max), so at most 3 closes per pick


def strip_box_padding(name, size, reported=0.0):
    """
    The open-set detector pads every side of the box it reports, so the box of the target is larger than the object
    and an open fingertip right beside the object is already inside it. Takes the padding off every side of the
    externally detected target box (each side shorter by twice the value, at least MIN_STRIPPED_SIDE) before it is
    used for the planning scene and the grasp geometry; the box centre stays. Returns the new size list.

    reported: the padding the detection message carries (DetectedObject.box_padding, 0 = none or unknown).
    ~open_set_strip_reported_padding (bool, default false, re-read per goal): take off the reported padding when the
    detection carries one. Otherwise, and for a detection without it, ~open_set_box_padding (m, default 0.0 = off,
    re-read per goal) is taken off.
    """
    padding, source = float(rospy.get_param('~open_set_box_padding', 0.0)), 'configured'
    if rospy.get_param('~open_set_strip_reported_padding', False) and reported > 0.0:
        padding, source = float(reported), 'reported by the detector'
    if padding <= 0.0:
        return list(size)
    stripped = [max(float(v) - 2.0 * padding, MIN_STRIPPED_SIDE) for v in size]
    rospy.loginfo(f'{name}: detector box padding of {padding * 100:.1f} cm ({source}) taken off every side, size '
                  f'{[round(float(v), 3) for v in size]} -> {[round(v, 3) for v in stripped]}')
    return stripped


def padding_left(reported, detected_side, stripped_side):
    '''the detector's padding per side (m) still in a box whose side went from detected_side to stripped_side'''
    return max(float(reported) - (float(detected_side) - float(stripped_side)) / 2.0, 0.0)


def no_open_set_grasp_reason(name, support, offered, clear):
    '''
    why no open-set grasp of name is left to offer: AnyGrasp gave none (offered 0), none keeps the fingertips clear of
    the support (clear 0), or none of the clear ones has an IK solution (the IK pre-filter, no collision check: the
    grasp is out of the arm's reach from where the robot stands)
    '''
    if not offered:
        return f'no open-set grasp of {name}: the grasp generator offered none'
    if not clear:
        return f'no open-set grasp of {name} keeps the fingertips clear of {support} ({offered} offered)'
    return (f'none of the {clear} open-set grasps of {name} that keep the fingertips clear of {support} has an IK '
            f'solution ({offered} offered): out of the arm\'s reach from where the robot stands')


def open_set_selector_name(name):
    '''
    the pose selector name of an open-set object asked for by its description: the open-set perception stores what it
    finds under the description in lower case with every run of other characters than a-z and 0-9 made one underscore
    ("tennis ball" -> tennis_ball, instances tennis_ball_1, ...); a name that already has that form stays as it is
    '''
    return re.sub(r'[^a-z0-9]+', '_', name.strip().lower()).strip('_') or name


class PickTools:
    def __init__(self):

        # parameters
        self.global_reference_frame = rospy.get_param('~global_reference_frame', 'map')
        self.detach_all_objects_flag = rospy.get_param('~detach_all_objects', False)
        self.arm_group_name = rospy.get_param('~arm_group_name', 'arm')
        gripper_group_name = rospy.get_param('~gripper_group_name', 'gripper')
        self.gripper_group_name = gripper_group_name
        self._fingertip_envelope = None  # lazily, see fingertip_envelope()
        arm_goal_tolerance = rospy.get_param('~arm_goal_tolerance', 0.01)
        self.planning_time = rospy.get_param('~planning_time', 20.0)
        self.pregrasp_posture_required = rospy.get_param('~pregrasp_posture_required', False)
        self.pregrasp_posture = rospy.get_param('~pregrasp_posture', 'home')
        # the config gives the tables in the robot's own map ('map'): a robot in its own scene copy of a multi-robot sim
        # adds them in its map frame (~global_reference_frame), not in the first robot's room
        self.planning_scene_boxes = boxes_in_robot_map(rospy.get_param('~planning_scene_boxes', []),
                                                       self.global_reference_frame)
        # raise the bottom of perceived object boxes that reach into a table of the planning scene (noisy depth) to its
        # top, so the object does not collide with its support, e.g. during the lift
        self.clamp_object_boxes_to_support = rospy.get_param('~clamp_object_boxes_to_support', False)
        # MoveIt's pickup plans the grasps it is given in parallel and executes the first one that
        # planned, not the best scored one; external (AnyGrasp) candidates arrive best first, so they
        # are offered in batches of this size to keep the score order (0 = all at once)
        self.external_grasp_batch_size = int(rospy.get_param('~external_grasp_batch_size', 3))
        # external (AnyGrasp) grasps: drop those whose grasp pose has no IK solution before planning (a standing
        # Pringles can: 50 grasps, 32 infeasible, ~2 min of MTC), then offer at most the best N (0 = all)
        self.external_grasp_ik_prefilter = rospy.get_param('~external_grasp_ik_prefilter', True)
        self.external_grasp_max_attempts = int(rospy.get_param('~external_grasp_max_attempts', 12))
        self.cable_gate_passing = 0  # leading grasps of the current pick predicted to pass the cable guard
        self.clear_planning_scene = rospy.get_param('~clear_planning_scene', True)
        self.clear_octomap_flag = rospy.get_param('~clear_octomap', False)
        # MoveIt's pick pipeline lets the gripper touch the target object and the support
        # surface, but never the octomap, so the voxels measured on the target itself make
        # every grasp fail at the 'approach & translate' stage. These two parameters allow
        # those contacts for the duration of a single pick.
        self.allow_octomap_contact = rospy.get_param('~allow_octomap_contact_during_pick', True)
        self.octomap_touch_links = rospy.get_param('~octomap_touch_links', [])
        self.poses_to_go_before_pick = rospy.get_param('~poses_to_go_before_pick', [])
        self.list_of_disentangle_objects = rospy.get_param('~list_of_disentangle_objects', [])
        # if true the arm is moved to a pose where objects are inside fov and pose selector is triggered
        # to accept obj pose updates
        self.perceive_object = rospy.get_param('~perceive_object', True)
        # the arm pose where the objects are inside the fov (used to move the arm to perceive objs right after)
        self.arm_pose_with_objs_in_fov = rospy.get_param('~arm_pose_with_objs_in_fov', 'observe100cm_right')
        # configure the desired grasp planner to use
        import_file = rospy.get_param('~import_file', 'grasp_planner.simple_pregrasp_planner')
        import_class = rospy.get_param('~import_class', 'SimpleGraspPlanner')
        # the AnyGrasp servers and the view service of THIS robot (/mobipick2/... for a second robot)
        any_names = anygrasp_default_names(robot_prefix())
        self.anygrasp_action_name = rospy.get_param('~anygrasp_action_name', any_names['grasp'])
        self.anygrasp_generate_action_name = rospy.get_param('~anygrasp_generate_action_name', any_names['generate'])
        self.anygrasp_handles_execution = rospy.get_param('~anygrasp_handles_execution', False)
        self.anygrasp_server_timeout = rospy.get_param('~anygrasp_server_timeout', 2.0)
        self.anygrasp_result_timeout = rospy.get_param('~anygrasp_result_timeout', 300.0)
        self.anygrasp_arm_pose = rospy.get_param('~anygrasp_arm_pose', 'anygrasp')
        # a grasplan/ViewObject service that moves the camera to a view of the object that suits AnyGrasp (e.g. the
        # whole object within the depth range); when it is missing or fails the pick fails, unless
        # ~anygrasp_named_view_fallback sends the arm to anygrasp_arm_pose instead (the old behaviour)
        self.anygrasp_view_service = rospy.get_param('~anygrasp_view_service', any_names['view'])
        self.gripper_action_name = rospy.get_param('~gripper_action_name', robot_topic('gripper_hw'))
        self.gripper_action_timeout = rospy.get_param('~gripper_action_timeout', 2.0)
        # MoveIt's pickup/place action servers live in move_group, which on the real robot runs on the
        # robot PC; connecting to it from another machine can take seconds, so the client is created
        # once at startup (a missing server at startup is fatal) and reused for every request
        self.moveit_action_startup_timeout = rospy.get_param('~moveit_action_startup_timeout', 60.0)
        self.moveit_action_server_timeout = rospy.get_param('~moveit_action_server_timeout', 10.0)
        # plan and execute the grasps with MoveIt Task Constructor (the default) instead of move_group's pickup action (false)
        self.use_mtc = rospy.get_param('~use_mtc', True)
        # TODO: include octomap

        if self.anygrasp_server_timeout < 0 or self.anygrasp_result_timeout < 0 or self.gripper_action_timeout < 0:
            raise ValueError('Action timeouts must be zero or positive')

        # to be able to transform PoseStamped later in the code
        self.tf_listener = TransformListener()

        # import grasp planner and make object out of it
        self.grasp_planner = getattr(importlib.import_module(import_file), import_class)()
        self.anygrasp_action_client = actionlib.SimpleActionClient(self.anygrasp_action_name, PickObjectAction)
        self.anygrasp_generate_action_client = actionlib.SimpleActionClient(
            self.anygrasp_generate_action_name, GenerateGraspsAction
        )
        self.gripper_action_client = actionlib.SimpleActionClient(self.gripper_action_name, GripperCommandAction)

        # service clients
        pose_selector_activate_srv_name = rospy.get_param('~pose_selector_activate_srv_name', '/pose_selector_activate')
        pose_selector_class_query_srv_name = rospy.get_param(
            '~pose_selector_class_query_srv_name', '/pose_selector_class_query'
        )
        pose_selector_get_all_poses_srv_name = rospy.get_param(
            '~pose_selector_get_all_poses_srv_name', '/pose_selector_get_all'
        )
        pose_selector_delete_srv_name = rospy.get_param('~pose_selector_delete_srv_name', '/pose_selector_delete')
        rospy.loginfo(
            f'waiting for pose selector services: {pose_selector_activate_srv_name},'
            f' {pose_selector_class_query_srv_name}, {pose_selector_get_all_poses_srv_name},'
            f' {pose_selector_delete_srv_name}'
        )
        # if wait_for_service fails, it will throw a
        # rospy.exceptions.ROSException, and the node will exit (as long as
        # this happens before roscpp_initialize_named()).
        rospy.wait_for_service(pose_selector_activate_srv_name, 30.0)
        rospy.wait_for_service(pose_selector_class_query_srv_name, 30.0)
        rospy.wait_for_service(pose_selector_get_all_poses_srv_name, 30.0)
        rospy.wait_for_service(pose_selector_delete_srv_name, 30.0)
        self.activate_pose_selector_srv = rospy.ServiceProxy(pose_selector_activate_srv_name, SetBool)
        self.pose_selector_class_query_srv = rospy.ServiceProxy(pose_selector_class_query_srv_name, ClassQuery)
        self.pose_selector_get_all_poses_srv = rospy.ServiceProxy(pose_selector_get_all_poses_srv_name, GetPoses)
        self.pose_selector_delete_srv = rospy.ServiceProxy(pose_selector_delete_srv_name, PoseDelete)
        rospy.loginfo('found pose selector services')

        try:
            rospy.loginfo('waiting for move_group action server')
            roscpp_initialize_named(sys.argv)
            self.robot = moveit_commander.RobotCommander()
            connect_move_groups(
                self.robot, {'arm', self.arm_group_name, gripper_group_name}, self.moveit_action_startup_timeout
            )
            self.gripper = getattr(self.robot, gripper_group_name)
            self.robot.arm.set_planning_time(self.planning_time)
            self.robot.arm.set_goal_tolerance(arm_goal_tolerance)
            self.scene = moveit_commander.PlanningSceneInterface()
            self.get_planning_scene_srv = rospy.ServiceProxy('get_planning_scene', GetPlanningScene)
            rospy.loginfo('found move_group action server')
        except RuntimeError:
            # roscpp_initialize_named overwrites the signal handler,
            # so if a RuntimeError occurs here, we have to manually call
            # signal_shutdown() in order for the node to properly exit.
            rospy.logfatal(
                'grasplan pick server could not connect to Moveit in time, exiting! \n' + traceback.format_exc()
            )
            rospy.signal_shutdown('fatal error')
            sys.exit(1)

        self.mtc = None
        if self.use_mtc:
            from grasplan.mtc_pick_place import MtcPickPlace

            self.mtc = MtcPickPlace(
                self.arm_group_name,
                self.robot.arm.get_end_effector_link(),
                self.robot.get_link_names(group=gripper_group_name),
                self.robot.get_planning_frame(),
                lambda: self.pick_action_server.is_preempt_requested(),
            )
            self.mtc.named_pose_q = self.robot.arm.get_named_target_values
            self.mtc.transport_arm = self.robot.arm
            rospy.loginfo('pick: grasps are planned and executed with MoveIt Task Constructor')
        self.pickup_action_client = actionlib.SimpleActionClient('pickup', PickupAction)
        if not self.use_mtc:
            rospy.loginfo(f'waiting for {rospy.resolve_name("pickup")} action server')
            if not self.pickup_action_client.wait_for_server(rospy.Duration(self.moveit_action_startup_timeout)):
                rospy.logfatal(
                    f'MoveIt action server {rospy.resolve_name("pickup")} not found within '
                    f'{self.moveit_action_startup_timeout} s, grasplan pick server exiting!'
                )
                rospy.signal_shutdown('fatal error')
                sys.exit(1)
            rospy.loginfo(f'found {rospy.resolve_name("pickup")} action server')

        self.add_custom_boxes_to_ps(self.planning_scene_boxes)

        # to publish object pose for debugging purposes
        self.obj_pose_pub = rospy.Publisher('~obj_pose', PoseStamped, queue_size=1)

        # publishers
        self.event_out_pub = rospy.Publisher('~event_out', String, queue_size=1)
        self.planning_scene_pub = rospy.Publisher('planning_scene', PlanningScene, queue_size=1)
        self.trigger_perception_pub = rospy.Publisher(
            rospy.get_param('~perception_trigger_topic', '/object_recognition/event_in'), String, queue_size=1
        )
        self.pick_grasps_marker_array_pub = rospy.Publisher(
            rospy.get_param('~grasps_marker_topic', '/gripper'), MarkerArray, queue_size=1
        )
        self.pose_selector_objects_marker_array_pub = rospy.Publisher(
            rospy.get_param('~pose_selector_marker_topic', '/pose_selector_objects'), MarkerArray, queue_size=1
        )

        # subscribers
        self.grasp_type = 'side_grasp'  # only used for simple_pregrasp_planner at the moment
        rospy.Subscriber('~grasp_type', String, self.graspTypeCB)

        # offer action lib server
        self.motion_lock = threading.Lock()   # a pick and a push share the planner and the arm: one at a time
        self.pick_action_server = actionlib.SimpleActionServer(
            'pick_object', PickObjectAction, self.pick_goal, False
        )
        # prepare fallback option because moveit pickup action server ignores preemption requests
        # create joint controller cancellers for both arm and gripper
        ns = rospy.get_namespace().strip('/')  # programatically get robot namespace
        self.action_client_helper = ActionClientHelper(ns, self.pick_action_server, controller_names=['arm', 'gripper'])
        watch_server(self.pick_action_server)
        self.pick_action_server.start()

        # pushing an object aside (its own action; refused unless ~push_aside_enabled is on): same planner and scene
        self.push_server = None
        try:
            from grasplan.push_aside.server import PushObjectServer

            self.push_server = PushObjectServer(self)
        except Exception as e:  # noqa: BLE001 - the pick works without it
            rospy.logwarn(f'push object server not started: {e}')

        rospy.loginfo('pick node ready!')

    def pick_goal(self, goal):
        if not self.motion_lock.acquire(False):
            self.pick_action_server.set_aborted(PickObjectResult(success=False), 'pick refused: a push runs')
            return
        try:
            self.pick_obj_action_callback(goal)
        finally:
            self.motion_lock.release()

    @action('pick', lambda goal: goal.object_name)
    def pick_obj_action_callback(self, goal):
        # Explicitly check for preemption at the start
        if self.pick_action_server.is_preempt_requested():
            rospy.logwarn("Preemption requested at the start of the goal. Aborting goal...")
            self.pick_action_server.set_preempted()
            return

        self.pick_failure_reason = ''   # why a check before MTC stopped the pick
        self.retract_failure = ''   # set by retract_after_failure when the arm could not go back
        if self.mtc is not None:
            self.mtc.failure_reason, self.mtc.executed = '', False  # nothing left over from the previous goal
            # goal-scoped: set by the MTC executor when a motion of the pick itself starts, never reset by a pickup
            self.mtc.pick_stage_executed = False
            self.pick_goal_token = getattr(self, 'pick_goal_token', 0) + 1   # names this goal in the MTC record
            self.mtc.pick_goal_token = self.pick_goal_token
            self.mtc.planning_exhausted, self.mtc.planning_breakdown = None, ''
        self.pick_note = ''   # what a successful pick did not do (the single plan's end move), for the status text
        self.dropped_copies = []   # entries ~drop_unknown_copy_of_target left out of this goal's planning scene
        self.in_open_set_fallback = False   # the second try of a known object with the open-set grasp finder runs
        self.open_set_fallback_done = False   # at most one second try per goal
        self.stored_grasp_count = 0   # the stored grasps this goal's closed-set pick offered (for that try's text)
        self.pick_target_name = ''   # the instance this goal's pick resolved (soup -> soup_1)

        # Unknown objects are sent directly to the open-set pipeline. A known object's result is final, including a
        # failed Grasplan attempt, unless ~known_pick_open_set_fallback gives it one second try (see there).
        if self.grasp_planner.supports_object(goal.object_name):
            started = time.time()
            success = self.pick_object(
                goal.object_name, goal.support_surface_name, self.grasp_type, goal.ignore_object_list
            )
            second = self.known_pick_open_set_fallback(goal, success, time.time() - started)
            if second is not None:
                success, status_text, preempted = second
                if preempted:
                    rospy.logwarn(status_text)
                    self.pick_action_server.set_preempted(PickObjectResult(success=False), status_text)
                    return
            self.transport_after_pick(success)
            if second is None:
                status_text = 'Grasplan pick succeeded' if success else 'Grasplan pick failed'
            if success and getattr(self, 'pick_note', ''):
                status_text += f'; {self.pick_note}'
            for name in getattr(self, 'dropped_copies', []) if success else []:
                status_text += f'; a second entry {name} at the same place was left out of the obstacle map for this pick'
            if second is None and not success and self.failure_text():
                status_text += f': {self.failure_text()}'
            preempted = False
        else:
            if self.anygrasp_handles_execution:
                success, status_text, preempted = self.pick_unknown_object_with_anygrasp(goal)
            else:
                success, status_text, preempted = self.pick_unknown_object_with_grasplan(goal)

        if preempted:
            rospy.logwarn(status_text)
            self.pick_action_server.set_preempted(PickObjectResult(success=False), status_text)
            return

        if self.pick_action_server.is_preempt_requested():
            rospy.logwarn("Preemption requested during pick goal processing.")
            self.pick_action_server.set_preempted()
            return

        # Handle the goal result
        if success:
            rospy.loginfo("Pick goal completed successfully.")
            self.pick_action_server.set_succeeded(PickObjectResult(success=True), status_text)
        else:
            rospy.logwarn("Pick goal failed to complete: %s", status_text)
            self.pick_action_server.set_aborted(PickObjectResult(success=False), status_text)

    def transport_after_pick(self, success):
        '''
        (~plan_transport_during_pick, careful, off in code) after a successful closed-set pick: the move to the
        transport pose that was planned while the pick executed (mtc_pick_place.TransportMove.finish); MTC usually ran
        it already during the gripper check after the lift (MtcPickPlace.lift_check), then only its result is reported
        here. A failed move only goes into the status text, the pick stays successful, and the caller's own transport
        move then runs as before. Never after a failed or cancelled pick: a plan made meanwhile and not run is dropped.
        '''
        mtc = getattr(self, 'mtc', None)
        move = getattr(mtc, 'transport_move', None)
        done = getattr(mtc, 'transport_done', None)   # the move already ran during the check after the lift
        if move is None and done is None:
            return
        mtc.transport_move, mtc.transport_done = None, None
        if not success or (done is None and self.pick_action_server.is_preempt_requested()):
            if move is not None:
                move.cancel()   # a planning still waiting for the attach ends now, so the next pick can plan
            return
        if done is None:
            mtc.update_cable_guard()
            done = move.finish(self.robot.arm, mtc.cable_guard)
        moved, how = done
        if moved:
            rospy.loginfo(f'transport during pick: {how}')
            return
        self.pick_note = f'{self.pick_note}; {how}' if getattr(self, 'pick_note', '') else how
        rospy.logwarn(f'transport during pick: picked, but {how}')

    def open_set_fallback_refusal(self, success):
        '''
        why a known object's failed pick gets no second try with the open-set grasp finder, '' when it gets one
        (~known_pick_open_set_fallback, careful, off in code): only a pick whose stored grasps were all refused in
        planning (MTC ended at "none of the N grasps could be planned") before any pick stage of this goal ran, with
        nothing in the gripper, no cancel and no check before MTC that stopped it
        '''
        mtc = getattr(self, 'mtc', None)
        if success:
            return 'the pick succeeded'
        if getattr(self, 'open_set_fallback_done', False):
            return 'this goal already had its second try'
        if mtc is None:
            return 'no MTC (the second try needs its planning result)'
        if getattr(self, 'anygrasp_handles_execution', False):
            return '~anygrasp_handles_execution is on (the open-set path does not execute through grasplan)'
        record = getattr(mtc, 'planning_exhausted', None)
        if not record or record[2] <= 0:
            return 'the pick did not end with every stored grasp refused in planning'
        if record[0] != getattr(self, 'pick_goal_token', None) or record[1] != getattr(self, 'pick_target_name', ''):
            return f'the last planning record is not of this goal and target ({record[1]})'
        if getattr(mtc, 'pick_stage_executed', False):
            return 'a pick stage of this goal ran (arm or gripper)'
        if getattr(self, 'pick_failure_reason', ''):
            return f'a check before MTC stopped the pick ({self.pick_failure_reason})'
        if getattr(self, 'retract_failure', ''):
            return 'the arm could not go back after the failure'
        if self.pick_action_server.is_preempt_requested() or rospy.is_shutdown():
            return 'the pick was cancelled'
        if self.scene.get_attached_objects():
            return 'an object is attached to the gripper'
        return ''

    def known_pick_open_set_fallback(self, goal, success, first_seconds):
        '''
        ~known_pick_open_set_fallback (careful, default off, read per goal): a known object whose stored grasps were
        all refused in planning (open_set_fallback_refusal) gets ONE second try in the same goal with the open-set path
        (pick_unknown_object_with_grasplan: the grasp view, the open-set grasp finder for its name, the measured box as
        the planning object). Returns None when no second try ran (the caller keeps its text), else (success, status
        text naming both attempts, preempted).
        '''
        if not rospy.get_param('~known_pick_open_set_fallback', False):
            return None
        # the instance the first attempt resolved ("soup" -> soup_1): view, known-target goal, gate and text use it
        name = getattr(self, 'pick_target_name', '') or goal.object_name
        why_not = self.open_set_fallback_refusal(success)
        if not why_not and not self.known_target_generate_client().wait_for_server(
                rospy.Duration(self.anygrasp_server_timeout)):
            why_not = (f'the grasp server offers no known-target action ({self.known_target_generate_action_name()} is '
                       'not available)')
        if why_not:
            if not success:
                rospy.loginfo(f'second try of {name} with the grasp finder for unknown objects not offered: {why_not}')
            return None
        mtc = self.mtc
        stored = getattr(self, 'stored_grasp_count', 0) or mtc.planning_exhausted[2]
        breakdown = getattr(mtc, 'planning_breakdown', '')
        first = f'all {stored} stored grasps of {name} were refused' + (f' ({breakdown})' if breakdown else '')
        rospy.logwarn(f'{first} in {first_seconds:.1f} s: second try with the grasp finder for unknown objects '
                      '(~known_pick_open_set_fallback)')
        # only the second try's own reasons count from here; the first attempt's text is kept in `first`
        self.pick_failure_reason, self.retract_failure, mtc.failure_reason = '', '', ''
        self.pick_note, self.dropped_copies = '', []
        mtc.transport_move, mtc.transport_done = None, None
        self.open_set_fallback_done, self.in_open_set_fallback = True, True
        started = time.time()
        try:
            second_goal = copy.deepcopy(goal)
            second_goal.object_name = name
            success, message, preempted = self.pick_unknown_object_with_grasplan(second_goal)
        finally:
            self.in_open_set_fallback = False
        rospy.loginfo(f'second try of {name} with the grasp finder for unknown objects: '
                      f'{"held" if success else "failed"} after {time.time() - started:.1f} s '
                      f'(first attempt {first_seconds:.1f} s)')
        if preempted:
            return False, message, True
        if success:
            return True, (f'Grasplan pick succeeded with the grasp finder for unknown objects after {first}'), False
        return False, (f'Grasplan pick failed: {first}; the second try with the grasp finder for unknown objects '
                       f'failed too: {message}'), False

    def known_target_generate_action_name(self):
        '''the grasp server's known-target action (~anygrasp_generate_known_action_name, default the generate action's
        name + "_known_target"): a GenerateGrasps goal there targets exactly that pose selector entry, fails closed
        when it is missing and leaves it as it is'''
        return rospy.get_param('~anygrasp_generate_known_action_name',
                               f'{self.anygrasp_generate_action_name}_known_target')

    def known_target_generate_client(self):
        '''the client of the known-target action, made at its first use (only with ~known_pick_open_set_fallback on)'''
        name = self.known_target_generate_action_name()
        client = getattr(self, 'known_target_client', None)
        if client is None or getattr(self, 'known_target_client_name', '') != name:
            client = actionlib.SimpleActionClient(name, GenerateGraspsAction)
            self.known_target_client, self.known_target_client_name = client, name
        return client

    def second_try_stop(self, when):
        '''(success, text, preempted) when the second try must not move on: rechecked right before its view move and
        before its generate goal (a cancel, a shutdown or an attached object since the first attempt); None to go on'''
        if self.pick_action_server.is_preempt_requested() or rospy.is_shutdown():
            return False, f'the pick was cancelled {when} of the second try with the grasp finder for unknown objects', True
        held = self.scene.get_attached_objects()
        if held:
            return False, (f'the second try with the grasp finder for unknown objects stopped {when}: the gripper '
                           f'holds {", ".join(sorted(held))}'), False
        return None

    def known_target_gate(self, name, detected):
        '''
        the second try (~known_pick_open_set_fallback) picks the grasp finder's object only when all 8 corners of its
        measured box, expressed in the frame of the pose selector box of name, lie inside that box grown by
        ~known_pick_fallback_target_margin (m, default 0.03) per side: a bounded check of position and extent (a mask
        that leaked onto a neighbour, the klt wall or the table makes the box spill out), not an identity proof (an
        object wholly inside that volume passes; and a box measured around part of the object can still spill out: a
        conservative refusal on the measured box, not on its points). Returns '' when it passes, else why not (also
        when the entry or the transform is missing). Logs how far the measured box reaches beyond the known one per
        axis, its size, yaw, padding, point count and depth completion, pass or refuse.
        '''
        margin = float(rospy.get_param('~known_pick_fallback_target_margin', 0.03))
        target = objectToPick(name)
        try:
            resp = self.pose_selector_get_all_poses_srv()
        except rospy.ServiceException as error:
            return f'the second try could not check the grasp finder\'s object against {name}: pose selector: {error}'
        entry = None
        for o in resp.poses.objects:
            if f'{o.class_id}_{o.instance_id}' == target.get_object_class_and_id_as_string():
                entry = o
        if entry is None:
            return f'the second try could not check the grasp finder\'s object: {name} is no longer in the pose selector'
        entry_frame = object_list_frame(resp.poses, self.global_reference_frame)
        detected_frame = detected.header.frame_id or self.global_reference_frame
        if detected_frame == entry_frame:
            matrix = np.eye(4)
        else:
            matrix = self.frame_matrix(entry_frame, detected_frame)
            if matrix is None:
                return (f'the second try could not check the grasp finder\'s object against {name}: no transform from '
                        f'{detected_frame} to {entry_frame}')
        sizes = [detected.size.x, detected.size.y, detected.size.z, entry.size.x, entry.size.y, entry.size.z]
        if not all(math.isfinite(v) and v > 0.0 for v in sizes):
            return f'the second try could not check the grasp finder\'s object against {name}: a box has no valid size'

        def rotation_of(q):
            if not any((q.x, q.y, q.z, q.w)):
                return np.eye(3)
            return tf.transformations.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
        signs = np.array([[sx, sy, sz] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for sz in (-1.0, 1.0)])
        c = detected.pose.position
        measured_half = np.array([detected.size.x, detected.size.y, detected.size.z]) / 2.0
        corners = np.array([c.x, c.y, c.z]) + (signs * measured_half).dot(rotation_of(detected.pose.orientation).T)
        corners = np.hstack([corners, np.ones((8, 1))]).dot(np.asarray(matrix, dtype=float).T)[:, :3]
        e = entry.pose.position
        local = (corners - np.array([e.x, e.y, e.z])).dot(rotation_of(entry.pose.orientation))
        known_half = np.array([entry.size.x, entry.size.y, entry.size.z]) / 2.0
        spill = np.abs(local).max(axis=0) - known_half   # per axis of the known box: > 0 reaches beyond it
        centre = corners.mean(axis=0) - np.array([e.x, e.y, e.z])
        inside = bool(np.all(spill <= margin))
        q = detected.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        shape = getattr(detected, 'shape', None)
        points = shape.points if shape is not None and shape.valid else 'unknown'
        completed = ('unknown' if shape is None or not shape.valid
                     else ('no' if shape.height_reliable else 'yes (height from completed depth)'))
        rospy.loginfo(f'second try: the grasp finder\'s object reaches {spill[0] * 1000:.0f} / {spill[1] * 1000:.0f} / '
                      f'{spill[2] * 1000:.0f} mm beyond the box of {name} along its x / y / z (allowed {margin * 1000:.0f}'
                      f' mm; centre {np.linalg.norm(centre) * 100:.1f} cm away; measured box {detected.size.x * 1000:.0f} x '
                      f'{detected.size.y * 1000:.0f} x {detected.size.z * 1000:.0f} mm, yaw {yaw:.0f} deg, padding '
                      f'{getattr(detected, "box_padding", 0.0) * 1000:.0f} mm, {points} points, depth completed: '
                      f'{completed}): {"inside" if inside else "outside"}')
        if inside:
            return ''
        return (f'the grasp finder\'s object reaches {spill.max() * 100:.1f} cm beyond where {name} was detected, more than '
                f'its box grown by {margin * 100:.0f} cm: not picked (it may be a neighbour, or the object merged with one)')

    def note_held_mode(self, name):
        '''
        ~known_pick_open_set_fallback only (flag off: no parameter write or delete at all): the held object's mode for
        the place and insert nodes, kept with the attached object, not with the goal. An attachment made by the second
        try writes its name to ~open_set_fallback_held (namespace-resolved, next to the grasp catalog the place node
        reads), so place and insert handle it as an open-set object (measured height, no untangle detour); a pick that
        attaches an object the normal way clears it. The place and insert nodes clear it when they let go.
        '''
        if not rospy.get_param('~known_pick_open_set_fallback', False):
            return
        if getattr(self, 'in_open_set_fallback', False):
            rospy.set_param('~open_set_fallback_held', name)
            rospy.loginfo(f'{name} was picked by the second try: place and insert handle it as an open-set object')
        elif rospy.has_param('~open_set_fallback_held'):
            rospy.delete_param('~open_set_fallback_held')

    def pick_unknown_object_with_anygrasp(self, goal):
        object_name = goal.object_name
        rospy.loginfo(
            'object %r is not known by %s; trying AnyGrasp action server %s',
            object_name,
            type(self.grasp_planner).__name__,
            rospy.resolve_name(self.anygrasp_action_name),
        )

        grasplan_action_name = rospy.resolve_name('pick_object')
        anygrasp_action_name = rospy.resolve_name(self.anygrasp_action_name)
        if anygrasp_action_name == grasplan_action_name:
            message = f'AnyGrasp fallback action {anygrasp_action_name} resolves to the Grasplan action itself'
            rospy.logerr(message)
            return False, message, False

        if not self.anygrasp_action_client.wait_for_server(rospy.Duration(self.anygrasp_server_timeout)):
            message = (
                f'object {object_name!r} is not known by Grasplan and AnyGrasp action server '
                f'{anygrasp_action_name} is unavailable'
            )
            rospy.logerr(message)
            return False, message, False

        viewed, message = self.move_to_anygrasp_view(object_name)
        if self.stopped_during_grasp_view():
            return False, GRASP_VIEW_CANCELLED, True
        if not viewed:
            rospy.logerr(message)
            return False, message, False

        anygrasp_goal = PickObjectGoal()
        anygrasp_goal.object_name = object_name
        anygrasp_goal.support_surface_name = goal.support_surface_name
        anygrasp_goal.ignore_object_list = list(goal.ignore_object_list)
        self.anygrasp_action_client.send_goal(anygrasp_goal)

        deadline = None
        if self.anygrasp_result_timeout > 0:
            deadline = time.monotonic() + self.anygrasp_result_timeout

        while not rospy.is_shutdown():
            if self.pick_action_server.is_preempt_requested():
                self.anygrasp_action_client.cancel_goal()
                return False, 'AnyGrasp fallback was cancelled', True
            if self.anygrasp_action_client.wait_for_result(rospy.Duration(0.1)):
                break
            if deadline is not None and time.monotonic() >= deadline:
                self.anygrasp_action_client.cancel_goal()
                message = f'timed out waiting for AnyGrasp after {self.anygrasp_result_timeout:.1f} seconds'
                rospy.logerr(message)
                self.open_gripper()
                return False, message, False
        else:
            self.anygrasp_action_client.cancel_goal()
            return False, 'ROS shutdown while waiting for AnyGrasp', True

        state = self.anygrasp_action_client.get_state()
        result = self.anygrasp_action_client.get_result()
        server_text = self.anygrasp_action_client.get_goal_status_text() or 'no status text'
        success = state == GoalStatus.SUCCEEDED and result is not None and result.success
        if success:
            message = f'AnyGrasp succeeded: {server_text}'
            rospy.loginfo(message)
            return True, message, False

        message = (
            f'AnyGrasp failed with action state {ACTION_STATES.get(state, str(state))}, '
            f'result.success={getattr(result, "success", None)}: '
            f'{server_text}'
        )
        rospy.logerr(message)
        self.open_gripper()
        return False, message, False

    def pick_unknown_object_with_grasplan(self, goal):
        object_name = goal.object_name
        second_try = getattr(self, 'in_open_set_fallback', False)
        # the second try of a known object asks the server's known-target action (same message, its own name)
        client = self.known_target_generate_client() if second_try else self.anygrasp_generate_action_client
        action_name = rospy.resolve_name(self.known_target_generate_action_name() if second_try
                                         else self.anygrasp_generate_action_name)
        rospy.loginfo(
            'object %r is %s; requesting candidates from %s for Grasplan execution',
            object_name,
            'known, second try after its stored grasps' if second_try
            else f'not known by {type(self.grasp_planner).__name__}',
            action_name,
        )
        if rospy.get_param('~open_set_topdown_test_only', False):  # testing the fallback: skip AnyGrasp, read per pick
            return self.pick_topdown_without_anygrasp(goal, 'AnyGrasp skipped (~open_set_topdown_test_only)')
        if not client.wait_for_server(rospy.Duration(self.anygrasp_server_timeout)):
            message = f'AnyGrasp generate action server {action_name} is unavailable'
            rospy.logerr(message)
            return False, message, False

        if second_try:
            stop = self.second_try_stop('before the grasp view')
            if stop is not None:
                return stop
        viewed, message = self.move_to_anygrasp_view(object_name)
        if self.stopped_during_grasp_view():
            return False, GRASP_VIEW_CANCELLED, True
        if not viewed:
            rospy.logerr(message)
            return False, message, False

        generate_goal = GenerateGraspsGoal(object_name=object_name)
        if second_try:
            stop = self.second_try_stop('before the grasp finder was asked')
            if stop is not None:
                return stop
        TIMER.open('anygrasp')   # closed after the wait, or with the action on an early return
        client.send_goal(generate_goal)
        deadline = None
        if self.anygrasp_result_timeout > 0:
            deadline = time.monotonic() + self.anygrasp_result_timeout

        while not rospy.is_shutdown():
            if self.pick_action_server.is_preempt_requested():
                client.cancel_goal()
                return False, 'AnyGrasp generation was cancelled', True
            if client.wait_for_result(rospy.Duration(0.1)):
                break
            if deadline is not None and time.monotonic() >= deadline:
                client.cancel_goal()
                message = f'timed out waiting for AnyGrasp after {self.anygrasp_result_timeout:.1f} seconds'
                rospy.logerr(message)
                return False, message, False
        else:
            client.cancel_goal()
            return False, 'ROS shutdown while waiting for AnyGrasp', True
        TIMER.close()

        state = client.get_state()
        result = client.get_result()
        server_text = client.get_goal_status_text() or 'no status text'
        if state != GoalStatus.SUCCEEDED or result is None or not result.success:
            message = (
                f'AnyGrasp generation failed with action state {ACTION_STATES.get(state, str(state))}, '
                f'result.success={getattr(result, "success", None)}: {server_text}'
            )
            rospy.logerr(message)
            return self.pick_topdown_without_anygrasp(goal, message)

        detection = result.detection
        if not detection.object.class_id or not detection.grasps:
            message = 'AnyGrasp returned an incomplete detection'
            rospy.logerr(message)
            return self.pick_topdown_without_anygrasp(goal, message)
        anchored_object_name = f'{detection.object.class_id}_{detection.object.instance_id}'
        if second_try:
            refused = self.known_target_gate(object_name, detection.object)
            if refused:
                rospy.logerr(refused)
                return False, refused, False
        success = self.pick_object(
            anchored_object_name,
            goal.support_surface_name,
            self.grasp_type,
            goal.ignore_object_list,
            external_grasp_candidates=detection.grasps,
            external_reference_frame=detection.object.header.frame_id,
            external_object=detection.object,
            perceive_object=False,
        )
        message = (
            f'Grasplan picked open-set object {anchored_object_name}'
            if success
            else f'Grasplan failed to pick open-set object {anchored_object_name}'
        )
        if not success and self.failure_text():
            message += f': {self.failure_text()}'
        return success, message, False

    def pick_topdown_without_anygrasp(self, goal, anygrasp_message):
        '''
        AnyGrasp gave no grasp at all: with ~open_set_topdown_fallback, pick the object with the top-down fallback
        from its pose selector box (the perception committed it there); returns (success, message, preempted)
        '''
        if not rospy.get_param('~open_set_topdown_fallback', False):
            return False, anygrasp_message, False
        selector_name = open_set_selector_name(goal.object_name)
        rospy.logwarn(f'{anygrasp_message}; trying the top-down fallback from the pose selector box of '
                      f'{selector_name}' + (f' ({goal.object_name!r})' if selector_name != goal.object_name else ''))
        success = self.pick_object(
            selector_name,
            goal.support_surface_name,
            self.grasp_type,
            goal.ignore_object_list,
            external_grasp_candidates=[],
            perceive_object=False,
        )
        if success:
            return True, f'Grasplan picked open-set object {goal.object_name} with the top-down fallback', False
        message = f'{anygrasp_message}; the top-down fallback failed too'
        if self.failure_text():
            message += f': {self.failure_text()}'
        return False, message, False

    def graspTypeCB(self, msg):
        self.grasp_type = msg.data

    def scene_objects(self, names=None):
        '''
        The planning scene's world objects, expressed in ~global_reference_frame: move_group returns them in its model
        frame (map), a robot in its own scene copy works in its own map frame (robot2/map), and the support and height
        checks compare frames (see grasplan.tools.scene_frames). With one robot nothing changes.
        '''
        objects = self.scene.get_objects(names) if names is not None else self.scene.get_objects()
        return objects_in_frame(objects, getattr(self, 'global_reference_frame', ''), self.frame_matrix)

    def frame_matrix(self, target, source):
        '''4x4 matrix that maps points of source into target from tf, None if tf does not know it'''
        try:
            self.tf_listener.waitForTransform(target, source, rospy.Time(0), rospy.Duration(0.5))
            return tf_matrix(*self.tf_listener.lookupTransform(target, source, rospy.Time(0)))
        except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as error:
            rospy.logwarn(f'planning scene objects: no transform from {source} to {target}, kept in {source}: {error}')
            return None

    def transform_pose(self, pose, target_reference_frame):
        '''
        transform a pose from any rerence frame into the target reference frame
        '''
        self.tf_listener.getLatestCommonTime(target_reference_frame, pose.header.frame_id)
        return self.tf_listener.transformPose(target_reference_frame, pose)

    @timed('scene')
    def make_object_pose_and_add_objs_to_planning_scene(
        self, object_to_pick, ignore_object_list=[], external_object=None
    ):
        '''
        ignore_object_list: if an object is inside another one, you can add it to the ignore_object_list and it will
                            not be added to the planning scene, but it will rather be removed from the planning scene
        external_object: grasplan/DetectedObject of the target as perceived by the open-set pipeline that produced
                         the grasp candidates. Its box is added to the planning scene as-is (same perception, same
                         frame, orientation kept) instead of the pose selector copy, so the pick does not depend on
                         the pose selector round trip; every other pose selector object is still added as obstacle.
        '''
        assert isinstance(object_to_pick, objectToPick)
        external_object_name = None
        if external_object is not None:
            external_object_name = f'{external_object.class_id}_{external_object.instance_id}'
        else:
            # query pose selector
            resp = self.pose_selector_class_query_srv(object_to_pick.obj_class)
            if len(resp.poses) == 0:
                self.fail(
                    f'cannot pick {object_to_pick.get_object_class_and_id_as_string()}: no {object_to_pick.obj_class} '
                    'is in the pose selector (it was not perceived, or perceived with low confidence so its pose was '
                    'not committed); perceive it with high confidence first'
                )
                return None, None, None
        # at least one object of the same class as the object we want to pick was perceived, continue
        object_to_pick_id = object_to_pick.id
        object_to_pick_pose = None
        object_to_pick_bounding_box = None
        object_found = False
        # query pose selector
        resp = self.pose_selector_get_all_poses_srv()
        perceived = {f'{o.class_id}_{o.instance_id}' for o in resp.poses.objects} | {external_object_name}
        # the objects left from the last goal are no supports (they are replaced or removed after the adds)
        supports = (self.support_boxes(exclude=perceived | getattr(self, 'scene_before_refresh', set()))
                    if self.clamp_object_boxes_to_support else [])
        target = None   # (pose, size) of the verified open-set target: perceived boxes overlapping it are left out
        copies = self.unknown_copies_of_target(object_to_pick, resp) if external_object is None else {}
        self.target_padding_left = 0.0   # the detector's padding per side still in the target's box
        if external_object is not None:
            target_pose = PoseStamped()
            target_pose.header.frame_id = external_object.header.frame_id or self.global_reference_frame
            target_pose.pose = copy.deepcopy(external_object.pose)
            target_size = [external_object.size.x, external_object.size.y, external_object.size.z]
            detected_side = target_size[0]
            target_size = strip_box_padding(external_object_name, target_size, external_object.box_padding)
            self.target_padding_left = padding_left(external_object.box_padding, detected_side, target_size[0])
            self.complete_one_sided_box(external_object_name, target_pose, target_size)
            target = (target_pose, target_size)
        if len(resp.poses.objects) > 0:
            for pose_selector_object in resp.poses.objects:
                # object name
                object_name = pose_selector_object.class_id + '_' + str(pose_selector_object.instance_id)
                is_target = False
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
                if object_to_pick.any_obj_id and object_to_pick.obj_class == pose_selector_object.class_id:
                    object_to_pick_pose = copy.deepcopy(pose_stamped_msg)
                    object_to_pick_bounding_box = copy.deepcopy(object_bounding_box)
                    object_to_pick_id = copy.deepcopy(pose_selector_object.instance_id)
                    object_found = is_target = True
                    rospy.loginfo(
                        f'found an instance of the object class you want to pick in pose selector: {object_name}'
                    )
                elif object_to_pick.get_object_class_and_id_as_string() == object_name:
                    object_to_pick_pose = copy.deepcopy(pose_stamped_msg)
                    object_to_pick_bounding_box = copy.deepcopy(object_bounding_box)
                    object_to_pick_id = copy.deepcopy(pose_selector_object.instance_id)
                    object_found = is_target = True
                    rospy.loginfo(f'found specific object to be picked in pose selector: {object_name}')
                if is_target and self.lift_sunk_target(object_name, pose_stamped_msg, object_bounding_box, supports):
                    object_to_pick_pose = copy.deepcopy(pose_stamped_msg)   # the grasps start from the raised pose
                # planning scene exceptions
                if object_name in ignore_object_list:
                    # check if object is already in the planning scene, if so, remove it
                    if object_name in self.scene.get_known_object_names():
                        self.scene.remove_world_object(object_name)
                elif object_name == external_object_name:
                    rospy.loginfo(f'{object_name} is added from the external detection, skipping pose selector copy')
                elif self.overlaps_target(object_name, pose_stamped_msg, object_bounding_box, target, external_object_name,
                                          supports):
                    self.remove_from_scene(object_name)
                elif object_name in copies:
                    self.remove_from_scene(object_name)
                    if object_name not in getattr(self, 'dropped_copies', []):
                        self.dropped_copies = getattr(self, 'dropped_copies', []) + [object_name]
                else:
                    rospy.loginfo(f'adding object {object_name} to planning scene')
                    # add all perceived objects to planning scene (one at at time)
                    self.add_object_box(object_name, pose_stamped_msg, object_bounding_box, supports,
                                        keep_implausible=is_target)
        if external_object is not None:
            object_to_pick_pose, object_to_pick_bounding_box = target
            object_to_pick_id = external_object.instance_id
            object_found = True
            rospy.loginfo(
                f'adding object {external_object_name} to planning scene from the external detection '
                f'(frame {object_to_pick_pose.header.frame_id}, '
                f'size {[round(v, 3) for v in object_to_pick_bounding_box]})'
            )
            self.add_object_box(external_object_name, object_to_pick_pose, object_to_pick_bounding_box, supports,
                                keep_implausible=True)
        if not object_found:
            same_class = sorted(f'{o.class_id}_{o.instance_id}' for o in resp.poses.objects
                                if o.class_id == object_to_pick.obj_class)
            self.fail(
                f'cannot pick {object_to_pick.get_object_class_and_id_as_string()}: it is not in the pose selector'
                + (f', which holds {", ".join(same_class)} of that class' if same_class else '')
                + '; perceive it again or pick one that is there'
            )
            return None, None, None
        self.log_pick_target(external_object_name or f'{object_to_pick.obj_class}_{object_to_pick_id}',
                             object_to_pick_pose, object_to_pick_bounding_box, supports)
        # in the robot's map frame, like its grasps and the support boxes the open-set checks compare it with (several
        # robots in one sim: robot k's map frame is not the planning frame)
        return (
            self.transform_pose(object_to_pick_pose, self.global_reference_frame),
            object_to_pick_bounding_box,
            object_to_pick_id,
        )

    def unknown_copies_of_target(self, object_to_pick, resp):
        '''
        ~drop_unknown_copy_of_target (careful, default off, read per goal): {name: shared fraction} of the pose selector
        entries of a closed-set pick that may be the target itself, stored a second time by the search for unknown
        objects (a perceive by description commits the object under its own name, the detector for known objects sees
        it too): such an entry blocks every lift, as the held object starts inside its box. The test is
        same_object_copy (an entry without stored grasps, each centre inside the other box, sharing at least half of
        the smaller volume, volumes within a factor two). These entries are left out of the planning scene and stay out
        until the next goal builds the scene from the pose selector again (as the open-set path does with boxes on its
        target; putting one back correctly would need ownership of the shared scene); the pose selector keeps them. No container knowledge exists in this node,
        so distinct contents filling most of a known box can be taken for a copy (a known limit of the heuristic).
        '''
        target = None
        for o in resp.poses.objects:   # the target as the scene loop below picks it (the last instance of the class)
            name = f'{o.class_id}_{o.instance_id}'
            if (object_to_pick.any_obj_id and object_to_pick.obj_class == o.class_id) or \
                    object_to_pick.get_object_class_and_id_as_string() == name:
                target = (name, o)
        if target is None or not rospy.get_param('~drop_unknown_copy_of_target', False):
            return {}
        target_name, t = target

        def box(o):
            p, q = o.pose.position, o.pose.orientation
            return (p.x, p.y, p.z), (q.x, q.y, q.z, q.w), (o.size.x, o.size.y, o.size.z)

        copies = {}
        for o in resp.poses.objects:
            name = f'{o.class_id}_{o.instance_id}'
            if name == target_name:
                continue
            # one pose selector answer: all its entries share its frame
            same, shared = same_object_copy(box(t), box(o), self.grasp_planner.supports_object(target_name),
                                            self.grasp_planner.supports_object(name), same_frame=True)
            if same:
                rospy.logwarn(f'{name}: may be the same object as target {target_name}, found by the unknown-object '
                              f'search too (centres inside each other\'s box, shares {shared * 100:.0f} % of the '
                              'smaller volume): left out of the planning scene for this pick')
                copies[name] = shared
        return copies

    def lift_sunk_target(self, name, pose_stamped, size, supports):
        '''
        ~lift_sunk_target_to_support (default off): a closed-set pick target whose box bottom reaches into its support
        (the pose estimate of a known object is often a few mm too low) is raised whole until its bottom stands 1 mm
        above the support top, at most ~lift_sunk_target_max (m, default 0.03), so the grasps are built from where it
        stands, not only its scene box. Changes pose_stamped in place, before its scene box is added (which then has
        nothing left to clamp). Needs the supports (~clamp_object_boxes_to_support). Returns whether it raised it.
        '''
        if not rospy.get_param('~lift_sunk_target_to_support', False):
            return False
        frame_supports = supports_in_frame(supports, pose_stamped.header.frame_id)
        if not frame_supports:
            return False
        max_lift = float(rospy.get_param('~lift_sunk_target_max', 0.03))
        p, o = pose_stamped.pose.position, pose_stamped.pose.orientation
        z, lifted, too_deep = lift_onto_support((p.x, p.y, p.z), (o.x, o.y, o.z, o.w), size, frame_supports, max_lift)
        if too_deep > 0.0:
            rospy.logwarn(f'{name}: pose {too_deep * 100:.1f} cm inside its support, more than the limit '
                          f'{max_lift * 100:.1f} cm: left as perceived')
            return False
        if lifted <= 0.0:
            return False
        rospy.loginfo(f'{name}: pose raised {lifted * 100:.1f} cm onto its support (was z {p.z:.3f})')
        pose_stamped.pose.position = copy.deepcopy(p)   # the pose selector answer keeps the perceived value
        pose_stamped.pose.position.z = z
        return True

    def log_pick_target(self, name, pose_stamped, size, supports):
        '''
        one line on the pose the grasps of this pick are built from, closed-set and open-set, also when it rests on its
        support or floats (a line only for a sunk box would be a one-sided sample)
        '''
        p, o = pose_stamped.pose.position, pose_stamped.pose.orientation
        frame = pose_stamped.header.frame_id
        loaded = supports_in_frame(supports, frame) if self.clamp_object_boxes_to_support else None
        rospy.loginfo(pick_target_report(name, frame, (p.x, p.y, p.z), (o.x, o.y, o.z, o.w), size, loaded))

    def support_boxes(self, exclude=()):
        '''
        {frame: [(center, orientation, size)]} of the table-sized (>= 30 cm wide) boxes of the planning scene that are
        not perceived objects (tables, walls: the ones an object box may reach into), for clamp_box_to_support
        '''
        boxes = {}
        # the configured tables directly: add_custom_boxes_to_ps() has only just sent them to move_group (a topic),
        # the scene query below may not see them yet
        for b in self.planning_scene_boxes:
            boxes.setdefault(b['frame_id'], []).append((
                (b['box_position_x'], b['box_position_y'], b['box_position_z']),
                (b['box_orientation_x'], b['box_orientation_y'], b['box_orientation_z'], b['box_orientation_w']),
                (b['box_x_dimension'], b['box_y_dimension'], b['box_z_dimension']),
            ))
        for name, obj in self.scene_objects().items():
            if name in exclude or any(b['scene_name'] == name for b in self.planning_scene_boxes):
                continue
            for primitive, pose in zip(obj.primitives, obj.primitive_poses):
                if primitive.type != SolidPrimitive.BOX or min(primitive.dimensions[:2]) < 0.3:
                    continue  # not a table: e.g. the box of an object picked earlier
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

    def complete_one_sided_box(self, name, pose_stamped, size):
        '''
        ~open_set_complete_one_sided_boxes (default true): the open-set box comes from one view and holds only the
        front of the object (real Pringles can 2026-09-28: 7.3 x 3.6 x 24 cm), so a standing elongated box gets its full
        depth behind the visible face (grasp_scoring.complete_one_sided_box), in the planning scene and for grasping.
        The line of sight runs from ~open_set_camera_frame to the box centre. pose_stamped and size change in place.
        '''
        if not rospy.get_param('~open_set_complete_one_sided_boxes', True):
            return
        camera = rospy.get_param('~open_set_camera_frame', robot_frame('eef_main_cam_depth_optical_frame'))
        frame = pose_stamped.header.frame_id
        try:
            self.tf_listener.waitForTransform(frame, camera, rospy.Time(0), rospy.Duration(1.0))
            (cx, cy, cz), _ = self.tf_listener.lookupTransform(frame, camera, rospy.Time(0))
        except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn(f'{name}: no {camera} in {frame}, box kept as measured: {e}')
            return
        p, o = pose_stamped.pose.position, pose_stamped.pose.orientation
        rotation = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3].tolist()
        completed = complete_one_sided_box(size, rotation, (p.x, p.y, p.z), (p.x - cx, p.y - cy, p.z - cz))
        if completed is None:
            return
        new_size, (x, y, z) = completed
        rospy.loginfo(f'{name}: box {[round(v, 3) for v in size]} holds only the side the camera saw, completed to '
                      f'{[round(v, 3) for v in new_size]} (centre {math.hypot(x - p.x, y - p.y) * 100:.1f} cm further '
                      f'from the camera)')
        size[:] = new_size
        p.x, p.y, p.z = x, y, z

    def add_object_box(self, name, pose_stamped, size, supports=None, keep_implausible=False):
        '''
        add a perceived object box to the planning scene; with ~clamp_object_boxes_to_support its bottom is raised to
        the top of the support box (supports: support_boxes()) it reaches into; only the scene box changes, the pose
        used for grasping stays as perceived. A box whose bottom is more than ~max_box_sink_into_support (m,
        default 0.09, 0 = off) inside its support is implausible (real 2026-09-28: a false DOPE bleach_1 11.2 cm deep,
        raised right onto the tomato soup can; the real klt_1 reached 6.4 cm) and left out, unless keep_implausible
        (the object being picked). Returns whether the box went into the scene.
        '''
        frame_supports = supports_in_frame(supports, pose_stamped.header.frame_id)
        if frame_supports:
            p, o = pose_stamped.pose.position, pose_stamped.pose.orientation
            max_sink = rospy.get_param('~max_box_sink_into_support', 0.09)
            if not keep_implausible and max_sink > 0.0:
                sink = depth_below_support_top((p.x, p.y, p.z), (o.x, o.y, o.z, o.w), size, frame_supports)
                if sink > max_sink:
                    rospy.logwarn(f'{name}: box bottom {sink * 100:.1f} cm inside its support (more than '
                                  f'{max_sink * 100:.0f} cm): implausible, a false detection? Left out of the planning '
                                  f'scene')
                    self.remove_from_scene(name)
                    return False
            center, clamped, lifted = clamp_box_to_support((p.x, p.y, p.z), (o.x, o.y, o.z, o.w), size, frame_supports)
            if lifted > 0.0:
                rospy.loginfo(f'{name}: box bottom was {lifted * 100:.1f} cm inside its support, raised to its top')
                pose_stamped = copy.deepcopy(pose_stamped)
                pose_stamped.pose.position.z = float(center[2])
                size = [float(v) for v in clamped]
        # ~planning_scene_box_padding: a margin on every side of the perceived boxes of the other objects, so that
        # MoveIt's joint-space moves keep clear of them (the executed arm may brush a box that is just not in the way
        # of the plan). Independent of ~open_set_box_padding, which takes the detector's padding off the box. The
        # target of the pick (keep_implausible) stays as perceived: its fingers have to reach it
        if not keep_implausible:
            size = padded_box_size(size, rospy.get_param('~planning_scene_box_padding', 0.0))
        self.scene.add_box(name, pose_stamped, size)
        self.scene_added(name)
        return True

    def remove_from_scene(self, name):
        '''remove a world object left from an earlier goal, if the planning scene holds it'''
        if name in self.scene.get_known_object_names():
            self.scene.remove_world_object(name)

    def overlaps_target(self, name, pose_stamped, size, target, target_name, supports=None):
        '''
        ~drop_boxes_overlapping_target (default 0.2, 0 = off): a perceived box that shares at least this fraction of
        the smaller box's volume with the verified open-set target (target: (pose, size) of the object being picked)
        is a false detection on it and left out of the planning scene (real 2026-09-28: a false DOPE bleach_1 box around
        the tomato soup can blocked every grasp); neighbours that only touch it stay.
        ~drop_floating_boxes_at_target (m, 0 = off): a box that reaches into the target box at all and whose bottom
        floats more than this above its support (supports: support_boxes()) is left out too: a real object neither
        hovers nor reaches into another one, and any box inside the target's blocks every lift, as the held object
        starts in collision with it (real 2026-09-28 20:37: a false DOPE screwdriver_1 box ~12 cm above table_2,
        1.7 % into the Pringles can box, failed all 12 grasps at the lift). Default 0 (off); the sim launch profile
        passes 0.03 (Oscar 2026-09-28).
        '''
        if target is None or pose_stamped.header.frame_id != target[0].header.frame_id:
            return False
        limit = rospy.get_param('~drop_boxes_overlapping_target', 0.2)
        float_limit = rospy.get_param('~drop_floating_boxes_at_target', 0.0)
        if limit <= 0.0 and float_limit <= 0.0:
            return False
        p, o = pose_stamped.pose.position, pose_stamped.pose.orientation
        tp, to = target[0].pose.position, target[0].pose.orientation
        fraction = box_overlap_fraction((p.x, p.y, p.z), (o.x, o.y, o.z, o.w), size,
                                        (tp.x, tp.y, tp.z), (to.x, to.y, to.z, to.w), target[1])
        if limit > 0.0 and fraction >= limit:
            rospy.logwarn(f'{name}: its box shares {fraction * 100:.0f} % of the smaller volume with the target '
                          f'{target_name}: a false detection on it? Left out of the planning scene')
            return True
        if float_limit <= 0.0 or fraction <= 0.0:
            return False
        height = height_above_support_top((p.x, p.y, p.z), (o.x, o.y, o.z, o.w), size,
                                          supports_in_frame(supports, pose_stamped.header.frame_id))
        if height is None or height <= float_limit:
            return False
        rospy.logwarn(f'{name}: its box reaches into the target {target_name} ({fraction * 100:.1f} % of the smaller '
                      f'volume) and floats {height * 100:.1f} cm above its support: a false detection? Left out of the '
                      f'planning scene')
        return True

    def clean_scene(self):
        '''
        iterate over all object in the scene, delete them from the scene
        '''
        for item in self.scene.get_known_object_names():
            self.scene.remove_world_object(item)

    def scene_refresh_begin(self):
        '''
        ~clear_planning_scene: the world objects of the scene before this goal adds its boxes (they are removed by
        scene_refresh_end unless added again); empty without it. Nothing is removed here: an object added again is
        replaced in one scene update and so stays masked out of the octomap all the time
        '''
        self.scene_refreshed = set()   # world objects this goal's setup added (add_box), see scene_added
        if not self.clear_planning_scene:
            return set()
        rospy.logwarn('Renewing the planning scene: objects not added again are removed after the adds')
        return set(self.scene.get_known_object_names())

    def scene_added(self, name):
        '''note an object the scene setup of this goal added (see scene_refresh_end)'''
        if hasattr(self, 'scene_refreshed'):
            self.scene_refreshed.add(name)

    def scene_refresh_end(self, before):
        '''remove the objects of the scene before this goal that its setup did not add again'''
        stale = sorted(before - getattr(self, 'scene_refreshed', set()))
        if stale:
            known = set(self.scene.get_known_object_names())
            for name in stale:
                if name in known:
                    self.scene.remove_world_object(name)
            rospy.loginfo(f'planning scene: removed the objects not added again: {stale}')
        self.__dict__.pop('scene_refreshed', None)   # adds after the setup are no longer noted

    def clear_octomap(self, octomap_srv_name='clear_octomap'):
        '''
        call service to clear octomap
        '''
        rospy.logwarn('Clearing octomap')
        rospy.ServiceProxy(octomap_srv_name, Empty)()

    def read_allowed_collision_matrix(self):
        '''
        return the allowed collision matrix of the planning scene that move_group
        maintains, or None when it cannot be read
        '''
        try:
            request = GetPlanningSceneRequest()
            request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            acm = self.get_planning_scene_srv(request).scene.allowed_collision_matrix
        except rospy.ServiceException as e:
            rospy.logwarn(f'could not read the allowed collision matrix: {e}')
            return None
        if not acm.entry_names:
            rospy.logwarn('the allowed collision matrix is empty')
            return None
        return acm

    def publish_allowed_collision_matrix(self, acm):
        '''
        replace the allowed collision matrix of the planning scene that move_group maintains
        '''
        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.allowed_collision_matrix = acm
        self.planning_scene_pub.publish(planning_scene)

    def acm_allowing_octomap_contact(self, acm, object_name):
        '''
        extend the allowed collision matrix acm so that the octomap may touch the gripper
        and the object being picked. The octomap remains an obstacle for the rest of the
        robot, and the original matrix is restored once the pick is over.
        '''
        touch_links = self.octomap_touch_links or self.robot.get_link_names(group=self.gripper_group_name)
        rospy.loginfo(f'allowing {OCTOMAP_COLLISION_NAME} to touch {object_name} and the gripper during this pick')
        return self.allow_collisions_with(acm, OCTOMAP_COLLISION_NAME, list(touch_links) + [object_name])

    def allow_collisions_with(self, acm, name, other_names):
        '''
        mark the collisions between name and every entry of other_names as allowed in the
        AllowedCollisionMatrix message acm, adding the names that it does not contain yet
        '''
        names = list(acm.entry_names)
        rows = [list(entry.enabled) for entry in acm.entry_values]
        for missing in [name] + list(other_names):
            if missing not in names:
                names.append(missing)
                for row in rows:
                    row.append(False)
                rows.append([False] * len(names))
        index = names.index(name)
        for other in other_names:
            other_index = names.index(other)
            rows[index][other_index] = True
            rows[other_index][index] = True
        acm.entry_names = names
        acm.entry_values = [AllowedCollisionEntry(enabled=row) for row in rows]
        return acm

    def stopped_during_grasp_view(self):
        '''
        True when the pick was cancelled while the grasp view ran: the view is a blocking service call that does not
        see the cancel, so the check comes right after it, before any AnyGrasp goal is sent (not 0.1 s after it)
        '''
        if not self.pick_action_server.is_preempt_requested():
            return False
        rospy.logwarn(GRASP_VIEW_CANCELLED)
        return True

    @timed('view')
    def move_to_anygrasp_view(self, object_name):
        '''
        point the camera at the object for AnyGrasp through the view service (a view sampled around the object's
        committed pose); returns (success, message). Without a committed pose or the service the pick fails clearly
        (Oscar 2026-09-28: the sampled view replaced the fixed pose); ~anygrasp_named_view_fallback (default false)
        restores the old fallback to anygrasp_arm_pose.
        '''
        fallback = rospy.get_param('~anygrasp_named_view_fallback', False) and self.anygrasp_arm_pose
        if self.anygrasp_view_service:
            try:
                rospy.wait_for_service(self.anygrasp_view_service, timeout=1.0)
                response = rospy.ServiceProxy(self.anygrasp_view_service, ViewObject)(object_name=object_name)
                if response.success:
                    rospy.loginfo(f'AnyGrasp view of {object_name!r}: {response.message}')
                    return True, response.message
                if 'no committed pose' in response.message:
                    reason = f'{object_name} has no committed pose: perceive {object_name} first ({response.message})'
                else:
                    reason = f'no grasp view of {object_name}: {response.message}'
            except (rospy.ROSException, rospy.ServiceException) as exc:
                reason = f'grasp view service {self.anygrasp_view_service} unavailable ({exc})'
        else:
            reason = 'no grasp view service configured (~anygrasp_view_service is empty)'
        if not fallback:
            return False, reason
        rospy.logwarn(f'{reason}; using {fallback!r} (~anygrasp_named_view_fallback)')
        if self.move_arm_to_posture(fallback):
            return True, f'fixed pose {fallback!r}'
        return False, f'{reason}; failed to move the arm to {fallback!r}'

    def start_move_while_planning(self, poses):
        '''
        (~plan_pick_during_start_move, careful, off in code): instead of moving through poses one by one before
        planning the pick (the closed-set untangle poses, 6-14 s in the sim), plan and cable-check them all now, send
        them as one motion and let MTC plan the pick meanwhile from their end (mtc_pick_place.StartMove). True when the
        motion runs; False (the old way) without MTC or when a pose cannot be planned and checked from the one before.
        '''
        from grasplan.mtc_pick_place import StartMove, plan_pick_during_start_move
        if not plan_pick_during_start_move() or getattr(self, 'mtc', None) is None:
            return False
        with TIMER.stage('named_move'):
            self.mtc.update_cable_guard()
            move = StartMove.plan(self.robot.arm, poses, self.mtc.cable_guard)
        if move is None:
            return False
        move.start(self.mtc.execute_client)
        self.mtc.start_move = move
        return True

    def finish_start_move(self):
        '''wait for a start move the pick did not use (nothing planned, preempted); no-op otherwise'''
        if getattr(getattr(self, 'mtc', None), 'start_move', None) is None:
            return
        arrived, why = self.mtc.finish_start_move()
        if not arrived:
            rospy.logwarn(f'start move: {why}')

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

    def move_arm_to_pick_start(self, pose):
        '''
        the open-set pick's start move from the grasp view to ~open_set_pick_start_pose. With the careful flag
        ~pick_start_move_carrier_stops (off in code) the cable guard's chain replay refuses a plan it predicts
        to stop (the monitor stopped 3 of 4 such moves at table 2, 2026-10-03), the move is replanned up to
        ~pick_start_move_attempts times (default 3, about 2.3 s per replay) and otherwise goes via ~pick_start_move_via
        (default [observe100cm_right], the grasp view's observation pose), each leg checked the same way; refused
        there too, nothing moves and the pick reports why. One log line per start move: the replay verdict per plan,
        the detour, the cable monitor's own largest stretch during the move. Off, or in cable-aware mode:
        move_arm_to_posture as before.
        '''
        from grasplan.mtc_pick_place import guarded_named_move, monitor_stretch, pick_start_move_carrier_stops
        if not pick_start_move_carrier_stops() or getattr(self, 'mtc', None) is None:
            return self.move_arm_to_posture(pose)
        if cable_detour.requested_cable_aware():   # a switch of the untangle (hack) mode: cable-aware mode moves as before
            return self.move_arm_to_posture(pose)
        self.mtc.update_cable_guard()
        attempts = max(1, int(rospy.get_param('~pick_start_move_attempts', 3)))
        via = [str(v) for v in rospy.get_param('~pick_start_move_via', ['observe100cm_right'])]
        rospy.loginfo(f'moving arm to {pose} (pick start move, chain replay stops refuse, up to {attempts} plans, '
                      f'then via {via})')
        report, monitor = {}, monitor_stretch()
        monitor.start()
        started = time.time()
        with TIMER.stage('named_move'):
            ok = guarded_named_move(self.robot.arm, pose, self.mtc.cable_guard, attempts, via=via, chain_stops=True,
                                    report=report)
        plans = ', '.join(f'{name} #{attempt} {stretch:+.3f} {"pass" if passed else "refused"}'
                          for name, attempt, stretch, passed, _ in report.get('plans', []))
        peak = 'unknown' if monitor.peak is None else f'{monitor.peak:+.3f}'
        rospy.loginfo(f'pick start move to {pose}: {"done" if ok else "REFUSED"} in {time.time() - started:.1f} s; '
                      f'replay per plan: {plans or "none"}; detour: {report.get("via") or "no"}; '
                      f'cable monitor max stretch during the move: {peak}')
        if not ok:
            self.pick_start_refused = report.get('reason', 'no plan')
        return ok

    @timed('gripper_open')
    def open_gripper(self):
        '''Open the gripper through its GripperCommand action server.'''
        if not self.gripper_action_client.wait_for_server(rospy.Duration(self.gripper_action_timeout)):
            rospy.logerr('cannot open gripper: action server %s is unavailable', self.gripper_action_name)
            return False

        open_positions = self.grasp_planner.gripper_open_distance
        open_position = open_positions[0] if isinstance(open_positions, (list, tuple)) else open_positions
        # the Robotiq action servers (real and sim) refuse a goal whose max_effort is outside 30..100 and the gripper
        # stays where it is: with the unset 0 the gripper never opened (sim 2026-10-27: fingertips of a half-open
        # gripper inside the gelatin box at every top grasp), so send the configured gripper effort
        efforts = self.grasp_planner.gripper_joint_efforts
        goal = GripperCommandGoal()
        goal.command.position = open_position
        goal.command.max_effort = float(efforts[0] if isinstance(efforts, (list, tuple)) else efforts)
        self.gripper_action_client.send_goal(goal)
        if not self.gripper_action_client.wait_for_result(rospy.Duration(self.gripper_action_timeout)):
            self.gripper_action_client.cancel_goal()
            rospy.logerr('timed out while opening gripper through %s', self.gripper_action_name)
            return False
        if self.gripper_action_client.get_state() != GoalStatus.SUCCEEDED:
            rospy.logerr(f'{self.gripper_action_name} did not open the gripper to {open_position:.3f} m (max effort '
                         f'{goal.command.max_effort:.0f}): '
                         f'{self.gripper_action_client.get_goal_status_text() or "no status text"}')
            return False
        return True

    def pre_open_gripper(self):
        '''
        The pick's pre-open. Safe flag ~skip_pre_open_when_open (off in code): when the finger joint
        (~skip_pre_open_finger_joint) of a joint_states message that arrives within 1 s already reads open (pads within
        ~skip_pre_open_tolerance, 0.015 m, of the configured open width ~gripper_open), the goal would change nothing and
        is skipped (~0.9 s per pick); no reading or a partly closed gripper opens as before. One log line per pick.
        '''
        if rospy.get_param('~skip_pre_open_when_open', False):
            from grasplan.mtc_pick_place import _current_joint
            joint = rospy.get_param('~skip_pre_open_finger_joint', robot_frame('gripper_finger_joint'))
            theta = _current_joint(joint, timeout=1.0)
            open_positions = self.grasp_planner.gripper_open_distance
            open_width = float(open_positions[0] if isinstance(open_positions, (list, tuple)) else open_positions)
            tolerance = rospy.get_param('~skip_pre_open_tolerance', 0.015)
            if reads_open(theta, open_width, tolerance):
                rospy.loginfo(f'pre-open skipped: {joint} reads {theta:.3f} rad = {pad_gap(theta) * 1000:.0f} mm, '
                              f'within {tolerance * 1000:.0f} mm of the open {open_width * 1000:.0f} mm')
                return True
            rospy.loginfo('pre-open: ' + (f'no {joint} reading within 1 s' if theta is None else
                                          f'{joint} reads {theta:.3f} rad = {pad_gap(theta) * 1000:.0f} mm')
                          + ', opening the gripper')
        rospy.loginfo('opening the gripper before planning the pick (nothing is attached)')
        return self.open_gripper()

    def move_gripper_to_posture(self, gripper_posture_name):
        '''
        WARNING, THIS FUNCTION SHOULD NOT BE USED!

        The gripper configurations in the SRDF are in radians, but the actual
        gripper action server (/mobipick/gripper_hw, type
        control_msgs/GripperCommand) expects values in meters. This means that
        when this function is used to send the gripper to the "opened"
        position, it will close and vice versa. Use the GripperCommand action
        server directly instead.

        use moveit commander to send the gripper to a predefined configuration
        defined in srdf
        '''
        self.robot.gripper.set_named_target(gripper_posture_name)
        self.robot.gripper.go()

    def ensure_attached(self, object_name):
        '''
        After a successful pick the object must hang on the gripper in the planning scene (shown purple in
        RViz): MoveIt's pickup attaches it, but when it does not (seen with open-set objects), attach the
        world box explicitly so placing, inserting and every later arm motion plan with it.
        '''
        attached = self.scene.get_attached_objects([object_name])
        if attached:
            rospy.loginfo(f'{object_name} is attached to {attached[object_name].link_name}')
            return True
        objects = self.scene.get_objects([object_name])
        if object_name not in objects:
            rospy.logwarn(f'{object_name} is neither attached nor in the planning scene after the pick')
            return False
        collision_object = objects[object_name]
        if not collision_object.primitives:
            rospy.logwarn(f'{object_name} has no primitive to attach')
            return False
        eef_link = self.robot.arm.get_end_effector_link()
        touch_links = self.robot.get_link_names(group=self.gripper.get_name())
        pose = PoseStamped()
        pose.header.frame_id = collision_object.header.frame_id
        pose.pose = collision_object.pose if any(
            (collision_object.pose.orientation.x, collision_object.pose.orientation.y,
             collision_object.pose.orientation.z, collision_object.pose.orientation.w)
        ) else collision_object.primitive_poses[0]
        size = list(collision_object.primitives[0].dimensions)
        # no remove of the world box first: attaching an object takes the world object of the same name out in the
        # same scene update, so the object never leaves the octomap's mask (see scene_refresh_begin)
        self.scene.attach_box(eef_link, object_name, pose, size, touch_links=touch_links)
        rospy.logwarn(f'moveit did not attach {object_name}; attached its box to {eef_link} explicitly')
        return True

    def detach_all_objects(self):
        for attached_object in self.scene.get_attached_objects().keys():
            self.gripper.detach_object(name=attached_object)

    def clear_mesh_markers(self, namespace, publisher):
        marker_array_msg = MarkerArray()
        marker = Marker()
        marker.id = 0
        marker.ns = namespace
        marker.action = Marker.DELETEALL
        marker_array_msg.markers.append(marker)
        publisher.publish(marker_array_msg)

    def add_custom_boxes_to_ps(self, planning_scene_boxes):
        # add a list of custom boxes defined by the user to the planning scene
        for planning_scene_box in planning_scene_boxes:
            # add a box to the planning scene
            table_pose = PoseStamped()
            table_pose.header.frame_id = planning_scene_box['frame_id']
            box_x = planning_scene_box['box_x_dimension']
            box_y = planning_scene_box['box_y_dimension']
            box_z = planning_scene_box['box_z_dimension']
            table_pose.pose.position.x = planning_scene_box['box_position_x']
            table_pose.pose.position.y = planning_scene_box['box_position_y']
            table_pose.pose.position.z = planning_scene_box['box_position_z']
            table_pose.pose.orientation.x = planning_scene_box['box_orientation_x']
            table_pose.pose.orientation.y = planning_scene_box['box_orientation_y']
            table_pose.pose.orientation.z = planning_scene_box['box_orientation_z']
            table_pose.pose.orientation.w = planning_scene_box['box_orientation_w']
            self.scene.add_box(planning_scene_box['scene_name'], table_pose, (box_x, box_y, box_z))
            self.scene_added(planning_scene_box['scene_name'])

    def pick_object(
        self,
        object_name_as_string,
        support_surface_name,
        grasp_type,
        ignore_object_list=[],
        external_grasp_candidates=None,
        external_reference_frame=None,
        external_object=None,
        perceive_object=None,
    ):
        '''
        1) move arm to a position where the attached camera can see the scene (octomap will be populated)
        2) clear octomap
        3) add table and object to be grasped to planning scene
        4) generate a list of grasp configurations
        5) call pick moveit functionality
        '''
        rospy.loginfo(f'attempting to pick object : {object_name_as_string}')
        self.pick_failure_reason = ''   # only this attempt's check counts (the AnyGrasp pick may try twice)
        self.topdown_fallback_reason = ''   # why no open-set grasp was offered, when only the fallback was
        if len(ignore_object_list) > 0:
            rospy.logwarn(f'the following objects: {ignore_object_list} will be ignored from the planning scene')

        if not self.detach_all_objects_flag and len(self.scene.get_attached_objects().keys()) > 0:
            held = ', '.join(sorted(self.scene.get_attached_objects().keys()))
            return self.fail(f'cannot pick {object_name_as_string}: the gripper already holds {held} (attached in the '
                             'planning scene); place or insert it first')

        object_to_pick = objectToPick(object_name_as_string)

        # open gripper
        # rospy.loginfo('gripper will open now')
        # self.move_gripper_to_posture('open')

        # detach (all) object if any from the gripper
        if self.detach_all_objects_flag:
            self.detach_all_objects()

        # ::::::::: perceive object to be picked (optional, read from parameter server if this is required)

        if perceive_object is None:
            perceive_object = self.perceive_object
        if perceive_object:
            # send arm to a pose where objects are inside fov
            self.move_arm_to_posture(self.arm_pose_with_objs_in_fov)
            # populate pose selector with pose information
            self.activate_pose_selector_srv(True)
            # wait until pose selector gets updates
            rospy.sleep(4.0)
            # deactivate pose selector detections
            self.activate_pose_selector_srv(False)

        # ::::::::: setup planning scene
        rospy.loginfo('setup planning scene')

        # renew the planning scene if needed: the objects of the last goal are replaced in place by this goal's boxes
        # and only the ones not added again are removed afterwards. Removing everything first left each object out of
        # the scene, and so out of the octomap's mask, until it was added again: the camera cloud of that moment put
        # cells inside the object into the octomap, and the mask keeps them there once the object is back (the
        # updater neither adds nor clears masked cells), so the object later collided with its own stale cells
        self.scene_before_refresh = self.scene_refresh_begin()

        # add a list of custom boxes defined by the user to the planning scene
        self.add_custom_boxes_to_ps(self.planning_scene_boxes)

        # add all perceived objects of interest to planning scene and return the pose, bb, and id of the
        # object to be picked
        object_pose, bounding_box, id = self.make_object_pose_and_add_objs_to_planning_scene(
            object_to_pick, ignore_object_list=ignore_object_list, external_object=external_object
        )
        self.scene_refresh_end(self.scene_before_refresh)
        # ~clear_target_octomap_cells waits for the mask to apply; stamped only with it on (no ROS clock needed else)
        self.target_added_at = rospy.get_time() if rospy.get_param('~clear_target_octomap_cells', False) else None

        if object_pose is None:
            return False

        # this condition is when user only specified object class but no id, then we assign the first available id
        if id is not None:
            object_to_pick.set_id(id)
        self.pick_target_name = object_to_pick.get_object_class_and_id_as_string()
        if self.mtc is not None:
            # a round object may be grasped turned about its approach axis when the cable guard needs it
            round_object = bounding_box is not None and is_compact_round(bounding_box)
            self.mtc.yaw_free_objects = {object_to_pick.get_object_class_and_id_as_string()} if round_object else set()
            # open-set grasps (segmented, padded box) keep the open fingers outside the object box, so the gripper may
            # touch the object only from the grasp pose on; closed-set grasps put the fingers inside the full
            # DOPE box (klt rim, handles) and keep the allowance from the start
            self.mtc.strict_contact_order = external_grasp_candidates is not None
            # the IK pin is for this pick's ranked open-set grasps (set by reachable_external_grasps): none left from an
            # earlier pick, whose grasp ids may repeat
            self.mtc.grasp_ik_states = {}
            self.mtc.regrasp_info = {}   # set per pick by note_regrasp_info
            self.mtc.grasp_ik_branches = {}   # the cable-ranked IK branches per grasp
        self.cable_gate_passing = 0
        self.grasp_backoff = {}   # per goal: grasp id -> back-off of the table clearance step (raise_low_grasps)
        self.grasps_tried, self.pick_started = 0, time.time()   # for the failure text: how hard this pick tried
        self.target_cells_cleared = False   # ~clear_target_octomap_cells: once per pick, before its first MTC plan
        self.open_set_pick = external_grasp_candidates is not None   # the cable replay detour is for closed-set picks
        self.detoured = ''   # the pose the cable replay detour moved the arm to in this pick

        self.obj_pose_pub.publish(object_pose)  # publish object pose for visualization purposes

        # print objects that were added to the planning scene
        rospy.loginfo(f'planning scene objects: {self.scene.get_known_object_names()}')

        # move arm to pregrasp in joint space, not really needed, can be removed
        if self.pregrasp_posture_required:
            self.move_arm_to_posture(self.pregrasp_posture)
        # open-set picks (Oscar 2026-09-28): leave the grasp view for ~open_set_pick_start_pose (transport; empty
        # = plan from the view as before) with the guarded named move, so MTC plans the grasp from there instead of
        # swinging the wrist straight from the upside-down view (real T1: wrist_3 272 -> 133 deg at ~85 deg/s into a
        # protective stop). The IK pre-filter, the cable ranking and the IK pin below read the joints after this move.
        # ~open_set_pick_from_current_state: the move waits until the grasps are ranked from the current
        # state (reachable_external_grasps -> settle_pick_start) and happens only when that state does not suit
        self.deferred_start_pose, self.stayed_for_pick, self.pick_start_failed = '', '', ''
        self.pick_start_refused = ''
        if external_grasp_candidates is not None:
            start_pose = rospy.get_param('~open_set_pick_start_pose', 'transport')
            if start_pose and pick_from_current_state():
                self.deferred_start_pose = start_pose
            elif start_pose and not self.move_arm_to_pick_start(start_pose):
                self.pick_start_failed = start_pose
                return self.start_pose_failed()
        # a gripper left closed with nothing in it (real 2026-09-28: a Pringles can lost during a place) has its fingers
        # inside the target box in every grasp pose the IK pre-filter and MTC check (MTC sends the open posture only at
        # execution), so every grasp fails as "in collision"; ~open_gripper_before_pick (default true) opens it first
        if rospy.get_param('~open_gripper_before_pick', True):
            if not self.pre_open_gripper():
                rospy.logwarn('could not open the gripper before planning; the grasps may collide with the object')

        # check if user cancelled action
        if self.pick_action_server.is_preempt_requested():
            rospy.logwarn(
                f'grasplan {self.pick_action_server.action_server.ns} ' 'action server goal cancel request received'
            )
            return False

        # ::::::::: pick
        rospy.loginfo('picking object now')

        # generate a list of moveit grasp messages, poses are also published for visualization purposes
        if external_grasp_candidates is None:
            grasps = self.grasp_planner.make_grasps_msgs(
                object_to_pick.get_object_class_and_id_as_string(),
                object_pose,
                self.robot.arm.get_end_effector_link(),
                grasp_type,
            )
            self.note_regrasp_info(grasps, [None] * len(grasps), object_pose, bounding_box, support_surface_name, False)
            self.stored_grasp_count = len(grasps)   # for the text of a second try (~known_pick_open_set_fallback)
        else:
            grasps, candidates = [], []
            self.grasp_funnel_start(object_to_pick.get_object_class_and_id_as_string(), object_pose)
            if external_grasp_candidates:
                grasps = self.grasp_planner.make_grasps_msgs_from_candidates(
                    object_to_pick.get_object_class_and_id_as_string(),
                    external_grasp_candidates,
                    external_reference_frame,
                    self.robot.arm.get_end_effector_link(),
                )
                self.grasp_funnel('candidates', grasps)
                widths = [candidate.width for candidate in external_grasp_candidates]
                grasps, widths, low = self.top_grasps_for_low_objects(
                    grasps, widths, object_pose, bounding_box, external_object)
                self.grasp_funnel('low_object_kept', grasps)
                grasps, widths = self.standing_tilt_band_grasps(grasps, widths, object_pose, bounding_box)
                grasps, widths = self.align_jaws_to_box(grasps, widths, object_pose, bounding_box)
                self.note_regrasp_info(grasps, widths, object_pose, bounding_box, support_surface_name, True)
                grasps = self.raise_low_grasps(grasps, support_surface_name, widths, sink=low)
                self.grasp_funnel('clearance_kept', grasps)
                grasps = self.prefer_less_backoff(grasps)
                candidates = grasps
                grasps = self.reachable_external_grasps(grasps)
                self.grasp_funnel_ranked(grasps)
                if self.pick_start_failed:
                    return self.start_pose_failed()
            if not grasps:
                self.topdown_fallback_reason = no_open_set_grasp_reason(
                    object_to_pick.get_object_class_and_id_as_string(), support_surface_name,
                    len(external_grasp_candidates or []), len(candidates))
                rospy.logwarn(f'{self.topdown_fallback_reason}: trying the top-down fallback')
                grasps = self.topdown_fallback_grasps(object_to_pick, object_pose, bounding_box, support_surface_name)
                self.grasp_funnel('topdown_fallback', grasps)
                if not grasps:
                    return self.fail(f'{self.topdown_fallback_reason} and the top-down fallback found none')

        # clear octomap from the planning scene if needed
        if self.clear_octomap_flag:
            self.clear_octomap()

        # go to intermediate arm poses if needed to disentangle arm cable
        untangle = self.untangle_poses_before_pick(object_to_pick.obj_class)
        single = self.single_plan_for(untangle, external_grasp_candidates is not None)
        if single is not None:
            untangle = []   # the poses are stages of the one MTC task
        elif untangle and self.start_move_while_planning(untangle):
            untangle = []   # running now, the pick is planned meanwhile
        for arm_pose in untangle:
            rospy.loginfo(f'going to intermediate arm pose {arm_pose} to disentangle cable')
            self.move_arm_to_posture(arm_pose)

        # check if user cancelled action
        if self.pick_action_server.is_preempt_requested():
            rospy.logwarn(
                f'grasplan {self.pick_action_server.action_server.ns} ' 'action server goal cancel request received'
            )
            self.finish_start_move()
            return False

        # try to pick object with moveit
        # result = self._pick_with_moveit_commander(object_to_pick, grasps, support_surface_name)
        if self.deferred_start_pose:   # not settled by the ranking (no IK pre-filter, top-down fallback): as before
            pose, self.deferred_start_pose = self.deferred_start_pose, ''
            if not self.move_arm_to_posture(pose):
                self.pick_start_failed = pose
                return self.start_pose_failed()
        first = grasps
        retry = rospy.get_param('~open_set_pick_from_current_state_retry', True)
        if self.stayed_for_pick and retry and 0 < self.cable_gate_passing < len(grasps):
            # from the current state only the grasps predicted to pass; the others from the start pose (retry below)
            first = grasps[: self.cable_gate_passing]
            rospy.loginfo(f'from the current arm state: the {len(first)} predicted-pass grasps, the other '
                          f'{len(grasps) - len(first)} from {self.stayed_for_pick} if needed')
        if single is not None:
            result = self.offer_single_plan(object_to_pick, grasps, support_surface_name, single)
        else:
            result = self.offer_grasps(object_to_pick, first, support_surface_name, external_grasp_candidates is not None)
        self.finish_start_move()   # nothing planned (or preempted) while the start move ran: let it end first
        if result is False:
            return False   # preempted
        # planned from the current state and every grasp failed before the arm moved: once more from the
        # start pose, like without the switch (~open_set_pick_from_current_state_retry)
        if (
            self.stayed_for_pick
            and result not in (MoveItErrorCodes.SUCCESS, None)
            and self.arm_did_not_move(result)
            and not self.pick_action_server.is_preempt_requested()
            and retry
        ):
            pose, self.stayed_for_pick = self.stayed_for_pick, ''
            rospy.logwarn(f'every grasp failed from the current arm state: moving the arm to {pose} and trying again')
            if not self.move_arm_to_posture(pose):
                self.pick_start_failed = pose
                return self.start_pose_failed()
            if getattr(self, 'ik_prefilter', None) is not None:   # the same IK solutions, ranked from here
                grasps = self.limit_offer(self.rank_prefiltered(self.robot.get_current_state().joint_state))
            else:
                grasps = self.reachable_external_grasps(candidates)
            if grasps:
                result = self.offer_grasps(object_to_pick, grasps, support_surface_name, True)
                if result is False:
                    return False
        # every AnyGrasp grasp failed before the arm moved (no IK, blocked lift, ...): try the top-down fallback once
        if (
            external_grasp_candidates is not None
            and result not in (MoveItErrorCodes.SUCCESS, None)
            and not any(g.id.startswith('topdown_') for g in grasps)
            and self.arm_did_not_move(result)
            and not self.pick_action_server.is_preempt_requested()
        ):
            fallback = self.topdown_fallback_grasps(object_to_pick, object_pose, bounding_box, support_surface_name)
            self.grasp_funnel('topdown_fallback', fallback)
            if fallback:
                result = self._pick_with_action(object_to_pick, fallback, support_surface_name)
        if external_grasp_candidates is None:
            result = self.offer_extra_grasps(object_to_pick, object_pose, bounding_box, support_surface_name, grasp_type,
                                             single, result)
            if result is False:
                return False   # preempted
        if self.mtc is not None and self.mtc.executed and getattr(self.mtc, 'executed_grasp', None) is not None:
            self.grasp_funnel('executed', [self.mtc.executed_grasp])
        # handle moveit pick result
        if result == MoveItErrorCodes.SUCCESS:
            self.ensure_attached(object_to_pick.get_object_class_and_id_as_string())
            self.note_held_mode(object_to_pick.get_object_class_and_id_as_string())
            # remove picked object pose from pose selector
            rospy.loginfo(
                'removing picked object from pose selector due to succesfull execution (as reported by moveit)'
            )
            self.pose_selector_delete_srv(class_id=object_to_pick.obj_class, instance_id=object_to_pick.id)
            rospy.loginfo(f'Successfully picked object : {object_to_pick.get_object_class_and_id_as_string()}')
            # clear possible grasps shown as mesh in rviz
            self.clear_mesh_markers(namespace='grasp_poses', publisher=self.pick_grasps_marker_array_pub)
            self.clear_mesh_markers(namespace='object', publisher=self.pose_selector_objects_marker_array_pub)
            return True
        else:
            rospy.logerr('grasp failed')
            if result:  # if result is None it means moveit action server was not found within 2 secs
                print_moveit_error(result)  # only print moveit error if result is different than None
            if not self.failure_text():   # the MTC reason (named code, stop) is the better one when it exists
                self.fail(motion_failure_text('the pick', result, self.pick_tried_text(object_to_pick)))
            self.add_fallback_reason()
            if self.mtc is not None and self.mtc.executed and not self.pick_action_server.is_preempt_requested():
                self.retract_after_failure('pick')
        return False

    def offer_extra_grasps(self, object_to_pick, object_pose, bounding_box, support_surface_name, grasp_type, single,
                           result):
        '''
        ~extra_grasp_sets (careful, default off): a closed-set pick whose stored grasps all failed in planning, through
        the whole pipeline (the single plan and the old way), offers the class's extra grasps through the same pipeline
        (grasp_planner.extra_grasps_msgs, ids after the stored ones). The arm may already stand at its pre-pick pose
        (untangle poses, start move of the old way); they come only when no pick stage of this goal ran: the goal-scoped latch
        mtc.pick_stage_executed is set before every gripper command of a pick solution (the pre-open too, also when it
        fails) and every arm motion from the move to the pregrasp on, so it or a detour or a cancel rules them out.
        Returns the new result, or the given one when nothing was offered: a success, a pick stage executed, a cancel,
        no server answer (None), the flag off or no extras.
        '''
        if self.mtc is not None:
            # pre-pick repositioning (the old way's untangle poses, the start move) is allowed before the extras, as
            # before the stored grasps; any pick stage of this goal that ran (the latch), or a detour, is not
            pick_moved = bool(getattr(self.mtc, 'pick_stage_executed', False) or getattr(self, 'detoured', ''))
        else:
            pick_moved = not self.arm_did_not_move(result)
        if (result in (MoveItErrorCodes.SUCCESS, None) or pick_moved
                or self.pick_action_server.is_preempt_requested() or not hasattr(self.grasp_planner, 'extra_grasps_msgs')):
            return result
        extra = self.grasp_planner.extra_grasps_msgs(
            object_to_pick.get_object_class_and_id_as_string(), object_pose, self.robot.arm.get_end_effector_link(),
            grasp_type)
        if not extra:
            return result
        rospy.logwarn(f'every stored grasp of {object_to_pick.get_object_class_and_id_as_string()} failed before any '
                      f'pick stage ran: trying its {len(extra)} extra grasps ({extra[0].id} to {extra[-1].id}, '
                      f'~extra_grasp_sets)')
        self.note_regrasp_info(extra, [None] * len(extra), object_pose, bounding_box, support_surface_name, False)
        if single is not None:
            return self.offer_single_plan(object_to_pick, extra, support_surface_name, single)
        return self.offer_grasps(object_to_pick, extra, support_surface_name, False)

    def single_plan_for(self, untangle, open_set):
        '''
        (careful feature flag ~mtc_single_plan_pick, default false): (poses before the grasp, pose after the lift)
        when this pick plans them and the grasp as one MTC task: a closed-set pick with MTC; None otherwise (the old
        way). ~mtc_single_plan_pick_end_pose (default transport, empty = none) is the pose after the lift.
        '''
        from grasplan import mtc_pick_place
        if open_set or not mtc_pick_place.single_plan_pick() or getattr(self, 'mtc', None) is None:
            return None
        if not mtc_pick_place.monitor_resets_at_trajectory_start():
            # the guard checks the legs apart, as the monitor sees them only when it starts afresh at each one; without
            # it the whole path would be refused for nearly every grasp (the legs leave the chain taut): the old way
            rospy.logwarn('single plan skipped: the cable monitor does not start afresh at each trajectory '
                          '(cable_model/reset_at_trajectory_start is off), the old way')
            return None
        single = (list(untangle), mtc_pick_place.single_plan_end_pose())
        if not single[0] and not single[1]:
            return None
        if single[0] and mtc_pick_place.plan_pick_during_start_move():
            rospy.loginfo('single plan: ~plan_pick_during_start_move is on too; the single plan moves through the '
                          'untangle poses itself, no start move')
        return single

    def offer_single_plan(self, object_to_pick, grasps, support_surface_name, single):
        '''
        offer the grasps as single-plan tasks (the untangle poses, the grasp and the end pose in one MTC task);
        when none of them could be planned and the arm did not move, the old way: the poses one by one, then the pick.
        The MoveIt error code of the last try, False when preempted.
        '''
        before, end = single
        rospy.loginfo(f'single plan: {before} + pick of {object_to_pick.get_object_class_and_id_as_string()}'
                      f'{f" + {end}" if end else ""} as one MTC task')
        self.mtc.single_plan = single
        self.mtc.untangle_leg_refused = ''
        try:
            result = self.offer_grasps(object_to_pick, grasps, support_surface_name, False)
        finally:
            self.mtc.single_plan = None
        if result == MoveItErrorCodes.SUCCESS:
            if end and self.mtc.end_move_done:
                rospy.loginfo(f'single plan: picked and at {end}')
            elif end and getattr(self.mtc, 'end_move_failure', ''):
                # the caller's next arm move must know (e.g. a protective stop of the cable monitor is still on)
                self.pick_note = f'the move to {end} failed: {self.mtc.end_move_failure}, the arm is not at {end}'
                rospy.logwarn(f'single plan: picked, but {self.pick_note}')
            elif end:
                rospy.loginfo(f'single plan: picked (not moved to {end}: the lift was replanned)')
            return result
        if result is False or result is None or self.pick_action_server.is_preempt_requested():
            return result
        untangle_failure = getattr(self.mtc, 'untangle_failure', '') if self.mtc.executed else ''
        if untangle_failure:
            # the old way goes on after a failed untangle move: so does the single plan, before anything was grasped
            rospy.logwarn(f'single plan: {untangle_failure}; the old way from here: the untangle poses one by one, '
                          f'then the pick')
        elif not self.arm_did_not_move(result):
            return result
        elif self.mtc.untangle_leg_refused:
            rospy.logwarn(f'single plan: refused by the cable guard at {self.mtc.untangle_leg_refused}, the old way: '
                          f'the untangle poses one by one, then the pick')
        else:
            rospy.logwarn('single plan: no grasp could be planned as one task, the old way: the untangle poses one by '
                          'one, then the pick')
        for arm_pose in before:
            rospy.loginfo(f'going to intermediate arm pose {arm_pose} to disentangle cable')
            self.move_arm_to_posture(arm_pose)
        if self.pick_action_server.is_preempt_requested():
            return False
        result = self.offer_grasps(object_to_pick, grasps, support_surface_name, False)
        single_reason = untangle_failure or (f'the cable guard refused {self.mtc.untangle_leg_refused}'
                                             if self.mtc.untangle_leg_refused else '')
        if result != MoveItErrorCodes.SUCCESS and result is not False and single_reason:
            # the agent gets why the single plan was given up too, not only the old way's reason
            # the raw reason: failure_text() explains a cable guard refusal once, over the whole text
            old = (getattr(self, 'pick_failure_reason', '') or getattr(self.mtc, 'failure_reason', '')
                   or f'MoveIt error {result}')
            self.pick_failure_reason = f'single plan given up ({single_reason}); then the old way failed: {old}'
        return result

    def grasp_funnel_start(self, object_name, object_pose):
        '''
        ~open_set_grasp_funnel_markers (debug output, default false, read once per pick): shows how the open-set grasps
        thin out step by step. Each grasp_funnel call of this pick then publishes the grasps that survived that step as
        arrows in a namespace named after the step on the latched ~grasp_funnel MarkerArray, together with the earlier
        steps of the pick and a count label per step above the object, and all steps with their counts and grasp ids
        as JSON on the latched ~grasp_funnel_summary. Off, nothing is advertised or published. The grasps and their
        order never change.
        '''
        self.funnel = None
        if object_pose is None or not rospy.get_param('~open_set_grasp_funnel_markers', False):
            return
        if getattr(self, 'funnel_publishers', None) is None:
            self.funnel_publishers = (
                rospy.Publisher('~grasp_funnel', MarkerArray, queue_size=1, latch=True),
                rospy.Publisher('~grasp_funnel_summary', String, queue_size=1, latch=True),
            )
        markers = MarkerArray()
        markers.markers.append(delete_all_marker(object_pose.header))   # the previous pick's arrows go
        self.funnel = {'object': object_name, 'pose': copy.deepcopy(object_pose), 'markers': markers, 'steps': []}

    def grasp_funnel(self, step, grasps):
        '''publish the grasps that survived step (see grasp_funnel_start); returns grasps unchanged'''
        funnel = getattr(self, 'funnel', None)
        if funnel is None:
            return grasps
        shown = [grasp for grasp in grasps or [] if grasp is not None]
        header = shown[0].grasp_pose.header if shown else funnel['pose'].header
        funnel['markers'].markers.extend(funnel_step_markers(header, step, len(funnel['steps']), shown, funnel['pose']))
        funnel['steps'].append({'step': step, 'count': len(shown), 'ids': [grasp.id for grasp in shown]})
        markers_publisher, summary_publisher = self.funnel_publishers
        markers_publisher.publish(funnel['markers'])
        summary_publisher.publish(String(data=json.dumps({'object': funnel['object'], 'steps': funnel['steps']})))
        return grasps

    def grasp_funnel_ranked(self, offered):
        '''the funnel steps of reachable_external_grasps: ik_reachable (an IK solution, also one in collision only),
        cable_pass (with the guard on: the leading grasps of offered that the cable ranking predicts to pass, tried
        first) and offered (every grasp handed to MTC, cut to ~external_grasp_max_attempts: the cable_pass ones, then
        the held-back rest, tried only after all of those failed). cable_pass ranks and removes nothing, so offered can
        be larger.'''
        if getattr(self, 'funnel', None) is None:
            return
        prefilter = getattr(self, 'ik_prefilter', None)
        if prefilter is not None:
            reachable, _, colliding = prefilter
            self.grasp_funnel('ik_reachable', reachable + colliding)
        if getattr(self.mtc, 'cable_guard', None) is not None:
            self.grasp_funnel('cable_pass', offered[: self.cable_gate_passing])
        self.grasp_funnel('offered', offered)

    def retract_after_failure(self, what):
        '''
        a failed pick that moved the arm leaves it over the table (Oscar 2026-09-28, banana: "after failing it should
        retract the arm, not leave the arm in the open"): the gripper was opened already, the arm goes back to
        ~retract_pose_after_failure (default transport, empty = stays) with the guarded named move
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

    def shape_rule(self, external_object):
        '''
        careful flag ~grasp_shape_features (code default off): the grasp-type rule from the shape features the
        perception measured from the object's point cloud (grasplan.shape_grasp_choice: top_only, side_standing,
        side_short_axis or auto), logged with its reason; None when the flag is off, the detection carries no valid
        features or the rule is auto, so the box rules decide as before. Limits: ~open_set_low_object_max_height,
        ~shape_sphere_top_max_height, ~shape_side_min_height.
        '''
        if not rospy.get_param('~grasp_shape_features', False) or external_object is None:
            return None
        features = features_from_message(external_object.shape) if hasattr(external_object, 'shape') else None
        if features is None:
            rospy.loginfo('shape features: none in the detection, the box rules decide')
            return None
        rule, why = choose_grasp_rule(
            features,
            low_max_height=rospy.get_param('~open_set_low_object_max_height', LOW_OBJECT_MAX_HEIGHT),
            sphere_top_max_height=rospy.get_param('~shape_sphere_top_max_height', SPHERE_TOP_MAX_HEIGHT),
            side_min_height=rospy.get_param('~shape_side_min_height', SIDE_MIN_HEIGHT),
        )
        rospy.loginfo(f'shape features: rule {rule} ({why})')
        return None if rule == AUTO else rule

    def top_grasps_for_low_objects(self, grasps, widths, object_pose, bounding_box, external_object=None):
        '''
        Oscar (2026-09-28, real strawberry): a very low object is grasped from the top only. Low: its box
        (object_pose orientation, gravity-aligned frame) lower than ~open_set_low_object_max_height, or both horizontal
        sides below ~open_set_small_object_max_footprint (0 = off; a small object without real depth gets a filled-in,
        too tall box). Open-set grasps more than ~open_set_low_object_max_tilt_deg off vertical are dropped (0 = rule
        off); the caller lowers the others to the fingertip clearance (raise_low_grasps sink) and falls back to the
        top-down grasps when none is left. Returns (grasps, widths, low).
        '''
        max_tilt = rospy.get_param('~open_set_low_object_max_tilt_deg', LOW_OBJECT_MAX_TILT_DEG)
        if max_tilt <= 0.0 or not grasps or not bounding_box or object_pose is None:
            return grasps, widths, False
        o = object_pose.pose.orientation
        rotation = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3].tolist()
        max_height = rospy.get_param('~open_set_low_object_max_height', LOW_OBJECT_MAX_HEIGHT)
        max_footprint = rospy.get_param('~open_set_small_object_max_footprint', SMALL_OBJECT_MAX_FOOTPRINT)
        rule = self.shape_rule(external_object)   # flag ~grasp_shape_features
        if rule in (SIDE_STANDING, SIDE_SHORT_AXIS):
            return grasps, widths, False
        if rule != TOP_ONLY and not is_low_object(bounding_box, rotation, max_height, max_footprint):
            return grasps, widths, False
        kept, kept_widths, dropped = [], [], []
        for grasp, width in zip(grasps, widths):
            o = grasp.grasp_pose.pose.orientation
            tilt = tilt_from_vertical_deg(tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])[:3, 0])
            if tilt <= max_tilt:
                kept.append(grasp)
                kept_widths.append(width)
            else:
                dropped.append(f'{grasp.id} {tilt:.0f}')
        height, footprint = box_height_and_footprint(bounding_box, rotation)
        rospy.loginfo(
            f'low object ({height * 100:.1f} cm tall, '
            f'{footprint * 100:.1f} cm wide): top grasps only, {len(kept)} of '
            f'{len(grasps)} within {max_tilt:.0f} deg of vertical'
            + (f', dropped (deg off vertical): {", ".join(dropped)}' if dropped else '')
            + ('' if kept else '; the top-down fallback grasps instead')
        )
        return kept, kept_widths, True

    def standing_tilt_band_grasps(self, grasps, widths, object_pose, bounding_box):
        '''
        careful flag ~grasp_standing_tilt_band (off in code): for a standing elongated object taller than
        LOW_OBJECT_MAX_HEIGHT (box shape only) the open-set grasps whose approach lies between
        ~grasp_standing_tilt_band_min_deg (25) and ~grasp_standing_tilt_band_max_deg (65) off vertical are dropped before
        the cable ranking: the tilted side grasps pinch the rim and the object tips at the place. When none is left the
        unfiltered grasps stay (log line), so the pick is never worse than before. Every dropped grasp is logged with its
        tilt. Returns (grasps, widths).
        '''
        if not rospy.get_param('~grasp_standing_tilt_band', False) or not grasps or not bounding_box or object_pose is None:
            return grasps, widths
        o = object_pose.pose.orientation
        rotation = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3].tolist()
        if not is_standing_elongated(bounding_box, rotation, min_height=rospy.get_param(
                '~open_set_low_object_max_height', LOW_OBJECT_MAX_HEIGHT)):
            dims = sorted(float(v) for v in bounding_box)
            rospy.loginfo(f'standing tilt band: object not standing elongated (height '
                          f'{box_height_and_footprint(bounding_box, rotation)[0]:.3f} m, elongation '
                          f'{dims[2] / dims[1] if dims[1] > 0.0 else 0.0:.2f} of at least {CYLINDER_MIN_ELONGATION}): '
                          f'all {len(grasps)} grasps kept')
            return grasps, widths
        low = rospy.get_param('~grasp_standing_tilt_band_min_deg', STANDING_BAND_MIN_TILT_DEG)
        high = rospy.get_param('~grasp_standing_tilt_band_max_deg', STANDING_BAND_MAX_TILT_DEG)
        kept, kept_widths, dropped = [], [], []
        for grasp, width in zip(grasps, widths):
            q = grasp.grasp_pose.pose.orientation
            tilt = tilt_from_vertical_deg(tf.transformations.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, 0])
            if in_tilt_band(tilt, low, high):
                dropped.append(f'{grasp.id} {tilt:.0f}')
            else:
                kept.append(grasp)
                kept_widths.append(width)
        if not dropped:
            rospy.loginfo(f'standing tilt band: no grasp of {len(grasps)} between {low:.0f} and {high:.0f} deg off vertical')
            return grasps, widths
        if not kept:
            rospy.logwarn(f'standing tilt band: all {len(grasps)} grasps are between {low:.0f} and {high:.0f} deg off '
                          f'vertical ({", ".join(dropped)}): keeping them (fallback)')
            return grasps, widths
        rospy.loginfo(f'standing tilt band: kept {len(kept)} of {len(grasps)} grasps, dropped (deg off vertical): '
                      f'{", ".join(dropped)}')
        return kept, kept_widths

    def align_jaws_to_box(self, grasps, widths, object_pose, bounding_box):
        '''
        ~open_set_align_jaw_to_box (default false, re-read per goal): a jaw across a box diagonal pinches two opposite
        edges and the object slides out in the lift (sim 2026-10-27, a flat box). Each near-vertical open-set grasp
        whose jaw is more than ALIGN_JAW_MIN_OFF_DEG off both horizontal axes of the target box gets a copy turned about
        its approach so the jaw lies along the nearest axis whose side fits the open gripper (grasp_scoring
        jaw_alignment_turn), offered right before it; the original stays as the next choice. The copy is also moved
        along its jaw so the jaw's midline passes through the box centre: turned about an off-centre tcp (AnyGrasp
        grasps sit up to ~4.5 cm off the centre), the jaws would close beside the box end (sim 2026-10-27: closed to
        1.45 cm, the box lost); its height and its place along the faces stay. Round boxes keep their grasps (any turn
        holds the same). Returns (grasps, widths); a copy's width is at least the side it closes on.
        ~open_set_align_jaw_narrowest_side (default false, re-read per goal, only with the flag above): the first copy
        closes across the narrowest horizontal side that fits instead of the nearest one, also for a grasp that already
        closes across a wider side; the nearest-side copy, when it is another side, comes second, then the original.
        Then every grasp that closes across that narrowest side (copies and originals alike) moves ahead of all the
        others, each group in its quality order: MTC tries the grasps in the order given and AnyGrasp's quality would
        otherwise put a wide-side copy of a better grasp first (sim 2026-10-28: the executed grasp closed across the
        wider side). The cable ranking after this keeps each of its groups in this order, so a grasp the cable guard
        is predicted to refuse is still offered after the predicted-pass ones.
        The funnel markers show the result as the step jaw_aligned (only while the flag is on).
        '''
        if not rospy.get_param('~open_set_align_jaw_to_box', False):
            return grasps, widths
        if not grasps or not bounding_box or object_pose is None or is_compact_round(bounding_box):
            return grasps, widths
        frame = grasps[0].grasp_pose.header.frame_id
        if frame and object_pose.header.frame_id and object_pose.header.frame_id != frame:
            object_pose = self.transform_pose(object_pose, frame)
        o = object_pose.pose.orientation
        rotation = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3].tolist()
        c = object_pose.pose.position
        centre = (c.x, c.y, c.z)
        open_distance = self.grasp_planner.gripper_open_distance
        open_distance = open_distance[0] if isinstance(open_distance, (list, tuple)) else open_distance
        max_span = float(open_distance) - 2.0 * ALIGN_JAW_SIDE_CLEARANCE
        narrowest = rospy.get_param('~open_set_align_jaw_narrowest_side', False)
        aligned, aligned_widths, added = [], [], []
        for grasp, width in zip(grasps, widths):
            o = grasp.grasp_pose.pose.orientation
            axes = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3]
            for turn, span in jaw_alignment_turns(axes[:, 0], axes[:, 1], bounding_box, rotation, max_span,
                                                  narrowest=narrowest):
                twin = copy.deepcopy(grasp)
                twin.id = f'{grasp.id}_aligned{turn:+.0f}'
                m = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w]).dot(
                    tf.transformations.rotation_matrix(math.radians(turn), (1, 0, 0)))
                q = tf.transformations.quaternion_from_matrix(m)
                p = twin.grasp_pose.pose.orientation
                p.x, p.y, p.z, p.w = q
                position = twin.grasp_pose.pose.position
                shift = jaw_centring_shift(m[:3, 1], (position.x, position.y, position.z), centre)
                position.x, position.y, position.z = position.x + shift[0], position.y + shift[1], position.z + shift[2]
                aligned.append(twin)
                aligned_widths.append(max(float(width), span))
                added.append(f'{grasp.id} {turn:+.0f} onto {span * 100:.1f} cm, '
                             f'moved {math.sqrt(sum(v * v for v in shift)) * 100:.1f} cm')
            aligned.append(grasp)
            aligned_widths.append(width)
        rospy.loginfo(f'jaw along the box{" (narrowest side first)" if narrowest else ""}: {len(added)} turned '
                      f'copies of {len(grasps)} grasps, each offered right before its original'
                      + (f' (deg about the approach, side closed on, move to the box centre line): {", ".join(added)}'
                         if added else ''))
        if narrowest:
            narrow = []
            for grasp in aligned:
                o = grasp.grasp_pose.pose.orientation
                axes = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3]
                narrow.append(closes_on_narrowest_side(axes[:, 0], axes[:, 1], bounding_box, rotation, max_span))
            order = [i for i, n in enumerate(narrow) if n] + [i for i, n in enumerate(narrow) if not n]
            aligned, aligned_widths = [aligned[i] for i in order], [aligned_widths[i] for i in order]
            rospy.loginfo(f'jaw along the box: {sum(narrow)} of {len(narrow)} grasps close across the narrowest side '
                          f'that fits, offered before the others: {", ".join(aligned[i].id for i in range(sum(narrow)))}')
        self.grasp_funnel('jaw_aligned', aligned)
        return aligned, aligned_widths
    def note_regrasp_info(self, grasps, widths, object_pose, bounding_box, support_surface_name, open_set):
        '''
        flag ~grasp_regrasp_on_overclose: per grasp, tell the MTC executor the PERCEIVED width (m: AnyGrasp's jaw
        opening plus ~anygrasp_gripper_width_offset when ~anygrasp_use_gripper_width is on, or for the hand-made
        closed-set grasps the object box along the finger axis, never Gazebo's truth) and how deep a re-grasp after
        over-closing may go: the least of ~grasp_regrasp_max_depth (0.03), what the perceived box extends beyond the pad
        tips along the approach, and the room before the fingertips reach ~open_set_min_fingertip_height above the
        support. Below 5 mm (nothing beyond the tips: the banana end; the table; a low object) the grasp is shallow by
        design and the re-grasp skips it, with the reason in the log. raise_low_grasps marks the backed-off ones.
        closed-set grasps are only measured (the close is bounded by the configured width): no re-grasp, a log line.
        '''
        if self.mtc is None:
            return
        self.mtc.regrasp_info = {}
        if not (rospy.get_param('~grasp_regrasp_on_overclose', False) or rospy.get_param('~grasp_regrasp_log_only', False)
                or rospy.get_param('~grasp_standing_tilt_band', False)):
            return
        cap = rospy.get_param('~grasp_regrasp_max_depth', 0.03)
        frame = object_pose.header.frame_id if object_pose is not None else ''
        top = self.support_top_z(support_surface_name, frame) if support_surface_name else None
        min_fingertip = max(rospy.get_param('~open_set_min_fingertip_height', 0.0), 0.0)
        envelope = self.fingertip_envelope() if top is not None else None
        use_gripper_width = getattr(self.grasp_planner, 'anygrasp_use_gripper_width', False)
        offset = float(getattr(self.grasp_planner, 'anygrasp_gripper_width_offset', 0.0)) if use_gripper_width else 0.0
        for grasp, width in zip(grasps, widths):
            pose = grasp.grasp_pose.pose
            q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
            tcp = tf.transformations.quaternion_matrix(q)
            tcp[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
            opening = (width + offset) if (open_set and width) else None
            same_frame = grasp.grasp_pose.header.frame_id == frame
            box_width, source, confidence = None, 'opening' if opening else None, 'low'
            width_pinch = None
            if bounding_box and object_pose is not None and same_frame:
                o = object_pose.pose.orientation
                box = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])
                box[:3, 3] = [object_pose.pose.position.x, object_pose.pose.position.y, object_pose.pose.position.z]
                if open_set:   # closed-set grasps keep the box extent along the finger axis, measured only
                    box_in_tcp = np.linalg.inv(tcp).dot(box)
                    box_width, source, confidence = width_across_pads(bounding_box, box_in_tcp, opening)
                    width_pinch = pinch_width(bounding_box, box_in_tcp, opening, getattr(self, 'target_padding_left', 0.0))
                else:
                    box_width, source, confidence = self.box_width_for_grasp(grasp, object_pose, bounding_box), 'box', 'medium'
            # the AnyGrasp opening carries a margin over the object (T2: 10-30 mm), so it is only an upper bound; the
            # width is the footprint extent of the perceived box across the pads (no per-object knowledge of
            # open-set objects: a box with two equal sides is confidence low)
            perceived, disagree = perceived_width(opening, box_width)
            extent = self.box_width_for_grasp(grasp, object_pose, bounding_box) if same_frame else None
            info = {'width': perceived, 'width_open': opening, 'width_box': box_width, 'width_pinch': width_pinch,
                    'width_extent': extent,
                    'tilt_deg': closing_axis_tilt_deg(tcp[:3, :3]) if same_frame else None, 'disagree': disagree,
                    'source': source, 'confidence': confidence,
                    'open_set': open_set, 'max_depth': 0.0, 'reason': 'no box'}
            if perceived and bounding_box and object_pose is not None and grasp.grasp_pose.header.frame_id == frame:
                o = object_pose.pose.orientation
                box = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])
                box[:3, 3] = [object_pose.pose.position.x, object_pose.pose.position.y, object_pose.pose.position.z]
                beyond = box_max_x_in_tcp(bounding_box, np.linalg.inv(tcp).dot(box).tolist()) - pad_tip_x(
                    theta_for_gap(perceived))
                room = None
                if top is not None and envelope:
                    approach = tcp[:3, 0]
                    if approach[2] < -1e-3:
                        lowest = pose.position.z + lowest_point_offset(envelope, q, perceived)
                        room = (lowest - top - min_fingertip) / -approach[2]
                info['max_depth'], info['reason'] = regrasp_max_depth(beyond, cap, room)
            self.mtc.regrasp_info[grasp.id] = info

    def support_top_z(self, support_surface_name, frame):
        '''z of the top of the support surface's boxes in frame, None if unknown'''
        support = self.scene_objects([support_surface_name]).get(support_surface_name)
        if support is None or not support.primitives or support.header.frame_id != frame:
            return None
        return max(support.pose.position.z + pose.position.z + primitive.dimensions[2] / 2.0
                   for primitive, pose in zip(support.primitives, support.primitive_poses))

    @staticmethod
    def box_width_for_grasp(grasp, object_pose, bounding_box):
        '''the object box's extent along the grasp's finger axis (TCP y), None without a box or pose (closed-set grasps)'''
        if not bounding_box or object_pose is None:
            return None
        o, g = object_pose.pose.orientation, grasp.grasp_pose.pose.orientation
        r_obj = tf.transformations.quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3]
        y_tcp = tf.transformations.quaternion_matrix([g.x, g.y, g.z, g.w])[:3, 1]
        return box_extent_along(bounding_box, r_obj, y_tcp)

    def raise_low_grasps(self, grasps, support_surface_name, widths=None, sink=False):
        '''
        AnyGrasp does not know the Robotiq 140 fingers, so for small objects it proposes grasps whose fingers would
        go into the table (a strawberry, a banana). Two limits above the top of the support surface (m, 0 =
        off, re-read on every goal), the higher requirement wins:
        ~open_set_min_grasp_height: of the TCP.
        ~open_set_min_fingertip_height: of the lowest fingertip point while the gripper closes from open down to the
        grasp width (widths, AnyGrasp jaw opening per grasp; 0 or missing = fully closed), from the URDF: on a tilted
        grasp the lower finger dips below the TCP, and the 140's tips move 2.4 cm forward while closing.
        A grasp that is too low is moved back along its approach axis (TCP +x) until both hold, at most
        ~open_set_max_grasp_backoff (m, 0 = no limit): further back the fingers would close on air, so such a grasp
        is dropped, as is a grasp approaching sideways (less than 17 degrees downwards) whose fingertips are too low
        (backing off does not raise it). sink (a low object, top grasps only): a grasp higher than both limits is moved
        down along its approach to them, like the top-down fallback, so the fingers close around the object rather
        than on its top (~open_set_low_object_sink, default true). Returns the grasps to try.
        '''
        min_height = rospy.get_param('~open_set_min_grasp_height', 0.0)
        min_fingertip_height = rospy.get_param('~open_set_min_fingertip_height', 0.0)
        max_backoff = rospy.get_param('~open_set_max_grasp_backoff', 0.0)
        # grasp id -> how far it was moved back (m, 0 = not moved back, a sink forward counts as 0), read by
        # prefer_less_backoff; a grasp the step did not measure (early return, object not on this surface) has none
        self.grasp_backoff = {}
        if (min_height <= 0.0 and min_fingertip_height <= 0.0) or not support_surface_name or not grasps:
            return grasps
        support = self.scene_objects([support_surface_name]).get(support_surface_name)
        frame = grasps[0].grasp_pose.header.frame_id
        if support is None or not support.primitives or support.header.frame_id != frame:
            rospy.logwarn(f'open-set grasp height: no {support_surface_name} box in frame {frame}, grasps unchanged')
            return grasps
        top = -float('inf')
        for primitive, pose in zip(support.primitives, support.primitive_poses):
            top = max(top, support.pose.position.z + pose.position.z + primitive.dimensions[2] / 2.0)
        envelope = self.fingertip_envelope() if min_fingertip_height > 0.0 else None
        widths = list(widths) if widths is not None else [0.0] * len(grasps)
        sink = sink and rospy.get_param('~open_set_low_object_sink', True)
        kept, raised, dropped, lowered = [], [], [], []
        for grasp, width in zip(grasps, widths):
            pose = grasp.grasp_pose.pose
            q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
            approach = tf.transformations.quaternion_matrix(q)[:3, 0]
            if pose.position.z < top - 0.05:
                kept.append(grasp)
                continue  # the object is not on this surface (e.g. fell to the floor): back-off unknown
            # -inf: no TCP limit (a sink then goes by the fingertips only)
            missing = top + min_height - pose.position.z if min_height > 0.0 else -float('inf')
            if envelope:
                lowest = pose.position.z + lowest_point_offset(envelope, q, width)
                missing = max(missing, top + min_fingertip_height - lowest)
            if missing <= 0.0:
                if sink and -float('inf') < missing < 0.0 and approach[2] <= -0.3:
                    shift = missing / -approach[2]   # negative: forward along the approach, down
                    pose.position.x -= shift * approach[0]
                    pose.position.y -= shift * approach[1]
                    pose.position.z -= shift * approach[2]
                    lowered.append(f'{grasp.id} {missing * 100:.1f} cm')
                self.grasp_backoff[grasp.id] = 0.0
                kept.append(grasp)
                continue
            if approach[2] > -0.3:
                if envelope and lowest < top + min_fingertip_height:
                    dropped.append(f'{grasp.id} ({(lowest - top) * 100:+.1f} cm)')
                else:
                    self.grasp_backoff[grasp.id] = 0.0
                    kept.append(grasp)
                continue
            shift = missing / -approach[2]
            if 0.0 < max_backoff < shift:
                dropped.append(f'{grasp.id} (needs {shift * 100:.1f} cm back)')
                continue
            pose.position.x -= shift * approach[0]
            pose.position.y -= shift * approach[1]
            pose.position.z -= shift * approach[2]
            raised.append(f'{grasp.id} +{missing * 100:.1f} cm')
            self.grasp_backoff[grasp.id] = shift
            mtc = getattr(self, 'mtc', None)
            info = getattr(mtc, 'regrasp_info', {}).get(grasp.id) if mtc is not None else None
            if info is not None:   # backed off from the table on purpose, the re-grasp must not push it deeper
                info['max_depth'], info['reason'] = 0.0, 'backoff'
            kept.append(grasp)
        if raised:
            rospy.loginfo(f'raised {len(raised)} of {len(grasps)} grasps (tcp {min_height * 100:.1f} cm, fingertips '
                          f'{min_fingertip_height * 100:.1f} cm above {support_surface_name}, top {top:.3f}): '
                          f'{", ".join(raised)}')
        if lowered:
            rospy.loginfo(f'lowered {len(lowered)} of {len(grasps)} top grasps of a low object to the clearance above '
                          f'{support_surface_name} (tcp {min_height * 100:.1f} cm, fingertips '
                          f'{min_fingertip_height * 100:.1f} cm, top {top:.3f}): {", ".join(lowered)}')
        if dropped:
            rospy.loginfo(f'dropped {len(dropped)} grasps that cannot keep the fingertips '
                          f'{min_fingertip_height * 100:.1f} cm above {support_surface_name} (sideways, or more than '
                          f'{max_backoff * 100:.1f} cm back): '
                          f'{", ".join(dropped)}')
        return kept

    def prefer_less_backoff(self, grasps):
        '''
        ~open_set_prefer_less_backoff (off by default, re-read on every goal): the grasps come in steps of how far
        raise_low_grasps moved them back along their approach (5 mm, smallest first), each step in its previous order:
        the further back, the less of the pads reaches around the object (rig, heavy lying can, approach 39 deg off
        vertical: moved back 0.9 cm held, 1.3 cm dropped). A heuristic, no guarantee of a firmer grasp. Done once,
        before the IK pre-filter, whose two groups (collision-free IK first) and the cable ranking after it partition
        stably: the keys are cable pass, collision-free IK, back-off step, previous order. The offer limit
        (~external_grasp_max_attempts) cuts after this order, so it changes which grasps are offered, not only their
        order (limit_offer logs the steps it kept). A grasp without a measured back-off counts as 0 ("unknown" in the
        log). Order only: every offered grasp is planned and checked as before.
        '''
        if not grasps or not prefer_less_backoff_on():
            return grasps
        backoff = getattr(self, 'grasp_backoff', None) or {}
        ordered = order_by_backoff(grasps, [backoff.get(g.id) for g in grasps])
        rospy.loginfo('prefer less back-off: grasps in order of how far they were moved back: ' + ', '.join(
            f'{g.id} ' + (f'{backoff[g.id] * 100:.1f} cm' if g.id in backoff else 'unknown') for g in ordered))
        return ordered

    def add_fallback_reason(self):
        '''
        the pick failed after only the top-down fallback grasps were planned: its failure text also says why no
        open-set grasp was offered (e.g. none within the arm's reach), not only that the fallback found no plan
        '''
        why = getattr(self, 'topdown_fallback_reason', '')
        if not why:
            return
        mtc = getattr(self, 'mtc', None)
        reason = getattr(self, 'pick_failure_reason', '') or (mtc.failure_reason if mtc is not None else '')
        self.fail(f'{reason} (only the top-down fallback grasps were tried: {why})')

    def fail(self, reason):
        '''Log why the pick cannot go on and keep it for the action's status text; returns False'''
        rospy.logerr(reason)
        self.pick_failure_reason = reason
        return False

    def pick_tried_text(self, object_to_pick):
        '''"12 grasps of relay_1 tried, 4.1 s": every grasp handed to MoveIt or MTC in this pick (batches, retry from
        the start pose, top-down fallback), for the failure text'''
        started = getattr(self, 'pick_started', None)
        return tried_text(getattr(self, 'grasps_tried', 0), 'grasp',
                          f'of {object_to_pick.get_object_class_and_id_as_string()}',
                          time.time() - started if started else 0.0)

    def failure_text(self):
        '''Why the last pick failed: a check before MTC, else MTC's reason, else empty'''
        reason = getattr(self, 'pick_failure_reason', '')
        if not reason and getattr(self, 'mtc', None) is not None:
            reason = self.mtc.failure_reason
        return cable_detour.explain_refusal(reason) + (getattr(self, 'retract_failure', '') if reason else '')

    def start_pose_failed(self):
        '''the arm could not reach the open-set pick start pose: the pick stops, the reason goes to the action text'''
        reason = f'could not move the arm to {self.pick_start_failed!r} before planning the grasp'
        if getattr(self, 'pick_start_refused', ''):
            reason = f'pick start move refused by the cable guard ({self.pick_start_refused})'
        rospy.logerr(reason)
        if self.mtc is not None:
            self.mtc.failure_reason = reason
        return False

    def settle_pick_start(self, ranked, reachable, solutions, colliding, start):
        '''
        The open-set grasps were ranked from the current arm state (IK seeded there, cable prediction from
        there). Plan from here, without the move to the start pose, when the first grasp to be tried is predicted to
        pass the cable gate and turns wrist_3 by at most ~open_set_pick_from_current_max_wrist_3_deg (default 90; the
        swing from the upside-down grasp view that the start pose avoids was 139 deg, real T1 2026-09-28). Otherwise move
        to the start pose now and rank again from there, with the same IK solutions. Returns the grasps to offer;
        [] with self.pick_start_failed set when the move failed.
        '''
        if not ranked:
            return ranked   # nothing reachable: the top-down fallback, if any, is planned from the start pose
        pose, self.deferred_start_pose = self.deferred_start_pose, ''
        reason = self.current_state_unsuitable(ranked[0], dict(zip((g.id for g in reachable), solutions)), start)
        if reason is None:
            self.stayed_for_pick = pose
            rospy.loginfo(f'planning the grasp from the current arm state, without the move to {pose}')
            return ranked
        rospy.loginfo(f'moving the arm to {pose} before planning the grasp: {reason}')
        if not self.move_arm_to_pick_start(pose):
            self.pick_start_failed = pose
            return []
        state = self.robot.get_current_state()
        return self.rank_by_predicted_cable_stretch(reachable, solutions, state.joint_state) + colliding

    def current_state_unsuitable(self, first, solutions_by_id, start):
        '''why the current arm state is no start for the first grasp (settle_pick_start), None when it is'''
        solution = solutions_by_id.get(first.id)
        if solution is None:
            return f'{first.id} has only an IK solution in collision'
        guard = self.mtc.cable_guard if self.mtc is not None else None
        if guard is not None and self.cable_gate_passing < 1:
            return 'no grasp is predicted to pass the cable guard from here'
        limit = math.radians(rospy.get_param('~open_set_pick_from_current_max_wrist_3_deg', 90.0))
        now = dict(zip(start.name, start.position)) if start is not None else {}
        goal = dict(zip(solution.name, solution.position))
        wrist_3 = next((name for name in goal if name.endswith('wrist_3_joint')), None)
        if wrist_3 is None or wrist_3 not in now:
            return 'wrist_3 unknown'
        turn = abs(goal[wrist_3] - now[wrist_3])
        if turn > limit:
            return f'wrist_3 would turn {math.degrees(turn):.0f} deg (more than {math.degrees(limit):.0f})'
        return None

    def offer_grasps(self, object_to_pick, grasps, support_surface_name, external):
        '''
        offer_grasp_batches, and with ~grasp_pinch_retry_next (open-set picks with MTC) on: a pinch verdict does not end
        the pick, the arm backs out, returns to the pick start pose and the untried grasps the cable ranking predicts to
        pass are offered, up to ~grasp_pinch_retry_max (2) more times. All from the box perceived before the first close,
        with no new perception. It needs the arm cable plan check: without it the retry motions go unchecked and the sim
        monitor stopped the next grasp 3 of 3 times, so the pick then ends after the pinch as if the switch were off.
        '''
        if not (external and self.mtc is not None and rospy.get_param('~grasp_pinch_retry_next', False)):
            return self.offer_grasp_batches(object_to_pick, grasps, support_surface_name, external)
        name = object_to_pick.get_object_class_and_id_as_string()
        scene_object = self.scene.get_objects([name]).get(name)
        limit = int(rospy.get_param('~grasp_pinch_retry_max', PINCH_RETRY_MAX))
        pinches = []
        while True:
            result = self.offer_grasp_batches(object_to_pick, grasps, support_surface_name, True)
            moved, reason = self.mtc.executed, self.mtc.failure_reason
            if pinches:   # the arm moved for the first pinch, also when this pass planned nothing
                self.mtc.executed = True
                if result not in (MoveItErrorCodes.SUCCESS, None, False):
                    self.mtc.failure_reason = '; '.join(pinches + [reason])
                    if not moved:   # nothing closed in this pass: the object leaves the scene as after any failed close
                        self.remove_from_scene(name)
            if not (moved and self.mtc.pinch_verdict) or self.pick_action_server.is_preempt_requested():
                return result
            if self.mtc.cable_guard is None:
                rospy.logwarn(f'pinch retry of {name} skipped: the arm cable plan check is off')
                return result
            pinches.append(reason)
            stop = self.pinch_retry_stop(name, grasps, scene_object, len(pinches), limit)
            if stop:
                rospy.logwarn(f'pinch retry of {name}: {stop}')
                self.mtc.failure_reason = '; '.join(pinches + [f'no other grasp tried: {stop}'])
                return result
            position = [g.id for g in grasps].index(self.mtc.executed_offer_id) + 1
            rospy.logwarn(f'pinch retry of {name}: offering the {self.cable_gate_passing - position} grasps ranked after '
                          f'{self.mtc.executed_offer_id} (retry {len(pinches)} of {limit})')
            grasps = grasps[position:self.cable_gate_passing]   # the held-back grasps are predicted to fail the guard
            self.cable_gate_passing = len(grasps)

    def pinch_retry_stop(self, name, grasps, scene_object, retries, limit):
        '''
        why no further grasp follows this pinch ('' when one does). When it is empty the arm has backed out and stands at
        ~open_set_pick_start_pose (empty = stays where it backed out to): the grasps were ranked and their IK pinned for
        a pick from there, not from next to the object, where the sim monitor stopped the next grasp's path twice.
        '''
        if retries > limit:
            return f'~grasp_pinch_retry_max ({limit}) reached'
        if self.mtc.executed_offer_id not in [g.id for g in grasps]:
            return f'the pinched grasp {self.mtc.executed_offer_id} is not in the offer'
        if self.mtc.executed_offer_id == grasps[-1].id:
            return 'no grasp left in the offer'
        if [g.id for g in grasps].index(self.mtc.executed_offer_id) + 1 >= self.cable_gate_passing:
            return 'no untried grasp is predicted to pass the cable guard'
        if scene_object is None:
            return f'{name} was not in the planning scene before the close'
        stop = self.mtc.leave_pinched_grasp(self.mtc.executed_grasp, scene_object)
        if stop:
            return stop
        pose = rospy.get_param('~open_set_pick_start_pose', 'transport')
        if pose and not self.move_arm_to_pick_start(pose):
            refused = getattr(self, 'pick_start_refused', '')
            return f'the arm could not return to {pose}' + (f' ({refused})' if refused else '')
        return ''

    def offer_grasp_batches(self, object_to_pick, grasps, support_surface_name, external):
        '''
        plan and execute the ranked grasps: in batches of ~external_grasp_batch_size (external = open-set), the cable
        gate's predicted-pass grasps first; the MoveIt error code of the last try, False when preempted
        '''
        batch = self.external_grasp_batch_size if external else 0
        planning_started = time.time()
        # cable gate: the grasps predicted to pass the cable guard go first in batches of their own; the rest is
        # offered only when all of them failed
        gated = external and 0 < self.cable_gate_passing < len(grasps)
        if (batch > 0 and len(grasps) > batch) or gated:
            result = None
            for start, end in gate_chunks(len(grasps), self.cable_gate_passing if gated else 0, batch):
                chunk = grasps[start:end]
                if gated and start == self.cable_gate_passing:
                    rospy.loginfo(f'cable gate: all {start} predicted-pass grasps failed, offering the '
                                  f'{len(grasps) - start} held back')
                rospy.loginfo(
                    f'trying grasps {start + 1}-{start + len(chunk)} of {len(grasps)} (best first, qualities '
                    f'{", ".join(f"{g.grasp_quality:.3f}" for g in chunk)})'
                )
                chunk_started = time.time()
                result = self._pick_with_action(object_to_pick, chunk, support_surface_name)
                rospy.loginfo(f'grasps {start + 1}-{start + len(chunk)}: result {result} after '
                              f'{time.time() - chunk_started:.1f} s ({time.time() - planning_started:.1f} s in total)')
                if result == MoveItErrorCodes.SUCCESS or result is None:
                    break
                if self.mtc is not None and self.mtc.executed:
                    break  # the arm moved (e.g. closed on nothing): report instead of retrying from a changed state
                if self.pick_action_server.is_preempt_requested():
                    return False   # preempted
        else:
            result = self._pick_with_action(object_to_pick, grasps, support_surface_name)
        return result

    def arm_did_not_move(self, result):
        '''whether a failed pick left the arm where it was: MTC knows, MoveIt's pickup only when planning failed'''
        if self.mtc is not None:
            return not self.mtc.executed and not getattr(self, 'detoured', '')
        return result in (MoveItErrorCodes.PLANNING_FAILED, MoveItErrorCodes.NO_IK_SOLUTION)

    def support_top(self, support_surface_name, frame):
        '''top z of the support surface box in frame, None if it is not in the planning scene in that frame'''
        if not support_surface_name:
            return None
        support = self.scene_objects([support_surface_name]).get(support_surface_name)
        if support is None or not support.primitives or support.header.frame_id != frame:
            return None
        return max(
            support.pose.position.z + pose.position.z + primitive.dimensions[2] / 2.0
            for primitive, pose in zip(support.primitives, support.primitive_poses)
        )

    def topdown_fallback_grasps(self, object_to_pick, object_pose, bounding_box, support_surface_name):
        '''
        ~open_set_topdown_fallback: when AnyGrasp offers no usable grasp of an open-set object, grasp it straight
        down from its box instead (grasplan.tools.topdown_grasps): closing across a horizontal box axis at most
        ~open_set_topdown_max_width wide (narrow one first, each also turned 180 degrees), the TCP as low as
        ~open_set_min_fingertip_height (lowest fingertip point) and ~open_set_min_grasp_height (TCP) above the support
        allow, and the pads reaching at least ~open_set_topdown_min_overlap below the object top. Returns MoveIt grasps
        (ids topdown_N), [] when off or impossible.
        '''
        if not rospy.get_param('~open_set_topdown_fallback', False):
            return []
        name = object_to_pick.get_object_class_and_id_as_string()
        frame = object_pose.header.frame_id
        top = self.support_top(support_surface_name, frame)
        envelope = self.fingertip_envelope()
        if top is None or not envelope:
            rospy.logwarn(f'top-down fallback for {name}: no {support_surface_name} box in {frame} or no fingertip '
                          'envelope, skipped')
            return []
        p, o = object_pose.pose.position, object_pose.pose.orientation
        poses, skipped = topdown_grasps(
            (p.x, p.y, p.z),
            (o.x, o.y, o.z, o.w),
            bounding_box,
            top,
            # over the whole closing motion: the perceived box is often wider than the object, the fingers close
            # further than its width and the Robotiq 140 tips move down while closing
            lambda q, width: lowest_point_offset(envelope, q, 0.0),
            rospy.get_param('~open_set_min_fingertip_height', 0.0),
            rospy.get_param('~open_set_min_grasp_height', 0.0),
            rospy.get_param('~open_set_topdown_max_width', 0.10),
            rospy.get_param('~open_set_topdown_min_overlap', 0.01),
            # the Robotiq 2F-140 knuckles and base start ~0.14 m above the TCP (URDF): a
            # taller object puts them inside its box
            rospy.get_param('~open_set_topdown_max_depth', 0.12),
        )
        if skipped:
            rospy.loginfo(f'top-down fallback for {name}: skipped {"; ".join(skipped)}')
        if not poses:
            rospy.logerr(f'top-down fallback for {name}: no grasp, box {[round(v, 3) for v in bounding_box]}')
            return []
        candidates = []
        for position, q, width in poses:
            candidate = GraspCandidate(quality=0.5, width=width)
            candidate.pose.position.x, candidate.pose.position.y, candidate.pose.position.z = position
            candidate.pose.orientation.x, candidate.pose.orientation.y = q[0], q[1]
            candidate.pose.orientation.z, candidate.pose.orientation.w = q[2], q[3]
            candidates.append(candidate)
        grasps = self.grasp_planner.make_grasps_msgs_from_candidates(
            name, candidates, frame, self.robot.arm.get_end_effector_link()
        )
        for i, grasp in enumerate(grasps):
            grasp.id = f'topdown_{i}'
        rospy.logwarn(
            f'top-down fallback for {name}: {len(grasps)} grasp(s), widths '
            f'{", ".join(f"{w * 100:.1f}" for _, _, w in poses)} cm, TCP '
            f'{(poses[0][0][2] - top) * 100:.1f} cm above {support_surface_name}'
        )
        return grasps

    def fingertip_envelope(self):
        '''fingertip corners in the TCP frame over the closing motion (tools.gripper_envelope), [] if unknown'''
        if self._fingertip_envelope is None:
            self._fingertip_envelope = []
            try:
                from urdf_parser_py.urdf import URDF

                robot = URDF.from_xml_string(rospy.get_param('robot_description'))
                tips = [
                    link
                    for link in self.robot.get_link_names(group=self.gripper_group_name)
                    if 'fingertip' in link
                ]
                actuated = self.gripper.get_active_joints()[0]
                self._fingertip_envelope = fingertip_envelope(
                    robot, self.robot.arm.get_end_effector_link(), tips, actuated
                )
                rospy.loginfo(f'fingertip envelope from {tips}, {actuated}: {len(self._fingertip_envelope)} samples')
            except Exception as e:  # keep picking with the TCP limit only
                rospy.logerr(f'no fingertip envelope, ~open_set_min_fingertip_height is ignored: {e}')
        return self._fingertip_envelope

    def _pick_with_moveit_commander(self, object_to_pick, grasps, support_surface_name):
        self.robot.arm.set_support_surface_name(support_surface_name)
        result = self.robot.arm.pick(object_to_pick.get_object_class_and_id_as_string(), grasps)
        return result

    def _pick_with_action(self, object_to_pick, grasps, support_surface_name):
        """
        Picks the object using the action client directly, bypassing the moveit_commander.
        This is so we can set the support_surface_name without also setting allow_gripper_support_collision to "true",
        otherwise there will be collisions.
        """
        result = None
        PICK_OBJECT_SERVER_NAME = 'pickup'
        self.grasps_tried = getattr(self, 'grasps_tried', 0) + len(grasps)

        if self.mtc is not None:
            return self._pick_with_mtc(object_to_pick, grasps, support_surface_name)

        action_client = self.pickup_action_client
        if action_client.wait_for_server(timeout=rospy.Duration(self.moveit_action_server_timeout)):
            rospy.loginfo(f'found {rospy.resolve_name(PICK_OBJECT_SERVER_NAME)} action server')
            goal = PickupGoal()
            goal.target_name = object_to_pick.get_object_class_and_id_as_string()
            goal.group_name = self.arm_group_name
            goal.possible_grasps = grasps
            goal.support_surface_name = support_surface_name
            goal.allowed_planning_time = self.planning_time
            goal.planning_options.planning_scene_diff.is_diff = True
            goal.planning_options.planning_scene_diff.robot_state.is_diff = True
            goal.planning_options.replan_delay = 2.0

            # move_group validates the grasp trajectories against the planning scene it
            # maintains, while planning the pick and again on every scene update during
            # execution, so the octomap exception has to live there and not only in this goal
            original_acm = self.read_allowed_collision_matrix() if self.allow_octomap_contact else None
            if original_acm is not None:
                self.publish_allowed_collision_matrix(
                    self.acm_allowing_octomap_contact(copy.deepcopy(original_acm), goal.target_name)
                )
            try:
                rospy.loginfo(
                    f'sending pick {object_to_pick.get_object_class_and_id_as_string()} goal '
                    f'to {rospy.resolve_name(PICK_OBJECT_SERVER_NAME)} action server'
                )
                rospy.loginfo(f'waiting for result from {rospy.resolve_name(PICK_OBJECT_SERVER_NAME)} action server')
                self.action_client_helper.send_goal_to_rogue_server_and_wait(goal, action_client, patience_timeout=0.1)
                pickup_result = action_client.get_result()
                result = pickup_result.error_code.val  # get moveit error code
                if result == MoveItErrorCodes.SUCCESS:
                    executed = pickup_result.grasp
                    rospy.loginfo(
                        f'moveit executed grasp {executed.id!r} (quality {executed.grasp_quality:.3f}) out of '
                        f'{len(grasps)} offered'
                    )
            finally:
                if original_acm is not None:
                    rospy.loginfo(f'restoring the allowed collision matrix, {OCTOMAP_COLLISION_NAME} blocks again')
                    self.publish_allowed_collision_matrix(original_acm)
        else:
            rospy.logerr(
                f'action server {rospy.resolve_name(PICK_OBJECT_SERVER_NAME)} was not found within '
                f'{self.moveit_action_server_timeout} s'
            )
        return result

    @timed('ik_prefilter')
    def reachable_external_grasps(self, grasps):
        '''
        External grasps whose grasp pose has an IK solution (compute_ik, seeded with the current state, no collision
        check: the fingers touch the object box there, which MTC allows), best first, at most
        external_grasp_max_attempts of them. Unfiltered when compute_ik is unavailable. With the MTC cable guard on,
        the grasps whose IK solution the guard's cable model predicts to pass come first (ranking only). The IK
        solutions of the offered grasps are handed to MTC (mtc.grasp_ik_states), which plans each grasp to exactly
        that joint state instead of solving IK again, so the ranked branch is the one planned.
        '''
        started = time.time()
        offered = len(grasps)
        self.ik_prefilter = None   # (reachable, solutions, colliding), re-ranked by a retry without a new IK
        if self.mtc is not None:
            self.mtc.grasp_ik_states = {}
            self.mtc.grasp_ik_branches = {}   # the cable-ranked IK branches per grasp
        if self.external_grasp_ik_prefilter and grasps:
            ik = rospy.ServiceProxy('compute_ik', GetPositionIK, persistent=True)
            try:
                ik.wait_for_service(2.0)
                state = self.robot.get_current_state()
                seed = self.ik_seed_state(state)
                reachable, solutions, colliding = [], [], []
                # with the strict contact order MTC's grasp IK rejects solutions that collide with the object,
                # so the ranked (and pinned) solution must be collision-free too; grasps whose only solution collides
                # (e.g. with the octomap, which MTC may touch) stay offered, after the others and not pinned
                strict = bool(getattr(self.mtc, 'strict_contact_order', False)) if self.mtc is not None else False
                ik_timeout = external_grasp_ik_timeout()
                for grasp in grasps:
                    response = None
                    for avoid_collisions in ((True, False) if strict else (False,)):
                        request = GetPositionIKRequest()
                        request.ik_request.group_name = self.arm_group_name
                        request.ik_request.robot_state = seed
                        request.ik_request.avoid_collisions = avoid_collisions
                        request.ik_request.ik_link_name = self.robot.arm.get_end_effector_link()
                        request.ik_request.pose_stamped = grasp.grasp_pose
                        request.ik_request.timeout = rospy.Duration(ik_timeout)
                        response = ik(request)
                        if response.error_code.val == MoveItErrorCodes.SUCCESS:
                            break
                    if response.error_code.val != MoveItErrorCodes.SUCCESS:
                        continue
                    if strict and not avoid_collisions:
                        colliding.append(grasp)
                    else:
                        reachable.append(grasp)
                        solutions.append(self.least_stretch_branch(ik, request, response.solution.joint_state,
                                                                   state.joint_state, grasp.id))
                rospy.loginfo(f'IK pre-filter ({ik_timeout * 1000:.0f} ms per call): '
                              f'{len(reachable) + len(colliding)} of {offered} grasps reachable'
                              + (f', {len(colliding)} of them only with a colliding IK solution' if strict else '')
                              + f' ({time.time() - started:.1f} s)')
                self.ik_prefilter = (reachable, solutions, colliding)
                grasps = self.rank_prefiltered(state.joint_state, settle=True)
            except (rospy.ROSException, rospy.ServiceException) as e:
                rospy.logwarn(f'IK pre-filter skipped, compute_ik unavailable: {e}')
            finally:
                ik.close()
        return self.limit_offer(grasps)

    def rank_prefiltered(self, start, settle=False):
        '''
        the IK pre-filter's grasps ranked by the cable stretch predicted from start (sensor_msgs/JointState), the
        ranked IK solutions pinned in MTC; settle: decide first whether the pick starts from here
        (settle_pick_start). Also used by the retry from the start pose, which needs no new IK.
        '''
        reachable, solutions, colliding = self.ik_prefilter
        grasps = self.rank_by_predicted_cable_stretch(reachable, solutions, start) + colliding
        if settle and getattr(self, 'deferred_start_pose', ''):
            grasps = self.settle_pick_start(grasps, reachable, solutions, colliding, start)
        if self.mtc is not None:
            by_id = {grasp.id: solution for grasp, solution in zip(reachable, solutions)}
            offered_ids = [g.id for g in grasps[: self.external_grasp_max_attempts or len(grasps)]]
            self.mtc.grasp_ik_states = {i: by_id[i] for i in offered_ids if i in by_id}
        return grasps

    def limit_offer(self, grasps):
        '''at most ~external_grasp_max_attempts grasps; the cable gate count follows'''
        if 0 < self.external_grasp_max_attempts < len(grasps):
            rospy.loginfo(f'offering the best {self.external_grasp_max_attempts} of {len(grasps)} grasps')
            backoff = getattr(self, 'grasp_backoff', None) or {}
            if backoff and prefer_less_backoff_on():
                # the limit cuts after the back-off order: which grasps are offered changes, so say per group
                cut = grasps[: self.external_grasp_max_attempts]
                free = {g.id for g in (getattr(self, 'ik_prefilter', None) or ([], [], []))[0]}
                rospy.loginfo(
                    'prefer less back-off: before / after the offer limit: '
                    f'predicted cable pass {self.cable_gate_passing} / '
                    f'{min(self.cable_gate_passing, len(cut))}, collision-free IK '
                    f'{sum(g.id in free for g in grasps)} / {sum(g.id in free for g in cut)}; per back-off step '
                    f'(5 mm) {backoff_step_counts(grasps, backoff)} / {backoff_step_counts(cut, backoff)}')
            grasps = grasps[: self.external_grasp_max_attempts]
        self.cable_gate_passing = min(self.cable_gate_passing, len(grasps))
        if self.cable_gate_passing:
            rospy.loginfo(f'cable gate: {self.cable_gate_passing} predicted-pass offered first, '
                          f'{len(grasps) - self.cable_gate_passing} held back')
        return grasps

    def ik_seed_state(self, state):
        '''
        the robot state that seeds the IK pre-filter: the current one, or, while the move to the open-set start pose
        waits, the current one with the arm at that pose, so the grasps get the same IK branches as when
        the arm had moved there first (sim 2026-09-29: seeded at the upside-down grasp view, the Pringles branches
        failed the cable guard in the shoulder span, seeded at transport they planned at once)
        '''
        pose = getattr(self, 'deferred_start_pose', '')
        if not pose:
            return state
        try:
            values = self.robot.arm.get_named_target_values(pose)
        except Exception as e:  # noqa: BLE001 - an unknown pose keeps the current state as the seed
            rospy.logwarn(f'IK seed: no joint values of {pose!r} ({e}), seeding with the current state')
            return state
        seed = copy.deepcopy(state)
        names, positions = list(seed.joint_state.name), list(seed.joint_state.position)
        for name, value in values.items():
            if name in names:
                positions[names.index(name)] = value
        seed.joint_state.position = positions
        return seed

    def tilt_and_gap(self, grasp):
        '''"tilt 46deg gap 82mm" of a grasp for the log: approach angle off vertical, planned opening ("?" if unknown)'''
        try:
            q = grasp.grasp_pose.pose.orientation
            tilt = f'{tilt_from_vertical_deg(tf.transformations.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, 0]):.0f}deg'
        except Exception:  # noqa: BLE001 - a log aid never breaks the ranking
            tilt = '?'
        try:
            gap = f'{grasp.pre_grasp_posture.points[-1].positions[0] * 1000:.0f}mm'
        except Exception:  # noqa: BLE001
            gap = '?'
        return f'tilt {tilt} gap {gap}'

    def least_stretch_branch(self, ik, request, solution, start, grasp_id):
        '''the IK branch of this grasp with the most cable slack (MtcPickPlace.least_stretch_branch)'''
        if self.mtc is None:
            return solution
        return self.mtc.least_stretch_branch(ik, request, solution, start, grasp_id)

    @timed('cable_rank')
    def rank_by_predicted_cable_stretch(self, grasps, joint_states, start=None):
        '''
        grasps (best first) with their IK joint states -> the grasps the MTC cable guard's model predicts to pass
        (max stretch <= ~mtc_cable_max_stretch) first, each group in its order. The prediction is the worst
        stretch along the joint-linear path from start (the current sensor_msgs/JointState) to the IK state, a cheap
        stand-in for MTC's path, which is planned to that same state (grasp_ik_states). Its trajectory check rejected
        the side grasps of a standing Pringles can one by one (night09-13): offer the likely ones first. Unchanged
        when the guard is off or its model is unavailable.
        '''
        if self.mtc is None or not grasps:
            return grasps
        self.mtc.update_cable_guard()
        guard = self.mtc.cable_guard
        if guard is None:
            return grasps
        stretches = []
        start_q = dict(zip(start.name, start.position)) if start is not None else None
        shaper = self.mtc.cable_shaper if cable_shaping.shaping_on() else None
        grid = shaper.ready() if shaper is not None else None
        for joint_state in joint_states:
            goal_q = dict(zip(joint_state.name, joint_state.position))
            try:
                if grid is not None and start_q:
                    # the stretch of the path MTC will be shaped along (grid, not the plain joint line)
                    a = {cable_path.short_name(n): v for n, v in start_q.items() if arm_joint_tag() in n}
                    b = {cable_path.short_name(n): v for n, v in goal_q.items() if arm_joint_tag() in n}
                    found = cable_path.slack_path(grid, a, b, guard.max_stretch)
                    stretches.append(found[1] if found is not None else grid.worst_along(a, b))
                    continue
                stretches.append(max(guard.model.evaluate(q).max_stretch for q in joint_path(start_q, goal_q)))
            except Exception as e:  # noqa: BLE001 - no prediction keeps the grasp where it is
                rospy.logwarn(f'cable ranking: no prediction for a grasp: {e}')
                stretches.append(None)
        ordered, passing = order_by_predicted_stretch(grasps, stretches, guard.max_stretch)
        self.cable_gate_passing = passing   # the cable gate offers these first
        # per grasp (quality order), so a gate that holds back most grasps can be judged from the log
        # tilt = approach angle off vertical, gap = the planned opening in mm (tilted grasps pinch a standing can)
        rospy.loginfo('cable ranking per grasp: ' + ', '.join(
            f'{g.id} q{g.grasp_quality:.2f} {self.tilt_and_gap(g)} ' + ('?' if s is None else f'{s:+.3f}')
            for g, s in zip(grasps, stretches)))
        known = sorted(s for s in stretches if s is not None)
        rospy.loginfo(
            f'cable ranking: {passing} of {len(grasps)} reachable grasps predicted to pass the cable guard '
            f'(<= {guard.max_stretch:+.3f} on the way to the grasp; best {known[0]:+.3f}, worst {known[-1]:+.3f})'
            if known else f'cable ranking: no prediction for {len(grasps)} grasps'
        )
        return ordered

    def _pick_with_mtc(self, object_to_pick, grasps, support_surface_name):
        '''
        same goal as _pick_with_action, planned and executed with MoveIt Task Constructor (grasplan.mtc_pick_place).
        MTC plans in this node, so the octomap contact is allowed inside the task and move_group's allowed
        collision matrix stays untouched.
        '''
        goal = PickupGoal()
        goal.target_name = object_to_pick.get_object_class_and_id_as_string()
        goal.group_name = self.arm_group_name
        goal.possible_grasps = grasps
        goal.support_surface_name = support_surface_name
        goal.allowed_planning_time = self.planning_time
        rospy.loginfo(f'planning pick of {goal.target_name} with MTC, {len(grasps)} grasps')
        # grasp_ik_states stays set for every batch of this pick (pick_object resets it for the next pick)
        self.clear_target_octomap_cells(goal.target_name)
        pickup_result = self.mtc.pickup(goal)
        result = pickup_result.error_code.val
        # not during the single plan: its pickup again would replay the untangle legs from the detour pose and check the
        # pick part the same way; the single plan falls back to the old way instead, which may detour
        detour = self.cable_replay_detour(result) if result != MoveItErrorCodes.SUCCESS and \
            getattr(self.mtc, 'single_plan', None) is None else None
        if detour is not None:
            self.detoured = detour   # the arm moved: arm_did_not_move() and the failure text must know
            pickup_result = self.mtc.pickup(goal)
            result = pickup_result.error_code.val
            if result != MoveItErrorCodes.SUCCESS and self.mtc.failure_reason:
                self.mtc.failure_reason = f'after the cable replay detour to {detour}: {self.mtc.failure_reason}'
        if result == MoveItErrorCodes.SUCCESS:
            executed = pickup_result.grasp
            rospy.loginfo(
                f'mtc executed grasp {executed.id!r} (quality {executed.grasp_quality:.3f}) out of {len(grasps)} offered'
            )
        return result

    def clear_target_octomap_cells(self, target_name):
        '''
        ~clear_target_octomap_cells (careful flag, off in code): once per pick, right before its first MTC plan, free the
        octomap cells that overlap the target's box as the planning scene holds it (unpadded). The camera maps the
        inside of an object while it is not yet a scene object (the perceive before the pick); once the object is in
        the scene it is masked out of the octomap and the updater neither adds nor clears cells inside it, so they stay
        and the lifted object later counts as colliding with its own old place. move_group's ~clear_octomap_box does
        it under the map's lock; without that service (a move_group without it): a warning, the pick goes on.
        '''
        if getattr(self, 'target_cells_cleared', True) or not rospy.get_param('~clear_target_octomap_cells', False):
            return
        self.target_cells_cleared = True
        target = self.scene.get_objects([target_name]).get(target_name)
        if target is None:
            rospy.logwarn(f'clear target octomap cells: {target_name} is not in the planning scene; nothing cleared')
            return
        name = rospy.get_param('~clear_octomap_box_service', 'move_group/clear_octomap_box')
        # a camera cloud taken before the target was in the scene can still be integrated after its ADD (0.51 s seen in
        # the sim) and make cells inside it again; clear only ~clear_target_octomap_cells_delay s after the ADD
        delay = float(rospy.get_param('~clear_target_octomap_cells_delay', 1.0))
        added = getattr(self, 'target_added_at', None)
        since = rospy.get_time() - added if added is not None else None
        if since is not None and since < delay:
            with TIMER.stage('octomap_clear_wait'):   # its share of the TIMING line
                rospy.sleep(delay - since)
        request = ApplyPlanningSceneRequest()
        request.scene.is_diff = True
        request.scene.world.collision_objects = [target]
        try:
            rospy.wait_for_service(name, timeout=1.0)
            done = rospy.ServiceProxy(name, ApplyPlanningScene)(request).success
        except (rospy.ROSException, rospy.ServiceException) as error:
            rospy.logwarn(f'clear target octomap cells: {name} unavailable ({error}); the octomap cells inside '
                          f'{target_name} stay')
            return
        if done:
            when = f'{rospy.get_time() - added:.1f} s after it was added to the scene' if added is not None else \
                'at an unknown time after it was added to the scene'
            rospy.loginfo(f'cleared the octomap cells inside {target_name} before planning its pick, {when}')
        else:
            rospy.logwarn(f'clear target octomap cells: {name} refused the box of {target_name} (no octomap, or an '
                          f'unknown frame); the cells stay')

    def untangle_poses_before_pick(self, obj_class):
        '''
        the fixed untangle poses a closed-set pick visits first (the objects of ~list_of_disentangle_objects): in hack
        mode (~cable_detour_mode, the default) ~poses_to_go_before_pick, in cable_aware mode none, the MTC cable guard
        keeps the motion free of cable entanglement instead
        '''
        if obj_class not in self.list_of_disentangle_objects:
            return []
        if getattr(self, 'in_open_set_fallback', False):
            # the second try of a known object takes the open-set path, which has no untangle poses
            rospy.loginfo(f'second try with the grasp finder for unknown objects: no untangle poses before {obj_class}')
            return []
        if cable_detour.cable_aware(self.mtc, f'pick of {obj_class}'):
            rospy.loginfo(f'cable-aware mode: no untangle poses before the pick of {obj_class}')
            return []
        return list(self.poses_to_go_before_pick)

    def cable_replay_detour(self, result):
        '''
        careful flag ~mtc_cable_replay_detour (off in code): when an MTC pick of a closed-set object moved nothing and
        the cable guard refused at least one solution by its chain replay alone (the monitor's chain catches on the way
        although the geometry is slack), move the arm to the first pose of ~mtc_cable_replay_detour_poses (default
        [untangle_cable_guide_2_right]) that the guard passes, chain replay included, as a trajectory of its own; the
        caller then plans the pick once more from there. Offline the multimeter's pregrasp, refused from home, passed
        from untangle_cable_guide_2_right only that way, as two trajectories (the sim monitor starts a fresh chain at
        each one); a detour inside one MTC solution did not help. Never after a cancel, never for open-set picks (they
        stay free of the untangle detour) and only while the named-move guard enforces (the sim): in log mode (the real
        robot's default) the leg would move whatever the chain replay says, so there is no detour. Also only while the
        cable monitor starts its chain afresh at each executed trajectory (cable_model/reset_at_trajectory_start, on in
        the sim): the pick after the detour is checked from a fresh chain, and a monitor that carries the chain the leg
        left behind would stop it. Returns the pose the arm went to, else None.
        '''
        if not rospy.get_param('~mtc_cable_replay_detour', False) or self.mtc is None or self.mtc.executed:
            return None
        if cable_detour.requested_cable_aware():   # the detour pose is an untangle pose: cable-aware mode has none
            return None
        if result == MoveItErrorCodes.PREEMPTED or self.pick_action_server.is_preempt_requested():
            return None
        guard = self.mtc.cable_guard
        if guard is None or getattr(self, 'open_set_pick', False) or not getattr(self.mtc, 'chain_rejections', 0):
            return None
        from grasplan.mtc_pick_place import (guarded_named_move, monitor_resets_at_trajectory_start,
                                             named_move_guard_mode)
        if named_move_guard_mode() != 'enforce':
            rospy.loginfo('cable replay detour: the chain replay refused the pick, but named moves are not enforced by '
                          'the cable guard (log mode, the real robot default), so no detour')
            return None
        if not monitor_resets_at_trajectory_start():
            rospy.loginfo('cable replay detour: the chain replay refused the pick, but the cable monitor carries its '
                          'chain from one trajectory to the next (cable_model/reset_at_trajectory_start off), so the '
                          'check of the pick after the detour, which starts from a fresh chain, would not match it: '
                          'no detour')
            return None
        for pose in rospy.get_param('~mtc_cable_replay_detour_poses', ['untangle_cable_guide_2_right']):
            rospy.loginfo(f'cable replay detour: the chain replay refused the pick from here; moving the arm to {pose} '
                          f'as a separate motion and planning the pick again from there')
            if guarded_named_move(self.robot.arm, pose, guard, via=[], chain_stops=True):
                return pose
        rospy.logwarn('cable replay detour: no detour pose was reachable with the cable check passed, the pick stays '
                      'refused by the cable guard')
        return None

    def start_pick_node(self):
        # wait for trigger via topic or action lib
        rospy.loginfo('ready to receive pick requests')
        rospy.spin()
        # shutdown moveit cpp interface before exit
        moveit_commander.roscpp_shutdown()


if __name__ == '__main__':
    rospy.init_node('pick_object_node', anonymous=False)
    pick = PickTools()
    pick.start_pick_node()
