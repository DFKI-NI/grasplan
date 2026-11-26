#!/usr/bin/env python3

# Copyright (c) 2026 DFKI GmbH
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
Push an object on a table aside with the fingers of the open gripper (experimental, off in code: ~push_aside_enabled).

One goal: fill the planning scene from the pose selector (like a pick), choose the push (grasplan.push_aside.geometry), plan it
as one MTC task, execute it slowly, retreat. Nothing is judged here: the caller observes before and after and compares. Contact is
allowed only inside the plan (target x finger links, target x its table; the way back after an interrupt: target x gripper links
for 'back'); the live planning scene's allowed collision matrix and attached objects are never written. After a push the target's
box in the live scene becomes the space the target may be in (the tool's travel is known, the object's is not), until the next
observation.

    current state, connect to above the pre-contact pose, down, forward to the contact (fingers beside the object), attach the
    target in the plan only, push, detach, back, up

The table edge rule (geometry) is checked before planning with the measured footprint and limits the distance; while pushing, the
tool position is watched (travel past the plan = stop).
'''

import copy
import time

import numpy as np
import rospy
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Vector3, Vector3Stamped
from moveit_msgs.msg import ExecuteTrajectoryGoal, MoveItErrorCodes, PlanningSceneComponents, RobotState, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene, ApplyPlanningSceneRequest, GetPlanningSceneRequest, GetPositionFK, GetPositionFKRequest
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from moveit.task_constructor import stages

from grasplan import cable_detour
from grasplan.push_aside import geometry as geo
from grasplan.push_aside import motion
from grasplan.push_aside import outcome as oc
from grasplan.tools.octomap_probe import occupied_leaves

ARM, NOOP = 'arm', 'noop'
STANDOFF = (0.01, 0.10)   # hard: how far before the contact point the fingers come down
MAX_LIFT = 0.40   # hard: the highest way up
MAX_RAISE = 0.01   # hard: how far over the contact height the tool may stand
STILL = (0.002, 0.5, 3.0)   # an arm stands when no joint moves this far (rad) in this long (s of ROS time), seen within this long (s of wall time)
START_TOLERANCE = 0.01   # rad, how far from the start of a trajectory move_group lets the arm be (its own default)
NOT_USED = 'reachability not used in the ranking'
NOT_ASKED = 'reachability not asked: no candidate left to score'


class PushRefused(Exception):
    '''a goal that ends before anything moves; str = the reason, outcome = which one'''
    def __init__(self, outcome, reason):
        super().__init__(reason)
        self.outcome = outcome


def number(name, default, low, high):
    """a finite number parameter clamped to low..high (no parameter widens what contact, speed or distance mean)"""
    value = float(rospy.get_param(name, default))
    if not np.isfinite(value):
        raise PushRefused(oc.EXECUTION_FAILURE, f'{name} is not a finite number')
    return min(high, max(low, value))


class ReachFailed(Exception):
    '''the reachability service did not answer a line: it says nothing about the line'''


def least_length(distance):
    """the shortest straight motion that counts as the whole one: the solver's tolerance leaves the reached length a fraction of a
    millimetre off the asked one, so with the asked length itself as the minimum a good plan is refused"""
    return max(distance - 0.002, 0.5 * distance)


class ArmMayMove(Exception):
    """a stopped motion that was not confirmed as stopped: nothing may be planned from here"""


class PushStopped(Exception):
    '''the arm moved already: a motion failed or was cancelled'''


class PushAside:
    def __init__(self, tools, mtc):
        '''tools: the PickTools node object (scene, boxes, pose selector), mtc: its MtcPickPlace'''
        self.tools, self.mtc = tools, mtc
        self.stands_at = ''   # where the named moves of the running goal left the arm
        self.markers = None   # callable(scene, candidates, chosen) set by the server (RViz)
        self.fk = rospy.ServiceProxy('compute_fk', GetPositionFK)

    # ---------------------------------------------------------------- settings

    def settings(self, goal):
        if goal.allow_side_collisions:
            raise PushRefused(oc.NO_FEASIBLE_PUSH, 'pushing objects beside the path along is not supported yet')
        p = rospy.get_param
        return geo.PushSettings(
            edge_margin=float(p('~push_edge_margin', 0.05)),
            pose_error=float(p('~push_pose_error', 0.02)),
            obstacle_clearance=float(p('~push_obstacle_clearance', 0.03)),
            min_distance=float(p('~push_min_distance', 0.05)),
            max_distance=float(p('~push_max_distance', 0.25)),
            standoff=number('~push_standoff', 0.04, *STANDOFF),
            max_opening=float(p('~push_max_opening', 0.10)),
            clear_height=number('~push_clear_height', 0.025, geo.CLEAR_HEIGHT_FLOOR, geo.CLEAR_HEIGHT_MAX),
            allow_unknown_space=bool(goal.allow_unknown_space),
        ).checked()

    def finger_links(self):
        '''the links that may touch the object: the gripper's fingertip links, or those of them ~push_contact_links names'''
        links = [l for l in self.mtc.gripper_links if 'fingertip' in l]
        wanted = rospy.get_param('~push_contact_links', [])
        if wanted:
            links = [l for l in links if l in wanted]
        if not links:
            raise PushRefused(oc.EXECUTION_FAILURE, 'no fingertip link of the gripper is allowed to touch the object '
                              '(~push_contact_links names none, or the gripper has none)')
        return links

    # ---------------------------------------------------------------- scene

    def setup_scene(self, goal, object_to_push):
        '''fill the planning scene from the pose selector as a pick does; returns (name, box pose matrix (4x4) in the
        global frame, size) of the target'''
        t = self.tools
        before = t.scene_refresh_begin()
        t.add_custom_boxes_to_ps(t.planning_scene_boxes)
        pose, size, object_id = t.make_object_pose_and_add_objs_to_planning_scene(object_to_push)
        t.scene_refresh_end(before)
        if pose is None:
            raise PushRefused(oc.INSUFFICIENT_PERCEPTION, t.pick_failure_reason or 'the object is not in the pose selector')
        if object_id is not None:
            object_to_push.set_id(object_id)
        name = object_to_push.get_object_class_and_id_as_string()
        end = time.monotonic() + 3.0   # the scene query only sees the boxes once move_group has them
        while name not in t.scene.get_known_object_names():
            if time.monotonic() > end:
                raise PushRefused(oc.INSUFFICIENT_PERCEPTION, f'{name} never appeared in the planning scene')
            time.sleep(0.1)
        matrix = np.eye(4)
        o = pose.pose.orientation
        matrix[:3, :3] = motion.quaternion_to_rotation([o.x, o.y, o.z, o.w])
        matrix[:3, 3] = [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z]
        return name, matrix, [float(v) for v in size]

    def cancelled(self):
        return PushRefused(oc.EXECUTION_FAILURE, 'cancelled before the push motion' if self.stands_at else 'cancelled before the arm moved')

    def detour_poses(self):
        '''the arm poses a known object's pick visits first to keep the arm cable out of trouble (~poses_to_go_before_pick), for any
        object: from the observation pose the straight way to the tool-down pose turns the wrist through a tight cable. None in the
        cable-aware mode, as for a pick'''
        if cable_detour.cable_aware(self.mtc, 'push'):
            return []
        return [str(pose) for pose in (getattr(self.tools, 'poses_to_go_before_pick', None) or [])]

    def go_detour(self, poses, is_preempted):
        '''the named moves, one by one, checked by the cable guard like every named move; the first that does not arrive ends the goal,
        before anything is planned. A leg runs to its end (the arm commander's own move): a cancel is seen
        before and after each leg'''
        for pose in poses:
            if is_preempted():
                raise self.cancelled()
            rospy.loginfo(f'push: going to arm pose {pose} first, for the arm cable')
            before, self.stands_at, why = self.stands_at, f'the place where the move to {pose} left it', ''
            try:
                arrived = self.tools.move_arm_to_posture(pose) is True
                why = (getattr(self.tools, 'arm_move_report', None) or {}).get('reason', '')
            except Exception as e:  # noqa: BLE001 - ends the goal
                arrived, why = False, f'{type(e).__name__}: {e}'
            if not arrived:
                raise PushRefused(oc.EXECUTION_FAILURE, f'the arm move to {pose} before the push failed: {why or "the motion did not arrive"}'
                                  + (f' (the last pose it reached: {before})' if before else ''))
            self.stands_at = pose
        if poses and is_preempted():
            raise self.cancelled()

    def clear_own_cells(self, name, added_at, is_preempted):
        '''free the octomap cells that overlap the target's box as the planning scene holds it (unpadded), through move_group's
        clear_octomap_box; returns '' or why they stay. The camera maps the target while it is not yet a scene object; once it is one it
        is masked out of the octomap, its cells stay, and the box the plan carries with the gripper would count as colliding with
        them. Not before ~clear_target_octomap_cells_delay s after the box was added: a cloud taken before that can still come in.
        Nothing else in the octomap changes; no octomap contact is ever allowed'''
        delay = number('~clear_target_octomap_cells_delay', 1.0, 0.0, 5.0)
        end = time.monotonic() + 10.0   # a clock that stands still must not hold the goal
        while rospy.get_time() - added_at < delay and time.monotonic() < end:
            if is_preempted():
                raise self.cancelled()
            time.sleep(0.05)   # wall time: rospy.sleep would wait for that clock
        target = self.tools.scene.get_objects([name]).get(name)
        if target is None:
            why = f'{name} is not in the planning scene'
        else:
            service = rospy.get_param('~clear_octomap_box_service', 'move_group/clear_octomap_box')
            request = ApplyPlanningSceneRequest()
            request.scene.is_diff = True
            request.scene.world.collision_objects = [target]
            try:
                rospy.wait_for_service(service, timeout=1.0)
                done = rospy.ServiceProxy(service, ApplyPlanningScene)(request).success
                why = '' if done else f'{service} refused its box (no octomap, or an unknown frame)'
            except Exception as e:  # noqa: BLE001 - the cells only stay: the plan then avoids them, nothing is less safe
                why = f'{service} unavailable ({e})'
        if why:
            rospy.logwarn(f'push: the octomap cells inside {name} stay: {why}')
        else:
            rospy.loginfo(f'push: freed the octomap cells inside {name}, {rospy.get_time() - added_at:.1f} s after it was added to the scene')
        return why

    def world_boxes(self):
        '''{name: [(matrix, size)]} of every box of the planning scene (robot free) in the global frame, and the names of objects
        with other shapes'''
        boxes, others = {}, []
        for name, obj in self.tools.scene_objects().items():
            base = self.pose_matrix(obj.pose) if hasattr(obj, 'pose') else np.eye(4)
            found = []
            for primitive, pose in zip(obj.primitives, obj.primitive_poses):
                if primitive.type == SolidPrimitive.BOX:
                    found.append((base @ self.pose_matrix(pose), [float(v) for v in primitive.dimensions[:3]]))
            if found:
                boxes[name] = found
            if not found or len(found) < len(obj.primitives) or len(obj.meshes) or len(getattr(obj, 'planes', ())):
                others.append(name)   # a shape without a footprint here, also when the object has a box, too
        return boxes, others

    @staticmethod
    def pose_matrix(pose):
        out = np.eye(4)
        o = pose.orientation
        out[:3, :3] = motion.quaternion_to_rotation([o.x, o.y, o.z, o.w])
        out[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
        return out

    @staticmethod
    def prism(matrix, size, name=''):
        corners = motion.box_corners(matrix[:3, 3], motion.rotation_matrix_to_quaternion(matrix[:3, :3]), size)
        return geo.prism_from_points(corners, name)

    def find_table(self, target, boxes, exclude=()):
        '''(name, polygon (4, 2), top z) of the box the target stands on: top face within ~push_table_tolerance of its bottom, the
        target's centre inside it, table sized; None when there is none'''
        tolerance = float(rospy.get_param('~push_table_tolerance', 0.05))
        best = None
        for name, items in boxes.items():
            if name in exclude:
                continue
            for matrix, size in items:
                if min(size[0], size[1]) < 0.3:
                    continue
                p = self.prism(matrix, size, name)
                if p is None or abs(p.top - target.bottom) > tolerance:
                    continue
                n, c = geo.half_planes(p.footprint)
                if (n @ target.center <= c).all() and (best is None or p.top > best[2]):
                    best = (name, p.footprint, p.top)
        return best

    def octomap_points(self, table_top, target, margin=0.02):
        '''(N, 2) points of the octomap leaves above the table top + margin and outside the target's padded box, in the global
        frame, and the octomap's stamp; (None, None) when there is no octomap to ask (a missing octomap is not an empty one)'''
        request = GetPlanningSceneRequest()
        request.components.components = PlanningSceneComponents.OCTOMAP
        octomap = self.tools.get_planning_scene_srv(request).scene.world.octomap
        if not octomap.octomap.data or octomap.octomap.binary:
            return None, None
        leaves = occupied_leaves(octomap.octomap.data, octomap.octomap.resolution)
        if not len(leaves):
            return None, None
        frame = octomap.header.frame_id
        origin = self.pose_matrix(octomap.origin)
        points = np.c_[leaves[:, :3], np.ones(len(leaves))] @ origin.T
        points = points[:, :3] if frame in ('', self.tools.global_reference_frame) else self.transform_points(points[:, :3], frame)
        size = float(leaves[:, 3].max())
        above = points[(points[:, 2] > table_top + margin) & (points[:, 2] < target.top + 0.4)]
        c, r = geo.footprint_circle(target.footprint)
        # cells of the target itself: inside its footprint grown by a cell and the margin
        n, off = geo.half_planes(target.footprint)
        inside = ((above[:, :2] @ n.T) <= off + margin + size).all(axis=1) & (above[:, 2] < target.top + margin + size)
        return above[~inside][:, :2], octomap.header.stamp

    def transform_points(self, points, frame):
        m = self.tools.frame_matrix(self.tools.global_reference_frame, frame)
        if m is None:
            raise PushRefused(oc.INSUFFICIENT_PERCEPTION, f'no transform from {frame} to {self.tools.global_reference_frame}')
        return (np.c_[points, np.ones(len(points))] @ np.asarray(m).T)[:, :3]

    def view_of(self, goal):
        if not goal.view_point.header.frame_id:
            return None
        p = goal.view_point.point
        if goal.view_point.header.frame_id == self.tools.global_reference_frame:
            return (p.x, p.y)
        m = self.transform_points(np.array([[p.x, p.y, p.z]]), goal.view_point.header.frame_id)[0]
        return (m[0], m[1])

    def build_scene(self, view, name, matrix, size, settings):
        boxes, others = self.world_boxes()
        target = self.prism(matrix, size, name)
        table = self.find_table(target, boxes, exclude=(name,))
        if table is None:
            raise PushRefused(oc.INSUFFICIENT_PERCEPTION, f'the table {name} stands on is unknown (no table-sized box under it)')
        obstacles = []
        for other, items in boxes.items():
            if other in (name, table[0]):
                continue
            prisms = [self.prism(m, s, other) for m, s in items]
            prisms = [p for p in prisms if p is not None]
            if not prisms:
                continue
            p = geo.merged_prism(prisms, other)
            # on the table (or above it, within reach of the push)
            if p.bottom < table[2] + 0.25 and p.top > table[2] - 0.01 and not self.covers(p, table):
                obstacles.append(p)
        points, stamp = self.octomap_points(table[2], target) if rospy.get_param('~push_use_octomap', True) else (None, None)
        # an object without a box (a mesh) that stands on the table has no footprint to check
        unknown = any(self.unknown_on_table(o, table) for o in others)
        return geo.PushScene(target, table[1], obstacles, points, view, unknown), table, stamp

    @staticmethod
    def covers(prism, table):
        '''whether a box is a wall or another support the table polygon lies inside of: not something to push against'''
        n, c = geo.half_planes(prism.footprint)
        return bool((n @ np.asarray(table[1]).T <= c[:, None]).all())

    def unknown_on_table(self, name, table):
        '''whether an object with a shape that is no box has a part on or near the table (0.3 m around it, above its top)'''
        obj = self.tools.scene_objects([name]).get(name)
        if obj is None:
            return True
        base = self.pose_matrix(obj.pose) if hasattr(obj, 'pose') else np.eye(4)
        n, c = geo.half_planes(np.asarray(table[1]))
        poses = list(obj.primitive_poses) + list(obj.mesh_poses) + list(getattr(obj, 'plane_poses', ()))
        places = [base[:3, 3]] + [(base @ self.pose_matrix(p))[:3, 3] for p in poses]
        return any(bool((n @ p[:2] <= c + 0.3).all()) and p[2] > table[2] - 0.05 for p in places)

    # ---------------------------------------------------------------- planning

    def reach(self):
        '''(callable(approach, end) -> the line's score 0..1 or None = the arm cannot follow it, what to say about it). The callable
        is None when no reachability service is named (the default) or it is not there: every line ranks the same then, none is out
        of reach. It raises ReachFailed when the service fails'''
        name = rospy.get_param('~push_reach_service', '')
        if not name:
            return None, f'{NOT_USED} (switched off)'
        failed = []
        try:
            from arm_reachability.ranking import reach_for_ranking
            from arm_reachability.service_client import ServiceReach
            from arm_reachability.srv import LineReachability
            rospy.wait_for_service(name, timeout=0.5)
            proxy = rospy.ServiceProxy(name, LineReachability)

            def ask(request):   # a failure may come without a text: noted here
                failed[:] = ['the service failed']
                response = proxy(request)
                failed[:] = [] if response.success else [response.message or 'the service gave no answer']
                return response
            service = ServiceReach(ask, self.tools.global_reference_frame)
            scored, said = reach_for_ranking(service)
        except Exception as e:  # noqa: BLE001 - the score only ranks: without it the push is planned all the same
            return None, f'{NOT_USED} ({type(e).__name__}: {e})'
        if scored is None:
            return None, said

        def line(approach, end):
            failed[:] = ['the request could not be made']
            score = scored(approach, end)
            if failed or (score is None and service.last_error):
                raise ReachFailed(service.last_error or failed[0])
            return score
        return line, said

    @staticmethod
    def reach_angle(candidate):
        return f'angle_deg={np.degrees(np.arctan2(candidate.direction[1], candidate.direction[0])):.4f}'

    def log_reach(self, candidate, settings, lines):
        '''one line per candidate whose line was scored: the tool line that was asked for and how its total came about (a candidate
        rejected before the score has no line). Text only, nothing depends on it'''
        if candidate.reason and candidate.reason != 'out of reach':
            return
        try:
            start, end, back = lines[id(candidate)]
            t = candidate.terms
            score = f'{t["reach"]:.9f}' if 'reach' in t else 'out_of_reach'
            ends = ' '.join(f'{k}={",".join(f"{float(v):.9f}" for v in p)}' for k, p in (('approach', start), ('end', end)))
            rest = ' '.join(f'{k}={t[k]:.9f}' for k in ('field', 'length', 'purpose')) + f' back={back:.9f}'
            if 'reach' in t:
                rest += f' weights={",".join(f"{float(v):g}" for v in settings.weights)} total={candidate.score:.9f}'
            rospy.loginfo(f'push reach: {self.reach_angle(candidate)} {ends} reach={score} {rest}')
        except Exception as e:  # noqa: BLE001 - a log line never stops a push
            rospy.logwarn(f'push reach: no line for a candidate ({e})')

    def log_chosen(self, candidate, attempt, flip, names, solution):
        '''the planned joints where the tool starts towards the object and where the push ends (text only)'''
        rospy.loginfo(f'push reach: attempt {attempt} {self.reach_angle(candidate)} result=planned')
        try:
            subs = dict(zip(names, solution.toMsg().sub_trajectory))
            first, last = subs['forward to the contact'].trajectory.joint_trajectory, subs['push'].trajectory.joint_trajectory

            def joints(t, k):
                return ','.join(f'{j}:{float(q):.9f}' for j, q in zip(t.joint_names, t.points[k].positions))
            rospy.loginfo(f'push chosen: attempt {attempt} {self.reach_angle(candidate)} flip={int(bool(flip))} '
                          f'start_joints={joints(first, 0)} end_joints={joints(last, -1)}')
        except Exception as e:  # noqa: BLE001 - a log line never stops a push
            rospy.logwarn(f'push chosen: no joints line ({e})')

    def tool_heights(self, candidate, table_top):
        '''(TCP height at the contact, raised, the fingertips' lowest point below the TCP (<= 0)) for this candidate'''
        lowest = 0.0
        try:
            envelope = self.tools.fingertip_envelope()
            if envelope:
                from grasplan.tools.gripper_envelope import lowest_point_offset
                q = motion.rotation_matrix_to_quaternion(motion.tool_rotation(candidate.direction))
                lowest = lowest_point_offset(envelope, q, candidate.opening)
        except Exception as e:  # noqa: BLE001 - without the envelope the fingers are taken to end at the TCP
            rospy.logwarn(f'push: no fingertip envelope ({e})')
        return motion.tcp_heights(candidate.contact[2], table_top, lowest) + (lowest,)

    @staticmethod
    def lift(target, tcp_z, lowest):
        '''how far up the arm goes after the push: ~push_lift, at least 0.05 m over the target's top with the fingertips' lowest
        point; None when that is more than MAX_LIFT'''
        needed = target.top - (tcp_z + lowest) + 0.05
        up = max(number('~push_lift', 0.15, 0.05, MAX_LIFT), needed)
        return up if up <= MAX_LIFT else None

    @staticmethod
    def tcp_line(candidate, tcp_z, settings):
        '''the straight line the tool centre point drives for this candidate: (where it starts, where the fingers touch, where the
        push ends, how far it stays behind the contact side). One place: the motion is planned on it and the reachability is asked for it'''
        d = np.array([candidate.direction[0], candidate.direction[1], 0.0])
        half = number('~push_finger_half_width', 0.0136, 0.0, 0.03)   # TCP to the fingers' outer face along the push
        back = half + geo.slant_offset(candidate, settings)   # forward ends where the first fingertip touches, also on a slanted side
        contact_tcp = np.array([candidate.contact[0], candidate.contact[1], tcp_z]) - d * back
        return contact_tcp - d * settings.standoff, contact_tcp, contact_tcp + d * candidate.distance, back

    def make_task(self, name, table_name, candidate, tcp_z, flip, settings, push_length, up=None):
        '''the MTC task of one candidate: (task, roles, stage names)'''
        mtc, s = self.mtc, settings
        d = candidate.direction
        fingers = self.finger_links()
        pre, contact_tcp, _, _ = self.tcp_line(candidate, tcp_z, s)
        hover = pre + np.array([0.0, 0.0, number('~push_hover', 0.10, 0.02, 0.30)])
        rotation = motion.tool_rotation(d, flip)
        frame = self.tools.global_reference_frame
        task, roles = mtc.start_task(f'push {name}')
        names = ['current state']

        def scene_stage(title, fill):
            stage = stages.ModifyPlanningScene(title)
            fill(stage)
            task.add(stage)
            roles.append(NOOP)
            names.append(title)
            return stage

        def allow(stage, on):
            stage.allowCollisions(name, fingers, on)
            if table_name:
                stage.allowCollisions(name, [table_name], on)

        def motion_stage(title, direction, distance):
            move = stages.MoveRelative(title, mtc.cartesian)
            move.group = mtc.arm_group
            move.ik_frame = PoseStamped(header=rospy.Header(frame_id=mtc.eef_link))
            move.min_distance, move.max_distance = least_length(distance), distance
            move.setDirection(mtc.direction_in_planning_frame(Vector3Stamped(
                header=rospy.Header(frame_id=frame), vector=Vector3(*direction))))
            task.add(move)
            roles.append(ARM)
            names.append(title)

        scene_stage('keep contacts off', lambda st: st.allowCollisions(name, fingers, False))
        task.add(mtc.connect('move above the approach'))
        roles.append(ARM)
        names.append('move above the approach')
        target = PoseStamped(header=rospy.Header(frame_id=frame))
        q = motion.rotation_matrix_to_quaternion(rotation)
        target.pose.position.x, target.pose.position.y, target.pose.position.z = (float(v) for v in hover)
        target.pose.orientation.x, target.pose.orientation.y = float(q[0]), float(q[1])
        target.pose.orientation.z, target.pose.orientation.w = float(q[2]), float(q[3])
        task.add(mtc.compute_ik('above the approach', mtc.to_planning_frame(target), task['keep contacts off']))
        roles.append(NOOP)
        names.append('above the approach')
        motion_stage('down', (0.0, 0.0, -1.0), float(hover[2] - pre[2]))
        scene_stage('allow contact', lambda st: allow(st, True))
        motion_stage('forward to the contact', (d[0], d[1], 0.0), s.standoff)
        scene_stage('attach in the plan', lambda st: st.attachObject(name, mtc.eef_link))
        motion_stage('push', (d[0], d[1], 0.0), push_length)
        scene_stage('detach in the plan', lambda st: st.detachObject(name, mtc.eef_link))
        # the fingers stand at the object when the push ends: the contact is forbidden again once they have left it
        motion_stage('back', (-d[0], -d[1], 0.0), number('~push_retreat', 0.05, 0.02, 0.10))
        scene_stage('no contact again', lambda st: st.allowCollisions(name, fingers, False))
        motion_stage('up', (0.0, 0.0, 1.0), number('~push_lift', 0.15, 0.05, MAX_LIFT) if up is None else up)
        return task, roles, names

    # ---------------------------------------------------------------- the goal

    def execute(self, goal, is_preempted=lambda: False):
        '''one PushObject goal; returns a dict with the PushObjectResult fields'''
        result = {'outcome': oc.NO_FEASIBLE_PUSH, 'reason': '', 'contact_made': False, 'frame_id': self.tools.global_reference_frame,
                  'contact_strategy': 'outer_face', 'phases': {}, 'secondary_objects': [], 'rejections': {}, 'plans_tried': 0,
                  'candidates_evaluated': 0, 'candidates_feasible': 0, 'pusher_travel': 0.0, 'edge_margin_violated': False,
                  'scene_restored': False, 'reachability': NOT_USED, 'unknown_clutter_checked': False, 'octomap_stamp': None, 'table_polygon': [], 'edge_margin': 0.0, 'initial_position': (0.0, 0.0, 0.0), 'direction': (0.0, 0.0), 'intended_length': 0.0,
                  'contact_point': (0.0, 0.0, 0.0)}
        self.stands_at = ''
        before = self.safe_snapshot()
        started = time.monotonic()
        preempt_before = self.mtc.is_preempt_requested
        self.mtc.is_preempt_requested = is_preempted
        try:
            self._execute(goal, result, is_preempted)
        except PushRefused as e:
            result['outcome'], result['reason'] = e.outcome, str(e) + self.stands_text()
        except Exception as e:  # noqa: BLE001 - every failure is a result, never a dead server
            rospy.logerr(f'push: {type(e).__name__}: {e}')
            if result['contact_made']:
                result['outcome'], result['reason'] = oc.EXECUTION_FAILURE, f'push stopped by an error: {e}'
            else:
                result['outcome'], result['reason'] = oc.EXECUTION_FAILURE, f'push not started: {e}' + self.stands_text()
        finally:
            self.mtc.is_preempt_requested = preempt_before
            result['scene_restored'] = self.snapshots_equal(before, self.safe_snapshot())
        result['phases']['total'] = time.monotonic() - started
        return result

    def stands_text(self):
        return f'; the arm stands at {self.stands_at}' if self.stands_at else ''

    def scene_snapshot(self):
        '''the live allowed collision matrix and the attached objects, to compare before and after'''
        acm = self.tools.read_allowed_collision_matrix()
        attached = self.tools.scene.get_attached_objects()
        return ((tuple(acm.entry_names), tuple(tuple(e.enabled) for e in acm.entry_values)) if acm is not None else None,
                tuple(sorted(attached)))

    @staticmethod
    def snapshots_equal(a, b):
        '''unreadable (None) is never equal'''
        return a is not None and b is not None and a[0] is not None and a == b

    def safe_snapshot(self):
        try:
            return self.scene_snapshot()
        except Exception as e:  # noqa: BLE001 - a check that cannot be made is reported as not restored
            rospy.logwarn(f'push: the planning scene could not be read: {e}')
            return None

    def _execute(self, goal, result, is_preempted):
        from grasplan.tools.common import objectToPick   # the pick's own name parser
        phases = result['phases']
        if rospy.get_param('~push_aside_enabled', False) is not True:
            raise PushRefused(oc.EXECUTION_FAILURE, 'push-aside is switched off')
        if not goal.object_id:
            raise PushRefused(oc.INSUFFICIENT_PERCEPTION, 'no object named')
        self.check_goal(goal)
        settings = self.settings(goal)
        rospy.loginfo(f'push: fingertip links that may touch the object: {self.finger_links()}')
        held = sorted(self.tools.scene.get_attached_objects())
        if held:
            raise PushRefused(oc.EXECUTION_FAILURE, f'the gripper holds {", ".join(held)}: place it first')
        fact = self.mtc.gripper_fact   # (its gripper_holds_object() answers yes when the check is off)
        if fact is not None and fact.generate_facts():
            raise PushRefused(oc.EXECUTION_FAILURE, 'the gripper holds something: place it first')
        self.mtc.update_cable_guard()
        t0 = time.monotonic()
        obj = objectToPick(goal.object_id)
        name, matrix, size = self.setup_scene(goal, obj)
        added_at = rospy.get_time()
        view = self.view_of(goal)   # once: where the observer looked from, also when its frame moves with the arm
        purpose = goal.purpose or 'reveal'
        hint = (goal.direction_hint.x, goal.direction_hint.y) if (goal.direction_hint.x or goal.direction_hint.y) else None
        distance = goal.distance if goal.distance > 0 else None
        seen = []   # the octomap points of every read of this goal

        lines = {}   # what the reachability was asked for: candidate -> (start, end, how far behind the contact side)

        def asked(reach, table_top):
            def score(c):
                start, _, end, back = self.tcp_line(c, self.tool_heights(c, table_top)[0], settings)
                lines[id(c)] = (start, end, back)
                return reach(start, end)
            return score

        def look(reach=None):
            '''the scene and the candidates of now, filled into the result'''
            scene, table, stamp = self.build_scene(view, name, matrix, size, settings)
            result['unknown_clutter_checked'] = scene.points is not None
            result['octomap_stamp'] = stamp
            if scene.points is not None:
                seen.append(scene.points)
            # a cloud taken on the way can free cells by its rays too: what any read of this goal saw stays in the way
            scene.points = np.unique(np.vstack(seen), axis=0) if seen else None
            result['table_polygon'] = [(float(x), float(y), float(table[2])) for x, y in np.asarray(table[1])]
            result['edge_margin'] = float(settings.edge_margin)
            target = scene.target
            result['initial_position'] = (float(target.center[0]), float(target.center[1]), float((target.bottom + target.top) / 2.0))
            try:
                candidates = geo.candidate_pushes(scene, settings, distance, purpose, hint, None if reach is None else asked(reach, table[2]))
            except ValueError as e:
                raise PushRefused(oc.INSUFFICIENT_PERCEPTION, str(e))
            result['candidates_evaluated'] = len(candidates)
            if reach is not None:
                if not lines:   # every candidate was rejected before its line came to be scored: the map answered nothing
                    result['reachability'] = NOT_ASKED
                for c in candidates:
                    self.log_reach(c, settings, lines)
            if purpose == 'reposition' and hint is not None:   # the caller chose the direction: it is only checked and clipped
                h = np.array(hint) / np.linalg.norm(hint)
                candidates = [c for c in candidates if c.direction @ h > 0.9999]
            feasible = [c for c in candidates if c.feasible]
            result['candidates_feasible'] = len(feasible)
            result['rejections'] = geo.reject_counts(candidates)
            if self.markers is not None:
                self.markers(scene, table, candidates, None)
            if not feasible:
                raise PushRefused(oc.NO_FEASIBLE_PUSH, 'no push is feasible: ' + self.counts_text(result['rejections']))
            return scene, table, candidates, feasible

        poses = self.detour_poses()
        # always right before the octomap is read: the free-space test and the planner see the same map
        cells_stay = self.clear_own_cells(name, added_at, is_preempted)
        if poses:
            look()   # nothing to push: refused before the arm moves
            t1 = time.monotonic()
            self.go_detour(poses, is_preempted)
            phases['detour'] = time.monotonic() - t1
            cells_stay = self.clear_own_cells(name, added_at, is_preempted)   # the map may have new ones; what is seen now decides
        reach, result['reachability'] = self.reach()
        try:
            scene, table, candidates, feasible = look(reach)
        except ReachFailed as e:   # all ranked the same: some scored and some not would prefer lines for no reason
            reach = None
            result['reachability'] = f'{NOT_USED} ({e})'
            scene, table, candidates, feasible = look()
        target = scene.target
        phases['plan_scene'] = time.monotonic() - t0 - phases.get('detour', 0.0)
        chosen = None
        plan_start = time.monotonic()
        failures = []
        tried = 0
        for candidate in feasible[:int(number('~push_max_plans', 3, 1, 5))]:
            if is_preempted():
                raise self.cancelled()
            tried += 1
            if reach is not None:
                rospy.loginfo(f'push reach: planning attempt {tried} {self.reach_angle(candidate)}')
            self.open_fingers(candidate.opening)   # planned with the fingers as they will be
            for flip in (False, True):
                result['plans_tried'] += 1
                planned = self.plan_candidate(name, table, candidate, flip, settings, target)
                if planned is not None:
                    chosen = (candidate,) + planned
                    break
                failures.append(f'{self.mtc.last_plan_failure or "not planned"}')
            if chosen:
                break
            if reach is not None:
                rospy.loginfo(f'push reach: attempt {tried} {self.reach_angle(candidate)} result=failed reason={"; ".join(failures[-2:])}')
        phases['plan'] = time.monotonic() - plan_start
        if chosen is None:
            raise PushRefused(oc.NO_FEASIBLE_PUSH, cable_detour.explain_refusal(
                              f'none of {result["plans_tried"]} push motion(s) could be planned ({tried} of {len(feasible)} feasible directions tried): '
                              + '; '.join(sorted(set(failures))) + '; rejected candidates: ' + self.counts_text(result['rejections'])
                              + (f'; the octomap cells inside {name} were not cleared: {cells_stay}' if cells_stay else '')))
        candidate, flip, (task, roles, names), solution, up = chosen
        if reach is not None:
            self.log_chosen(candidate, tried, flip, names, solution)
        result['direction'] = tuple(float(v) for v in candidate.direction)
        result['intended_length'] = float(candidate.distance)
        result['contact_point'] = tuple(float(v) for v in candidate.contact)
        result['secondary_objects'] = [n for n in candidate.terms.get('side_objects', [])]
        if self.markers is not None:
            self.markers(scene, table, candidates, candidate)
        self.run(candidate, names, solution, name, target, up, result, is_preempted)

    @staticmethod
    def check_goal(goal):
        numbers = [goal.distance, goal.direction_hint.x, goal.direction_hint.y]
        if not np.isfinite(np.array(numbers, dtype=float)).all() or goal.distance < 0:
            raise PushRefused(oc.EXECUTION_FAILURE, 'the goal holds a number that is not finite or a negative distance')
        if goal.purpose not in ('', 'reveal', 'reposition'):
            raise PushRefused(oc.EXECUTION_FAILURE, f'unknown purpose {goal.purpose!r} (reveal or reposition)')

    @staticmethod
    def counts_text(counts):
        return ', '.join(f'{n} x {reason}' for reason, n in sorted(counts.items())) or 'nothing to reject'

    def plan_candidate(self, name, table, candidate, flip, settings, target):
        '''(flip, (task, roles, names), solution, lift) of the first plan that passes the checks, else None'''
        tcp_z, raised, lowest = self.tool_heights(candidate, table[2])
        if raised and tcp_z > self.max_contact_z(candidate, table[2]):
            self.mtc.last_plan_failure = 'the fingertips cannot come low enough: raised, the object would tip over'
            return None
        up = self.lift(target, tcp_z, lowest)
        if up is None:
            self.mtc.last_plan_failure = 'too tall to lift over'
            return None
        self.mtc.last_plan_failure = ''
        rospy.loginfo(f'push: planning {name} {candidate.distance:.3f} m towards {np.degrees(np.arctan2(candidate.direction[1], candidate.direction[0])) % 360.0:.0f} '
                      f'degrees, contact {np.round(candidate.contact, 3).tolist()}, tool height {tcp_z:.3f}, {"flipped" if flip else "straight"}')
        task, roles, names = self.make_task(name, table[0], candidate, tcp_z, flip, settings, candidate.distance, up)
        if not self.mtc.plan(task, f'push {name} {"flipped" if flip else "straight"}'):
            return None
        return flip, (task, roles, names), self.mtc.chosen_solution, up

    @staticmethod
    def max_contact_z(candidate, table_top):
        '''the highest place of the TCP at the contact: the contact height is the tip-over rule, this is a centimetre over it'''
        return candidate.contact[2] + MAX_RAISE

    # ---------------------------------------------------------------- execution

    SLOW = ('forward to the contact', 'push', 'back')
    MOTIONS = ('move above the approach', 'down', 'forward to the contact', 'push', 'back', 'up')

    def prepare(self, names, solution):
        '''[(stage, joint trajectory)] of the motions, the slow ones already slowed: everything that can fail about a trajectory
        fails here, before the arm moves'''
        subs = list(solution.toMsg().sub_trajectory)
        if len(subs) != len(names):
            raise PushRefused(oc.EXECUTION_FAILURE, f'the planned solution has {len(subs)} motions where {len(names)} were expected')
        steps = []
        for stage, sub in zip(names, subs):
            trajectory = sub.trajectory.joint_trajectory
            if stage in self.MOTIONS and trajectory.points:
                steps.append((stage, self.slowed(trajectory, number('~push_speed', 0.03, 0.005, motion.PUSH_SPEED_MAX))
                              if stage in self.SLOW else trajectory))
        missing = [m for m in ('forward to the contact', 'push', 'back', 'up') if m not in [stage for stage, _ in steps]]
        if missing:
            raise PushRefused(oc.EXECUTION_FAILURE, f'the planned solution has no motion for: {", ".join(missing)}')
        rospy.loginfo('push: planned lengths of the straight motions: ' + ', '.join(
            f'{stage} {self.length_text(trajectory)}' for stage, trajectory in steps if stage != self.MOTIONS[0]))
        return steps

    def length_text(self, trajectory):
        '''how far the tool is between the ends of a trajectory, for the log'''
        ends = [self.tool_position_of(trajectory.joint_names, trajectory.points[k].positions) for k in (0, -1)]
        return 'unknown' if any(e is None for e in ends) else f'{float(np.linalg.norm(ends[1] - ends[0])):.3f} m'

    def run(self, candidate, names, solution, name, target, up, result, is_preempted):
        from grasplan.mtc_pick_place import announce_trajectory_start
        steps = self.prepare(names, solution)
        announce_trajectory_start('push')
        t0 = time.monotonic()
        pre_tool = start_tool = None   # where the tool stood before 'forward to the contact' and before 'push'
        pushing = False
        try:
            for stage, trajectory in steps:
                if is_preempted():
                    raise PushStopped('cancelled')
                if stage == 'forward to the contact':
                    pre_tool = start_tool = self.tool_position()   # nothing touches the object yet
                    result['contact_made'] = True     # from here on the fingers may touch it, whatever happens
                    result['phases']['approach'] = time.monotonic() - t0
                elif stage == 'push':
                    start_tool, pushing = self.tool_position(), True
                elif stage == 'back':
                    start_tool = self.tool_position()
                code = self.execute_watched(trajectory, candidate, stage, start_tool, is_preempted)
                if code != MoveItErrorCodes.SUCCESS:
                    raise PushStopped(f'{stage}: {self.mtc.execution_failure or f"motion error {code}"}')
                if stage == 'push':
                    result['phases']['push'] = time.monotonic() - t0
                    result['pusher_travel'], pushing = float(motion.travelled(start_tool, self.tool_position(), candidate.direction)[0]), False
        except Exception as e:  # noqa: BLE001 - whatever stopped it, an arm at the object goes back
            result['outcome'] = oc.EXECUTION_FAILURE
            shift = result['pusher_travel']   # where the push ended, 0 before it
            why = str(e) if isinstance(e, (PushStopped, ArmMayMove)) else f'{type(e).__name__}: {e}'
            may_move, rest = isinstance(e, ArmMayMove), 0.0   # rest: when the arm was last seen standing
            if result['contact_made'] and not may_move:   # a stopped arm runs on for a moment: what is read or planned in it is wrong when it is used
                unrest, rest = self.wait_still(trajectory.joint_names), rospy.get_time()
                if unrest:
                    may_move, why = True, f'{why}; {unrest}, it may still move'
            if pushing:   # stopped in the push itself
                travel = self.travel_now(start_tool, candidate, rest)
                result['pusher_travel'] = travel or 0.0
                shift = candidate.distance if travel is None else travel   # unknown: the whole planned push
            if may_move:
                read = '' if not pushing else ('; the travel is unknown' if travel is None else f'; the {travel:.3f} m of travel were read before it stood')
                result['reason'] = f'the push stopped: {why}{read}; no way back was started, the planning scene was not changed'
            elif not result['contact_made']:
                result['reason'] = f'the push stopped before the contact: {why}'
            else:
                try:
                    back = self.go_back(name, candidate, pre_tool, up, rest)   # once: nothing else is tried
                except ArmMayMove as stopped:
                    result['reason'] = f'the push stopped: {why}; the way back stopped: {stopped}; the planning scene was not changed'
                    return
                unrest = self.wait_still(trajectory.joint_names) if back else ''
                if unrest:   # stopped on its way back
                    result['reason'] = f'the push stopped: {why}; the way back stopped: {back}; {unrest}, it may still move; the planning scene was not changed'
                    return
                said = self.write_occupancy(name, target, candidate, shift)
                if back:
                    said = f'; arm left at contact ({back})' + (said or (
                        f'; the box of {name} in the planning scene covers the gripper until the object is removed from the scene or seen again without an arm move' if shift >= 0.001 else ''))
                result['reason'] = f'the push stopped: {why}{said}'
            return
        result['outcome'], result['reason'] = oc.EXECUTED_UNVERIFIED, (
            'the push motion was executed' + self.write_occupancy(name, target, candidate, result['pusher_travel']))

    def travel_now(self, start_tool, candidate, rest):
        '''how far the tool went along the push since it started (>= 0), None when its place cannot be read'''
        try:
            return float(max(0.0, motion.travelled(start_tool, self.tool_position(after=rest), candidate.direction)[0]))
        except Exception as e:  # noqa: BLE001 - said; the way back reads the tool again
            rospy.logwarn(f'push: the travel of the tool is unknown: {e}')
            return None

    def occupancy(self, target, candidate, shift):
        '''(centre (3,), size (3,) along the push, across it, up) of the space the target may be in after the tool went `shift` along
        the push: the edge rule's circle on both ends (it covers every turn), as wide as the centre can slide while the contact
        lasts (the contact point stays on the target's outline, anywhere a fingertip reaches across the push)'''
        center, circle = geo.footprint_circle(target.footprint)
        gate = geo.edge_radius(target)
        half = number('~push_finger_half_width', 0.0136, 0.0, 0.03)
        across = max(half, candidate.opening / 2.0 + geo.PushSettings.tip_thickness)
        middle = center + np.asarray(candidate.direction) * shift / 2.0
        return (np.array([middle[0], middle[1], (target.bottom + target.top) / 2.0]),
                np.array([shift + 2.0 * gate, 2.0 * (gate + circle + across), target.top - target.bottom]))

    def write_occupancy(self, name, target, candidate, shift):
        '''the target's box in the live planning scene becomes the space it may be in; no contact permission, replaced by the next
        observation. Called with the arm at rest: after its way up, or left at the target when no way back worked (the box then covers the gripper). Returns '' or '; why not' for the reason'''
        if shift < 0.001:
            return ''   # the push never began: the target stands where it was seen
        try:
            center, size = self.occupancy(target, candidate, shift)
            pose = PoseStamped(header=rospy.Header(frame_id=self.tools.global_reference_frame))
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in center)
            angle = np.arctan2(candidate.direction[1], candidate.direction[0])
            pose.pose.orientation.x = pose.pose.orientation.y = 0.0
            pose.pose.orientation.z, pose.pose.orientation.w = float(np.sin(angle / 2.0)), float(np.cos(angle / 2.0))
            self.tools.scene.add_box(name, pose, [float(v) for v in size])
            rospy.loginfo(f'push: {name} takes {size.round(3).tolist()} at {center.round(3).tolist()} in the planning scene after '
                          f'{shift:.3f} m of push, until it is observed again')
            limit = time.monotonic() + 2.0   # published, not called: wait until move_group holds it
            while not self.box_at(name, center, size):
                if time.monotonic() > limit:
                    return f'; the planning scene still holds the old place of {name}'
                time.sleep(0.05)
            return ''
        except Exception as e:  # noqa: BLE001 - part of the reason
            return f'; the planning scene could not be updated ({type(e).__name__}: {e})'

    def box_at(self, name, center, size):
        '''whether the planning scene holds the object as this one box'''
        items = self.world_boxes()[0].get(name, ())
        return any(np.linalg.norm(m[:3, 3] - center) < 0.005 and np.allclose(s, size, atol=0.002) for m, s in items)

    def arm_joints(self, timeout):
        '''{joint: rad} of the arm from a joint_states message stamped after this call, None when none came'''
        from grasplan.mtc_pick_place import _current_arm_q   # the pick's own reader
        asked, end = rospy.Time.now(), time.monotonic() + timeout
        while True:
            joints = _current_arm_q(max(end - time.monotonic(), 0.05), asked)
            if joints or time.monotonic() >= end:   # {}: a message of other joints (gripper, wheels)
                return joints or None

    def wait_still(self, names):
        '''wait until the arm (all joints of names) stands (STILL); '' then, else why that is not known. Never raises'''
        moves, span, limit = STILL
        low = high = None
        why = f'the arm did not come to rest within {limit:.0f} s'
        end = time.monotonic() + limit
        try:
            while time.monotonic() < end:   # nothing else ends it: a cancel is what brought us here
                asked = rospy.get_time()
                now = self.arm_joints(0.5)   # stamped between asked and here
                if not now or any(j not in now for j in names):
                    low, why = None, 'no new joint states of the whole arm came, so whether it stands is unknown'
                else:
                    if low is not None:
                        low, high = {j: min(low[j], now[j]) for j in names}, {j: max(high[j], now[j]) for j in names}
                    if low is None or max(high[j] - low[j] for j in names) >= moves:
                        low = high = now
                        since, why = rospy.get_time(), f'the arm did not come to rest within {limit:.0f} s'
                    elif asked - since >= span:
                        return ''
                time.sleep(0.02)
        except Exception as e:  # noqa: BLE001 - said; an arm that may move is not planned from
            why = f'whether the arm stands is unknown ({type(e).__name__}: {e})'
        rospy.logwarn(f'push: {why}')
        return why

    def start_gap(self, trajectory):
        '''why this trajectory is not sent: move_group would not start it from where the arm is now, or that cannot be told ('' = send it)'''
        try:
            limit = float(rospy.get_param('move_group/trajectory_execution/allowed_start_tolerance', START_TOLERANCE))
            if limit == 0.0:
                return ''   # move_group does not check
            joints = self.arm_joints(1.0) or {}
            missing = [j for j in trajectory.joint_names if j not in joints]
            if missing:
                return f'no new joint state of {", ".join(missing)} came, so where the arm stands is unknown; nothing was sent'
            gaps = {j: abs(joints[j] - q) for j, q in zip(trajectory.joint_names, trajectory.points[0].positions)}
            worst = max(gaps, key=gaps.get)
            return '' if gaps[worst] <= limit else (f'the arm stood {gaps[worst]:.4f} rad from the start of the planned way at {worst} '
                                                    f'(limit {limit:g}); nothing was sent')
        except Exception as e:  # noqa: BLE001 - part of the reason
            return f'the arm could not be compared with the start of the motion ({type(e).__name__}: {e}); nothing was sent'

    def go_back(self, name, candidate, pre_tool, up, rest):
        '''back over the executed line to where the tool stood before the contact, then up; slow, watched, tried once. Returns '' or why the arm
        stays where it is. The goal's cancel does not stop it: it is what a cancel asks for'''
        try:
            if pre_tool is None:
                return 'the place before the contact is unknown'
            along, _ = motion.travelled(pre_tool, self.tool_position(after=rest), candidate.direction)
            task, roles, names = self.retreat_task(name, candidate, max(0.0, along), up)
            if not self.mtc.plan(task, 'push retreat'):
                return f'no way back was planned: {self.mtc.last_plan_failure or "not planned"}'
            speed = number('~push_speed', 0.03, 0.005, motion.PUSH_SPEED_MAX)
            steps = [(stage, sub.trajectory.joint_trajectory) for stage, sub in
                     zip(names, self.mtc.chosen_solution.toMsg().sub_trajectory)
                     if stage in ('back', 'up') and sub.trajectory.joint_trajectory.points]
            steps = [(stage, self.slowed(t, speed) if stage == 'back' else t) for stage, t in steps]
            for stage, trajectory in steps:
                start, planned = (self.tool_position(), max(0.0, along)) if stage == 'back' else (None, None)
                code = self.execute_watched(trajectory, candidate, 'retreat ' + stage, start, lambda: False, planned)
                if code != MoveItErrorCodes.SUCCESS:
                    return f'the way {stage} failed: {self.mtc.execution_failure or code}'
            return ''
        except ArmMayMove:
            raise
        except Exception as e:  # noqa: BLE001 - reported, the arm holds
            return f'{type(e).__name__}: {e}'

    def retreat_task(self, target, candidate, back, up):
        mtc = self.mtc
        task, roles = mtc.start_task('push retreat')
        names = ['current state']
        d = candidate.direction

        def contact(title, on):
            # the target still stands at its old place in this scene, and the gripper moves back through the space it swept: every
            # gripper link may touch it on the way back (never an arm link), in this plan only, and not on the way up
            stage = stages.ModifyPlanningScene(title)
            stage.allowCollisions(target, list(mtc.gripper_links), on)
            task.add(stage)
            roles.append(NOOP)
            names.append(title)

        contact('allow contact', True)
        for title, direction, distance in (('back', (-d[0], -d[1], 0.0), back), ('up', (0.0, 0.0, 1.0), up)):
            if title == 'up':
                contact('no contact again', False)
            elif distance < 0.002:
                continue   # already there
            move = stages.MoveRelative(title, mtc.cartesian)
            move.group = mtc.arm_group
            move.ik_frame = PoseStamped(header=rospy.Header(frame_id=mtc.eef_link))
            move.min_distance, move.max_distance = least_length(distance), distance
            move.setDirection(mtc.direction_in_planning_frame(Vector3Stamped(
                header=rospy.Header(frame_id=self.tools.global_reference_frame), vector=Vector3(*direction))))
            task.add(move)
            roles.append(ARM)
            names.append(title)
        return task, roles, names

    def open_fingers(self, opening):
        efforts = rospy.get_param('~gripper_joint_efforts')   # as the pick: a command without an effort is refused
        posture = JointTrajectory()
        posture.points = [JointTrajectoryPoint(positions=[float(opening)],
                                               effort=[float(efforts[0] if isinstance(efforts, (list, tuple)) else efforts)])]
        code = self.mtc.command_gripper(posture)
        if code != MoveItErrorCodes.SUCCESS:
            raise PushRefused(oc.EXECUTION_FAILURE, f'the gripper could not be set: {self.mtc.execution_failure or code}')
        # command_gripper also reports success for a refused command: the fingers have to be measured where the plan needs them
        client = self.mtc.gripper_client
        measured = getattr(client.get_result(), 'position', None)
        tolerance = number('~push_opening_tolerance', 0.015, 0.005, 0.03)
        if client.get_state() != GoalStatus.SUCCEEDED or measured is None or not abs(measured - opening) <= tolerance:
            raise PushRefused(oc.EXECUTION_FAILURE, f'the fingers should be {opening:.3f} m apart and the gripper reports '
                              f'{"nothing" if measured is None else f"{measured:.3f} m"}: no push')

    def slowed(self, trajectory, speed):
        '''the joint trajectory stretched in time so that the tool nowhere moves faster than speed (capped); unchanged when the
        tool path cannot be computed: then PushRefused, a fast push is never the fallback'''
        points = list(trajectory.points)
        poses = [self.tool_position_of(trajectory.joint_names, p.positions) for p in points]
        times = [p.time_from_start.to_sec() for p in points]
        factor = motion.time_scale(poses, times, speed) if all(p is not None for p in poses) else None
        if factor is None:
            raise PushRefused(oc.EXECUTION_FAILURE, 'the speed of the planned push could not be checked')
        out = copy.deepcopy(trajectory)
        for p in out.points:
            p.time_from_start = rospy.Duration(p.time_from_start.to_sec() * factor)
            p.velocities = [v / factor for v in p.velocities]
            p.accelerations = [a / factor ** 2 for a in p.accelerations]
        return out

    def tool_position_of(self, names, positions):
        '''the TCP of a joint state by forward kinematics (move_group), None when it fails'''
        request = GetPositionFKRequest()
        request.header.frame_id = self.tools.global_reference_frame
        request.fk_link_names = [self.mtc.eef_link]
        request.robot_state = RobotState()
        request.robot_state.joint_state.name, request.robot_state.joint_state.position = list(names), list(positions)
        try:
            r = self.fk(request)
        except rospy.ServiceException as e:
            rospy.logwarn(f'push: compute_fk failed: {e}')
            return None
        if r.error_code.val != MoveItErrorCodes.SUCCESS or not r.pose_stamped:
            return None
        p = r.pose_stamped[0].pose.position
        return np.array([p.x, p.y, p.z])

    def tool_position(self, timeout=1.0, after=0.0):
        '''where the TCP is now, in the global frame (3,), by tf; after (s of ROS time): not from before it'''
        end = time.monotonic() + timeout
        while True:
            tr = self.mtc.tf_buffer.lookup_transform(self.tools.global_reference_frame, self.mtc.eef_link, rospy.Time(0), rospy.Duration(timeout))
            if tr.header.stamp.to_sec() >= after:
                break
            if time.monotonic() > end:
                raise RuntimeError('the place of the tool is from before the arm came to rest')
            time.sleep(0.01)
        age = (rospy.Time.now() - tr.header.stamp).to_sec()   # tf answers with its last value when it stands still
        if age > number('~push_max_tool_age', 0.5, 0.05, 1.0):
            raise RuntimeError(f'the place of the tool is {age:.1f} s old')
        p = tr.transform.translation
        return np.array([p.x, p.y, p.z])

    def execute_watched(self, trajectory, candidate, stage, start_tool, is_preempted, back=None):
        '''
        run a joint trajectory with move_group's execute action. Stopped (goal cancelled, arm at rest) by a cancel of the push, a
        shutdown, a motion that takes much longer than planned, any error in here, and in the contact stages (back = the length of a
        retreat) when the tool went further than the plan says or its place cannot be read any more. Not sent at all from an arm that
        does not stand at its start (start_gap). Returns a MoveIt code, mtc.execution_failure says why
        '''
        mtc = self.mtc
        mtc.execution_failure = ''
        robot_trajectory = RobotTrajectory()
        robot_trajectory.joint_trajectory = trajectory
        tolerance = number('~push_travel_tolerance', 0.01, 0.002, 0.01)
        planned = {'push': candidate.distance, 'forward to the contact': number('~push_standoff', 0.04, *STANDOFF),
                   'back': number('~push_retreat', 0.05, 0.02, 0.10)}.get(stage, back)
        way = candidate.direction if stage in ('push', 'forward to the contact') else -np.asarray(candidate.direction)
        mtc.execution_failure = self.start_gap(trajectory)
        if mtc.execution_failure:
            return MoveItErrorCodes.CONTROL_FAILED
        end = time.monotonic() + 1.5 * trajectory.points[-1].time_from_start.to_sec() + 5.0
        mtc.execute_client.send_goal(ExecuteTrajectoryGoal(trajectory=robot_trajectory))
        done, code = False, MoveItErrorCodes.CONTROL_FAILED
        try:
            while not mtc.execute_client.wait_for_result(rospy.Duration(0.04)):
                if rospy.is_shutdown() or is_preempted():
                    mtc.execution_failure, code = 'cancelled', MoveItErrorCodes.PREEMPTED
                    return code
                if time.monotonic() > end:
                    mtc.execution_failure = 'the motion took much longer than planned'
                    return code
                if planned is not None:
                    along, beside = motion.travelled(start_tool, self.tool_position(timeout=0.1), way)
                    if along > planned + tolerance or beside > 2 * tolerance:
                        mtc.execution_failure = (f'the tool went {along:.3f} m along and {beside:.3f} m beside the push, the plan says '
                                                 f'{planned:.3f} m')
                        return code
            done = True
        except Exception as e:  # noqa: BLE001 - an arm that cannot be watched is stopped
            mtc.execution_failure = f'the motion could not be watched ({type(e).__name__}: {e})'
            return code
        finally:
            if not done:
                mtc.execute_client.cancel_goal()
                if not mtc.execute_client.wait_for_result(rospy.Duration(2.0)):
                    raise ArmMayMove(f'{mtc.execution_failure}; the arm did not confirm the stop within 2 s and may still move')
        result = mtc.execute_client.get_result()
        code = result.error_code.val if result is not None else MoveItErrorCodes.CONTROL_FAILED
        if code != MoveItErrorCodes.SUCCESS:
            from grasplan.tools.moveit_errors import moveit_code_text
            mtc.execution_failure = f'the arm motion failed with {moveit_code_text(code)}'
            if code == MoveItErrorCodes.CONTROL_FAILED:   # the result holds the code alone
                mtc.execution_failure += '; possible cause: the motion started away from where the arm was'
        return code
