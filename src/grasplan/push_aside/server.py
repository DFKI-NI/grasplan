#!/usr/bin/env python3

'''The PushObject action server: hosted by the pick node, so that it shares its planning scene, planner and gripper. A push and a
pick never run at the same time: both take the node's motion_lock, the second one is refused.'''

import actionlib
import rospy

from geometry_msgs.msg import Point, Vector3
from grasplan.msg import PushObjectAction, PushObjectFeedback, PushObjectResult
from visualization_msgs.msg import MarkerArray

from grasplan.push_aside import outcome as oc
from grasplan.push_aside.markers import PushMarkers


class PushObjectServer:
    def __init__(self, tools, name='push_object'):
        from grasplan.push_aside.skill import PushAside

        self.tools = tools
        self.skill = PushAside(tools, tools.mtc) if tools.mtc is not None else None
        self.pub = rospy.Publisher('~push_markers', MarkerArray, queue_size=1, latch=True)
        self.markers = PushMarkers(tools.global_reference_frame)
        if self.skill is not None:
            self.skill.markers = self.publish_markers
        self.server = actionlib.SimpleActionServer(name, PushObjectAction, self.callback, False)
        self.server.start()
        rospy.loginfo(f'push object server ready ({rospy.resolve_name(name)}), '
                      f'{"enabled" if rospy.get_param("~push_aside_enabled", False) else "off (~push_aside_enabled is false)"}')

    def publish_markers(self, scene, table, candidates, chosen):
        try:
            self.pub.publish(self.markers.build(scene, table, candidates, chosen))
        except Exception as e:  # noqa: BLE001 - pictures never stop a push
            rospy.logwarn(f'push markers: {e}')

    def callback(self, goal):
        if not self.tools.motion_lock.acquire(False):
            why = 'a pick or another push runs'
            self.server.set_aborted(self.make({'outcome': oc.EXECUTION_FAILURE, 'reason': why}), why)
            return
        try:
            if self.skill is None:
                fields = {'outcome': oc.EXECUTION_FAILURE, 'reason': 'the push needs ~use_mtc'}
            else:
                fields = self.skill.execute(goal, self.server.is_preempt_requested)
            result = self.make(fields)
            if self.server.is_preempt_requested() and fields['outcome'] != oc.EXECUTED_UNVERIFIED:
                self.server.set_preempted(result, fields['reason'])
            elif fields['outcome'] in (oc.EXECUTED_UNVERIFIED,):
                self.server.set_succeeded(result, fields['reason'])
            else:
                self.server.set_aborted(result, fields['reason'])
        finally:
            self.tools.motion_lock.release()

    @staticmethod
    def make(f):
        r = PushObjectResult()
        r.outcome, r.reason = f.get('outcome', ''), f.get('reason', '')
        r.contact_made = bool(f.get('contact_made', False))
        r.frame_id = f.get('frame_id', '')
        r.initial_position = Point(*f.get('initial_position', (0.0, 0.0, 0.0)))
        d = f.get('direction', (0.0, 0.0))
        r.direction = Vector3(float(d[0]), float(d[1]), 0.0)
        r.intended_length = float(f.get('intended_length', 0.0))
        r.intended_displacement = Vector3(float(d[0]) * r.intended_length, float(d[1]) * r.intended_length, 0.0)
        r.contact_point = Point(*[float(v) for v in f.get('contact_point', (0.0, 0.0, 0.0))])
        r.contact_strategy = f.get('contact_strategy', '')
        r.pusher_travel = float(f.get('pusher_travel', 0.0))
        r.candidates_evaluated = int(f.get('candidates_evaluated', 0))
        r.candidates_feasible = int(f.get('candidates_feasible', 0))
        rejections = f.get('rejections', {})
        r.rejection_reasons, r.rejection_counts = sorted(rejections), [int(rejections[k]) for k in sorted(rejections)]
        r.plans_tried = int(f.get('plans_tried', 0))
        r.secondary_objects = list(f.get('secondary_objects', []))
        r.edge_margin_violated = bool(f.get('edge_margin_violated', False))
        r.scene_restored = bool(f.get('scene_restored', False))
        r.table_polygon = [Point(*p) for p in f.get('table_polygon', [])]
        r.edge_margin = float(f.get('edge_margin', 0.0))
        r.unknown_clutter_checked = bool(f.get('unknown_clutter_checked', False))
        if f.get('octomap_stamp') is not None:
            r.octomap_stamp = f['octomap_stamp']
        r.reachability = f.get('reachability', '')
        phases = f.get('phases', {})
        r.phase_names, r.phase_seconds = list(phases), [float(v) for v in phases.values()]
        return r
