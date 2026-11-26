#!/usr/bin/env python3
'''Tests of the push skill against stubbed ROS, MoveIt and planner: python3 test_push_aside_skill.py
(the geometry itself is tested in test_push_aside_geometry.py)'''

import os
import sys
import types
import unittest
from unittest.mock import MagicMock

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)   # the grasplan package directory
LIVE = os.environ.get('GRASPLAN_LIVE', ROOT)   # where the rest of the grasplan modules are: this package unless told otherwise
PARAMS = {}


class FakeDuration:
    def __init__(self, s=0.0):
        self.s = float(s)

    def to_sec(self):
        return self.s


NOW = [100.0]
CLOCK = [50.0]   # what rospy.get_time() says


class FakeStamp:
    def __init__(self, t):
        self.t = t

    def __sub__(self, other):
        return FakeDuration(self.t - other.t)

    def to_sec(self):
        return self.t


class P:   # a trajectory point
    def __init__(self, k):
        self.positions, self.velocities, self.accelerations, self.time_from_start = [float(k)] * 6, [1.0] * 6, [1.0] * 6, FakeDuration(k * 0.1)


class Trajectory:
    def __init__(self, n=3):
        self.points, self.joint_names = [P(k) for k in range(n)], ['j']


def install_stubs():
    rospy = types.ModuleType('rospy')
    rospy.get_param = lambda name, default=None: PARAMS.get(name, default)
    rospy.Duration = FakeDuration
    rospy.Time = type('Time', (), {'__init__': lambda self, *_: None, 'now': staticmethod(lambda: FakeStamp(NOW[0]))})
    rospy.sleep = lambda t=0.0, *_: CLOCK.__setitem__(0, CLOCK[0] + t)   # only rospy.get_time() passes
    rospy.get_time = lambda: CLOCK[0]
    rospy.wait_for_service = lambda name, timeout=None: None
    rospy.loginfo = rospy.logwarn = rospy.logerr = lambda *a: None
    rospy.is_shutdown = lambda: False
    rospy.ServiceProxy = lambda *_: MagicMock()
    rospy.Header = MagicMock
    rospy.ROSException = type('ROSException', (Exception,), {})
    rospy.ServiceException = type('ServiceException', (Exception,), {})
    sys.modules['rospy'] = rospy

    def mod(name, **attrs):
        m = types.ModuleType(name)
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[name] = m
        return m
    for n in ('geometry_msgs', 'moveit_msgs', 'shape_msgs', 'trajectory_msgs', 'actionlib_msgs', 'octomap_msgs', 'std_msgs', 'visualization_msgs'):
        mod(n)
    mod('actionlib_msgs.msg', GoalStatus=type('GoalStatus', (), {'SUCCEEDED': 3}))
    cls = lambda name: type(name, (), {'__init__': lambda self, *a, **k: self.__dict__.update(k)})
    mod('geometry_msgs.msg', PoseStamped=MagicMock, Vector3=lambda *a: a, Vector3Stamped=MagicMock, Point=MagicMock)
    codes = type('MoveItErrorCodes', (), {'SUCCESS': 1, 'PREEMPTED': -7, 'CONTROL_FAILED': -4, 'FAILURE': 99999})
    mod('moveit_msgs.msg', ExecuteTrajectoryGoal=MagicMock, MoveItErrorCodes=codes, PlanningSceneComponents=MagicMock(), RobotState=MagicMock,
        RobotTrajectory=MagicMock)
    mod('moveit_msgs.srv', ApplyPlanningScene='ApplyPlanningScene', ApplyPlanningSceneRequest=MagicMock, GetPlanningSceneRequest=MagicMock, GetPositionFK=MagicMock, GetPositionFKRequest=MagicMock)
    prim = type('SolidPrimitive', (), {'BOX': 1})
    mod('shape_msgs.msg', SolidPrimitive=prim)
    mod('trajectory_msgs.msg', JointTrajectory=cls('JointTrajectory'), JointTrajectoryPoint=cls('JointTrajectoryPoint'))
    mod('moveit', task_constructor=MagicMock())
    sys.modules['moveit.task_constructor'] = sys.modules['moveit'].task_constructor
    sys.modules['moveit.task_constructor'].stages = MagicMock()
    sys.modules['moveit.task_constructor'].stages.MoveRelative = MagicMock()
    grasplan = types.ModuleType('grasplan')
    grasplan.__path__ = [ROOT, LIVE]
    sys.modules['grasplan'] = grasplan
    oc = types.ModuleType('grasplan.tools')
    oc.__path__ = [os.path.join(LIVE, 'tools')]
    sys.modules['grasplan.tools'] = oc
    announce = types.ModuleType('grasplan.mtc_pick_place')
    announce.announce_trajectory_start = lambda *a: None
    sys.modules['grasplan.mtc_pick_place'] = announce
    err = types.ModuleType('grasplan.tools.moveit_errors')
    err.moveit_code_text = lambda c: f'code {c}'
    sys.modules['grasplan.tools.moveit_errors'] = err
    common = types.ModuleType('grasplan.tools.common')

    class objectToPick:
        def __init__(self, name):
            self.name, self.id = name, None

        def set_id(self, i):
            self.id = i

        def get_object_class_and_id_as_string(self):
            return self.name
    common.objectToPick = objectToPick
    sys.modules['grasplan.tools.common'] = common


install_stubs()
from grasplan.push_aside import outcome as oc  # noqa: E402
from grasplan.push_aside import skill as sk  # noqa: E402


class Goal:
    def __init__(self, object_id='box_1', purpose='reposition', distance=0.0, **kw):
        self.object_id, self.purpose, self.distance = object_id, purpose, distance
        self.direction_hint = type('V', (), {'x': kw.get('hx', 0.0), 'y': kw.get('hy', 0.0)})()
        self.allow_side_collisions, self.allow_unknown_space = kw.get('side', False), kw.get('unknown', False)
        self.view_point = type('P', (), {'header': type('H', (), {'frame_id': kw.get('view_frame', 'map')})(),
                                         'point': type('Q', (), {'x': 0.0, 'y': -1.2, 'z': 0.5})()})()


class Pose:
    def __init__(self, xyz, q=(0, 0, 0, 1)):
        self.position = type('P', (), {'x': xyz[0], 'y': xyz[1], 'z': xyz[2]})()
        self.orientation = type('O', (), {'x': q[0], 'y': q[1], 'z': q[2], 'w': q[3]})()


def world_box(size, xyz):
    obj = MagicMock()
    obj.pose = Pose((0, 0, 0))
    obj.primitives = [type('S', (), {'type': 1, 'dimensions': list(size)})()]
    obj.primitive_poses = [Pose(xyz)]
    obj.meshes, obj.mesh_poses, obj.planes, obj.plane_poses = [], [], [], []
    return obj


class Tools:
    """the parts of the pick node the skill uses"""
    def __init__(self, box=True, table=True, neighbours=()):
        self.global_reference_frame = 'map'
        self.planning_scene_boxes = []
        self.world = {}
        if table:
            self.world['table'] = world_box((1.2, 0.8, 0.02), (0.0, 0.0, 0.74))
        for k, (xyz, size) in enumerate(neighbours):
            self.world[f'n_{k}'] = world_box(size, xyz)
        self.calls = []
        self.box_there = box
        self.pick_failure_reason = 'the object is not in the pose selector'
        self.acm = MagicMock(entry_names=['a', 'b'], entry_values=[MagicMock(enabled=[True, False])])
        self.attached = {}
        self.scene = MagicMock()
        self.scene.get_known_object_names = lambda: list(self.world)
        self.scene.get_objects = lambda names=None: {n: self.world[n] for n in (self.world if names is None else names) if n in self.world}
        self.scene.get_attached_objects = lambda: dict(self.attached)
        self.moved, self.turned = [], []      # (name, position, size), quaternion of every add_box
        self.scene.add_box = self.add_box
        self.mtc = None
        self.get_planning_scene_srv = MagicMock(return_value=MagicMock())
        self.get_planning_scene_srv.return_value.scene.world.octomap.octomap.data = b''
        self.fingers = []

    def add_box(self, name, pose, size):
        q = pose.pose.position
        o = pose.pose.orientation
        self.moved.append((name, (q.x, q.y, q.z), tuple(size)))
        self.turned.append((o.x, o.y, o.z, o.w))
        self.world[name] = world_box(size, (q.x, q.y, q.z))
        self.world[name].primitive_poses = [Pose((q.x, q.y, q.z), (o.x, o.y, o.z, o.w))]

    def scene_refresh_begin(self):
        return set()

    def scene_refresh_end(self, before):
        pass

    def add_custom_boxes_to_ps(self, boxes):
        pass

    def make_object_pose_and_add_objs_to_planning_scene(self, obj):
        self.calls.append('make')
        if not self.box_there:
            return None, None, None
        self.world['box_1'] = world_box((0.2, 0.2, 0.2), (0.0, 0.0, 0.85))
        stamped = type('S', (), {'pose': Pose((0.0, 0.0, 0.85))})()
        return stamped, (0.2, 0.2, 0.2), 1

    def scene_objects(self, names=None):
        if names is not None:
            return {n: self.world[n] for n in names if n in self.world}
        return dict(self.world)

    def read_allowed_collision_matrix(self):
        return self.acm

    def fingertip_envelope(self):
        return []

    def frame_matrix(self, target, source):
        return np.eye(4)


class Solution:
    def __init__(self, n, motion_indices):
        self.n, self.m = n, motion_indices

    def toMsg(self):
        msg = MagicMock()
        out = []
        for i in range(self.n):
            sub = MagicMock()
            sub.trajectory.joint_trajectory = Trajectory(3 if i in self.m else 0)
            out.append(sub)
        msg.sub_trajectory = out
        return msg


class Mtc:
    def __init__(self, tools, plan_ok=True, codes=None):
        self.tools = tools
        self.gripper_links = ['fingertip_l', 'fingertip_r', 'left_inner_finger', 'knuckle_l', 'base']
        self.eef_link = 'tcp'
        self.arm_group = 'arm'
        self.cartesian = object()
        self.planning_frame = 'map'
        self.is_preempt_requested = lambda: False
        self.plan_ok = plan_ok
        self.last_plan_failure = ''
        self.execution_failure = ''
        self.plans = []
        self.executed, self.commands, self.efforts, self.reported = [], [], [], 'commanded'
        self.gripper_state = None
        self.codes = dict(codes or {})
        self.cable_guard = None
        self.gripper_fact = None
        self.roles = []

    def start_task(self, name, poses=()):
        self.roles = ['noop']
        return MagicMock(__getitem__=lambda s, k: MagicMock()), self.roles

    def connect(self, name):
        return MagicMock()

    def compute_ik(self, *a):
        return MagicMock()

    def to_planning_frame(self, p):
        return p

    def direction_in_planning_frame(self, v):
        return v

    def update_cable_guard(self):
        pass

    def plan(self, task, what):
        self.plans.append(what)
        if not self.plan_ok:
            self.last_plan_failure = 'collision'
            return False
        n = len(self.roles)
        self.chosen_solution = Solution(n, {i for i, r in enumerate(self.roles) if r == 'arm'})
        return True

    def command_gripper(self, posture):
        point = posture.points[-1]
        self.commands.append(point.positions[0])
        self.efforts.append(list(point.effort or []))
        return 1

    @property
    def gripper_client(self):
        # what the gripper reports after the last command; a command without an effort in range is refused and it stays open
        good = bool(self.efforts[-1:]) and self.efforts[-1] and 30.0 <= self.efforts[-1][0] <= 100.0
        position = self.reported if self.reported != 'commanded' else (self.commands[-1] if good else 0.148)
        state = self.gripper_state if self.gripper_state is not None else (3 if good else 5)
        return type('C', (), {'get_state': lambda _: state, 'get_result': lambda _: None if position is None else type('R', (), {'position': position})()})()


CLEAR_MAX = sk.geo.CLEAR_HEIGHT_MAX
ROS_SLEEP = sk.rospy.sleep


class Base(unittest.TestCase):
    def setUp(self):
        self.addCleanup(setattr, sk.time, 'sleep', sk.time.sleep)
        sk.time.sleep = lambda t: CLOCK.__setitem__(0, CLOCK[0] + t)
        sk.geo.CLEAR_HEIGHT_MAX = 0.10       # the cube of these tests is tall; the tests of the height itself put the real one back
        PARAMS.clear()
        PARAMS.update({'~push_aside_enabled': True, '~push_use_octomap': False, '~push_clear_height': 0.10, '~push_max_plans': 3, '~gripper_joint_efforts': [100.0]})
        self.tools = Tools()
        self.mtc = Mtc(self.tools)
        self.tools.mtc = self.mtc
        self.push = None

    def make(self, **kw):
        tools = Tools(**kw.pop('tools', {}))
        mtc = Mtc(tools, **kw.pop('mtc', {}))
        tools.mtc = mtc
        push = sk.PushAside(tools, mtc)
        push.tool = [0.0, 0.0, 0.0]          # where tf says the tool is
        push.tool_position = lambda timeout=1.0, after=0.0: np.array(push.tool)
        push.joints = {'j': 0.0}             # where the joint states say the arm is: the start of every trajectory here
        push.arm_joints = lambda timeout: push.joints and dict(push.joints)
        push.tool_position_of = lambda names, positions: np.array([0.0, 0.0, 0.0])   # compute_fk; slowed() itself is the real one
        mtc.execute_client = self.client(mtc, push)
        mtc.stages = []
        real = push.execute_watched

        def record(trajectory, candidate, stage, *a):
            mtc.stages.append(stage)
            return real(trajectory, candidate, stage, *a)
        push.execute_watched = record
        return tools, mtc, push

    def client(self, mtc, push):
        """a scripted execute_trajectory client: each wait moves the tool along the script of the running stage"""
        c = MagicMock()
        c.cancelled = []
        mtc.waits = {}      # stage -> callable(n) -> True when done (default: done at once)

        def send(goal):
            mtc.executed.append('arm')
            c.n = 0

        def wait(duration):
            if c.cancelled and c.cancelled[-1] == len(mtc.executed):
                return True
            c.n += 1
            script = mtc.waits.get(mtc.stages[-1])
            return True if script is None else script(c.n)
        c.send_goal, c.wait_for_result = send, wait
        c.cancel_goal = lambda: c.cancelled.append(len(mtc.executed))
        c.get_result = lambda: MagicMock(error_code=MagicMock(val=mtc.codes.get(len(mtc.executed), 1)))
        return c


class TestRefusals(Base):
    def test_flag_off_refuses_before_anything(self):
        PARAMS['~push_aside_enabled'] = False
        tools, mtc, push = self.make()
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE)
        self.assertEqual(r['reason'], 'push-aside is switched off')
        self.assertEqual(tools.calls, [])
        self.assertEqual(mtc.executed + mtc.commands + mtc.plans, [])
        self.assertFalse(r['contact_made'])

    def test_flag_is_off_by_default(self):
        PARAMS.pop('~push_aside_enabled')
        self.assertEqual(self.make()[2].execute(Goal())['reason'], 'push-aside is switched off')

    def test_unknown_object_is_insufficient_perception_and_moves_nothing(self):
        tools, mtc, push = self.make(tools={'box': False})
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.INSUFFICIENT_PERCEPTION)
        self.assertTrue(r['reason'])
        self.assertEqual(mtc.executed, [])

    def test_no_table_is_insufficient_perception(self):
        tools, mtc, push = self.make(tools={'table': False})
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.INSUFFICIENT_PERCEPTION)
        self.assertIn('table', r['reason'])
        self.assertEqual(mtc.executed, [])

    def test_no_feasible_push_lists_the_rejections(self):
        ring = [((x, y, 0.85), (0.04, 0.04, 0.2)) for x in (-0.2, 0.0, 0.2) for y in (-0.2, 0.0, 0.2) if (x, y) != (0.0, 0.0)]
        tools, mtc, push = self.make(tools={'neighbours': ring})
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.NO_FEASIBLE_PUSH)
        self.assertTrue(r['rejections'])
        self.assertEqual((mtc.plans, mtc.executed), ([], []))

    def test_no_plan_is_no_feasible_push_with_three_candidates_and_two_turns(self):
        tools, mtc, push = self.make(mtc={'plan_ok': False})
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.NO_FEASIBLE_PUSH)
        self.assertEqual(r['plans_tried'], 2 * min(3, r['candidates_feasible']))
        self.assertGreater(r['plans_tried'], 0)
        self.assertEqual(mtc.executed, [])
        self.assertFalse(r['contact_made'])

    def test_every_result_has_a_reason(self):
        for goal in (Goal(), Goal(object_id='')):
            tools, mtc, push = self.make(tools={'table': False})
            self.assertTrue(push.execute(goal)['reason'])

    def test_unknown_table_tolerance(self):
        PARAMS['~push_table_tolerance'] = -1.0
        tools, mtc, push = self.make()
        self.assertEqual(push.execute(Goal())['outcome'], oc.INSUFFICIENT_PERCEPTION)

    def test_side_collisions_are_refused_before_anything_moves(self):
        tools, mtc, push = self.make()
        r = push.execute(Goal(side=True))
        self.assertEqual(r['outcome'], oc.NO_FEASIBLE_PUSH)
        self.assertIn('not supported', r['reason'])
        self.assertEqual((mtc.plans, mtc.executed), ([], []))

    def test_no_view_point_is_insufficient_perception(self):
        tools, mtc, push = self.make()
        r = push.execute(Goal(view_frame=''))
        self.assertEqual(r['outcome'], oc.INSUFFICIENT_PERCEPTION)
        self.assertEqual((mtc.plans, mtc.executed), ([], []))


class TestOwnCells(Base):
    """the octomap cells the target left behind before it was a scene object, freed once before anything is planned"""

    def setUp(self):
        super().setUp()
        self.requests, self.asked, self.order = [], [], []
        self.answer = lambda: MagicMock(success=True)
        rospy = sk.rospy
        self.saved = rospy.ServiceProxy, rospy.wait_for_service
        rospy.wait_for_service = lambda name, timeout=None: self.asked.append((name, timeout))

        def proxy(name, kind):
            def call(request):
                self.order.append(('clear', sk.rospy.get_time()))
                self.requests.append((name, kind, request))
                return self.answer()
            return call
        rospy.ServiceProxy = proxy

    def tearDown(self):
        sk.rospy.ServiceProxy, sk.rospy.wait_for_service = self.saved

    def goal(self, push, is_preempted=lambda: False):
        build = push.build_scene

        def recorded(*a):
            self.order.append(('map read', sk.rospy.get_time()))
            return build(*a)
        push.build_scene = recorded
        return push.execute(Goal(), is_preempted)

    def test_the_targets_box_alone_once_before_the_map_is_read(self):
        tools, mtc, push = self.make(tools={'neighbours': [((0.45, 0.0, 0.8), (0.05, 0.05, 0.1))]}, mtc={'plan_ok': False})
        r = self.goal(push)
        self.assertEqual([o for o, _ in self.order], ['clear', 'map read'])
        name, kind, request = self.requests[0]
        self.assertEqual((name, kind, self.asked), ('move_group/clear_octomap_box', 'ApplyPlanningScene', [('move_group/clear_octomap_box', 1.0)]))
        self.assertEqual(len(request.scene.world.collision_objects), 1)
        self.assertIs(request.scene.world.collision_objects[0], tools.world['box_1'])   # its own box, as it is: not grown
        self.assertEqual(request.scene.world.collision_objects[0].primitives[0].dimensions, [0.2, 0.2, 0.2])
        self.assertIs(request.scene.is_diff, True)
        self.assertGreater(r['plans_tried'], 1)        # several plans, one clear
        self.assertNotIn('cleared', r['reason'])

    def test_not_before_the_delay_after_the_box_was_added(self):
        for value, least, most in ((None, 1.0, 1.2), (0.3, 0.3, 0.5), (0.0, 0.0, 0.01), (60.0, 5.0, 5.2)):
            self.order.clear()
            PARAMS.pop('~clear_target_octomap_cells_delay', None)
            if value is not None:
                PARAMS['~clear_target_octomap_cells_delay'] = value
            tools, mtc, push = self.make()
            added = []
            make = tools.make_object_pose_and_add_objs_to_planning_scene
            tools.make_object_pose_and_add_objs_to_planning_scene = lambda o: added.append(sk.rospy.get_time()) or make(o)
            self.goal(push)
            waited = self.order[0][1] - added[0]
            self.assertGreaterEqual(waited, least - 1e-6, value)
            self.assertLessEqual(waited, most, value)

    def test_a_clock_that_stands_still_does_not_hold_the_goal(self):
        tools, mtc, push = self.make()
        sleep, monotonic, t = sk.time.sleep, sk.time.monotonic, [0.0]
        sk.time.sleep = lambda *_: None
        sk.rospy.sleep = lambda *_: self.fail('waits for the clock that stands still')
        self.addCleanup(setattr, sk.rospy, 'sleep', ROS_SLEEP)
        sk.time.monotonic = lambda: t.__setitem__(0, t[0] + 0.5) or t[0]
        try:
            self.goal(push)
        finally:
            sk.time.sleep, sk.time.monotonic = sleep, monotonic
        self.assertEqual(len(self.requests), 1)

    def test_cancel_while_waiting_clears_and_plans_nothing(self):
        tools, mtc, push = self.make()
        n = []
        r = self.goal(push, lambda: n.append(1) or len(n) > 2)
        self.assertEqual((r['outcome'], r['reason']), (oc.EXECUTION_FAILURE, 'cancelled before the arm moved'))
        self.assertEqual((self.order, mtc.plans, mtc.executed), ([], [], []))

    def test_cells_that_stay_are_said_and_never_stop_the_goal(self):
        def missing(name, timeout=None):
            raise sk.rospy.ROSException('timeout exceeded')

        def broken():
            raise sk.rospy.ServiceException('lost')

        def odd():
            raise TypeError('odd')
        for kind, text in (('missing', 'move_group/clear_octomap_box unavailable (timeout exceeded)'), ('broken', 'unavailable (lost)'), ('other', 'unavailable (odd)'), ('refused', 'refused its box')):
            for planned in (True, False):
                tools, mtc, push = self.make(mtc={'plan_ok': planned})
                self.answer = {'broken': broken, 'other': odd}.get(kind, lambda: MagicMock(success=kind != 'refused'))
                sk.rospy.wait_for_service = missing if kind == 'missing' else lambda name, timeout=None: None
                r = self.goal(push)
                self.assertTrue(mtc.plans, kind)
                if planned:
                    self.assertTrue(mtc.executed, kind)
                else:
                    self.assertEqual(r['outcome'], oc.NO_FEASIBLE_PUSH)
                    self.assertIn('the octomap cells inside box_1 were not cleared: ', r['reason'])
                    self.assertIn(text, r['reason'])

    def test_a_target_that_left_the_scene_is_said(self):
        tools, mtc, push = self.make(mtc={'plan_ok': False})
        tools.scene.get_objects = lambda names=None: {}
        r = self.goal(push)
        self.assertIn('were not cleared: box_1 is not in the planning scene', r['reason'])
        self.assertEqual(self.requests, [])

    def test_the_service_name_is_a_parameter(self):
        PARAMS['~clear_octomap_box_service'] = 'other/clear'
        tools, mtc, push = self.make()
        self.goal(push)
        self.assertEqual((self.requests[0][0], self.asked[0][0]), ('other/clear', 'other/clear'))

    def test_no_wait_of_the_skill_hangs_on_the_ros_clock(self):
        with open(sk.__file__) as f:
            self.assertNotIn('rospy.sleep(', f.read())

    def test_switched_off_clears_nothing(self):
        PARAMS['~push_aside_enabled'] = False
        tools, mtc, push = self.make()
        self.goal(push)
        self.assertEqual((self.requests, self.asked), ([], []))

    def test_an_octomap_contact_is_never_allowed(self):
        tools, mtc, push = self.make(mtc={'plan_ok': False})
        real, tasks = sk.stages, []
        sk.stages = MagicMock()
        sk.stages.ModifyPlanningScene = sk.stages.MoveRelative = Stage
        mtc.start_task = lambda name, poses=(): (tasks.append(RecordedTask()) or tasks[-1], ['noop'])
        mtc.connect = lambda title: Stage(title)
        mtc.compute_ik = lambda title, pose, monitored: Stage(title)
        try:
            push.execute(Goal())
            candidate = sk.geo.PushCandidate(np.array([1.0, 0.0]), np.zeros(3), np.zeros(3), 0.08, distance=0.1)
            push.retreat_task('box_1', candidate, 0.1, 0.15)
        finally:
            sk.stages = real
        self.assertGreater(len(tasks), 2)
        seen = {(a, b) for t in tasks for st in t.stages for op in st.ops if op[0] in ('allow', 'forbid') for a in [op[1]] for b in op[2]}
        self.assertEqual({a for a, _ in seen}, {'box_1'})
        self.assertEqual({b for _, b in seen}, set(mtc.gripper_links) | {'table'})
        self.assertFalse(any('octomap' in str(op) for t in tasks for st in t.stages for op in st.ops))


class TestDetour(Base):
    """the arm poses before the push: scene, look, the legs, the cells, look again, plan"""
    POSES = ['pose_a', 'pose_b']

    def setup(self, poses=None, results=None, mtc=None, **kw):
        tools, mtc, push = self.make(mtc=mtc or {}, **kw)
        tools.poses_to_go_before_pick = self.POSES if poses is None else poses
        self.log = log = []
        results = dict(results or {})
        tools.arm_move_report = {}

        def move(pose):
            log.append(pose)
            out = results.get(pose, True)
            tools.arm_move_report = {'reason': 'cable guard: no'} if out is False else {}
            if isinstance(out, Exception):
                raise out
            return out
        tools.move_arm_to_posture = move
        clear, build, plan, make = push.clear_own_cells, push.build_scene, mtc.plan, tools.make_object_pose_and_add_objs_to_planning_scene
        push.clear_own_cells = lambda *a: log.append('clear') or clear(*a)
        push.build_scene = lambda *a: log.append('look') or build(*a)
        mtc.plan = lambda *a: log.append('plan') or plan(*a)
        tools.make_object_pose_and_add_objs_to_planning_scene = lambda o: log.append('scene') or make(o)
        return tools, mtc, push

    def test_the_order(self):
        tools, mtc, push = self.setup()
        r = push.execute(Goal())
        self.assertEqual(self.log[:8], ['scene', 'clear', 'look', 'pose_a', 'pose_b', 'clear', 'look', 'plan'])
        self.assertEqual(self.log.count('look'), 2)
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED)
        self.assertIn('detour', r['phases'])

    def test_every_object_goes_and_without_poses_nothing_moves(self):
        tools, mtc, push = self.setup(poses=[])
        push.execute(Goal())
        self.assertEqual(self.log[:4], ['scene', 'clear', 'look', 'plan'])
        tools, mtc, push = self.setup(poses=[])
        del tools.poses_to_go_before_pick
        self.assertEqual(push.execute(Goal())['outcome'], oc.EXECUTED_UNVERIFIED)

    def test_a_target_nothing_can_push_is_refused_before_the_arm_moves(self):
        tools, mtc, push = self.setup()
        tools.world['wall'] = world_box((0.5, 0.5, 0.2), (0.0, 0.0, 0.85))   # everything blocked
        r = push.execute(Goal())
        self.assertEqual((r['outcome'], self.log), (oc.NO_FEASIBLE_PUSH, ['scene', 'clear', 'look']))
        self.assertNotIn('the arm stands', r['reason'])

    def test_nothing_left_to_push_after_the_legs_is_said_with_the_place_of_the_arm(self):
        tools, mtc, push = self.setup()
        move = tools.move_arm_to_posture
        tools.move_arm_to_posture = lambda pose: tools.world.__setitem__('wall', world_box((0.5, 0.5, 0.2), (0.0, 0.0, 0.85))) or move(pose)
        r = push.execute(Goal())
        self.assertEqual((r['outcome'], self.log), (oc.NO_FEASIBLE_PUSH, ['scene', 'clear', 'look'] + self.POSES + ['clear', 'look']))
        self.assertTrue(r['reason'].startswith('no push is feasible: '))
        self.assertTrue(r['reason'].endswith('; the arm stands at pose_b'), r['reason'])

    def test_what_is_seen_after_the_legs_decides(self):
        tools, mtc, push = self.setup()
        planned = []
        real = push.make_task
        push.make_task = lambda name, table, candidate, *a: planned.append(np.array(candidate.direction)) or real(name, table, candidate, *a)
        push.execute(Goal())
        first = planned[0]
        tools, mtc, push = self.setup()
        planned = []
        real = push.make_task
        push.make_task = lambda name, table, candidate, *a: planned.append(np.array(candidate.direction)) or real(name, table, candidate, *a)
        move = tools.move_arm_to_posture
        at = first * 0.26
        tools.move_arm_to_posture = lambda pose: tools.world.__setitem__('wall', world_box((0.08, 0.08, 0.2), (at[0], at[1], 0.85))) or move(pose)
        push.execute(Goal())
        self.assertTrue(planned)
        self.assertTrue(all(p @ first < 0.99 for p in planned))

    def reads(self, *reads):
        '''what each read of the octomap sees ([] free, None no octomap) -> (result, the directions planned, the points each time)'''
        tools, mtc, push = self.setup(poses=self.POSES if len(reads) > 1 else [])
        PARAMS['~push_use_octomap'] = True
        left = list(reads)

        def read(table_top, target):
            points = left.pop(0)
            return (None, None) if points is None else (np.array(points, dtype=float).reshape(-1, 2), 'stamp')
        push.octomap_points = read
        planned, used = [], []
        real, candidates = push.make_task, sk.geo.candidate_pushes
        push.make_task = lambda name, table, candidate, *a: planned.append(np.array(candidate.direction)) or real(name, table, candidate, *a)
        self.addCleanup(setattr, sk.geo, 'candidate_pushes', candidates)
        sk.geo.candidate_pushes = lambda scene, *a: used.append(scene.points) or candidates(scene, *a)
        result = push.execute(Goal())
        sk.geo.candidate_pushes = candidates
        self.assertEqual(left, [])
        return result, planned, used

    def test_what_any_read_of_the_octomap_saw_stays_in_the_way(self):
        _, planned, _ = self.reads([], [])
        first = planned[0]
        blocked, other = [list(first * 0.26)], [[0.5, 0.3]]
        for reads in ((blocked, []), (blocked, other), ([], blocked), (blocked, None), (None, blocked)):
            r, planned, used = self.reads(*reads)
            self.assertTrue(planned, reads)
            self.assertTrue(all(p @ first < 0.99 for p in planned), reads)
            self.assertEqual(r['unknown_clutter_checked'], reads[1] is not None)   # the last read is the map of now
            self.assertIn(blocked[0], used[1].tolist())
            self.assertEqual(len(used[1]), 2 if reads[1] is other else 1)
        self.assertEqual(len(self.reads(blocked, blocked)[2][1]), 1)   # the same point counts once
        self.assertEqual(self.reads(None, None)[2], [None, None])
        self.assertEqual(len(self.reads(blocked, [])[2][0]), 1)

    def test_a_new_goal_forgets_the_reads_of_the_last(self):
        _, planned, _ = self.reads([], [])
        first = planned[0]
        tools, mtc, push = self.setup(poses=[])
        PARAMS['~push_use_octomap'] = True
        planned = []
        real = push.make_task
        push.make_task = lambda name, table, candidate, *a: planned.append(np.array(candidate.direction)) or real(name, table, candidate, *a)
        for points, same in (([list(first * 0.26)], False), (np.zeros((0, 2)), True)):
            push.octomap_points = lambda table_top, target, points=points: (np.array(points, dtype=float).reshape(-1, 2), 'stamp')
            del planned[:]
            push.execute(Goal())
            self.assertEqual(planned[0] @ first > 0.99, same)

    def test_the_view_point_is_read_once_before_the_legs(self):
        tools, mtc, push = self.setup()
        place = [np.eye(4)]
        tools.frame_matrix = lambda target, source: place[0]
        views = []
        build = push.build_scene
        push.build_scene = lambda *a: views.append(build(*a)) or views[-1]

        def move(pose, was=tools.move_arm_to_posture):
            place[0] = np.eye(4)
            place[0][0, 3] = 5.0          # the camera goes with the arm
            return was(pose)
        tools.move_arm_to_posture = move
        push.execute(Goal(view_frame='camera'))
        self.assertEqual(len(views), 2)
        for scene, _, _ in views:
            np.testing.assert_allclose(scene.view, (0.0, -1.2), atol=1e-9)

    def test_a_leg_that_does_not_arrive_ends_the_goal(self):
        for pose, legs in (('pose_a', ['pose_a']), ('pose_b', ['pose_a', 'pose_b'])):
            for out, text in ((False, 'cable guard: no'), (None, 'the motion did not arrive'), (RuntimeError('x'), 'RuntimeError: x'), (1, 'the motion did not arrive')):
                tools, mtc, push = self.setup(results={pose: out})
                r = push.execute(Goal())
                self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE, (pose, out))
                self.assertEqual(self.log, ['scene', 'clear', 'look'] + legs, (pose, out))
                self.assertIn(f'the arm move to {pose} before the push failed: {text}', r['reason'])
                self.assertIn(f'; the arm stands at the place where the move to {pose} left it', r['reason'])
                self.assertEqual('(the last pose it reached: pose_a)' in r['reason'], pose == 'pose_b')
                self.assertFalse(r['contact_made'])
                self.assertEqual((mtc.executed, mtc.commands), ([], []))

    def test_a_cancel_stops_between_the_legs_and_after_the_last(self):
        for at, legs, text in ((-1, [], 'cancelled before the arm moved'), (0, [], 'cancelled before the arm moved'), (1, ['pose_a'], 'cancelled before the push motion; the arm stands at pose_a'),
                               (2, ['pose_a', 'pose_b'], 'cancelled before the push motion; the arm stands at pose_b')):
            tools, mtc, push = self.setup()
            r = push.execute(Goal(), lambda: at < 0 or ('look' in self.log and sum(p in self.POSES for p in self.log) >= at))
            self.assertEqual((r['outcome'], r['reason']), (oc.EXECUTION_FAILURE, text))
            self.assertEqual(self.log, ['scene', 'clear'] + (['look'] if at >= 0 else []) + legs)

    def test_no_plan_says_where_the_arm_stands_and_how_many_directions_were_tried(self):
        PARAMS['~push_max_plans'] = 1
        tools, mtc, push = self.setup(mtc={'plan_ok': False})
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.NO_FEASIBLE_PUSH)
        self.assertGreater(r['candidates_feasible'], 1)
        self.assertIn(f"none of 2 push motion(s) could be planned (1 of {r['candidates_feasible']} feasible directions tried): ", r['reason'])
        self.assertTrue(r['reason'].endswith('; the arm stands at pose_b'), r['reason'])
        tools, mtc, push = self.setup(poses=[], mtc={'plan_ok': False})
        self.assertNotIn('the arm stands', push.execute(Goal())['reason'])

    def test_the_place_of_an_earlier_goal_is_not_said(self):
        tools, mtc, push = self.setup()
        push.execute(Goal())
        tools.poses_to_go_before_pick = []
        self.assertEqual(push.execute(Goal(), lambda: True)['reason'], 'cancelled before the arm moved')

    def test_the_cable_aware_mode_visits_none_and_says_so(self):
        PARAMS['~cable_detour_mode'] = 'cable_aware'
        tools, mtc, push = self.setup(mtc={'plan_ok': False})
        mtc.cable_guard = object()
        fail = lambda task, what: setattr(mtc, 'last_plan_failure', 'refused by the cable guard (wrist span)')
        mtc.plan = fail
        r = push.execute(Goal())
        self.assertEqual([e for e in self.log if e in self.POSES], [])
        self.assertIn('refused by the cable guard', r['reason'])
        self.assertIn('this mode visits no untangle pose', r['reason'])
        PARAMS['~cable_detour_mode'] = 'hack'
        tools, mtc, push = self.setup(mtc={'plan_ok': False})
        mtc.plan = lambda task, what: setattr(mtc, 'last_plan_failure', 'refused by the cable guard (wrist span)')
        self.assertNotIn('this mode visits no untangle pose', push.execute(Goal())['reason'])
        self.assertEqual([e for e in self.log if e in self.POSES], self.POSES)

    def test_the_cable_aware_mode_without_a_guard_keeps_the_poses(self):
        PARAMS['~cable_detour_mode'] = 'cable_aware'
        tools, mtc, push = self.setup()
        push.execute(Goal())
        self.assertEqual([e for e in self.log if e in self.POSES], self.POSES)

    def test_the_wait_before_the_clear_counts_from_the_scene_not_from_the_last_leg(self):
        tools, mtc, push = self.setup()
        seen = []
        real = push.clear_own_cells
        push.clear_own_cells = lambda name, added_at, is_preempted: seen.append((added_at, sk.rospy.get_time())) or real(name, added_at, is_preempted)
        move = tools.move_arm_to_posture
        tools.move_arm_to_posture = lambda pose: CLOCK.__setitem__(0, CLOCK[0] + 2.0) or move(pose)
        push.execute(Goal())
        self.assertEqual(len(seen), 2)
        self.assertAlmostEqual(seen[0][1] - seen[0][0], 0.0, places=6)
        self.assertEqual(seen[1][0], seen[0][0])
        self.assertGreater(seen[1][1] - seen[1][0], 4.9)

    def test_switched_off_moves_nothing(self):
        PARAMS['~push_aside_enabled'] = False
        tools, mtc, push = self.setup()
        push.execute(Goal())
        self.assertEqual(self.log, [])

class TestExecution(Base):
    def test_a_push_runs_every_stage_and_is_unverified(self):
        tools, mtc, push = self.make()
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED, r['reason'])
        self.assertTrue(r['contact_made'])
        self.assertEqual(len(mtc.executed), 6)   # above, down, forward, push, back, up
        self.assertEqual(len(mtc.commands), 1)
        self.assertGreater(r['intended_length'], 0.0)
        self.assertEqual(r['frame_id'], 'map')
        self.assertAlmostEqual(np.linalg.norm(r['direction']), 1.0)
        self.assertIsNone(r.get('final_position'))
        self.assertEqual(len(r['table_polygon']), 4)
        self.assertAlmostEqual(r['table_polygon'][0][2], 0.75)
        self.assertAlmostEqual(r['edge_margin'], 0.05)

    def test_the_outcome_is_never_success_from_the_arm(self):
        self.assertNotIn(push_outcome := self.make()[2].execute(Goal())['outcome'], (oc.SUCCESS, oc.PARTIAL_SUCCESS))

    STAGES = ['move above the approach', 'down', 'forward to the contact', 'push', 'back', 'up']
    AWAY = ['retreat back', 'retreat up']

    def test_the_stages_run_in_order(self):
        tools, mtc, push = self.make()
        push.execute(Goal())
        self.assertEqual(mtc.stages, self.STAGES)

    def moved(self, push, along):
        """the tool is `along` metres past its start once the push runs"""
        def go(n):
            push.tool = [along * push.sign, 0.0, 0.0]
            return True
        return go

    def run_stopped(self, stage_script=None, stage='push', **kw):
        """a push whose `stage` is scripted; the tool moves 0.06 m along the push direction before"""
        tools, mtc, push = self.make(**kw)
        real_task = push.make_task

        def make_task(name, table, candidate, *a):
            push.direction = candidate.direction
            return real_task(name, table, candidate, *a)
        push.make_task = make_task
        back = []
        real_retreat = push.retreat_task

        def retreat(target, candidate, distance, up):
            back.append(distance)
            return real_retreat(target, candidate, distance, up)
        push.retreat_task = retreat
        mtc.waits['forward to the contact'] = lambda n: setattr(push, 'tool', list(np.append(push.direction * 0.04, 0.0))) or True
        mtc.waits[stage] = lambda n: stage_script(n, push)
        return tools, mtc, push, back

    def check_retreat(self, mtc, r, back, distance):
        self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE)
        self.assertTrue(r['contact_made'])
        self.assertEqual(mtc.stages[-2:], self.AWAY)
        self.assertEqual(len(back), 1)
        self.assertAlmostEqual(back[0], distance, places=6)   # all the way to where it stood before the contact
        self.assertNotIn('arm left at contact', r['reason'])

    def moving(self, push, steps):
        '''after the stop the joint moves this much with every reading, then it stands; the tool 0.02 m further along with it'''
        reads = []

        def read(timeout):
            if push.stopped and len(reads) < len(steps):
                push.joints['j'] += steps[len(reads)]
                reads.append(CLOCK[0])
                if len(reads) == len(steps):
                    push.tool = list(np.append(push.direction * 0.08, 0.0))
            return dict(push.joints)
        push.arm_joints, push.stopped = read, False
        return reads

    def test_the_way_back_is_planned_from_an_arm_that_stands(self):
        flag = {'on': False}
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.06, 0.0))) or flag.__setitem__('on', True) or False)
        reads = self.moving(push, [0.01, 0.005, 0.003, 0.0021])
        cancel = mtc.execute_client.cancel_goal
        mtc.execute_client.cancel_goal = lambda: setattr(push, 'stopped', True) or cancel()
        at, plan, afters, tool = {}, mtc.plan, [], push.tool_position
        push.tool_position = lambda timeout=1.0, after=0.0: afters.append(after) or tool()
        mtc.plan = lambda task, what: at.__setitem__(what, (len(reads), CLOCK[0])) or push.joints.update(j=0.0) or plan(task, what)   # planned from where it is
        r = push.execute(Goal(), lambda: flag['on'])
        self.assertEqual(at['push retreat'][0], 4)                 # every motion of the arm was over
        self.assertGreaterEqual(at['push retreat'][1] - reads[-1], 0.5 - 1e-9)
        self.check_retreat(mtc, r, back, 0.08)                     # the way back starts where it came to rest
        self.assertAlmostEqual(r['pusher_travel'], 0.04, places=6) # and so does the box: 0.08 - the 0.04 before the contact
        self.assertIn('cancelled', r['reason'])
        rest = [a for a in afters if a]                            # both places of the tool are from after the last reading
        self.assertEqual(len(rest), 2)
        self.assertGreaterEqual(min(rest), reads[-1] + 0.5 - 1e-9)

    def unrest(self, read, act):
        real, t = sk.time.monotonic, [0.0]
        sk.time.monotonic = lambda: t.__setitem__(0, t[0] + 0.01) or t[0]
        try:
            return act(read)
        finally:
            sk.time.monotonic = real

    def not_at_rest(self, joints):
        q = [0.0]

        def read(timeout):
            q[0] += 0.0021
            if joints == 'raise':
                raise RuntimeError('x')
            return {'drift': {'j': q[0]}, 'other': {'k': 0.0}}.get(joints, joints) if isinstance(joints, str) else joints
        return read

    UNREST = (('drift', 'the arm did not come to rest within 3 s'), (None, 'no new joint states of the whole arm came, so whether it stands is unknown'),
              ('other', 'no new joint states of the whole arm came'), ('raise', 'whether the arm stands is unknown (RuntimeError: x)'))

    def test_an_arm_that_does_not_come_to_rest_is_not_planned_from(self):
        for joints, text in self.UNREST:
            for stage, at, push_read in (('push', 4, '; the 0.060 m of travel were read before it stood'), ('back', 5, ''), ('forward to the contact', 3, '')):
                tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.10, 0.0))) or True, mtc={'codes': {at: -4}})
                failed, real = [], push.wait_still
                push.wait_still = lambda names, read=self.not_at_rest(joints): setattr(push, 'arm_joints', read) or self.unrest(read, lambda _: real(names))
                r = push.execute(Goal())
                self.assertEqual((r['outcome'], back, mtc.plans.count('push retreat')), (oc.EXECUTION_FAILURE, [], 0), (joints, stage))
                self.assertNotIn('retreat back', mtc.stages)
                self.assertIn(f'code -4; possible cause: the motion started away from where the arm was; {text}', r['reason'])
                self.assertTrue(r['reason'].endswith(f', it may still move{push_read}; no way back was started, the planning scene was not changed'), r['reason'])
                self.assertNotIn('left at contact', r['reason'])
                self.assertEqual(tools.moved, [])   # no box is written

    def test_a_travel_that_cannot_be_read_is_not_a_number(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: True, mtc={'codes': {4: -4}})
        push.wait_still, push.travel_now = lambda names: 'it moves', lambda *a: None
        r = push.execute(Goal())
        self.assertIn('it moves, it may still move; the travel is unknown; no way back was started', r['reason'])
        self.assertEqual(r['pusher_travel'], 0.0)

    def test_a_cancel_that_stays_does_not_end_the_wait(self):
        flag = {'on': False}
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.06, 0.0))) or flag.__setitem__('on', True) or False)
        real, spans = push.wait_still, []
        push.wait_still = lambda names: (spans.append(CLOCK[0]), real(names), spans.append(CLOCK[0]))[1]
        push.execute(Goal(), lambda: flag['on'])
        self.assertGreaterEqual(spans[1] - spans[0], 0.5 - 1e-9)

    def test_a_way_back_that_stopped_is_waited_for_before_the_box_is_written(self):
        for joints, text in self.UNREST:
            tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.10, 0.0))) or True, mtc={'codes': {4: -4, 5: -4}})
            real, calls = push.wait_still, []

            def wait(names, joints=joints):
                calls.append(list(names))
                if len(calls) == 1:
                    return real(names)
                push.arm_joints = self.not_at_rest(joints)
                return self.unrest(None, lambda _: real(names))
            push.wait_still = wait
            r = push.execute(Goal())
            self.assertEqual((calls, len(back), tools.moved), ([['j'], ['j']], 1, []))
            self.assertIn('the way back stopped: the way back failed: the arm motion failed with code -4', r['reason'])
            self.assertIn(text, r['reason'])
            self.assertTrue(r['reason'].endswith(', it may still move; the planning scene was not changed'), r['reason'])

    def test_a_slow_drift_and_a_swing_are_not_rest(self):
        n = [0]

        def drift(timeout):
            n[0] += 1
            return {'j': n[0] * 0.0004}     # never 0.002 from one reading to the next

        def swing(timeout):
            n[0] += 1
            return {'j': (0.0, 0.0012, 0.0, -0.0012)[n[0] % 4]}     # never 0.002 from the first reading of the window
        for read in (drift, swing):
            tools, mtc, push = self.make()
            push.arm_joints = read
            self.assertEqual(self.unrest(read, lambda _: push.wait_still(['j'])), 'the arm did not come to rest within 3 s')

    def test_the_wait_reads_every_joint_and_starts_again_after_a_gap(self):
        tools, mtc, push = self.make()
        q = [0.0]

        def read(timeout):
            q[0] = min(q[0] + 0.01, 0.1)
            return {'a': 0.0, 'b': q[0], 'c': 0.0}
        push.arm_joints = read
        start = CLOCK[0]
        self.assertEqual(push.wait_still(['a', 'b', 'c']), '')
        self.assertGreater(CLOCK[0] - start, 0.5 + 9 * 0.02 - 1e-9)
        for gap in (None, {'a': 0.0, 'b': 0.0}):     # one reading without (a joint of) the arm, after 0.4 s
            n, start = [0], CLOCK[0]

            def read(timeout):
                n[0] += 1
                return gap if n[0] == 21 else {'a': 0.0, 'b': 0.0, 'c': 0.0}
            push.arm_joints = read
            self.assertEqual(push.wait_still(['a', 'b', 'c']), '')
            self.assertGreater(CLOCK[0] - start, 0.9 - 1e-9)

    def test_the_still_time_is_between_the_stamps(self):
        tools, mtc, push = self.make()
        took, start = [], CLOCK[0]

        def read(timeout):                  # every message comes 0.3 s after it was asked for: its stamp may be 0.3 s old
            CLOCK[0] += 0.3
            took.append(CLOCK[0])
            return {'j': 0.0}
        push.arm_joints = read
        self.assertEqual(push.wait_still(['j']), '')
        self.assertGreaterEqual(took[-1] - 0.3 - took[0], 0.5)

    def test_a_clock_that_stands_ends_at_the_limit(self):
        tools, mtc, push = self.make()
        sk.time.sleep = lambda t: None
        self.assertEqual(self.unrest(None, lambda _: push.wait_still(['j'])), 'the arm did not come to rest within 3 s')

    def test_nothing_waits_before_the_contact_or_for_an_arm_that_may_move(self):
        for stage, codes, contact in (('down', {2: -4}, False), ('up', {}, True)):
            tools, mtc, push = self.make(mtc={'codes': codes})
            push.wait_still = lambda names: self.fail('waited')
            self.assertEqual(push.execute(Goal())['contact_made'], contact)

    def test_the_joints_are_read_with_the_picks_reader_after_now(self):
        asked, answers = [], [{}, {}, {'j': 1.0}]
        sys.modules['grasplan.mtc_pick_place']._current_arm_q = lambda timeout, not_before: asked.append((round(timeout, 1), not_before.t)) or answers.pop(0)
        self.addCleanup(delattr, sys.modules['grasplan.mtc_pick_place'], '_current_arm_q')
        tools, mtc, push = self.make()
        del push.arm_joints
        NOW[0] = 123.0
        self.addCleanup(NOW.__setitem__, 0, 100.0)
        self.assertEqual(push.arm_joints(0.2), {'j': 1.0})          # messages of other joints are passed over
        self.assertEqual(asked, [(0.2, 123.0)] * 3)
        for last in (None, {}):
            answers[:] = [{}, {}] + [last] * 100
            self.assertIsNone(self.unrest(None, lambda _: push.arm_joints(0.1)))
            self.assertLess(len([a for a in asked]), 30)

    def test_a_motion_move_group_would_not_start_is_not_sent(self):
        for gap, limit, named in ((0.0154, None, True), (-0.0154, None, True), (0.009, None, False), (0.0154, 0.02, False), (0.5, 0.0, False), (0.015, 0.012, True),
                                  (2 * np.pi, None, True)):
            PARAMS.pop('move_group/trajectory_execution/allowed_start_tolerance', None)
            if limit is not None:
                PARAMS['move_group/trajectory_execution/allowed_start_tolerance'] = limit
            tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.10, 0.0))) or True, mtc={'codes': {4: -4}})
            plan = mtc.plan
            mtc.plan = lambda task, what: plan(task, what) and (what != 'push retreat' or push.joints.update(j=gap) or True)
            r = push.execute(Goal())
            text = f'arm left at contact (the way back failed: the arm stood {abs(gap):.4f} rad from the start of the planned way at j (limit {limit or 0.01:g}); nothing was sent)'
            self.assertEqual(text in r['reason'], named, (gap, limit, r['reason']))
            self.assertEqual(len(mtc.executed), 4 if named else 6)   # sent to move_group

    def test_nothing_is_sent_from_joints_that_are_not_known(self):
        for joints, text in ((None, 'no new joint state of j came, so where the arm stands is unknown; nothing was sent'),
                             ({'other': 0.0}, 'no new joint state of j came'), ('raise', 'the arm could not be compared with the start of the motion (ZeroDivisionError')):
            tools, mtc, push = self.make()
            push.arm_joints = lambda timeout, joints=joints: 1 / 0 if joints == 'raise' else joints
            r = push.execute(Goal())
            self.assertIn(f'the push stopped before the contact: move above the approach: {text}', r['reason'])
            self.assertEqual((mtc.executed, r['contact_made']), ([], False))

    def test_a_place_of_the_tool_from_before_the_rest_is_not_taken(self):
        for stamps, ok in (((99.7, 99.79, 99.8), True), ((99.8,), True), ((99.79,), False)):
            tools, mtc, push = self.make()
            left, asked = list(stamps), []

            def lookup(*a):
                tr = MagicMock()
                tr.header.stamp = FakeStamp(left.pop(0) if len(left) > 1 else left[0])
                tr.transform.translation.x = asked.append(1) or float(len(asked))
                tr.transform.translation.y = tr.transform.translation.z = 0.0
                return tr
            mtc.tf_buffer = MagicMock(lookup_transform=lookup)
            if ok:
                self.assertEqual(sk.PushAside.tool_position(push, after=99.8)[0], len(stamps))
            else:
                with self.assertRaisesRegex(RuntimeError, 'from before the arm came to rest'):
                    self.unrest(None, lambda _: sk.PushAside.tool_position(push, after=99.8))
                self.assertLess(len(asked), 200)
                self.assertGreater(len(asked), 20)

    def test_the_worst_joint_is_named(self):
        tools, mtc, push = self.make()
        t = type('T', (), {'joint_names': ['a', 'b', 'c'], 'points': [type('P', (), {'positions': [0.0, 1.0, 2.0]})(), type('P', (), {'positions': [9.0, 9.0, 9.0]})()]})()
        push.arm_joints = lambda timeout: {'c': 2.0, 'b': 1.03, 'a': 0.02, 'other': 5.0}
        self.assertEqual(push.start_gap(t), 'the arm stood 0.0300 rad from the start of the planned way at b (limit 0.01); nothing was sent')
        push.arm_joints = lambda timeout: {'c': 2.0, 'b': 1.0}
        self.assertIn('no new joint state of a came', push.start_gap(t))

    def test_a_failed_push_goes_back_all_the_way(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.10, 0.0))) or True, mtc={'codes': {4: -4}})
        r = push.execute(Goal())
        self.check_retreat(mtc, r, back, 0.10)
        self.assertIn('push stopped', r['reason'])

    def test_tf_lost_during_the_push_cancels_the_motion_and_goes_back(self):   # K1
        state = {'lost': False}

        def script(n, p):
            p.tool = list(np.append(p.direction * 0.07, 0.0))
            state['lost'] = n < 3
            return False
        tools, mtc, push, back = self.run_stopped(script)
        good = push.tool_position

        def tool(timeout=1.0, after=0.0):
            if state['lost']:
                state['lost'] = False   # lost for one read only: the retreat can read it again
                raise RuntimeError('lookup would require extrapolation')
            return good()
        push.tool_position = tool
        r = push.execute(Goal())
        self.assertEqual(mtc.execute_client.cancelled, [4])   # the running push goal, and only that one
        self.assertIn('could not be watched', r['reason'])
        self.check_retreat(mtc, r, back, 0.07)

    def test_tf_gone_for_good_cancels_and_says_the_arm_is_at_the_object(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: False)
        good, calls = push.tool_position, {'n': 0}

        def tool(timeout=1.0, after=0.0):
            calls['n'] += 1
            if calls['n'] > 2:   # readable before the contact and before the push, never again
                raise RuntimeError('no tf')
            return good()
        push.tool_position = tool
        r = push.execute(Goal())
        self.assertEqual(mtc.execute_client.cancelled, [4])
        self.assertIn('arm left at contact', r['reason'])
        self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE)

    def test_travel_past_the_plan_cancels_and_goes_back(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * (0.04 + 0.12), 0.0))) or n > 3)   # 2 cm too far
        r = push.execute(Goal(distance=0.1))
        self.assertEqual(mtc.execute_client.cancelled, [4])
        self.assertIn('the plan says', r['reason'])
        self.assertEqual(mtc.stages[-2:], self.AWAY)

    def test_travel_up_to_the_plan_does_not_stop(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * (0.04 + min(0.1, 0.05 * n)), 0.0))) or n > 4)
        r = push.execute(Goal(distance=0.1))
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED, r['reason'])
        self.assertAlmostEqual(r['pusher_travel'], 0.1, places=6)

    def test_a_cancel_during_the_push_stops_and_the_retreat_is_not_cancelled_by_it(self):
        flag = {'on': False}

        def script(n, p):
            p.tool = list(np.append(p.direction * 0.06, 0.0))
            flag['on'] = True
            return False
        tools, mtc, push, back = self.run_stopped(script)
        mtc.waits['retreat back'] = mtc.waits['retreat up'] = lambda n: n > 3   # motions that take a while
        r = push.execute(Goal(), lambda: flag['on'])
        self.assertEqual(mtc.execute_client.cancelled, [4])
        self.assertIn('cancelled', r['reason'])
        self.check_retreat(mtc, r, back, 0.06)

    def test_a_motion_that_never_ends_is_stopped(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: False)
        clock = {'t': 0.0}
        real = sk.time.monotonic

        def tick():
            clock['t'] += 1.0
            return clock['t']
        sk.time.monotonic = tick
        try:
            r = push.execute(Goal())
        finally:
            sk.time.monotonic = real
        self.assertEqual(mtc.execute_client.cancelled, [4])
        self.assertIn('longer than planned', r['reason'])

    def test_the_way_back_is_slow(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.1, 0.0))) or True, mtc={'codes': {4: -4}})
        push.tool_position_of = lambda names, positions: np.array([0.02 * positions[0], 0.0, 0.0])
        seen, record = {}, push.execute_watched

        def watch(trajectory, candidate, stage, *a):
            seen[stage] = trajectory.points[-1].time_from_start.to_sec()
            return record(trajectory, candidate, stage, *a)
        push.execute_watched = watch
        push.execute(Goal())
        self.assertAlmostEqual(seen['retreat back'], 0.2 * 0.2 / 0.03, places=6)

    def test_no_way_back_is_said(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: True, mtc={'codes': {4: -4}})
        plan = mtc.plan
        mtc.plan = lambda task, what: False if what == 'push retreat' else plan(task, what)
        r = push.execute(Goal())
        self.assertIn('arm left at contact', r['reason'])

    def test_a_speed_that_cannot_be_checked_stops_before_anything_moves(self):   # K2
        for bad in (lambda names, positions: None, lambda names, positions: 1 / 0):
            tools, mtc, push = self.make()
            push.tool_position_of = bad
            r = push.execute(Goal())
            self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE)
            self.assertEqual((mtc.executed, r['contact_made']), ([], False))   # the fingers open before planning, the arm stands

    def test_the_slow_stages_are_slowed_and_the_others_are_not(self):
        tools, mtc, push = self.make()
        push.tool_position_of = lambda names, positions: np.array([0.02 * positions[0], 0.0, 0.0])   # 0.2 m/s as planned
        seen = {}
        record = push.execute_watched

        def watch(trajectory, candidate, stage, *a):
            seen[stage] = trajectory.points[-1].time_from_start.to_sec()
            return record(trajectory, candidate, stage, *a)
        push.execute_watched = watch
        push.execute(Goal())
        for stage in ('forward to the contact', 'push', 'back'):
            self.assertAlmostEqual(seen[stage], 0.2 * 0.2 / 0.03, places=6)   # 0.03 m/s
        for stage in ('move above the approach', 'down', 'up'):
            self.assertAlmostEqual(seen[stage], 0.2)
        PARAMS['~push_speed'] = 9.0
        push.execute(Goal())
        self.assertAlmostEqual(seen['push'], 0.2 * 0.2 / 0.05, places=6)   # the hard cap

    def test_a_failed_approach_moves_the_arm_no_further(self):
        tools, mtc, push = self.make(mtc={'codes': {1: -4}})
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE)
        self.assertEqual(mtc.stages, ['move above the approach'])
        self.assertFalse(r['contact_made'])

    def test_stale_tf_is_no_position(self):
        tools, mtc, push = self.make()
        tr = MagicMock()
        tr.header.stamp = FakeStamp(99.0)
        tr.transform.translation = type('V', (), {'x': 1.0, 'y': 2.0, 'z': 3.0})()
        mtc.tf_buffer = MagicMock()
        mtc.tf_buffer.lookup_transform = lambda *a: tr
        with self.assertRaises(RuntimeError):
            sk.PushAside.tool_position(push)
        tr.header.stamp = FakeStamp(99.9)
        np.testing.assert_allclose(sk.PushAside.tool_position(push), [1, 2, 3])

    def test_the_preempt_check_is_restored_on_every_path(self):
        for kw in ({}, {'mtc': {'plan_ok': False}}, {'tools': {'table': False}}, {'mtc': {'codes': {4: -4}}}):
            tools, mtc, push = self.make(**kw)
            original = mtc.is_preempt_requested
            push.execute(Goal(), lambda: False)
            self.assertIs(mtc.is_preempt_requested, original)

    def test_an_exception_is_a_result_and_restores(self):
        tools, mtc, push = self.make()
        push.build_scene = lambda *a: 1 / 0
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE)
        self.assertIn('not started', r['reason'])
        self.assertTrue(r['scene_restored'])

    def test_scene_restored_reports_a_change(self):
        tools, mtc, push = self.make()
        self.assertTrue(push.execute(Goal())['scene_restored'])
        tools, mtc, push = self.make()
        original = push.run

        def run(*a):
            tools.acm = MagicMock(entry_names=['a', 'b', 'x'], entry_values=[MagicMock(enabled=[True])])
            return original(*a)
        push.run = run
        self.assertFalse(push.execute(Goal())['scene_restored'])
        tools, mtc, push = self.make()
        original2 = push.run

        def run2(*a):
            tools.attached['box_1'] = object()
            return original2(*a)
        push.run = run2
        self.assertFalse(push.execute(Goal())['scene_restored'])

    def test_wrong_number_of_motions_is_not_executed(self):
        tools, mtc, push = self.make()
        plan = mtc.plan

        def short(task, what):
            ok = plan(task, what)
            mtc.chosen_solution = Solution(3, {1})
            return ok
        mtc.plan = short
        r = push.execute(Goal())
        self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE)
        self.assertEqual(mtc.executed, [])

    def test_the_contact_links_are_fingers_only(self):
        tools, mtc, push = self.make()
        self.assertEqual(sorted(push.finger_links()), ['fingertip_l', 'fingertip_r'])


class TestSafety(Base):
    """the items of the safety read: held object, cancel before contact, unconfirmed stop, unknown shapes, limits, goal fields"""
    run_stopped = TestExecution.run_stopped

    def test_a_held_object_is_never_dropped(self):   # A1
        tools, mtc, push = self.make()
        tools.attached['cup_1'] = object()
        r = push.execute(Goal())
        self.assertEqual((r['outcome'], mtc.commands, mtc.executed, r['contact_made']), (oc.EXECUTION_FAILURE, [], [], False))
        self.assertIn('cup_1', r['reason'])
        tools, mtc, push = self.make()
        mtc.gripper_fact = MagicMock()
        mtc.gripper_fact.generate_facts = lambda: ['holds']
        r = push.execute(Goal())
        self.assertEqual((r['outcome'], mtc.commands, mtc.executed), (oc.EXECUTION_FAILURE, [], []))
        mtc.gripper_fact.generate_facts = lambda: []
        self.assertEqual(push.execute(Goal())['outcome'], oc.EXECUTED_UNVERIFIED)

    def test_a_cancel_before_the_contact_starts_no_motion(self):   # A3
        for stage in ('move above the approach', 'down'):
            flag = {'on': False}
            tools, mtc, push, back = self.run_stopped(lambda n, p: flag.__setitem__('on', True) or True, stage=stage)
            r = push.execute(Goal(), lambda: flag['on'])
            self.assertEqual(mtc.stages[-1], stage)
            self.assertEqual((back, r['contact_made'], r['outcome']), ([], False, oc.EXECUTION_FAILURE))
            self.assertIn('before the contact', r['reason'])
            self.assertNotIn('arm left', r['reason'])

    def test_contact_counts_from_the_start_of_the_contact_stage(self):   # A4
        tools, mtc, push, back = self.run_stopped(lambda n, p: True, stage='forward to the contact', mtc={'codes': {3: -4}})
        r = push.execute(Goal())
        self.assertTrue(r['contact_made'])
        self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE)

    def test_no_way_back_from_an_arm_that_may_still_move(self):   # A5
        flag = {'on': False}
        tools, mtc, push, back = self.run_stopped(lambda n, p: flag.__setitem__('on', True) or False)
        mtc.execute_client.cancel_goal = lambda: None   # the cancel is never confirmed
        r = push.execute(Goal(), lambda: flag['on'])
        self.assertEqual((back, mtc.stages[-1]), ([], 'push'))
        self.assertIn('may still move', r['reason'])

    def test_the_fingers_are_set_before_the_plan(self):   # A6
        tools, mtc, push = self.make()
        order = []
        mtc.plan = (lambda f: lambda task, what: order.append('plan') or f(task, what))(mtc.plan)
        mtc.command_gripper = (lambda f: lambda posture: order.append('fingers') or f(posture))(mtc.command_gripper)
        push.execute(Goal())
        self.assertEqual(order[:2], ['fingers', 'plan'])
        self.assertEqual(order.count('fingers'), 1)

    def test_the_gripper_command_has_the_effort_of_the_pick(self):
        for efforts, sent in (([100.0], 100.0), ((30.0, 40.0), 30.0), (55, 55.0)):
            PARAMS['~gripper_joint_efforts'] = efforts
            tools, mtc, push = self.make()
            self.assertEqual(push.execute(Goal())['outcome'], 'EXECUTED_UNVERIFIED')
            self.assertEqual(mtc.efforts, [[sent]])
            self.assertEqual(len(mtc.commands), 1)

    def test_fingers_that_are_not_where_the_plan_needs_them_end_the_goal_before_any_motion(self):
        opening = self.opening()
        for reported, state, pushed in ((opening, 3, True), (opening + 0.014, 3, True), (opening - 0.014, 3, True), (opening + 0.016, 3, False),
                                        (opening - 0.016, 3, False), (0.148, 3, False), (float('nan'), 3, False), (None, 3, False),
                                        (opening, 5, False), (opening, 4, False), (opening, 2, False), (None, 5, False)):
            tools, mtc, push = self.make()
            mtc.reported, mtc.gripper_state = reported, state
            r = push.execute(Goal())
            self.assertEqual(bool(mtc.executed), pushed, (reported, state))
            self.assertEqual(r['outcome'], 'EXECUTED_UNVERIFIED' if pushed else 'EXECUTION_FAILURE', (reported, state))
            if not pushed:
                self.assertEqual((mtc.plans, r['contact_made']), ([], False))
                self.assertIn('no push', r['reason'])

    def test_the_tolerance_of_the_opening_has_limits(self):
        opening = self.opening()
        for setting, off, pushed in ((0.0, 0.004, True), (0.0, 0.006, False), (9.0, 0.029, True), (9.0, 0.031, False)):
            PARAMS['~push_opening_tolerance'] = setting
            tools, mtc, push = self.make()
            mtc.reported = opening + off
            push.execute(Goal())
            self.assertEqual(bool(mtc.executed), pushed, (setting, off))

    def test_a_refused_gripper_command_is_not_taken_as_done(self):   # no usable effort: the gripper answers rejected and stays open
        for efforts in ([0.0], [101.0]):
            PARAMS['~gripper_joint_efforts'] = efforts
            tools, mtc, push = self.make()
            r = push.execute(Goal())
            self.assertEqual((r['outcome'], mtc.plans, mtc.executed), ('EXECUTION_FAILURE', [], []))

    def opening(self):
        tools, mtc, push = self.make()
        push.execute(Goal())
        return mtc.commands[0]

    def test_the_planned_lengths_are_logged(self):
        tools, mtc, push = self.make()
        lines = []
        real, sk.rospy.loginfo = sk.rospy.loginfo, lines.append
        self.addCleanup(setattr, sk.rospy, 'loginfo', real)
        push.tool_position_of = lambda names, positions: np.array([0.002 * positions[0], 0.0, 0.0])
        self.assertEqual(push.execute(Goal())['outcome'], 'EXECUTED_UNVERIFIED')
        text = [x for x in lines if 'planned lengths' in x]
        self.assertEqual(len(text), 1)
        for stage in ('down', 'forward to the contact', 'push', 'back', 'up'):
            self.assertIn(f'{stage} 0.004 m', text[0])
        self.assertNotIn('move above', text[0])
        self.assertEqual(len([x for x in lines if 'push: planning' in x and 'degrees' in x]), 1)
        push.tool_position_of = lambda names, positions: None
        self.assertEqual(push.length_text(Trajectory()), 'unknown')

    def test_a_straight_motion_counts_as_whole_a_little_before_its_end(self):
        for length, least in ((0.15, 0.148), (0.04, 0.038), (0.004, 0.002), (0.003, 0.0015), (0.002, 0.001), (0.001, 0.0005)):
            self.assertAlmostEqual(sk.least_length(length), least, places=9)
            self.assertTrue(0.0 < sk.least_length(length) < length)

    def test_an_object_without_a_box_on_the_table_is_unknown(self):   # A8
        for make in (lambda o: setattr(o, 'primitives', [type('S', (), {'type': 3, 'dimensions': [0.1, 0.03]})()]),
                     lambda o: (o.primitives.append(type('S', (), {'type': 2, 'dimensions': [0.1]})()), o.primitive_poses.append(Pose((0.3, 0.2, 0.8)))),
                     lambda o: (setattr(o, 'meshes', [1]), setattr(o, 'mesh_poses', [Pose((0.3, 0.2, 0.8))]))):
            tools, mtc, push = self.make()
            tools.world['odd'] = world_box((0.05, 0.05, 0.1), (0.3, 0.2, 0.8))
            make(tools.world['odd'])
            r = push.execute(Goal())
            self.assertEqual((r['outcome'], mtc.executed), (oc.INSUFFICIENT_PERCEPTION, []), r['reason'])
        tools, mtc, push = self.make()
        tools.world['odd'] = world_box((0.05, 0.05, 0.1), (5.0, 5.0, 0.8))
        tools.world['odd'].primitives[0].type = 3   # far away
        self.assertEqual(push.execute(Goal())['outcome'], oc.EXECUTED_UNVERIFIED)

    def test_an_unreadable_scene_is_not_restored(self):   # A9
        tools, mtc, push = self.make()
        tools.acm = None
        self.assertFalse(push.execute(Goal())['scene_restored'])
        tools, mtc, push = self.make()
        tools.read_allowed_collision_matrix = lambda: 1 / 0
        r = push.execute(Goal())
        self.assertFalse(r['scene_restored'])
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED)   # the result survives

    def test_parameters_do_not_widen_the_contact_links(self):   # A10
        tools, mtc, push = self.make()
        PARAMS['~push_contact_links'] = ['base', 'knuckle_l', 'left_inner_finger', 'fingertip_l', 'arm_link_3']
        self.assertEqual(push.finger_links(), ['fingertip_l'])
        PARAMS['~push_contact_links'] = ['base']
        r = push.execute(Goal())
        self.assertEqual((r['outcome'], mtc.executed, mtc.commands), (oc.EXECUTION_FAILURE, [], []))
        self.assertIn('fingertip link', r['reason'])

    def test_parameters_are_clamped_and_finite(self):
        PARAMS['~push_travel_tolerance'] = 5.0
        self.assertEqual(sk.number('~push_travel_tolerance', 0.01, 0.002, 0.01), 0.01)
        PARAMS['~push_finger_half_width'] = -1.0
        self.assertEqual(sk.number('~push_finger_half_width', 0.012, 0.0, 0.03), 0.0)
        PARAMS['~push_speed'] = float('nan')
        tools, mtc, push = self.make()
        self.assertEqual((push.execute(Goal())['outcome'], mtc.executed), (oc.EXECUTION_FAILURE, []))

    def test_only_true_switches_it_on(self):
        for value in ('false', 'true', 1, None, 'on'):
            PARAMS['~push_aside_enabled'] = value
            self.assertEqual(self.make()[2].execute(Goal())['reason'], 'push-aside is switched off', value)

    def test_bad_goals_are_refused(self):   # A11
        nan = float('nan')
        for goal in (Goal(distance=nan), Goal(distance=-0.1), Goal(hx=nan), Goal(hy=float('inf')), Goal(purpose='throw')):
            tools, mtc, push = self.make()
            r = push.execute(goal)
            self.assertEqual((r['outcome'], mtc.executed, mtc.commands), (oc.EXECUTION_FAILURE, [], []))

    def test_reposition_with_a_hint_pushes_that_way_or_not_at_all(self):
        tools, mtc, push = self.make()
        r = push.execute(Goal(hx=-2.0))
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED, r['reason'])
        np.testing.assert_allclose(r['direction'], [-1, 0], atol=1e-9)
        tools, mtc, push = self.make()
        self.assertEqual((push.execute(Goal(hy=1.0))['outcome'], mtc.executed), (oc.NO_FEASIBLE_PUSH, []))   # into the shadow

    def test_going_beside_the_line_stops_the_push(self):   # A12
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.05, 0.0) + [0.0, 0.0, 0.03])) or n > 3)
        push.execute(Goal())
        self.assertEqual(mtc.execute_client.cancelled, [4])

    def test_the_contact_stage_is_watched_too(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * 0.07, 0.0))) or n > 3, stage='forward to the contact')
        push.execute(Goal())
        self.assertEqual(mtc.execute_client.cancelled, [3])


class Stage:
    '''a recorded MTC stage'''
    def __init__(self, title, *args):
        self.title, self.args, self.ops, self.direction, self.min_distance, self.max_distance = title, args, [], None, None, None

    def allowCollisions(self, a, b, on):
        self.ops.append(('allow' if on else 'forbid', a, tuple(b)))

    def attachObject(self, name, link):
        self.ops.append(('attach', name, link))

    def detachObject(self, name, link):
        self.ops.append(('detach', name, link))

    def setDirection(self, d):
        self.direction = tuple(float(v) for v in d.vector)


class RecordedTask:
    def __init__(self):
        self.stages = []

    def add(self, stage):
        self.stages.append(stage)

    def __getitem__(self, title):
        return next(x for x in self.stages if getattr(x, 'title', '') == title)


class TestTask(Base):
    '''what the MTC tasks really hold (recorded stages)'''
    TIPS = ('fingertip_l', 'fingertip_r')
    D = np.array([0.6, 0.8])

    def setUp(self):
        super().setUp()
        self.real = sk.stages
        sk.stages = MagicMock()
        sk.stages.ModifyPlanningScene = sk.stages.MoveRelative = Stage
        self.tools, self.mtc, self.push = self.make()
        self.task = RecordedTask()
        self.mtc.start_task = lambda name, poses=(): (self.task, ['noop'])
        self.mtc.connect = lambda title: Stage(title)
        self.mtc.compute_ik = lambda title, pose, monitored: setattr(self, 'hover', pose) or Stage(title)
        self.settings = sk.geo.PushSettings(clear_height=0.10).checked()
        target = self.target = sk.geo.prism_from_box((0, 0, 0.85), (0.2, 0.2, 0.2), 0, 'box_1')
        contact = sk.geo.contact_of(target, self.D, self.settings)[0]
        self.candidate = sk.geo.PushCandidate(self.D, contact, contact - np.r_[self.D, 0] * self.settings.standoff, 0.08, distance=0.17)

    def tearDown(self):
        sk.stages = self.real

    def build(self, table='table'):
        return self.push.make_task('box_1', table, self.candidate, self.candidate.contact[2], False, self.settings, self.candidate.distance)

    def ops(self):
        return [(st.title, st.ops) for st in self.task.stages if st.ops]

    def test_contact_is_allowed_for_the_fingertips_and_the_table_only_and_taken_back(self):
        self.build()
        self.assertEqual(self.ops(), [
            ('keep contacts off', [('forbid', 'box_1', self.TIPS)]),
            ('allow contact', [('allow', 'box_1', self.TIPS), ('allow', 'box_1', ('table',))]),
            ('attach in the plan', [('attach', 'box_1', 'tcp')]),
            ('detach in the plan', [('detach', 'box_1', 'tcp')]),
            ('no contact again', [('forbid', 'box_1', self.TIPS)])])
        order = [st.title for st in self.task.stages]
        self.assertEqual(order, ['keep contacts off', 'move above the approach', 'above the approach', 'down', 'allow contact',
                                 'forward to the contact', 'attach in the plan', 'push', 'detach in the plan', 'back', 'no contact again', 'up'])

    def test_the_tool_stands_behind_the_contact_so_that_the_first_fingertip_only_touches(self):
        for angle, back in ((None, 0.0136), (0.0, 0.0136), (22.5, 0.0136 + 0.047 * np.tan(np.radians(22.5)))):
            if angle is not None:
                self.candidate.terms['face_angle_deg'] = angle
            self.push.make_task('box_1', 'table', self.candidate, 0.9, False, self.settings, 0.17)
            p = self.hover.pose.position
            want = self.candidate.contact[:2] - self.D * (back + self.settings.standoff)
            np.testing.assert_allclose((p.x, p.y, p.z), (want[0], want[1], 1.0), atol=1e-9, err_msg=str(angle))

    def test_the_lengths_are_exact(self):
        task, roles, names = self.build()
        self.assertEqual(len(names), len(self.task.stages) + 1)
        self.assertEqual(len(roles), len(names))
        st = self.task
        for title, d, length in (('down', (0, 0, -1), None), ('forward to the contact', (0.6, 0.8, 0), self.settings.standoff),
                                 ('push', (0.6, 0.8, 0), 0.17), ('back', (-0.6, -0.8, 0), 0.05), ('up', (0, 0, 1), 0.15)):
            np.testing.assert_allclose(st[title].direction, d, atol=1e-9, err_msg=title)
            self.assertAlmostEqual(st[title].min_distance, st[title].max_distance - 0.002, places=9, msg=title)
            if length is not None:
                self.assertAlmostEqual(st[title].max_distance, length, places=9, msg=title)

    def test_the_finger_stands_before_the_contact(self):
        for half, expected in ((None, 0.0136), (0.02, 0.02), (-1.0, 0.0), (9.0, 0.03)):
            PARAMS.pop('~push_finger_half_width', None)
            if half is not None:
                PARAMS['~push_finger_half_width'] = half
            self.task.stages.clear()
            self.build()
            p = self.hover.pose.position
            contact_tcp = np.array([p.x, p.y]) + self.D * self.settings.standoff
            along = float((self.candidate.contact[:2] - contact_tcp) @ self.D)
            self.assertAlmostEqual(along, expected, places=9, msg=str(half))
            self.assertAlmostEqual(float(p.z - self.task['down'].max_distance), float(self.candidate.contact[2]), places=9)

    def test_the_pushed_length_is_the_candidates(self):
        seen = []
        real = self.push.make_task
        self.push.make_task = lambda *a: seen.append(a[-2:]) or real(*a)
        self.push.plan_candidate('box_1', ('table', None, 0.75), self.candidate, False, self.settings, self.target)
        self.assertEqual([x[0] for x in seen], [self.candidate.distance])

    GRIPPER = ('fingertip_l', 'fingertip_r', 'left_inner_finger', 'knuckle_l', 'base')

    def test_the_way_back_may_touch_with_the_gripper_only_and_only_until_the_way_up(self):
        for back in (0.13, 0.0):
            self.task.stages.clear()
            task, roles, names = self.push.retreat_task('box_1', self.candidate, back, 0.17)
            move = ['back'] if back else []
            self.assertEqual([st.title for st in self.task.stages], ['allow contact'] + move + ['no contact again', 'up'])
            self.assertEqual(self.ops(), [('allow contact', [('allow', 'box_1', self.GRIPPER)]), ('no contact again', [('forbid', 'box_1', self.GRIPPER)])])
            self.assertEqual((len(names), len(roles)), (len(self.task.stages) + 1,) * 2)
            if back:
                np.testing.assert_allclose(self.task['back'].direction, (-0.6, -0.8, 0), atol=1e-9)
                np.testing.assert_allclose((self.task['back'].min_distance, self.task['back'].max_distance), (0.128, 0.13), atol=1e-9)
            np.testing.assert_allclose(self.task['up'].direction, (0, 0, 1), atol=1e-9)
            np.testing.assert_allclose((self.task['up'].min_distance, self.task['up'].max_distance), (0.168, 0.17), atol=1e-9)   # all the way

    def test_no_stage_of_a_push_lets_more_than_the_fingertips_touch(self):
        self.build()
        for title, ops in self.ops():
            for op, a, b in ops:
                if op == 'allow':
                    self.assertIn(b, (self.TIPS, ('table',)), title)

    def test_the_lift_clears_the_target(self):
        for top, lowest, expected in ((0.897, -0.0, 0.15), (1.05, 0.0, 0.25), (1.05, -0.01, 0.26), (1.20, 0.0, 0.40), (1.21, 0.0, None)):
            target = sk.geo.prism_from_box((0, 0, (0.75 + top) / 2), (0.2, 0.2, top - 0.75), 0, 'box_1')
            got = self.push.lift(target, 0.85, lowest)
            if expected is None:
                self.assertIsNone(got)
            else:
                self.assertAlmostEqual(got, expected, places=9)
        PARAMS['~push_lift'] = 0.3
        self.assertAlmostEqual(self.push.lift(self.target, 0.85, 0.0), 0.3)

    def test_a_target_that_is_too_tall_is_not_planned(self):
        tall = sk.geo.prism_from_box((0, 0, 1.0), (0.2, 0.2, 0.5), 0, 'box_1')
        self.assertIsNone(self.push.plan_candidate('box_1', ('table', None, 0.75), self.candidate, False, self.settings, tall))
        self.assertEqual((self.mtc.last_plan_failure, self.mtc.plans), ('too tall to lift over', []))

    def test_the_planned_way_up_is_the_lift(self):
        seen = []
        real = self.push.make_task
        self.push.make_task = lambda *a: seen.append(a[-1]) or real(*a)
        tall = sk.geo.prism_from_box((0, 0, 0.9), (0.2, 0.2, 0.3), 0, 'box_1')
        planned = self.push.plan_candidate('box_1', ('table', None, 0.75), self.candidate, False, self.settings, tall)
        self.assertAlmostEqual(seen[0], 0.25)
        self.assertAlmostEqual(self.task['up'].max_distance, 0.25)
        self.assertAlmostEqual(planned[3], 0.25)

    def test_the_fingers_start_up_clear_of_the_old_place_of_the_target(self):   # the pair is forbidden again there
        for wanted, standoff in ((0.01, 0.01), (0.04, 0.04), (0.10, 0.10), (0.001, 0.01), (-1.0, 0.01), (0.5, 0.10)):
            PARAMS['~push_standoff'] = wanted
            settings = self.push.settings(Goal())
            self.assertAlmostEqual(settings.standoff, standoff)
            self.task.stages.clear()
            self.push.make_task('box_1', 'table', self.candidate, self.candidate.contact[2], False, settings, 0.1)
            p = self.hover.pose.position   # above the pre-contact place, where the way up starts
            face = np.array([p.x, p.y]) + self.D * 0.0136     # the fingers' outer face
            gap = float((self.candidate.contact[:2] - face) @ self.D)
            self.assertAlmostEqual(gap, standoff, places=9)
            self.assertGreater(gap, 0.0099)

    def test_a_raised_tool_is_no_more_than_a_centimetre_over_the_contact_height(self):   # B3
        low = types.ModuleType('grasplan.tools.gripper_envelope')
        low.lowest_point_offset = lambda envelope, q, opening: -(self.candidate.contact[2] - 0.75 - 0.01 + self.raised)
        sys.modules['grasplan.tools.gripper_envelope'] = low
        self.addCleanup(sys.modules.pop, 'grasplan.tools.gripper_envelope')
        self.tools.fingertip_envelope = lambda: [1]
        for self.raised, ok in ((0.009, True), (0.011, False), (0.03, False)):
            self.mtc.roles = ['noop']
            planned = self.push.plan_candidate('box_1', ('table', None, 0.75), self.candidate, False, self.settings, self.target)
            self.assertEqual(planned is not None, ok, self.raised)
        self.assertIn('tip over', self.mtc.last_plan_failure)


class TestOccupancy(Base):
    '''after a push the target's box in the live scene is the space the target may be in'''
    run_stopped = TestExecution.run_stopped
    GATE, TIP = np.hypot(0.1, 0.1), 0.007      # the target: 0.2 x 0.2 x 0.2

    def check(self, tools, push, shift):
        self.assertEqual(len(tools.moved), 1)
        name, p, size = tools.moved[0]
        self.assertEqual(name, 'box_1')
        np.testing.assert_allclose(p, np.r_[push.direction * shift / 2, 0.85], atol=1e-6)
        s = sk.geo.PushSettings()
        self.opening = min(s.max_opening, s.opening_ratio * 0.2)
        self.assertGreater(self.opening / 2 + self.TIP, 0.0136 + 0.01)     # wider than the finger is thick
        np.testing.assert_allclose(size, (shift + 2 * self.GATE, 2 * (2 * self.GATE + self.opening / 2 + self.TIP), 0.2), atol=1e-6)
        x, y, z, w = tools.turned[0]
        angle = 2 * np.arctan2(z, w)
        np.testing.assert_allclose((np.cos(angle), np.sin(angle)), push.direction, atol=1e-6)
        self.assertEqual((x, y), (0.0, 0.0))

    def at(self, along):
        return lambda n, p: setattr(p, 'tool', list(np.append(p.direction * along, 0.0))) or True

    def test_a_finished_push_by_the_travel_of_the_tool_after_the_way_up(self):
        tools, mtc, push, back = self.run_stopped(self.at(0.04 + 0.07))
        seen = []
        mtc.waits['up'] = lambda n: seen.append(len(tools.moved)) or True
        r = push.execute(Goal(distance=0.1))   # 0.07 travelled of 0.10
        self.assertEqual((r['outcome'], r['reason']), (oc.EXECUTED_UNVERIFIED, 'the push motion was executed'))
        self.check(tools, push, 0.07)
        self.assertEqual(seen, [0])

    def test_a_stopped_push_by_the_travel_so_far_after_the_way_back(self):
        tools, mtc, push, back = self.run_stopped(self.at(0.09), mtc={'codes': {4: -4}})
        order = []
        mtc.plan = (lambda f: lambda task, what: order.append((what, len(tools.moved))) or f(task, what))(mtc.plan)
        mtc.waits['retreat up'] = lambda n: order.append(('up', len(tools.moved))) or True
        r = push.execute(Goal(distance=0.1))
        self.check(tools, push, 0.05)
        self.assertEqual(order[-2:], [('push retreat', 0), ('up', 0)])
        self.assertAlmostEqual(r['pusher_travel'], 0.05, places=6)
        self.assertAlmostEqual(back[0], 0.09, places=6)   # the whole executed line

    def test_a_stop_before_the_push_writes_nothing(self):
        for stage, codes in (('forward to the contact', {3: -4}), ('down', {2: -4})):
            tools, mtc, push, back = self.run_stopped(self.at(0.03), stage=stage, mtc={'codes': codes})
            self.assertEqual(push.execute(Goal())['outcome'], oc.EXECUTION_FAILURE)
            self.assertEqual(tools.moved, [], stage)

    def test_a_cancel_between_the_contact_and_the_push_writes_nothing(self):
        flag = {'on': False}
        tools, mtc, push, back = self.run_stopped(lambda n, p: True)
        go = mtc.waits['forward to the contact']
        mtc.waits['forward to the contact'] = lambda n: go(n) and (flag.__setitem__('on', True) or True)
        r = push.execute(Goal(), lambda: flag['on'])
        self.assertEqual((r['outcome'], tools.moved, r['pusher_travel']), (oc.EXECUTION_FAILURE, [], 0.0))
        self.assertNotIn('push', mtc.stages)

    def test_a_stop_in_the_way_back_or_up_keeps_the_whole_travel_and_goes_back_once(self):
        for code, remaining in ((5, 0.14), (6, 0.14)):
            tools, mtc, push, back = self.run_stopped(self.at(0.04 + 0.1), mtc={'codes': {code: -4}})
            r = push.execute(Goal(distance=0.1))
            self.assertEqual((r['outcome'], r['contact_made'], len(back)), (oc.EXECUTION_FAILURE, True, 1))
            self.assertAlmostEqual(back[0], remaining, places=6)
            self.assertEqual(mtc.stages[-2:], TestExecution.AWAY)
            self.check(tools, push, 0.1)

    def test_a_way_back_that_fails_is_the_end(self):
        for fail in ('plan', 'back', 'up', 'watch'):   # no plan, a failed motion, a trip of the watch
            tools, mtc, push, back = self.run_stopped(self.at(0.09), mtc={'codes': {4: -4}})
            if fail == 'plan':
                mtc.plan = (lambda f: lambda task, what: False if what == 'push retreat' else f(task, what))(mtc.plan)
            elif fail == 'watch':
                mtc.waits['retreat back'] = lambda n: setattr(push, 'tool', list(np.append(push.direction * -0.5, 0.0))) or n > 3
            else:
                mtc.codes[5 if fail == 'back' else 6] = -4
            r = push.execute(Goal(distance=0.1))
            self.assertEqual((r['outcome'], r['contact_made']), (oc.EXECUTION_FAILURE, True), fail)
            self.assertIn('arm left at contact', r['reason'], fail)
            self.assertEqual(mtc.stages.count('retreat back'), 0 if fail == 'plan' else 1, fail)
            self.assertEqual(sum(what == 'push retreat' for what in mtc.plans), 0 if fail == 'plan' else 1, fail)
            self.check(tools, push, 0.05)
            self.assertIn('; the box of box_1 in the planning scene covers the gripper until the object is removed from the scene or seen again without an arm move', r['reason'], fail)

    def test_a_way_back_that_fails_after_no_push_says_nothing_about_the_box(self):
        tools, mtc, push, back = self.run_stopped(self.at(0.04), stage='forward to the contact', mtc={'codes': {3: -4, 4: -4}})
        r = push.execute(Goal(distance=0.1))
        self.assertIn('arm left at contact', r['reason'])
        self.assertNotIn('covers the gripper', r['reason'])
        self.assertEqual(tools.moved, [])

    def test_a_box_that_could_not_be_written_is_said_alone(self):
        tools, mtc, push, back = self.run_stopped(self.at(0.09), mtc={'codes': {4: -4, 5: -4}})
        tools.scene.add_box = MagicMock(side_effect=RuntimeError('x'))
        r = push.execute(Goal(distance=0.1))
        self.assertIn('arm left at contact', r['reason'])
        self.assertIn('; the planning scene could not be updated (RuntimeError: x)', r['reason'])
        self.assertNotIn('covers the gripper', r['reason'])

    def test_a_way_back_that_may_still_move_writes_nothing(self):
        tools, mtc, push, back = self.run_stopped(self.at(0.09), mtc={'codes': {4: -4}})
        real = push.execute_watched

        def watched(trajectory, candidate, stage, *a):
            if stage == 'retreat back':
                raise sk.ArmMayMove('the arm may still move')
            return real(trajectory, candidate, stage, *a)
        push.execute_watched = watched
        r = push.execute(Goal(distance=0.1))
        self.assertEqual((r['outcome'], tools.moved), (oc.EXECUTION_FAILURE, []))
        self.assertIn('the way back stopped: the arm may still move; the planning scene was not changed', r['reason'])
        self.assertNotIn('arm left at contact', r['reason'])
        self.assertNotIn('retreat up', mtc.stages)

    def test_the_way_back_is_watched(self):
        tools, mtc, push, back = self.run_stopped(self.at(0.09), mtc={'codes': {4: -4}})
        mtc.waits['retreat back'] = lambda n: setattr(push, 'tool', list(np.append(push.direction * 0.09, 0.0) + [0.0, 0.0, 0.03])) or n > 3
        r = push.execute(Goal(distance=0.1))   # beside the line
        self.assertEqual(mtc.execute_client.cancelled, [5])
        self.assertIn('arm left at contact', r['reason'])
        self.assertNotIn('retreat up', mtc.stages)

    def test_the_way_back_of_a_finished_push_is_watched(self):
        tools, mtc, push, back = self.run_stopped(self.at(0.04 + 0.1))
        mtc.waits['back'] = lambda n: setattr(push, 'tool', list(np.append(push.direction * (0.14 - 0.07), 0.0))) or n > 3   # 0.02 too far
        push.execute(Goal(distance=0.1))
        self.assertEqual(mtc.execute_client.cancelled, [5])

    def test_an_unknown_travel_counts_as_the_whole_push(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: False)
        good, calls = push.tool_position, {'n': 0}

        def tool(timeout=1.0, after=0.0):
            calls['n'] += 1
            if calls['n'] in (4, 5):   # lost while the push is watched and when the travel is read; the way back reads it again
                raise RuntimeError('no tf')
            return good()
        push.tool_position = tool
        r = push.execute(Goal(distance=0.1))
        self.assertEqual(r['pusher_travel'], 0.0)
        self.check(tools, push, 0.1)

    def test_an_arm_that_may_move_writes_nothing_and_says_so(self):
        flag = {'on': False}
        tools, mtc, push, back = self.run_stopped(lambda n, p: flag.__setitem__('on', True) or False)
        mtc.execute_client.cancel_goal = lambda: None
        r = push.execute(Goal(), lambda: flag['on'])
        self.assertEqual(tools.moved, [])
        self.assertIn('the planning scene was not changed', r['reason'])

    def test_a_scene_that_refuses_the_box_is_in_the_reason(self):
        for mtc_codes in ({}, {4: -4}):
            tools, mtc, push, back = self.run_stopped(self.at(0.09), mtc={'codes': mtc_codes})
            tools.scene.add_box = lambda *a: 1 / 0
            r = push.execute(Goal(distance=0.1))
            self.assertIn('the planning scene could not be updated (ZeroDivisionError', r['reason'])
            self.assertEqual(r['outcome'], oc.EXECUTION_FAILURE if mtc_codes else oc.EXECUTED_UNVERIFIED)
            tools, mtc, push, back = self.run_stopped(self.at(0.09), mtc={'codes': mtc_codes})
            tools.scene.add_box = lambda *a: None   # never arrives
            real, clock = sk.time.monotonic, {'t': 0.0}
            sk.time.monotonic = lambda: clock.__setitem__('t', clock['t'] + 0.1) or clock['t']
            try:
                self.assertIn('still holds the old place', push.execute(Goal(distance=0.1))['reason'])
            finally:
                sk.time.monotonic = real

    def test_the_acm_and_the_attached_objects_stay(self):
        tools, mtc, push, back = self.run_stopped(self.at(0.14))
        self.assertTrue(push.execute(Goal(distance=0.1))['scene_restored'])


class TestReach(Base):
    '''the reachability service ranks; a missing or failing one never means out of reach'''
    def stub(self, answer):
        '''arm_reachability as it is: ServiceReach asks the proxy and turns a failure into None + last_error (which may be empty)'''
        for name in ('arm_reachability', 'arm_reachability.ranking', 'arm_reachability.service_client', 'arm_reachability.srv'):
            sys.modules[name] = types.ModuleType(name)
            self.addCleanup(sys.modules.pop, name, None)
        sys.modules['arm_reachability.srv'].LineReachability = object
        self.NOT = 'reachability not used in the ranking'
        PARAMS['~push_reach_service'] = 'arm_reachability/line_score'   # off unless the launch names it

        def proxy(request):
            value = answer(*request)
            if isinstance(value, Exception):
                raise value
            if isinstance(value, str):
                return types.SimpleNamespace(success=False, message=value)
            return types.SimpleNamespace(success=True, message='', value=value)

        class Service:
            def __init__(s, proxy, frame, **kw):
                s.status, s.last_error, s.frame, s.proxy = 'reachability scored', '', frame, proxy

            def __call__(s, approach, end):
                try:
                    r = s.proxy((approach, end))
                except Exception as e:
                    s.last_error = str(e)
                    return None
                s.last_error = '' if r.success else r.message
                return r.value if r.success else None
        sys.modules['arm_reachability.service_client'].ServiceReach = Service
        sys.modules['arm_reachability.ranking'].reach_for_ranking = lambda r: (r, r.status) if r.status == 'reachability scored' else (None, r.status)
        self.Service = Service
        real = sk.rospy.ServiceProxy
        sk.rospy.ServiceProxy = lambda name, kind=None: proxy if kind is object else real(name, kind)
        self.addCleanup(setattr, sk.rospy, 'wait_for_service', sk.rospy.wait_for_service)
        sk.rospy.wait_for_service = lambda name, timeout=None: None
        self.addCleanup(setattr, sk.rospy, 'ServiceProxy', real)

    def test_scores_rank(self):
        seen = []
        self.stub(lambda a, e: seen.append((a, e)) or 0.7)
        r = self.make()[2].execute(Goal())
        self.assertEqual((r['outcome'], r['reachability']), (oc.EXECUTED_UNVERIFIED, 'reachability scored'))
        self.assertEqual(len(seen), r['candidates_feasible'])

    def test_unreachable_lines_are_out_of_reach(self):
        self.stub(lambda a, e: None)
        r = self.make()[2].execute(Goal())
        self.assertEqual(r['outcome'], oc.NO_FEASIBLE_PUSH)
        self.assertIn('out of reach', r['rejections'])
        self.assertEqual(r['reachability'], 'reachability scored')

    def test_no_package_no_service_no_status_is_not_used(self):
        PARAMS['~push_reach_service'] = 'arm_reachability/line_score'
        r = self.make()[2].execute(Goal())   # no arm_reachability here
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED)
        self.assertIn('not used in the ranking', r['reachability'])
        self.stub(lambda a, e: None)
        sk.rospy.wait_for_service = lambda name, timeout=None: (_ for _ in ()).throw(RuntimeError('timeout'))
        r = self.make()[2].execute(Goal())
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED)
        self.assertIn('timeout', r['reachability'])
        sk.rospy.wait_for_service = lambda name, timeout=None: None
        service = self.Service.__init__
        self.Service.__init__ = lambda s, *a, **k: (service(s, *a, **k), setattr(s, 'status', self.NOT + ' (no service)'))[0]
        r = self.make()[2].execute(Goal())
        self.assertEqual((r['outcome'], r['reachability']), (oc.EXECUTED_UNVERIFIED, self.NOT + ' (no service)'))
        self.Service.__init__ = service
        PARAMS['~push_reach_service'] = ''
        self.assertIn('switched off', self.make()[2].execute(Goal())['reachability'])

    def lines(self):
        '''(result of a push, its "push reach:" log lines)'''
        out = []
        real, warn = sk.rospy.loginfo, sk.rospy.logwarn
        sk.rospy.loginfo = sk.rospy.logwarn = lambda text, *a: out.append(text)
        try:
            r = self.make()[2].execute(Goal())
        finally:
            sk.rospy.loginfo, sk.rospy.logwarn = real, warn
        return r, [t for t in out if 'push reach:' in t]

    @staticmethod
    def fields(line):
        return dict(part.split('=', 1) for part in line.split('push reach: ')[1].split(' ') if '=' in part)

    def test_off_unless_a_service_is_named(self):
        asked = []
        self.stub(lambda a, e: asked.append((a, e)) or 0.7)
        PARAMS.pop('~push_reach_service')
        sk.rospy.wait_for_service = lambda name, timeout=None: asked.append(name) if 'reach' in name or 'line_score' in name else None
        r, lines = self.lines()
        self.assertEqual((r['reachability'], asked, lines), (self.NOT + ' (switched off)', [], []))
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED)

    def test_the_named_service_is_asked(self):
        names = []
        self.stub(lambda a, e: 0.7)
        PARAMS['~push_reach_service'] = 'elsewhere/line_score'
        sk.rospy.wait_for_service = lambda name, timeout=None: names.append(name) if 'line_score' in name else None
        self.lines()
        self.assertEqual(names, ['elsewhere/line_score'])

    def test_wrong_namespace_is_not_used_and_not_out_of_reach(self):
        asked = []
        self.stub(lambda a, e: asked.append(1) or 0.7)
        sk.rospy.wait_for_service = lambda name, timeout=None: (_ for _ in ()).throw(RuntimeError('timeout exceeded')) if 'line_score' in name else None
        r, lines = self.lines()
        self.assertEqual((r['outcome'], asked, lines), (oc.EXECUTED_UNVERIFIED, [], []))
        self.assertIn('timeout exceeded', r['reachability'])
        self.assertNotIn('out of reach', r['rejections'])

    def test_a_line_per_scored_candidate_adds_up_and_the_attempts_fall(self):
        n = [0]

        def score(a, e):   # different for every line, so that the order is the score's
            n[0] += 1
            return (n[0] * 7 % 10 + 1) / 20.0
        self.stub(score)
        plan = sk.PushAside.plan_candidate
        sk.PushAside.plan_candidate = lambda *a, **k: None   # every attempt fails: all of them show
        self.addCleanup(setattr, sk.PushAside, 'plan_candidate', plan)
        r, lines = self.lines()
        rows = [self.fields(t) for t in lines if 'approach=' in t]
        self.assertEqual((len(rows), len(rows)), (n[0], r['candidates_feasible']))
        for f in rows:
            w = [float(v) for v in f['weights'].split(',')]
            parts = [float(f[k]) for k in ('field', 'reach', 'length', 'purpose')]
            self.assertAlmostEqual(sum(x * y for x, y in zip(w, parts)), float(f['total']), delta=1e-6)
            self.assertEqual((len(f['approach'].split(',')), len(f['end'].split(','))), (3, 3))
        self.assertGreater(len({f['reach'] for f in rows}), 1)
        self.assertTrue(all(abs(float(f['back']) - 0.0136) < 1e-9 for f in rows))   # the faces of this box are straight across
        tried = [t for t in lines if 'planning attempt ' in t]
        self.assertEqual(len(tried), min(3, len(rows)))
        self.assertGreater(len(tried), 1)
        self.assertEqual(len({f['angle_deg'] for f in rows}), len(rows))   # the angle names the candidate
        total = {f['angle_deg']: float(f['total']) for f in rows}
        self.assertEqual(len({self.fields(t)['angle_deg'] for t in tried}), len(tried))
        self.assertEqual([t.split('planning attempt ')[1].split(' ')[0] for t in tried], [str(k + 1) for k in range(len(tried))])
        values = [total[self.fields(t)['angle_deg']] for t in tried]
        self.assertEqual(values, sorted(values, reverse=True))
        self.assertEqual(values[0], max(total.values()))

    def test_a_line_out_of_reach_says_so_and_has_no_total(self):
        n = [0]

        def score(a, e):
            n[0] += 1
            return None if n[0] % 2 else 0.5
        self.stub(score)
        r, lines = self.lines()
        rows = [self.fields(t) for t in lines if 'approach=' in t]
        out = [f for f in rows if f['reach'] == 'out_of_reach']
        self.assertEqual((len(rows), len(out)), (n[0], r['rejections']['out of reach']))
        self.assertTrue(out and len(out) < len(rows) and not any('total' in f for f in out))

    def candidate(self, angle=0.0, reason='', **terms):
        c = sk.geo.PushCandidate(np.array([1.0, 0.0]), np.array([0.5, 0.2, 0.8]), np.array([0.4, 0.2, 0.8]), 0.10, 0.15, reason=reason, score=0.25)
        c.terms.update({'face_angle_deg': angle, 'field': 0.1, 'length': 0.2, 'purpose': 0.3, 'reach': 0.4, **terms})
        return c

    def test_the_line_is_the_tools_not_the_contacts(self):
        s = sk.geo.PushSettings()
        start, touch, end, back = sk.PushAside.tcp_line(self.candidate(), 0.77, s)
        self.assertAlmostEqual(back, 0.0136)
        np.testing.assert_allclose(touch, [0.5 - 0.0136, 0.2, 0.77])
        np.testing.assert_allclose(start, [0.5 - 0.0136 - s.standoff, 0.2, 0.77])
        np.testing.assert_allclose(end, [0.5 - 0.0136 + 0.15, 0.2, 0.77])
        slanted = sk.PushAside.tcp_line(self.candidate(20.0), 0.77, s)[3]
        self.assertAlmostEqual(slanted, 0.0136 + (0.05 + s.tip_thickness) * np.tan(np.radians(20.0)))

    def test_the_planned_motion_and_the_question_use_the_same_line(self):
        asked = []
        self.stub(lambda a, e: asked.append((a, e)) or 0.7)
        given = []
        real = sk.PushAside.tcp_line
        sk.PushAside.tcp_line = staticmethod(lambda c, z, s: given.append((tuple(c.direction), round(float(z), 9))) or real(c, z, s))
        self.addCleanup(setattr, sk.PushAside, 'tcp_line', staticmethod(real))
        r = self.make()[2].execute(Goal())
        self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED)
        queried, planned = given[:len(asked)], given[len(asked):]
        self.assertEqual(len(queried), r['candidates_feasible'])
        self.assertTrue(planned)
        self.assertIn(planned[0], queried)   # the same tool height too

    def test_the_lines_asked_for_are_the_tool_lines(self):
        asked = []
        self.stub(lambda a, e: asked.append((np.array(a), np.array(e))) or 0.7)
        _, lines = self.lines()
        rows = [self.fields(t) for t in lines if 'approach=' in t]
        self.assertEqual(len(rows), len(asked))
        for f in rows:
            start, end = (np.array([float(v) for v in f[k].split(',')]) for k in ('approach', 'end'))
            self.assertTrue(any(np.allclose(start, a, atol=1e-8) and np.allclose(end, e, atol=1e-8) for a, e in asked))
            self.assertGreater(float(np.linalg.norm(end - start)), 0.05)

    def test_a_log_line_takes_every_term_and_the_slant(self):
        out = []
        c = self.candidate(20.0)
        push = self.make()[2]
        s = sk.geo.PushSettings()
        start, _, end, back = push.tcp_line(c, 0.77, s)
        real = sk.rospy.loginfo
        sk.rospy.loginfo = out.append
        try:
            push.log_reach(c, s, {id(c): (start, end, back)})
            for reason in ('table edge', 'blocked by an object'):
                b = self.candidate(reason=reason)
                push.log_reach(b, s, {id(b): (start, end, back)})
        finally:
            sk.rospy.loginfo = real
        self.assertEqual(len(out), 1)   # a candidate rejected before the score has no line
        f = self.fields(out[0])
        self.assertEqual([float(f[k]) for k in ('field', 'length', 'purpose', 'reach', 'total')], [0.1, 0.2, 0.3, 0.4, 0.25])
        self.assertAlmostEqual(float(f['back']), 0.0136 + (0.05 + s.tip_thickness) * np.tan(np.radians(20.0)), places=8)
        np.testing.assert_allclose([float(v) for v in f['end'].split(',')], end, atol=1e-8)

    def test_the_chosen_plan_names_its_joints_and_failed_attempts_their_reason(self):
        self.stub(lambda a, e: 0.7)
        out = []
        real = sk.rospy.loginfo
        sk.rospy.loginfo = lambda text, *x: out.append(text)
        try:
            self.make()[2].execute(Goal())
            chosen = [t for t in out if 'push chosen: ' in t]
            results = [t for t in out if 'result=' in t]
            self.assertEqual((len(chosen), len(results)), (1, 1))
            self.assertTrue(results[0].endswith('result=planned') and results[0].startswith('push reach: attempt 1 angle_deg='))
            self.assertTrue(chosen[0].startswith('push chosen: attempt 1 angle_deg='))
            f = dict(part.split('=', 1) for part in chosen[0].split(' ') if '=' in part)
            self.assertIn(':', f['start_joints'])
            self.assertIn(':', f['end_joints'])
            self.assertIn(f['flip'], ('0', '1'))
            plan = sk.PushAside.plan_candidate
            sk.PushAside.plan_candidate = lambda *a, **k: None
            self.addCleanup(setattr, sk.PushAside, 'plan_candidate', plan)
            del out[:]
            self.make()[2].execute(Goal())
        finally:
            sk.rospy.loginfo = real
        failed = [t for t in out if 'result=failed reason=' in t]
        planning = [t for t in out if 'planning attempt ' in t]
        self.assertEqual(len(failed), len(planning))
        self.assertGreater(len(failed), 0)
        self.assertTrue(all(len(t.split('reason=')[1]) > 3 for t in failed))
        self.assertEqual([t for t in out if 'push chosen: ' in t or 'result=planned' in t], [])

    def test_the_joints_are_those_of_the_first_point_towards_the_object_and_the_last_of_the_push(self):
        ns = types.SimpleNamespace
        names = ['hover', 'down', 'forward to the contact', 'push', 'back']

        def sub(*points):
            return ns(trajectory=ns(joint_trajectory=ns(joint_names=['a', 'b'], points=[ns(positions=list(p)) for p in points])))
        subs = [sub((0.0, 0.0)), sub((9.0, 9.0)), sub((1.0, 2.0), (1.1, 2.1)), sub((3.0, 4.0), (5.0, 6.0)), sub((7.0, 7.0))]
        push, out, warned = self.make()[2], [], []
        real, warn = sk.rospy.loginfo, sk.rospy.logwarn
        sk.rospy.loginfo, sk.rospy.logwarn = out.append, warned.append
        try:
            push.log_chosen(self.candidate(), 2, True, names, ns(toMsg=lambda: ns(sub_trajectory=subs)))
            push.log_chosen(self.candidate(), 2, True, names, ns(toMsg=lambda: (_ for _ in ()).throw(RuntimeError('no message'))))
        finally:
            sk.rospy.loginfo, sk.rospy.logwarn = real, warn
        lines = [t for t in out if 'push chosen' in t]
        self.assertEqual(lines, ['push chosen: attempt 2 angle_deg=0.0000 flip=1 start_joints=a:1.000000000,b:2.000000000 end_joints=a:5.000000000,b:6.000000000'])
        self.assertEqual(len(warned), 1)   # the message failed: said, not raised
        self.assertEqual(len([t for t in out if 'result=planned' in t]), 2)

    def test_a_map_that_was_not_asked_is_not_called_scored(self):
        asked = []
        self.stub(lambda a, e: asked.append(1) or 0.7)
        real = sk.geo.evaluate

        def rejected(scene, d, st, distance, purpose, reach, points, shadow):   # every candidate is rejected before its line is scored
            c = real(scene, d, st, distance, purpose, None, points, shadow)
            c.reason = 'table edge'
            return c
        sk.geo.evaluate = rejected
        self.addCleanup(setattr, sk.geo, 'evaluate', real)
        r, lines = self.lines()
        self.assertEqual((r['outcome'], asked, lines), (oc.NO_FEASIBLE_PUSH, [], []))
        self.assertEqual(r['reachability'], 'reachability not asked: no candidate left to score')
        self.assertEqual(sk.NOT_ASKED, r['reachability'])

    def test_a_failure_in_mid_ranking_leaves_no_lines(self):
        n = [0]

        def score(a, e):
            n[0] += 1
            return 'no transform' if n[0] > 1 else 0.9   # the first line was scored already
        self.stub(score)
        r, lines = self.lines()
        self.assertEqual((r['outcome'], lines), (oc.EXECUTED_UNVERIFIED, []))
        self.assertEqual(r['reachability'], self.NOT + ' (no transform)')

    def test_a_line_that_cannot_be_written_stops_no_push(self):
        self.stub(lambda a, e: 0.7)
        real = sk.geo.evaluate

        def broken(*a, **k):
            c = real(*a, **k)
            c.terms.pop('field', None)
            return c
        sk.geo.evaluate = broken
        try:
            r, lines = self.lines()
        finally:
            sk.geo.evaluate = real
        self.assertEqual((r['outcome'], r['reachability']), (oc.EXECUTED_UNVERIFIED, 'reachability scored'))
        self.assertFalse([t for t in lines if 'approach=' in t])

    def test_a_service_that_fails_is_not_out_of_reach(self):
        for answer, said in ((lambda a, e: 'no transform', 'no transform'), (lambda a, e: 'no transform' if a[0] < 0 else 0.5, 'no transform'),
                             (lambda a, e: '', 'gave no answer'), (lambda a, e: RuntimeError('down'), 'down'),
                             (lambda a, e: RuntimeError(), 'the service failed')):   # always, for some lines, without a text
            self.stub(answer)
            r = self.make()[2].execute(Goal())
            self.assertEqual(r['outcome'], oc.EXECUTED_UNVERIFIED)
            self.assertIn(said, r['reachability'])
            self.assertIn('not used in the ranking', r['reachability'])
            self.assertNotIn('out of reach', r['rejections'])
            PARAMS['~push_reach_service'] = ''
            without = self.make()[2].execute(Goal())
            self.assertEqual((r['candidates_feasible'], r['rejections']), (without['candidates_feasible'], without['rejections']))


class TestScene(Base):
    def prism(self, bottom=0.75, center=(0.0, 0.0)):
        return sk.geo.prism_from_box((center[0], center[1], bottom + 0.1), (0.2, 0.2, 0.2), 0, 'box_1')

    @staticmethod
    def box(xyz, size):
        m = np.eye(4)
        m[:3, 3] = xyz
        return [(m, list(size))]

    def test_the_table_is_table_sized_under_the_target_and_holds_its_centre(self):
        push = self.make()[2]
        table = self.box((0, 0, 0.74), (1.2, 0.8, 0.02))
        self.assertEqual(push.find_table(self.prism(), {'table': table})[0], 'table')
        self.assertIsNone(push.find_table(self.prism(), {'tray': self.box((0, 0, 0.74), (0.25, 0.25, 0.02))}))
        self.assertIsNone(push.find_table(self.prism(), {'beside': self.box((2.0, 0, 0.74), (1.2, 0.8, 0.02))}))
        self.assertIsNone(push.find_table(self.prism(bottom=0.95), {'table': table}))

    def leaves(self, rows):
        real = sk.occupied_leaves
        sk.occupied_leaves = lambda data, resolution: np.array(rows, dtype=float).reshape(-1, 4)
        self.addCleanup(setattr, sk, 'occupied_leaves', real)

    def octomap(self, push, rows, origin=(0, 0, 0)):
        self.leaves(rows)
        octo = push.tools.get_planning_scene_srv.return_value.scene.world.octomap
        octo.octomap.data, octo.octomap.binary, octo.octomap.resolution = b'x', False, 0.02
        octo.header.frame_id, octo.header.stamp, octo.origin = 'map', 'stamp', Pose(origin)
        return push.octomap_points(0.75, self.prism())

    def test_octomap_leaves_above_the_table_outside_the_target_are_obstacles(self):
        push = self.make()[2]
        rows = [[0.4, 0.0, 0.80, 0.02], [0.4, 0.0, 0.74, 0.02], [0.0, 0.0, 0.85, 0.02]]   # clutter, the table, the target itself
        points, stamp = self.octomap(push, rows)
        np.testing.assert_allclose(points, [[0.4, 0.0]])
        self.assertEqual(stamp, 'stamp')
        np.testing.assert_allclose(self.octomap(push, rows, origin=(0.0, 0.1, 0.0))[0], [[0.4, 0.1]])

    def test_an_octomap_without_leaves_is_no_octomap(self):
        self.assertEqual(self.octomap(self.make()[2], []), (None, None))

    def test_an_unknown_object_that_left_the_scene_is_unknown(self):
        push = self.make()[2]
        self.assertTrue(push.unknown_on_table('gone', ('table', np.array([[-.6, -.4], [.6, -.4], [.6, .4], [-.6, .4]]), 0.75)))


class TestGuards(Base):
    run_stopped = TestExecution.run_stopped

    def solution(self, n, motion):
        tools, mtc, push = self.make()
        plan = mtc.plan

        def other(task, what):
            ok = plan(task, what)
            mtc.chosen_solution = Solution(n, motion)
            return ok
        mtc.plan = other
        return mtc, push.execute(Goal())

    def test_a_solution_with_more_motions_than_stages_is_not_executed(self):
        mtc, r = self.solution(20, set(range(20)))
        self.assertEqual((r['outcome'], mtc.executed), (oc.EXECUTION_FAILURE, []))
        self.assertIn('20 motions', r['reason'])

    def test_a_solution_without_the_push_motion_is_not_executed(self):
        tools, mtc, push = self.make()
        n = []
        prepare = push.prepare
        push.prepare = lambda names, solution: n.append(len(names)) or prepare(names, solution)
        push.execute(Goal())
        mtc, r = self.solution(n[0], set())
        self.assertEqual((r['outcome'], mtc.executed), (oc.EXECUTION_FAILURE, []))
        self.assertIn('no motion for', r['reason'])

    def test_a_cancel_before_the_plan_moves_nothing(self):
        tools, mtc, push = self.make()
        r = push.execute(Goal(), lambda: True)
        self.assertEqual((r['outcome'], mtc.plans, mtc.commands, mtc.executed), (oc.EXECUTION_FAILURE, [], [], []))
        self.assertIn('before the arm moved', r['reason'])

    def test_the_travel_tolerance_has_a_hard_limit(self):
        PARAMS['~push_travel_tolerance'] = 5.0
        tools, mtc, push, back = self.run_stopped(lambda n, p: setattr(p, 'tool', list(np.append(p.direction * (0.04 + 0.12), 0.0))) or n > 3)
        push.execute(Goal(distance=0.1))
        self.assertEqual(mtc.execute_client.cancelled, [4])

    def test_a_motion_without_a_result_is_a_failure(self):
        tools, mtc, push, back = self.run_stopped(lambda n, p: True)
        result = mtc.execute_client.get_result
        mtc.execute_client.get_result = lambda: None if len(mtc.executed) == 4 else result()
        self.assertEqual(push.execute(Goal())['outcome'], oc.EXECUTION_FAILURE)

    def test_a_shutdown_stops_the_push(self):
        down = {'on': False}
        tools, mtc, push, back = self.run_stopped(lambda n, p: down.__setitem__('on', True) or False)
        real = sk.rospy.is_shutdown
        sk.rospy.is_shutdown = lambda: down['on']
        self.addCleanup(setattr, sk.rospy, 'is_shutdown', real)
        push.execute(Goal())
        self.assertEqual(mtc.execute_client.cancelled[0], 4)

    def test_the_number_of_plans_is_limited(self):
        PARAMS['~push_max_plans'] = 99
        real = sk.geo.candidate_pushes
        sk.geo.candidate_pushes = lambda *a: real(*a) * 5
        self.addCleanup(setattr, sk.geo, 'candidate_pushes', real)
        tools, mtc, push = self.make(mtc={'plan_ok': False})
        r = push.execute(Goal())
        self.assertGreater(r['candidates_feasible'], 5)
        self.assertEqual(r['plans_tried'], 10)

    def test_the_age_of_the_tool_position_has_a_hard_limit(self):
        PARAMS['~push_max_tool_age'] = 60.0
        tools, mtc, push = self.make()
        tr = MagicMock()
        tr.header.stamp = FakeStamp(98.0)
        mtc.tf_buffer = MagicMock()
        mtc.tf_buffer.lookup_transform = lambda *a: tr
        with self.assertRaises(RuntimeError):
            sk.PushAside.tool_position(push)


class TestServer(Base):
    '''the action server: one motion at a time, the result holds what the check after the push needs'''
    def server(self, fields=None, skill=True):
        msgs = types.ModuleType('grasplan.msg')
        for n in ('PushObjectAction', 'PushObjectFeedback', 'PushObjectResult'):
            setattr(msgs, n, type(n, (), {}))
        sys.modules['grasplan.msg'] = msgs
        sys.modules['actionlib'] = MagicMock()
        sys.modules['visualization_msgs.msg'] = types.ModuleType('visualization_msgs.msg')
        for n in ('MarkerArray', 'Marker'):
            setattr(sys.modules['visualization_msgs.msg'], n, MagicMock)
        sys.modules['geometry_msgs.msg'].Point = lambda *a: a
        sys.modules['std_msgs.msg'] = types.ModuleType('std_msgs.msg')
        sys.modules['std_msgs.msg'].ColorRGBA = MagicMock
        sk.rospy.Publisher = MagicMock
        sk.rospy.resolve_name = lambda n: n
        for n in ('grasplan.push_aside.server', 'grasplan.push_aside.markers'):
            sys.modules.pop(n, None)
            self.addCleanup(sys.modules.pop, n, None)
        for n in ('grasplan.msg', 'actionlib', 'visualization_msgs.msg', 'std_msgs.msg'):
            self.addCleanup(sys.modules.pop, n, None)
        from grasplan.push_aside import server
        tools, mtc, push = self.make()
        import threading
        tools.motion_lock = threading.Lock()
        s = server.PushObjectServer(tools)
        s.skill = MagicMock()
        s.skill.execute = lambda goal, cancelled: dict({'outcome': oc.EXECUTED_UNVERIFIED, 'reason': 'x'}, **(fields or {}))
        s.server = MagicMock()
        s.server.is_preempt_requested = lambda: False
        return tools, s

    def test_a_push_is_refused_while_another_motion_holds_the_lock(self):
        tools, s = self.server()
        tools.motion_lock.acquire()
        s.skill.execute = lambda *a: self.fail('pushed')
        s.callback(Goal())
        s.server.set_aborted.assert_called_once()
        self.assertTrue(tools.motion_lock.locked())   # the other motion's lock stays

    def test_the_lock_is_free_again(self):
        tools, s = self.server()
        s.callback(Goal())
        self.assertFalse(tools.motion_lock.locked())
        s.skill.execute = lambda *a: 1 / 0
        with self.assertRaises(ZeroDivisionError):
            s.callback(Goal())
        self.assertFalse(tools.motion_lock.locked())

    def test_the_result_holds_the_table_and_the_reachability(self):
        tools, s = self.server({'table_polygon': [(0.0, 0.0, 0.75), (1.0, 0.0, 0.75), (1.0, 1.0, 0.75)], 'reachability': 'reachability scored'})
        s.callback(Goal())
        r = s.server.set_succeeded.call_args[0][0]
        self.assertEqual(r.table_polygon, [(0.0, 0.0, 0.75), (1.0, 0.0, 0.75), (1.0, 1.0, 0.75)])
        self.assertEqual(r.reachability, 'reachability scored')


class TestSettings(Base):
    def test_settings_come_from_parameters_and_stay_checked(self):
        PARAMS.update({'~push_edge_margin': 0.0, '~push_max_distance': 9.0})
        tools, mtc, push = self.make()
        s = push.settings(Goal())
        self.assertEqual(s.edge_margin, sk.geo.EDGE_MARGIN_FLOOR)
        self.assertEqual(s.max_distance, sk.geo.MAX_PUSH_DISTANCE)

    def test_the_height_the_fingers_clear(self):
        self.assertEqual(CLEAR_MAX, 0.03)
        sk.geo.CLEAR_HEIGHT_MAX = CLEAR_MAX
        tools, mtc, push = self.make()
        for value, clear in ((None, 0.025), (0.0, 0.01), (5.0, 0.03), (0.10, 0.03), (0.02, 0.02)):
            PARAMS.pop('~push_clear_height', None)
            if value is not None:
                PARAMS['~push_clear_height'] = value
            self.assertAlmostEqual(push.settings(Goal()).clear_height, clear, places=9, msg=str(value))
        PARAMS['~push_clear_height'] = float('nan')
        self.assertEqual((push.execute(Goal())['outcome'], mtc.executed), (oc.EXECUTION_FAILURE, []))

    def test_an_object_the_fingers_cannot_clear_is_refused_and_says_so(self):
        PARAMS.pop('~push_clear_height')   # a cube of 0.2 m: raised to 0.175, which is above half its depth
        tools, mtc, push = self.make()
        r = push.execute(Goal())
        self.assertEqual((r['outcome'], mtc.executed, mtc.commands), (oc.NO_FEASIBLE_PUSH, [], []))
        self.assertIn('would tip over: the gripper has to stand near the top to clear it', r['reason'])

    def test_a_long_box_is_pushed_on_its_short_sides_only_at_a_height_the_gripper_clears(self):
        PARAMS.pop('~push_clear_height')   # the real height rule: 0.147 - 0.025 over the table, half the short depth is 0.0985
        sk.geo.CLEAR_HEIGHT_MAX = CLEAR_MAX
        size, xyz = (0.297, 0.197, 0.147), (0.0, 0.0, 0.75 + 0.147 / 2.0)
        planned = []
        tools, mtc, push = self.make(mtc={'plan_ok': False})

        def add(obj):
            tools.world['box_1'] = world_box(size, xyz)
            return type('S', (), {'pose': Pose(xyz)})(), size, 1
        tools.make_object_pose_and_add_objs_to_planning_scene = add
        real = push.make_task
        push.make_task = lambda name, table, candidate, *a: planned.append(candidate) or real(name, table, candidate, *a)
        PARAMS['~push_max_plans'] = 5
        r = push.execute(Goal())
        self.assertTrue(planned, r['reason'])
        for c in planned:
            self.assertGreater(abs(c.direction[0]), 0.9, c.direction)          # along the long axis = onto a short side
            self.assertAlmostEqual(c.contact[2], 0.75 + 0.147 - 0.025, places=6)
        self.assertGreater(r['rejections'].get(sk.geo.TOO_TALL, 0), 0)         # the long sides: too shallow to push that high

    def test_a_goal_distance_limits_the_push(self):
        tools, mtc, push = self.make()
        self.assertAlmostEqual(push.execute(Goal(distance=0.08))['intended_length'], 0.08, places=6)


if __name__ == '__main__':
    unittest.main()
