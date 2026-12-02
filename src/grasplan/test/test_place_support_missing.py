'''A place whose support surface is missing from the planning scene for a moment reads the scene again and goes on;
still missing, it fails with a clear text instead of an exception in the action callback (sim: once in 90 places, a
place ordered 0.2 s after its pick ended with "Exception in execute callback: Object 'table_2' not in planning scene").
Mocks (no ROS master); needs the Mobipick image for the module imports.'''
import unittest
from types import SimpleNamespace as NS
from unittest import mock

import grasplan.place as place
from grasplan.tools import support_plane_tools as spt


class FakeScene:
    '''get_known_object_names answers from a list of reads; the last read repeats'''

    def __init__(self, *reads, attached=('power_drill_with_grip_1',)):
        self.reads = list(reads)
        self.calls = 0
        self.attached = {name: NS(link_name='gripper_tcp') for name in attached}

    def get_known_object_names(self):
        self.calls += 1
        return list(self.reads[min(self.calls, len(self.reads)) - 1])

    def get_attached_objects(self):
        return dict(self.attached)


class WaitForKnownObject(unittest.TestCase):
    def setUp(self):
        self.sleep = mock.Mock()

    def test_present_at_once_reads_once_and_never_sleeps(self):
        scene = FakeScene(['table_1', 'table_2'])
        self.assertEqual(spt.wait_for_known_object('table_2', scene, sleep=self.sleep), (True, 0, ['table_1', 'table_2']))
        self.assertEqual(scene.calls, 1)
        self.sleep.assert_not_called()

    def test_missing_once_then_back(self):
        scene = FakeScene(['table_1'], ['table_1', 'table_2'])
        self.assertEqual(spt.wait_for_known_object('table_2', scene, sleep=self.sleep), (True, 1, ['table_1']))
        self.sleep.assert_called_once_with(0.33)

    def test_always_missing_reads_three_more_times_about_one_second(self):
        scene = FakeScene(['table_1'])
        self.assertEqual(spt.wait_for_known_object('table_2', scene, sleep=self.sleep), (False, 3, ['table_1']))
        self.assertEqual(scene.calls, 4)
        self.assertEqual(self.sleep.call_count, 3)
        self.assertAlmostEqual(sum(c.args[0] for c in self.sleep.call_args_list), 1.0, delta=0.05)

    def test_default_sleep_is_time_sleep_looked_up_at_call_time(self):
        with mock.patch.object(spt.time, 'sleep') as sleep:
            spt.wait_for_known_object('table_2', FakeScene(['table_1']), rereads=2)
        self.assertEqual(sleep.call_count, 2)


class PlaceWithTheSupportMissing(unittest.TestCase):
    def setUp(self):
        self.log = {}
        for name in ('logerr', 'loginfo', 'logwarn'):
            patcher = mock.patch.object(place.rospy, name)
            self.log[name] = patcher.start()
            self.addCleanup(patcher.stop)
        sleep = mock.patch.object(spt.time, 'sleep')
        self.sleep = sleep.start()
        self.addCleanup(sleep.stop)
        self.plane = mock.patch.object(place, 'obj_to_plane', side_effect=RuntimeError('reached obj_to_plane'))
        self.obj_to_plane = self.plane.start()
        self.addCleanup(self.plane.stop)
        self.pl = place.PlaceTools.__new__(place.PlaceTools)
        self.pl.mtc = None
        self.pl.place_failure_reason = ''
        for name in ('add_planning_scene_objects', 'place_pose_selector_clear_srv', 'clear_place_poses_markers',
                     'add_objs_to_planning_scene'):
            setattr(self.pl, name, mock.Mock())
        self.pl.place_action_client = mock.Mock()

    def test_always_missing_fails_with_a_clear_text_and_no_exception(self):
        self.pl.scene = FakeScene(['table_1', 'table_3', 'klt_1'])
        self.assertFalse(self.pl.place_object('table_2'))
        self.assertEqual(
            self.pl.failure_text(),
            'cannot place on table_2: table_2 is not in the planning scene (still missing after 3 more reads over about '
            '1 s; objects in it: klt_1, table_1, table_3), so the place has no surface to place on')
        self.obj_to_plane.assert_not_called()
        self.log['logerr'].assert_called_once()

    def test_an_empty_scene_says_none(self):
        self.pl.scene = FakeScene([])
        self.assertFalse(self.pl.place_object('table_2'))
        self.assertIn('objects in it: none)', self.pl.failure_text())

    def test_missing_for_a_moment_goes_on_and_logs_what_the_scene_held(self):
        self.pl.scene = FakeScene(['table_1'], ['table_1'], ['table_1', 'table_2'])
        with self.assertRaisesRegex(RuntimeError, 'reached obj_to_plane'):
            self.pl.place_object('table_2')
        self.obj_to_plane.assert_called_once()
        self.assertEqual(self.pl.place_failure_reason, '')
        warning = self.log['logwarn'].call_args.args[0]
        self.assertEqual(warning, 'table_2 was missing from the planning scene for a moment (objects in it then: '
                                  'table_1); found it again at re-read 2')

    def test_found_again_puts_the_scene_frames_into_the_tf_buffer_again(self):
        # the try put the scene objects into the tf buffer while the support was missing: on a fresh node its frame
        # is not there, and the plane of the support could not be turned into place poses
        scene = FakeScene(['table_1'], ['table_1', 'table_2'])
        order = []
        self.pl.add_planning_scene_objects.side_effect = lambda s: order.append(('frames', s.calls))   # reads so far
        self.pl.scene = scene
        with self.assertRaisesRegex(RuntimeError, 'reached obj_to_plane'):
            self.pl.place_object('table_2')
        self.assertEqual(order, [('frames', 0), ('frames', 2)])   # before the first read, after the re-read that found it

    def test_present_puts_the_scene_frames_into_the_tf_buffer_once(self):
        self.pl.scene = FakeScene(['table_2'])
        with self.assertRaises(RuntimeError):
            self.pl.place_object('table_2')
        self.pl.add_planning_scene_objects.assert_called_once_with(self.pl.scene)

    def test_present_goes_on_without_a_warning(self):
        self.pl.scene = FakeScene(['table_2'])
        with self.assertRaisesRegex(RuntimeError, 'reached obj_to_plane'):
            self.pl.place_object('table_2')
        self.log['logwarn'].assert_not_called()
        self.sleep.assert_not_called()

    def test_a_support_that_is_no_box_fails_with_its_reason(self):
        self.pl.scene = FakeScene(['table_2'])
        self.obj_to_plane.side_effect = ValueError("Object 'table_2' is not a box")
        self.assertFalse(self.pl.place_object('table_2'))
        self.assertEqual(self.pl.failure_text(), "cannot place on table_2: Object 'table_2' is not a box")

    def test_a_support_that_vanishes_between_the_two_scene_reads_fails_with_its_reason(self):
        # get_obj_from_planning_scene lists the names, then reads the object: gone in between is a KeyError
        self.pl.scene = FakeScene(['table_2'])
        self.obj_to_plane.side_effect = KeyError('table_2')
        self.assertFalse(self.pl.place_object('table_2'))
        self.assertEqual(self.pl.failure_text(),
                         'cannot place on table_2: table_2 is no longer in the planning scene (gone since the check)')

    def test_an_earlier_failure_of_the_goal_stays_in_the_text(self):
        self.pl.place_failure_reason = 'the first attempt: no pose found'
        self.pl.scene = FakeScene(['table_1'])
        self.assertFalse(self.pl.place_object('table_2'))
        self.assertTrue(self.pl.failure_text().endswith('; the attempt before this one failed: the first attempt: '
                                                        'no pose found'))
        self.pl.place_failure_reason = 'the first attempt: no pose found'
        self.pl.scene = FakeScene(['table_2'])
        self.obj_to_plane.side_effect = ValueError("Object 'table_2' is not a box")
        self.assertFalse(self.pl.place_object('table_2'))
        self.assertEqual(self.pl.failure_text(), "cannot place on table_2: Object 'table_2' is not a box; the attempt "
                                                 "before this one failed: the first attempt: no pose found")

    def _reach_the_pose_loop(self, error):
        self.pl.scene = FakeScene(['table_2'])
        self.obj_to_plane.side_effect = None
        self.obj_to_plane.return_value = ['corner']
        for name, value in (('adjust_plane', ['corner']), ('make_plane_marker_msg', None)):
            patcher = mock.patch.object(place, name, return_value=value)
            patcher.start()
            self.addCleanup(patcher.stop)
        poses = mock.patch.object(place, 'gen_place_poses_from_plane', side_effect=error)
        self.gen_poses = poses.start()
        self.addCleanup(poses.stop)
        self.pl.plane_vis_pub = mock.Mock()
        self.pl.transform_points = mock.Mock()
        self.pl.picked_by_open_set_fallback = mock.Mock(return_value=False)
        self.pl.place_sampling_options = mock.Mock(return_value={})
        self.pl.place_reach_radii = mock.Mock(return_value=[1.0, 1.2])
        self.pl.reach_disk = mock.Mock()
        self.pl.global_reference_frame = 'map'
        self.pl.place_action_server = mock.Mock()
        self.pl.min_dist = 0.05
        self.pl.ignore_min_dist_list = []

    def test_a_support_lost_during_the_pose_draw_fails_with_a_clear_text(self):
        # attached_obj_height reads the support again on every reach radius
        self._reach_the_pose_loop(ValueError("Object 'table_2' not in planning scene"))
        self.assertFalse(self.pl.place_object('table_2'))
        self.gen_poses.assert_called_once()
        self.assertEqual(self.pl.failure_text(), "cannot place on table_2: Object 'table_2' not in planning scene")

    def test_a_support_lost_between_reads_during_the_pose_draw_fails_with_a_clear_text(self):
        self._reach_the_pose_loop(KeyError('table_2'))
        self.assertFalse(self.pl.place_object('table_2'))
        self.assertEqual(self.pl.failure_text(),
                         'cannot place on table_2: table_2 is no longer in the planning scene (gone since the check)')

    def test_the_scene_is_checked_after_the_perceived_objects_are_added(self):
        order = []
        self.pl.add_objs_to_planning_scene.side_effect = lambda: order.append('add')
        scene = FakeScene(['table_2'])
        names = scene.get_known_object_names
        scene.get_known_object_names = lambda: order.append('check') or names()
        self.pl.scene = scene
        with self.assertRaises(RuntimeError):
            self.pl.place_object('table_2')
        self.assertEqual(order, ['add', 'check'])


if __name__ == '__main__':
    unittest.main()
