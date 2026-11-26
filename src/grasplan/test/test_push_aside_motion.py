#!/usr/bin/env python3
'''Tests of the push motion helpers and outcomes: python3 test_push_aside_motion.py'''

import importlib.util
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    spec = importlib.util.spec_from_file_location('push_' + name, os.path.join(HERE, '..', 'push_aside', name + '.py'))
    m = importlib.util.module_from_spec(spec)
    sys.modules['push_' + name] = m
    spec.loader.exec_module(m)
    return m


m = load('motion')
o = load('outcome')


class TestTool(unittest.TestCase):
    def test_approach_down_closing_axis_across_z_along_the_push(self):
        for a in np.linspace(0, 2 * math.pi, 13):
            d = np.array([math.cos(a), math.sin(a)])
            r = m.tool_rotation(d)
            np.testing.assert_allclose(r[:, 0], [0, 0, -1], atol=1e-12)
            self.assertAlmostEqual(float(r[:2, 1] @ d), 0.0)
            np.testing.assert_allclose(r[:2, 2], d, atol=1e-12)
            np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(r), 1.0)
            f = m.tool_rotation(d, flip=True)
            np.testing.assert_allclose(f[:2, 2], -d, atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(f), 1.0)

    def test_quaternion_round_trip(self):
        for a in np.linspace(0, 2 * math.pi, 9):
            for flip in (False, True):
                r = m.tool_rotation((math.cos(a), math.sin(a)), flip)
                np.testing.assert_allclose(m.quaternion_to_rotation(m.rotation_matrix_to_quaternion(r)), r, atol=1e-9)
        np.testing.assert_allclose(m.quaternion_to_rotation([0, 0, 0, 0]), np.eye(3))

    def test_tool_pose(self):
        t = m.tool_pose((1, 2, 3), (1.0, 0.0))
        np.testing.assert_allclose(t[:3, 3], [1, 2, 3])
        self.assertEqual(t.shape, (4, 4))

    def test_tcp_height_keeps_the_fingertips_off_the_table(self):
        z, raised = m.tcp_heights(0.80, 0.75, -0.02)
        self.assertEqual((round(z, 6), raised), (0.80, False))
        z, raised = m.tcp_heights(0.76, 0.75, -0.03)
        self.assertAlmostEqual(z, 0.79)
        self.assertTrue(raised)


class TestBox(unittest.TestCase):
    def test_corners(self):
        c = m.box_corners((0, 0, 0), (0, 0, 0, 1), (2, 4, 6))
        np.testing.assert_allclose(c.max(axis=0), [1, 2, 3])
        np.testing.assert_allclose(c.min(axis=0), [-1, -2, -3])
        s = math.sin(math.pi / 4)
        c = m.box_corners((1, 0, 0), (0, 0, s, s), (2, 4, 6))   # turned 90 deg about z
        np.testing.assert_allclose(c.max(axis=0), [3, 1, 3], atol=1e-9)

    def test_tilted_box_height(self):
        h = math.sin(math.pi / 8)
        c = m.box_corners((0, 0, 0), (h, 0, 0, math.cos(math.pi / 8)), (1, 1, 0.2))
        self.assertGreater(c[:, 2].max(), 0.2)


class TestSpeed(unittest.TestCase):
    def test_scale_to_the_speed(self):
        pts = np.column_stack([np.linspace(0, 1, 11), np.zeros(11), np.zeros(11)])
        self.assertAlmostEqual(m.time_scale(pts, np.arange(11) * 1.0, 0.05), 2.0)   # 0.1 m/s is 2 x 0.05
        self.assertEqual(m.time_scale(pts, np.arange(11) * 10.0, 0.05), 1.0)       # already slower
        self.assertAlmostEqual(m.time_scale(pts, np.arange(11) * 1.0, 5.0), 2.0)   # the hard cap
        self.assertAlmostEqual(m.time_scale(pts, np.arange(11) * 1.0, 0.03), 0.1 / 0.03)

    def test_the_fastest_piece_counts(self):
        pts = np.array([[0, 0, 0], [0.01, 0, 0], [0.11, 0, 0]], dtype=float)
        self.assertAlmostEqual(m.time_scale(pts, [0.0, 1.0, 2.0], 0.05), 2.0)

    def test_unusable_input_is_none(self):
        p = np.zeros((2, 3))
        for pts, t, v in ((p, [0.0, 0.0], 0.03), (p, [1.0, 0.0], 0.03), (p[:1], [0.0], 0.03), (p, [0.0], 0.03), (p, [0.0, 1.0], 0.0), (p, [0.0, math.nan], 0.03),
                          (p * math.nan, [0.0, 1.0], 0.03), (p, [0.0, 1.0], math.nan)):
            self.assertIsNone(m.time_scale(pts, t, v))

    def test_travelled(self):
        along, side = m.travelled((0, 0, 0), (0.1, 0.0, 0.05), (1, 0))
        self.assertAlmostEqual(along, 0.1)
        self.assertAlmostEqual(side, 0.05)
        self.assertAlmostEqual(m.travelled((0, 0, 0), (0.0, -0.1, 0.0), (0, 1))[0], -0.1)


class TestOutcome(unittest.TestCase):
    def test_all_seven_are_reachable(self):
        X = o.EXECUTED_UNVERIFIED
        got = {
            o.classify(X, 0.1, True, 0.085, 0.09), o.classify(X, 0.1, True, 0.05, 0.05), o.classify(X, 0.1, True, 0.01, 0.015),
            o.classify(o.NO_FEASIBLE_PUSH, 0.1, False), o.classify(o.INSUFFICIENT_PERCEPTION, 0.1, False),
            o.classify(o.EXECUTION_FAILURE, 0.1, True, 0.1, 0.1), o.classify(X, 0.1, False)}
        self.assertEqual(got, set(o.OUTCOMES))

    def test_edges_of_the_classes(self):
        X = o.EXECUTED_UNVERIFIED
        self.assertEqual(o.classify(X, 0.1, True, 0.08, 0.08), o.SUCCESS)
        self.assertEqual(o.classify(X, 0.1, True, 0.0799, 0.0799), o.PARTIAL_SUCCESS)
        self.assertEqual(o.classify(X, 0.1, True, 0.02, 0.02), o.PARTIAL_SUCCESS)
        self.assertEqual(o.classify(X, 0.1, True, 0.0199, 0.0199), o.NO_DISPLACEMENT)
        self.assertEqual(o.classify(X, 0.1, True, 0.0, 0.5), o.PARTIAL_SUCCESS)   # went sideways: it moved, but not as asked
        self.assertEqual(o.classify(X, 0.1, True, None, None), o.VERIFICATION_FAILURE)

    def test_the_arm_result_never_makes_success(self):
        self.assertNotIn(o.SUCCESS, {o.classify(x, 0.1, True, 0.1, 0.1) for x in o.MOTION_OUTCOMES if x != o.EXECUTED_UNVERIFIED})
        with self.assertRaises(ValueError):
            o.classify('SUCCEEDED', 0.1, True, 0.1, 0.1)
        with self.assertRaises(ValueError):
            o.classify(o.SUCCESS, 0.1, True, 0.1, 0.1)

    def test_no_intended_push_is_never_a_success(self):
        for length in (0.0, -0.1, math.nan, math.inf):
            self.assertEqual(o.classify(o.EXECUTED_UNVERIFIED, length, True, 0.1, 0.1), o.EXECUTION_FAILURE)
        self.assertEqual(o.classify(o.EXECUTED_UNVERIFIED, 0.1, True, math.nan, math.nan), o.VERIFICATION_FAILURE)

    def test_names(self):
        self.assertEqual(len(o.OUTCOMES), 7)
        self.assertNotIn(o.EXECUTED_UNVERIFIED, o.OUTCOMES)


if __name__ == '__main__':
    unittest.main()
