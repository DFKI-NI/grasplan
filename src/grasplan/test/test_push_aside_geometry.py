#!/usr/bin/env python3
'''Tests of the geometry of pushing an object aside (pure numpy): python3 test_push_aside_geometry.py'''

import dataclasses
import importlib.util
import math
import os
import sys
import types
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('push_geometry', os.path.join(HERE, '..', 'push_aside', 'geometry.py'))
g = importlib.util.module_from_spec(spec)
sys.modules['push_geometry'] = g   # dataclasses look their module up
spec.loader.exec_module(g)

TABLE = np.array([[-0.6, -0.4], [0.6, -0.4], [0.6, 0.4], [-0.6, 0.4]])


def box(x, y, sx=0.10, sy=0.10, height=0.2, yaw=0.0, name='o'):
    return g.prism_from_box((x, y, height / 2), (sx, sy, height), yaw, name)


def cp(scn, settings=None, *a, **k):
    """g.candidate_pushes; a scene without a view is planned with unknown space allowed, unless the test says otherwise. The
    contact is not raised for the top of the object (the boxes here are tall) but where a test asks for it (clear=True)"""
    settings = settings or g.PushSettings()
    if not k.pop('clear', False):
        settings = dataclasses.replace(settings, clear_height=1.0)
    if scn.view is None and not k.pop('strict', False):
        settings = dataclasses.replace(settings, allow_unknown_space=True)
    return g.candidate_pushes(scn, settings, *a, **k)


def scene(target, obstacles=(), table=TABLE, points=None, view=None, **kw):
    return g.PushScene(target, table, list(obstacles), points, view, **kw)


def best(target, obstacles=(), settings=None, distance=None, purpose='reposition', hint=None, reach=None, **kw):
    return cp(scene(target, obstacles, **kw), settings, distance, purpose, hint, reach)[0]


def along(target, direction, obstacles=(), settings=None, distance=None, purpose='reposition', reach=None, clear=False, **kw):
    '''the candidate pushing exactly along direction'''
    d = np.asarray(direction, dtype=float) / np.linalg.norm(direction)
    return [c for c in cp(scene(target, obstacles, **kw), settings, distance, purpose, None, reach, clear=clear) if c.direction @ d > 0.999][0]


def slack(footprint, table=TABLE):
    n, c = g.half_planes(np.asarray(table, dtype=float))
    return c - (np.asarray(footprint) @ n.T).max(axis=0)


class TestShapes(unittest.TestCase):
    def test_hull_of_square_with_inner_points(self):
        h = g.convex_hull([(0, 0), (1, 0), (1, 1), (0, 1), (0.5, 0.5), (0.5, 0)])
        self.assertEqual(len(h), 4)
        self.assertAlmostEqual(g.polygon_area(h), 1.0)

    def test_hull_is_counter_clockwise_and_small_inputs(self):
        self.assertGreater(g.polygon_area(g.convex_hull(np.random.RandomState(0).rand(30, 2))), 0)
        self.assertEqual(len(g.convex_hull([(0, 0), (1, 1)])), 2)

    def test_centroid_of_a_triangle(self):
        c = g.polygon_centroid(np.array([[0, 0], [3, 0], [0, 3]], dtype=float))
        np.testing.assert_allclose(c, [1, 1])

    def test_distance_of_polygons(self):
        a, b = g.box_footprint((0, 0), (1, 1), 0), g.box_footprint((2, 0), (1, 1), 0)
        self.assertAlmostEqual(g.polygon_distance(a, b), 1.0)
        self.assertEqual(g.polygon_distance(a, g.box_footprint((0.5, 0.5), (1, 1), 0)), 0.0)
        self.assertAlmostEqual(g.polygon_distance(a, g.box_footprint((2, 2), (1, 1), 0)), math.sqrt(2))
        self.assertAlmostEqual(g.polygon_distance(a, g.box_footprint((2, 0), (1, 1), math.pi / 4)), 2 - 0.5 - math.sqrt(2) / 2, places=6)

    def test_min_area_box_of_a_turned_rectangle(self):
        pts = g.box_footprint((0.3, 0.1), (0.4, 0.2), 0.5)
        c, size, yaw = g.min_area_box(pts)
        np.testing.assert_allclose(c, [0.3, 0.1], atol=1e-9)
        np.testing.assert_allclose(size, [0.4, 0.2], atol=1e-9)
        self.assertAlmostEqual(yaw, 0.5)

    def test_shrink(self):
        np.testing.assert_allclose(np.abs(g.shrink_polygon(TABLE, 0.1)).max(axis=0), [0.5, 0.3])
        self.assertIsNone(g.shrink_polygon(TABLE, 0.5))

    def test_prism_from_points(self):
        p = g.prism_from_points(np.array([[0, 0, 0.1], [0.1, 0, 0.3], [0.1, 0.1, 0.2], [0, 0.1, 0.2]]))
        self.assertAlmostEqual(p.bottom, 0.1)
        self.assertAlmostEqual(p.top, 0.3)
        np.testing.assert_allclose(p.center, [0.05, 0.05])
        self.assertIsNone(g.prism_from_points(np.array([[0, 0, 0], [1, 1, 1]])))


class TestCloud(unittest.TestCase):
    def cloud(self, tilt=0.0):
        rng = np.random.RandomState(1)
        table = np.column_stack([rng.uniform(-0.6, 0.6, 3000), rng.uniform(-0.4, 0.4, 3000), rng.normal(0, 0.002, 3000)])
        obj = np.column_stack([rng.uniform(0.0, 0.1, 400), rng.uniform(0.0, 0.1, 400), rng.uniform(0.02, 0.2, 400)])
        far = np.column_stack([rng.uniform(-0.4, -0.3, 300), rng.uniform(-0.2, -0.1, 300), rng.uniform(0.02, 0.1, 300)])
        return np.vstack([table, obj, far])

    def test_plane_and_clusters(self):
        pts = self.cloud()
        plane = g.fit_plane(pts)
        self.assertGreater(plane[0][2], 0.999)
        self.assertAlmostEqual(plane[1], 0.0, places=2)
        clusters = g.cluster_points(g.points_above(pts, plane), radius=0.03)
        self.assertEqual(len(clusters), 2)
        c = g.prism_from_points(clusters[0]).center
        np.testing.assert_allclose(c, [0.05, 0.05], atol=0.02)
        hull = g.table_polygon(pts[plane[2]], (0.0, 0.0))
        self.assertTrue(g.valid_table(hull))
        np.testing.assert_allclose(hull.max(axis=0), [0.6, 0.4], atol=0.02)

    def test_the_larger_of_two_planes_wins_whatever_is_drawn_first(self):
        rng = np.random.RandomState(3)
        low = np.column_stack([rng.uniform(-1, 1, 3000), rng.uniform(-1, 1, 3000), rng.normal(0, 0.002, 3000)])
        high = np.column_stack([rng.uniform(-1, 1, 1500), rng.uniform(-1, 1, 1500), rng.normal(0.3, 0.002, 1500)])
        for seed in range(20):
            self.assertAlmostEqual(g.fit_plane(np.vstack([high, low]), seed=seed)[1], 0.0, places=2)

    def test_no_plane_is_none(self):
        rng = np.random.RandomState(2)
        self.assertIsNone(g.fit_plane(np.column_stack([np.zeros(500), rng.rand(500), rng.rand(500)])))   # a wall
        self.assertIsNone(g.fit_plane(rng.rand(5, 3)))

    def test_cluster_min_points_and_empty(self):
        self.assertEqual(g.cluster_points(np.zeros((0, 3))), [])
        self.assertEqual(g.cluster_points(np.random.RandomState(0).rand(20, 3) * 0.02, min_points=30), [])


class TestCloudTable(unittest.TestCase):
    def test_two_tables_with_a_gap_are_not_one(self):
        rng = np.random.RandomState(4)
        a = np.column_stack([rng.uniform(0, 1, 4000), rng.uniform(0, 1, 4000), np.zeros(4000)])
        b = a + [1.8, 0, 0]
        poly = g.table_polygon(np.vstack([a, b]), (0.5, 0.5))
        self.assertLess(poly[:, 0].max(), 1.1)
        self.assertGreater(g.polygon_area(poly), 0.8)
        self.assertGreater(g.table_polygon(np.vstack([a, b]), (2.3, 0.5))[:, 0].min(), 1.7)
        self.assertIsNone(g.table_polygon(a, (5.0, 5.0)))

    def test_stray_points_are_dropped(self):
        rng = np.random.RandomState(5)
        a = np.column_stack([rng.uniform(0, 1, 4000), rng.uniform(0, 1, 4000), np.zeros(4000)])
        self.assertLess(g.table_polygon(np.vstack([a, [[3.0, 3.0, 0.0]]]), (0.5, 0.5))[:, 0].max(), 1.1)


class TestField(unittest.TestCase):
    def test_points_away_from_one_source(self):
        f = g.phobic_field((0.5, 0.0), [(0.4, 0.0)])
        self.assertGreater(f[0], 0)
        self.assertAlmostEqual(f[1], 0)

    def test_between_two_equal_sources_is_zero(self):
        np.testing.assert_allclose(g.phobic_field((0, 0), [(0.1, 0), (-0.1, 0)]), [0, 0], atol=1e-6)

    def test_nearer_source_wins_and_falls_with_the_square(self):
        self.assertLess(g.phobic_field((0.0, 0), [(0.1, 0), (-0.4, 0)])[0], 0)
        a, b = g.phobic_field((0, 0), [(-0.1, 0)])[0], g.phobic_field((0, 0), [(-0.2, 0)])[0]
        self.assertAlmostEqual(a / b, 4.0, places=3)

    def test_no_sources_and_a_point_on_a_source(self):
        np.testing.assert_allclose(g.phobic_field((0, 0), np.zeros((0, 2))), [0, 0])
        self.assertTrue(np.isfinite(g.phobic_field((0.0, 0.0), [(0.0, 0.0), (0.1, 0.0)])).all())

    def test_grid_inside_the_table_and_points_away(self):
        pts, vec = g.field_grid(TABLE, g.footprint_sources(box(0.0, 0.0)))
        self.assertTrue((np.abs(pts) <= [0.6 + 1e-9, 0.4 + 1e-9]).all())
        self.assertGreater(vec[np.argmin(np.linalg.norm(pts - [0.3, 0.0], axis=1))][0], 0)

    def test_the_push_goes_away_from_the_cluster(self):
        c = best(box(0.0, 0.0), [box(0.3, 0.0), box(0.3, 0.15)])
        self.assertTrue(c.feasible)
        self.assertLess(c.direction[0], -0.7)

    def test_field_score_is_the_mean_cosine_and_half_without_obstacles(self):
        self.assertEqual(along(box(0, 0), (1, 0)).terms['field'], 0.5)
        self.assertGreater(along(box(0, 0), (-1, 0), [box(0.4, 0.0)]).terms['field'], 0.9)
        self.assertLess(along(box(0, 0), (1, 0), [box(0.4, 0.0)]).terms['field'], -0.5)


class TestEdgeRule(unittest.TestCase):
    """the table edge: a circle around the object, hard for every step, whatever the settings"""
    def test_edge_distance_of_a_circle(self):
        self.assertAlmostEqual(g.edge_free_distance((0, 0), 0.1, (1, 0), TABLE, 0.05), 0.45)
        self.assertAlmostEqual(g.edge_free_distance((0, 0), 0.1, (0, 1), TABLE, 0.05), 0.25)
        d = np.array([1.0, 1.0]) / math.sqrt(2)
        self.assertAlmostEqual(g.edge_free_distance((0, 0), 0.1, d, TABLE, 0.05), 0.25 * math.sqrt(2))

    def test_the_circle_covers_every_turn(self):
        t = box(0.0, 0.0, sx=0.3, sy=0.1)
        center, r = g.footprint_circle(t.footprint)
        np.testing.assert_allclose(center, [0, 0], atol=1e-9)
        self.assertAlmostEqual(r, math.hypot(0.15, 0.05))
        for a in np.linspace(0, math.pi, 20):
            self.assertTrue((np.linalg.norm(g.box_footprint((0, 0), (0.3, 0.1), a), axis=1) <= r + 1e-9).all())

    def test_the_radius_counts_not_the_centre(self):
        near = along(box(0.0, 0.0, sx=0.2, sy=0.2), (1, 0), settings=g.PushSettings(max_distance=0.3), distance=0.3)
        wide = along(box(0.0, 0.0, sx=0.2, sy=0.5), (1, 0), settings=g.PushSettings(max_distance=0.3), distance=0.3)
        self.assertLess(wide.edge_distance, near.edge_distance)

    def test_every_step_of_every_candidate_stays_inside(self):
        s = g.PushSettings(max_distance=0.3)
        for x, y, yaw in ((0.0, 0.0, 0.0), (0.3, 0.1, 0.4), (-0.3, -0.1, 0.9), (0.0, 0.2, 0.2)):
            t = box(x, y, sx=0.2, sy=0.1, yaw=yaw)
            start = slack(t.footprint).min()
            for c in cp(scene(t, table=TABLE), s, 0.3, 'reposition'):
                if c.feasible:
                    center, r = g.footprint_circle(t.footprint)
                    for k in range(21):
                        m = center + c.direction * c.distance * k / 20
                        n, off = g.half_planes(TABLE)
                        self.assertTrue((off - n @ m - r >= 0.05 + 0.02 - 1e-9).all() or start < 0.1, (x, y, c.direction, k))

    def test_pose_error_and_margin_widen_the_circle(self):
        t = box(0, 0)
        base = along(t, (0, 1), settings=g.PushSettings(max_distance=0.3), distance=0.3).edge_distance
        wide = along(t, (0, 1), settings=g.PushSettings(max_distance=0.3, pose_error=0.07), distance=0.3).edge_distance
        self.assertAlmostEqual(base - wide, 0.05, places=6)

    def test_a_smaller_margin_is_raised_to_the_floor(self):
        self.assertEqual(g.PushSettings(edge_margin=0.0).checked().edge_margin, g.EDGE_MARGIN_FLOOR)
        self.assertEqual(g.PushSettings(edge_margin=0.1).checked().edge_margin, 0.1)
        a = along(box(0, 0), (0, 1), settings=g.PushSettings(edge_margin=-1.0, max_distance=0.3), distance=0.3).edge_distance
        b = along(box(0, 0), (0, 1), settings=g.PushSettings(edge_margin=g.EDGE_MARGIN_FLOOR, max_distance=0.3), distance=0.3).edge_distance
        self.assertAlmostEqual(a, b)

    def test_no_setting_switches_the_rule_off(self):
        t = box(0.45, 0.0)
        for s in (g.PushSettings(), g.PushSettings(allow_unknown_space=True), g.PushSettings(edge_margin=-5.0, pose_error=-5.0)):
            c = along(t, (1, 0), settings=s, distance=0.3)
            self.assertEqual(c.reason, 'table edge')

    def test_a_target_over_the_margin_only_moves_clearly_away_from_the_edge(self):
        t = box(0.55, 0.0)
        for d in ((1, 0), (0, 1), (0, -1)):   # towards and along that edge
            self.assertEqual(along(t, d, distance=0.1).reason, 'table edge', d)
        self.assertTrue(along(t, (-1, 0), distance=0.1).feasible)

    def test_an_edge_parallel_push_over_the_margin_is_refused(self):
        self.assertEqual(g.edge_free_distance((0.5, 0.0), 0.14, (0.0, 1.0), TABLE, 0.05), 0.0)
        self.assertEqual(g.edge_free_distance((0.5, 0.0), 0.14, (-0.05, 0.99), TABLE, 0.05), 0.0)
        self.assertGreater(g.edge_free_distance((0.5, 0.0), 0.14, (-1.0, 0.0), TABLE, 0.05), 0.1)

    def test_edge_stop_fails_closed(self):
        s = g.PushSettings()
        fp = box(0, 0)
        for d in ((0, 0), (math.nan, 0.0), (math.inf, 1.0)):
            self.assertEqual(g.edge_stop(fp, d, TABLE, s), 0.0)
        for table in (None, TABLE * math.nan, TABLE[::-1], np.zeros((0, 2)), TABLE[:2]):
            self.assertEqual(g.edge_stop(fp, (1, 0), table, s), 0.0)
        self.assertEqual(g.edge_stop(box(math.nan, 0).footprint, (1, 0), TABLE, s), 0.0)
        self.assertEqual(g.edge_free_distance((0, 0), math.nan, (1, 0), TABLE, 0.05), 0.0)

    def test_edge_stop_uses_the_measured_position(self):
        s = g.PushSettings(pose_error=0.0)
        self.assertGreater(g.edge_stop(box(0.0, 0.0), (1, 0), TABLE, s), 0.4)
        self.assertLess(g.edge_stop(box(0.4, 0.0), (1, 0), TABLE, s), 0.1)
        self.assertEqual(g.edge_stop(box(0.6, 0.0), (1, 0), TABLE, s), 0.0)

    def test_unknown_table_is_refused_without_any_motion(self):
        for table in (None, np.zeros((0, 2)), TABLE[:2], TABLE[::-1], TABLE * 0.01, TABLE * math.nan):
            self.assertFalse(g.valid_table(table))
            with self.assertRaises(ValueError):
                cp(scene(box(0, 0), table=table))
        self.assertTrue(g.valid_table(TABLE))

    def test_the_hard_numbers(self):
        self.assertEqual((g.EDGE_MARGIN_FLOOR, g.MAX_PUSH_DISTANCE, g.POSE_ERROR_FLOOR), (0.04, 0.3, 0.02))
        self.assertEqual(g.PushSettings(pose_error=0.0).checked().pose_error, 0.02)
        self.assertEqual(g.PushSettings(pose_error=0.05).checked().pose_error, 0.05)
        s = g.PushSettings(max_distance=9.0, pose_error=0.0).checked()
        self.assertEqual(s.max_distance, 0.30)
        big = np.array([[-3, -3], [3, -3], [3, 3], [-3, 3]], dtype=float)
        self.assertAlmostEqual(along(box(0, 0), (1, 0), settings=g.PushSettings(max_distance=9.0), distance=9.0, table=big).distance, 0.30)
        self.assertAlmostEqual(along(box(0, 0), (1, 0), distance=0.1, table=big).distance, 0.1)

    def test_pose_error_of_zero_is_still_two_centimetres(self):
        self.assertEqual(along(box(0, 0), (0, 1), settings=g.PushSettings(pose_error=0.0), distance=0.3).edge_distance,
                         along(box(0, 0), (0, 1), distance=0.3).edge_distance)

    def test_circle_of_a_triangle_contains_its_farthest_corner(self):
        tri = np.array([[0.0, 0.0], [0.3, 0.0], [0.0, 0.1]])
        c, r = g.footprint_circle(tri)
        self.assertAlmostEqual(r, np.linalg.norm(tri - c, axis=1).max())
        self.assertGreater(r, np.linalg.norm(tri - c, axis=1).min() + 0.02)

    def test_slender_means_more_than_twice_the_smaller_width(self):
        self.assertAlmostEqual(g.edge_radius(box(0, 0, sx=0.05, sy=0.05, height=0.11)), 0.11)
        self.assertAlmostEqual(g.edge_radius(box(0, 0, sx=0.05, sy=0.05, height=0.09)), math.hypot(0.025, 0.025))
        self.assertAlmostEqual(g.edge_radius(box(0, 0, sx=0.2, sy=0.05, height=0.4)), 0.4)   # the smaller width counts
        self.assertAlmostEqual(g.edge_radius(box(0, 0, sx=0.2, sy=0.05, height=0.09)), math.hypot(0.1, 0.025))

    def test_a_slender_target_stops_earlier_at_the_edge(self):
        tall = along(box(0, 0, sx=0.1, sy=0.1, height=0.5), (0, 1), settings=g.PushSettings(allow_unknown_space=True), distance=0.3)
        flat = along(box(0, 0, sx=0.1, sy=0.1, height=0.1), (0, 1), settings=g.PushSettings(allow_unknown_space=True), distance=0.3)
        self.assertLess(tall.edge_distance, flat.edge_distance)

    def test_edge_stop_of_a_slender_object_and_with_the_pose_error(self):
        s = g.PushSettings()
        tall, flat = box(0, 0, height=0.5), box(0, 0, height=0.1)
        self.assertLess(g.edge_stop(tall, (1, 0), TABLE, s), g.edge_stop(flat, (1, 0), TABLE, s))
        self.assertLess(g.edge_stop(flat, (1, 0), TABLE, g.PushSettings(pose_error=0.06)), g.edge_stop(flat, (1, 0), TABLE, s))
        self.assertEqual(g.edge_stop(flat.footprint, (1, 0), TABLE, s), 0.0)   # a bare footprint has no height

    def test_hard_cap_on_the_distance(self):
        big = np.array([[-3, -3], [3, -3], [3, 3], [-3, 3]], dtype=float)
        for c in cp(scene(box(0, 0), table=big), g.PushSettings(max_distance=5.0), 5.0, 'reposition'):
            self.assertLessEqual(c.distance, g.MAX_PUSH_DISTANCE + 1e-9)
        self.assertLessEqual(along(box(0, 0), (1, 0), table=big, distance=0.2).distance, 0.2 + 1e-9)

    def test_tall_narrow_object_gets_a_wider_circle(self):
        self.assertEqual(g.edge_radius(box(0, 0, sx=0.05, sy=0.05, height=0.3)), 0.3)
        c = g.edge_radius(box(0, 0, sx=0.2, sy=0.2, height=0.1))
        self.assertAlmostEqual(c, math.hypot(0.1, 0.1))

    def test_inside_margin_after_the_push(self):
        s = g.PushSettings()
        self.assertTrue(g.inside_margin(box(0, 0).footprint, TABLE, s))
        self.assertFalse(g.inside_margin(box(0.56, 0).footprint, TABLE, s))
        self.assertFalse(g.inside_margin(box(0.515, 0).footprint, TABLE, s))   # 3.5 cm from the edge: outside a 5 cm margin
        self.assertTrue(g.inside_margin(box(0.49, 0).footprint, TABLE, s))
        self.assertFalse(g.inside_margin(box(0, 0).footprint, None, s))


class TestSettings(unittest.TestCase):
    def test_non_finite_settings_are_refused(self):
        for kw in ({'edge_margin': math.nan}, {'standoff': math.inf}, {'max_distance': math.nan}, {'weights': (math.nan, 0, 0, 0)}):
            with self.assertRaises(ValueError):
                g.PushSettings(**kw).checked()
            with self.assertRaises(ValueError):
                cp(scene(box(0, 0)), g.PushSettings(**kw))

    def test_distance_must_be_positive(self):
        for d in (0.0, -0.1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                cp(scene(box(0, 0)), None, d)

    def test_unknown_objects_refuse(self):
        with self.assertRaises(ValueError):
            cp(scene(box(0, 0), unknown_objects=True))

    def test_the_target_must_be_a_finite_shape(self):
        for t in (g.Prism(np.full((4, 2), math.nan), 0, 0.2), g.Prism(box(0, 0).footprint, 0.0, math.nan), g.Prism(box(0, 0).footprint[:2], 0.0, 0.2),
                  g.Prism(box(0, 0).footprint, 0.2, 0.2)):
            with self.assertRaises(ValueError):
                cp(scene(t))

    def test_no_view_is_refused_unless_unknown_space_is_allowed(self):
        for view in (None, (math.nan, 0.0), (0.0, 0.0)):
            with self.assertRaises(ValueError):
                g.candidate_pushes(scene(box(0, 0), view=view), g.PushSettings(), None, 'reposition')
        self.assertTrue(g.candidate_pushes(scene(box(0, 0), view=None), g.PushSettings(allow_unknown_space=True)))

    def test_non_finite_obstacle_points_refuse(self):
        with self.assertRaises(ValueError):
            cp(scene(box(0, 0), points=[(0.3, math.nan)]))


class TestObjects(unittest.TestCase):
    def test_circle_sweep_stops_before_a_point(self):
        self.assertAlmostEqual(g.free_distance(np.zeros(2), 0.1, np.array([1.0, 0]), [(0.4, 0.0)], 1.0), 0.3)
        self.assertAlmostEqual(g.free_distance(np.zeros(2), 0.1, np.array([1.0, 0]), [(0.4, 0.05)], 1.0), 0.4 - math.sqrt(0.01 - 0.0025))
        self.assertEqual(g.free_distance(np.zeros(2), 0.1, np.array([1.0, 0]), [(0.4, 0.2), (-0.3, 0.0)], 1.0), 1.0)
        self.assertEqual(g.free_distance(np.zeros(2), 0.1, np.array([1.0, 0]), np.zeros((0, 2)), 0.7), 0.7)
        self.assertEqual(g.free_distance(np.zeros(2), 0.2, np.array([1.0, 0]), [(0.1, 0.0)], 1.0), 0.0)

    def test_a_blocked_direction_is_rejected(self):
        c = along(box(0, 0), (1, 0), [box(0.17, 0.0, sx=0.06, sy=0.06)])
        self.assertEqual(c.reason, 'blocked by an object')

    def test_points_block_like_objects(self):
        pts = [(0.14, y) for y in np.linspace(-0.03, 0.03, 5)]
        self.assertEqual(along(box(0, 0), (1, 0), points=pts).reason, 'blocked by an object')
        self.assertNotEqual(along(box(0, 0), (-1, 0), points=pts).reason, 'blocked by an object')

    def test_clearance_negative_or_zero_does_not_open_the_path(self):
        for clearance in (-5.0, 0.0):
            c = along(box(0, 0), (1, 0), [box(0.2, 0.0, sx=0.06, sy=0.06)], g.PushSettings(obstacle_clearance=clearance), distance=0.2)
            self.assertLess(c.distance, 0.2)

    def test_side_collisions_are_refused(self):
        for scn in (scene(box(0, 0)),):
            with self.assertRaises(ValueError):
                g.PushSettings(allow_side_collisions=True).checked()
            with self.assertRaises(ValueError):
                g.candidate_pushes(scn, g.PushSettings(allow_side_collisions=True, allow_unknown_space=True))

    def test_room_where_the_fingers_come_down(self):
        t = box(0, 0)
        behind = box(-0.12, 0, sx=0.03, sy=0.03)   # 7 cm behind the contact: where the fingers stand
        self.assertEqual(along(t, (1, 0), [behind]).reason, 'contact side blocked')

    def test_a_point_beside_a_small_object_is_seen_by_the_finger_sweep_only(self):
        t = box(0, 0, sx=0.04, sy=0.04, height=0.04)
        # 6.2 cm to the side of the contact line and 5 cm ahead: the circle of the target misses it, the open fingers do not
        c = along(t, (1, 0), points=[(0.05, 0.062)], settings=g.PushSettings(min_distance=0.04), distance=0.2)
        self.assertEqual(c.reason, 'contact side blocked')
        self.assertTrue(along(t, (1, 0), points=[(0.05, 0.075)], distance=0.2).feasible)

    def test_a_box_around_the_whole_finger_column_blocks(self):
        t = box(0, 0, sx=0.1, sy=0.1)
        hollow = box(-0.1, 0.0, sx=0.1, sy=0.3, height=0.2)   # a box over the place the fingers come down, its outline points are outside
        self.assertEqual(along(t, (1, 0), [hollow]).reason, 'contact side blocked')

    def test_a_box_whose_outline_points_all_miss_the_fingers_still_blocks(self):   # T2
        c = along(box(0, 0), (1, 0))
        rect = g.finger_sweep(c, g.PushSettings().checked())
        # one large box over the column, its outline far outside the rectangle: only the polygon overlap sees it
        big = box(0.0, 0.0, sx=1.0, sy=2.0)
        self.assertFalse(g._points_inside(g.footprint_sources(big), rect))
        self.assertTrue(g._blocked(np.zeros((0, 2)), [big], rect))
        self.assertTrue(g._blocked(g.footprint_sources(big), [big], rect))
        self.assertFalse(g._blocked(np.zeros((0, 2)), [box(0.0, 0.9)], rect))
        self.assertEqual(along(box(0, 0), (1, 0), [big]).reason, 'contact side blocked')

    def test_requested_distance_too_short_is_named(self):
        self.assertEqual(along(box(0, 0), (1, 0), distance=0.03).reason, 'requested distance too short')

    def test_finger_sweep_of_a_narrow_object_hits_a_neighbour_beside_the_path(self):
        t = box(0, 0, sx=0.03, sy=0.03, height=0.2)
        beside = box(0.05, 0.05, sx=0.03, sy=0.03)   # beside the thin object, within the fingers' sweep
        c = along(t, (1, 0), [beside], g.PushSettings(obstacle_clearance=0.0, max_face_angle_deg=90))
        self.assertIn(c.reason, ('contact side blocked', 'blocked by an object', 'would tip over'))

    def test_no_feasible_push(self):
        ring = [box(x, y, sx=0.04, sy=0.04) for x in (-0.13, 0.0, 0.13) for y in (-0.13, 0.0, 0.13) if (x, y) != (0.0, 0.0)]
        cands = cp(scene(box(0, 0), ring))
        self.assertFalse(any(c.feasible for c in cands))
        self.assertTrue(g.reject_counts(cands))


class TestTipping(unittest.TestCase):
    def test_contact_height_is_the_lower_of_half_height_and_half_depth(self):
        wide = box(0, 0, sx=0.3, sy=0.3, height=0.2)
        self.assertAlmostEqual(g.contact_of(wide, np.array([1.0, 0.0]), g.PushSettings(clear_height=1.0).checked())[3], 0.1)
        tall = box(0, 0, sx=0.08, sy=0.08, height=0.4)
        self.assertAlmostEqual(g.contact_of(tall, np.array([1.0, 0.0]), g.PushSettings(clear_height=1.0).checked())[3], 0.04)

    def test_too_tall_and_narrow_would_tip(self):
        self.assertEqual(along(box(0, 0, sx=0.03, sy=0.1, height=0.2), (1, 0)).reason, 'would tip over')

    def test_contact_height_is_measured_from_the_table_not_from_zero(self):   # T1
        s = g.PushSettings(clear_height=1.0).checked()
        t = g.prism_from_box((0, 0, 0.72 + 0.1), (0.3, 0.3, 0.2), 0.0)
        point, _, _, height = g.contact_of(t, np.array([1.0, 0.0]), s)
        self.assertAlmostEqual(point[2], 0.82)
        self.assertAlmostEqual(height, 0.1)
        self.assertAlmostEqual(along(t, (1, 0)).contact[2], 0.82)

    def test_contact_never_above_the_object(self):
        c = along(box(0, 0, height=0.05, sx=0.3, sy=0.3), (1, 0))
        self.assertLess(c.contact[2], 0.05)
        self.assertGreater(c.contact[2], 0.0)

    def test_the_contact_is_raised_until_the_fingers_clear_the_top(self):
        for yaw in (0.0, math.pi):
            c = along(box(0, 0, sx=0.297, sy=0.197, height=0.147, yaw=yaw), (1, 0), clear=True)
            self.assertEqual(c.reason, '')
            self.assertAlmostEqual(c.contact[2], 0.122, places=9)
        t = g.prism_from_box((0, 0, 0.72 + 0.0735), (0.297, 0.197, 0.147), 0.0)   # on a table: 0.12 above it, not above zero
        point, _, _, height = g.contact_of(t, np.array([1.0, 0.0]), g.PushSettings().checked())
        self.assertAlmostEqual(point[2], 0.842, places=9)
        self.assertAlmostEqual(height, 0.122, places=9)
        c = along(box(0, 0, sx=0.297, sy=0.197, height=0.147), (1, 0), clear=True, settings=g.PushSettings(clear_height=0.04))
        self.assertAlmostEqual(c.contact[2], 0.107, places=9)

    def test_a_raised_contact_that_would_tip_the_object_is_refused(self):
        self.assertEqual(g.TOO_TALL, 'would tip over: the gripper has to stand near the top to clear it')
        self.assertIn(g.TOO_TALL, g.REASONS)
        self.assertEqual(along(box(0, 0, sx=0.15, sy=0.297, height=0.147), (1, 0), clear=True).reason, g.TOO_TALL)   # 0.122 > 0.075
        self.assertEqual(along(box(0, 0, sx=0.297, sy=0.197, height=0.147), (0, 1), clear=True).reason, g.TOO_TALL)  # 0.122 > 0.0985
        for sx, reason in ((0.243, g.TOO_TALL), (0.245, '')):   # half the depth decides: 0.1215 / 0.1225 against 0.122
            self.assertEqual(along(box(0, 0, sx=sx, sy=0.2, height=0.147), (1, 0), clear=True).reason, reason)
        self.assertEqual(along(box(0, 0, sx=0.03, sy=0.1, height=0.2), (1, 0), clear=True).reason, 'would tip over')

    def test_a_low_object_keeps_its_contact_height(self):
        for height in (0.03, 0.04, 0.05):
            c = along(box(0, 0, sx=0.2, sy=0.2, height=height), (1, 0), clear=True)
            low = along(box(0, 0, sx=0.2, sy=0.2, height=height), (1, 0))
            self.assertAlmostEqual(c.contact[2], low.contact[2], places=9)
            self.assertEqual(c.reason, low.reason)
        self.assertEqual(along(box(0, 0, sx=0.2, sy=0.2, height=0.05), (1, 0), clear=True).reason, '')

    def test_where_the_raise_starts(self):
        for height, contact in ((0.05, 0.025), (0.06, 0.035), (0.07, 0.045)):
            c = along(box(0, 0, sx=0.2, sy=0.2, height=height), (1, 0), clear=True)
            self.assertAlmostEqual(c.contact[2], contact, places=9)
            self.assertEqual(c.reason, '')

    def test_fixed_numbers_of_the_slant_offset(self):
        s = g.PushSettings().checked()
        for opening, angle, offset in ((0.10, 20.0, 0.020746), (0.02, 20.0, 0.006188), (0.10, 30.0, 0.032909), (0.05, 13.0, 0.007388)):
            c = g.PushCandidate(np.array([1.0, 0.0]), np.zeros(3), np.zeros(3), opening)
            c.terms['face_angle_deg'] = angle
            self.assertAlmostEqual(g.slant_offset(c, s), offset, places=5)

    def test_a_slanted_tall_object_is_raised_too(self):
        for angle, reason in ((20.0, ''), (-20.0, ''), (30.0, ''), (30.5, 'slanted contact side'), (-30.5, 'slanted contact side')):
            c = along(box(0, 0, sx=0.3, sy=0.3, height=0.147, yaw=math.radians(angle)), (1, 0), clear=True)
            self.assertEqual(c.reason, reason, angle)
            self.assertAlmostEqual(c.contact[2], 0.122, places=9)

    def test_the_contact_never_reaches_the_top_edge(self):
        for clear in (0.0, -1.0, 0.001):
            c = along(box(0, 0, sx=0.3, sy=0.3, height=0.1), (1, 0), clear=True, settings=g.PushSettings(clear_height=clear))
            self.assertAlmostEqual(c.contact[2], 0.09, places=9)

    def test_the_tool_stands_back_on_a_slanted_side(self):
        s = g.PushSettings().checked()
        t = box(0, 0, sx=0.3, sy=0.3, height=0.06, yaw=math.radians(20.0))
        c = along(t, (1, 0), clear=True)
        self.assertEqual(c.reason, '')
        self.assertAlmostEqual(c.terms['face_angle_deg'], 20.0, places=6)
        offset = (c.opening / 2.0 + 0.007) * math.tan(math.radians(20.0))
        self.assertAlmostEqual(g.slant_offset(c, s), offset, places=9)
        for rect, ahead in ((g.finger_column(c, s), 0.0), (g.finger_sweep(c, s), c.distance)):
            x = rect[:, 0]   # the push goes along x
            self.assertAlmostEqual(x.min(), c.contact[0] - 0.07 - offset, places=9)
            self.assertAlmostEqual(x.max(), c.contact[0] + ahead, places=9)
        straight = along(box(0, 0, sx=0.3, sy=0.3, height=0.06), (1, 0), clear=True)
        self.assertAlmostEqual(g.slant_offset(straight, s), 0.0, places=9)
        self.assertEqual(g.slant_offset(g.PushCandidate(c.direction, c.contact, c.approach, 0.08), s), 0.0)

    def test_too_flat(self):
        self.assertEqual(along(box(0, 0, height=0.02), (1, 0)).reason, 'too flat to push')


class TestUnknownSpace(unittest.TestCase):
    """the target's shadow as seen from the observer is unknown, not free"""
    VIEW = (0.0, -1.2)

    def test_shadow_lies_behind_the_target(self):
        t = box(0, 0, sx=0.2, sy=0.2)
        sh = g.shadow_polygon(t, self.VIEW, g.PushSettings())
        self.assertGreater(sh[:, 1].min(), 0.1)
        self.assertAlmostEqual(sh[:, 1].max() - sh[:, 1].min(), 0.4, places=6)
        self.assertGreater(sh[:, 0].max() - sh[:, 0].min(), 0.2)   # it widens with the distance
        self.assertIsNone(g.shadow_polygon(t, None, g.PushSettings()))
        self.assertIsNone(g.shadow_polygon(t, (0.0, 0.0), g.PushSettings()))

    def test_pushing_into_the_shadow_is_refused_and_sideways_is_not(self):
        t = box(0, 0, sx=0.2, sy=0.2)
        self.assertEqual(along(t, (0, 1), view=self.VIEW, distance=0.2).reason, 'unknown space')
        for d in ((1, 0), (-1, 0)):
            self.assertTrue(along(t, d, view=self.VIEW, distance=0.2).feasible)
        c = best(t, view=self.VIEW, purpose='reveal')
        self.assertGreater(abs(c.direction[0]), 0.99)

    def test_grown_is_the_footprint_plus_the_radius(self):   # T3
        f = box(0, 0, sx=0.2, sy=0.2).footprint
        np.testing.assert_allclose(g.grown(f, 0.02).max(axis=0), [0.12, 0.12], atol=1e-9)
        np.testing.assert_allclose(g.grown(f, 0.02).min(axis=0), [-0.12, -0.12], atol=1e-9)

    def test_the_shadow_test_counts_the_pose_error_of_the_footprint(self):   # T3
        t = box(0, 0, sx=0.2, sy=0.2)
        s = g.PushSettings().checked()
        # a shadow edge 3 cm behind the target: pushed straight into it the grown footprint (2 cm) has 1 cm left, the bare one 3 cm
        shadow = g.box_footprint((0.0, 0.33), (1.0, 0.4), 0.0)
        c = g.evaluate(scene(t, view=self.VIEW), np.array([0.0, 1.0]), s, 0.2, 'reposition', None, np.zeros((0, 2)), shadow)
        self.assertLessEqual(c.free_distance, 0.0101)
        self.assertGreater(g.shadow_free_distance(t.footprint, np.array([0.0, 1.0]), shadow, 0.2), 0.02)

    def test_a_thin_piece_of_shadow_on_the_way_is_not_stepped_over(self):   # T4
        t = box(0, 0, sx=0.02, sy=0.02)
        thin = g.box_footprint((0.0, 0.06), (0.4, 0.02), 0.0)   # 2 cm deep, crossed between 0.04 and 0.08
        free = g.shadow_free_distance(t.footprint, np.array([0.0, 1.0]), thin, 0.25)
        self.assertLessEqual(free, 0.0401)
        self.assertGreater(free, 0.03)

    def test_unknown_space_can_be_allowed(self):
        s = g.PushSettings(allow_unknown_space=True)
        self.assertTrue(along(box(0, 0, sx=0.2, sy=0.2), (0, 1), settings=s, view=self.VIEW, distance=0.2).feasible)

    def test_pusher_never_comes_down_in_the_shadow(self):
        t = box(0, 0, sx=0.2, sy=0.2)
        self.assertEqual(along(t, (0, -1), view=self.VIEW, distance=0.2).reason, 'unknown space')   # the pusher would stand behind

    def test_no_view_no_shadow(self):
        self.assertTrue(along(box(0, 0, sx=0.2, sy=0.2), (0, 1), distance=0.2).feasible)


class TestScoreAndContact(unittest.TestCase):
    def test_contact_point_and_approach(self):
        t = box(0.2, 0.1, sx=0.2, sy=0.1)
        c = along(t, (1, 0), distance=0.1)
        np.testing.assert_allclose(c.contact[:2], [0.1, 0.1], atol=1e-9)
        np.testing.assert_allclose(c.approach[:2], [0.1 - 0.04, 0.1], atol=1e-9)
        np.testing.assert_allclose(c.end - c.contact, [0.1, 0.0, 0.0], atol=1e-9)

    def test_opening_follows_the_target_width_and_is_capped(self):
        self.assertAlmostEqual(along(box(0, 0, sx=0.2, sy=0.05), (1, 0)).opening, 0.04)
        self.assertAlmostEqual(along(box(0, 0, sx=0.2, sy=0.5), (1, 0)).opening, 0.10)

    def test_a_slanted_side_is_rejected(self):
        c = [c for c in cp(scene(box(0, 0)), g.PushSettings()) if c.terms.get('face_angle_deg', 0) > 30.5]
        self.assertTrue(c and all(x.reason == 'slanted contact side' for x in c))

    def test_the_normals_of_the_sides_are_tried(self):
        out = g.directions(g.PushSettings(), None, box(0, 0, yaw=0.3))
        self.assertTrue(any(d @ [math.cos(0.3), math.sin(0.3)] > 0.99999 for d in out))
        self.assertGreater(len(out), 16)
        self.assertEqual(len(g.directions(g.PushSettings())), 16)

    def test_reveal_adds_the_directions_across_the_view(self):
        t = box(0, 0)
        for view in ((0.37, -1.2), (-1.0, 0.8)):
            out = g.directions(g.PushSettings(), None, t, view)
            sight = np.asarray(t.center) - view
            sight = sight / np.linalg.norm(sight)
            self.assertTrue(any(abs(d @ sight) < 1e-6 for d in out), view)
        self.assertEqual(len(g.directions(g.PushSettings())), 16)

    def test_a_hint_is_added_as_one_more_direction(self):
        h = np.array([math.cos(0.3), math.sin(0.3)])
        self.assertEqual(len(g.directions(g.PushSettings(), h)), 17)
        self.assertEqual(len(g.directions(g.PushSettings(), (1.0, 0.0))), 16)
        self.assertEqual(len(g.directions(g.PushSettings(), (0.0, 0.0))), 16)

    def test_wanted_distance(self):
        t = box(0, 0, sx=0.3, sy=0.2)
        s = g.PushSettings()
        self.assertEqual(g.wanted_distance(t, s, 0.07, 'reveal', None, (0.0, -1.0)), 0.07)
        self.assertAlmostEqual(g.wanted_distance(t, s, None, 'reveal', None, (0.0, -1.0)), 0.33)
        self.assertAlmostEqual(g.wanted_distance(t, s, None, 'reposition', None, (0.0, -1.0)), s.default_distance)
        self.assertAlmostEqual(g.wanted_distance(t, s, None, 'reveal', None, None), s.default_distance)

    def test_reach_ranks_and_rejects(self):
        table = np.array([[-2, -2], [2, -2], [2, 2], [-2, 2]], dtype=float)
        left = lambda c: 0.9 if c.direction[0] < -0.1 else 0.1
        self.assertLess(best(box(0, 0), table=table, reach=left).direction[0], 0.0)
        for value in (0.0, None, math.nan, -1.0):
            cands = cp(scene(box(0, 0), table=table), None, None, 'reposition', None, lambda c: value)
            self.assertTrue(all(c.reason for c in cands), value)
            self.assertTrue(any(c.reason == 'out of reach' for c in cands))

    def test_reach_gets_the_candidate_with_its_push(self):
        calls = []
        table = np.array([[-2, -2], [2, -2], [2, 2], [-2, 2]], dtype=float)
        cp(scene(box(0, 0), table=table), None, 0.1, 'reposition', None, lambda c: calls.append(c) or 0.5)
        self.assertGreater(len(calls), 10)
        for c in calls:
            self.assertAlmostEqual(c.distance, 0.1, places=6)
            self.assertIn('face_angle_deg', c.terms)
            self.assertAlmostEqual(float(np.linalg.norm(c.end - c.contact)), 0.1, places=6)

    def test_score_is_the_weighted_sum(self):
        c = along(box(0, 0), (1, 0), settings=g.PushSettings(), distance=0.1, reach=lambda c: 0.8)
        self.assertAlmostEqual(c.score, 0.4 * 0.5 + 0.3 * 0.8 + 0.2 * 1.0 + 0.1 * 1.0)

    def test_feasible_first_then_by_score(self):
        cands = cp(scene(box(0, 0), [box(0.3, 0.0)]))
        self.assertEqual([c.feasible for c in cands], sorted([c.feasible for c in cands], reverse=True))
        scores = [c.score for c in cands if c.feasible]
        self.assertEqual(scores, sorted(scores, reverse=True))


class TestResult(unittest.TestCase):
    def test_displacement(self):
        along, side, total = g.displacement((0, 0), (0.1, 0.02), (2.0, 0.0))
        self.assertAlmostEqual(along, 0.1)
        self.assertAlmostEqual(side, 0.02)
        self.assertAlmostEqual(total, math.hypot(0.1, 0.02))
        self.assertLess(g.displacement((0, 0), (-0.1, 0.0), (1, 0))[0], 0)

    def test_merged_prism(self):
        m = g.merged_prism([box(0, 0, height=0.1), box(0.3, 0, height=0.3)])
        self.assertAlmostEqual(m.top, 0.3)
        self.assertAlmostEqual(float(m.footprint[:, 0].max()), 0.35)


class TestFirstFailureWins(unittest.TestCase):
    '''each case fails two rules: the first one names the reason'''

    def test_table_edge_before_too_flat(self):
        t = box(0.5, 0, sx=0.1, sy=0.1, height=0.02)           # flat AND at the table edge pushing outwards
        self.assertEqual(along(t, (1, 0)).reason, 'table edge')

    def test_blocked_before_too_flat(self):
        t = box(0, 0, height=0.02)
        wall = box(0.12, 0, sx=0.03, sy=0.5)
        self.assertEqual(along(t, (1, 0), [wall]).reason, 'blocked by an object')

    def test_too_flat_before_tip_over(self):
        self.assertEqual(along(box(0, 0, sx=0.1, sy=0.1, height=0.02), (1, 0)).reason, 'too flat to push')

    def test_tip_over_before_too_tall_and_slant(self):
        t = box(0, 0, sx=0.03, sy=0.03, height=0.03, yaw=math.radians(45))   # shallow AND slanted
        self.assertEqual(along(t, (1, 0)).reason, 'would tip over')

    def test_too_tall_before_slant(self):
        t = box(0, 0, sx=0.1, sy=0.2, height=0.147, yaw=math.radians(35))   # face angle 35 deg > 30 too
        c = along(t, (1, 0), clear=True)
        self.assertGreater(c.terms['face_angle_deg'], 30.0)
        self.assertEqual(c.reason, g.TOO_TALL)

    def test_slant_before_contact_side_blocked(self):
        t = box(0, 0, sx=0.3, sy=0.3, height=0.147, yaw=math.radians(40))
        behind = box(-0.2, 0, sx=0.1, sy=0.3)
        self.assertEqual(along(t, (1, 0), [behind], clear=True).reason, 'slanted contact side')

    def test_contact_side_blocked_before_unknown_space(self):
        t = box(0, 0, sx=0.2, sy=0.2)
        def reason(obstacles):   # pushed towards the observer: the finger column stands in the shadow behind the target
            sc = g.PushScene(t, TABLE, obstacles, None, (1.2, 0.0))
            cs = g.candidate_pushes(sc, dataclasses.replace(g.PushSettings(), clear_height=1.0), 0.2, 'reposition', None, None)
            return [c for c in cs if c.direction @ np.array([1.0, 0.0]) > 0.999][0].reason
        self.assertEqual(reason([]), 'unknown space')
        self.assertEqual(reason([box(-0.12, 0, sx=0.03, sy=0.03)]), 'contact side blocked')

    def test_unknown_space_before_out_of_reach(self):
        sc = g.PushScene(box(0, 0, sx=0.2, sy=0.2), TABLE, [], None, (1.2, 0.0))
        for reach in (lambda c: None, lambda c: 0.0):
            cs = g.candidate_pushes(sc, dataclasses.replace(g.PushSettings(), clear_height=1.0), 0.2, 'reposition', None, reach)
            self.assertEqual([c for c in cs if c.direction @ np.array([1.0, 0.0]) > 0.999][0].reason, 'unknown space')


if __name__ == '__main__':
    unittest.main()
