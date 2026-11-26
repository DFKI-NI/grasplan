#!/usr/bin/env python3

'''
Geometry of pushing an object aside: pure numpy, no ROS. One frame with z up (the planning frame); the table is a
horizontal convex polygon, objects are vertical prisms (a convex 2-D footprint between a bottom and a top height), other
obstacles may also be points (octomap leaves).

  points -> fit_plane / points_above / cluster_points -> Prism      (for a cloud; the scene's boxes do not need it)
  candidate_pushes(scene) -> PushCandidates, feasible ones first, best first, each with its score or reject reason

A push is a straight line of `distance` along `direction` (unit, in the table plane) from `approach` (the tool stands
`standoff` behind the contact point) to the contact point and on. The table edge is a hard rule no setting reaches: a circle
around the object's footprint centre with the radius that contains every turn of it, plus the pose error, stays inside the
table polygon shrunk by the edge margin (never below EDGE_MARGIN_FLOOR) for every step of the push. A target that stands
nearer to an edge than that may only be pushed in directions that increase its distance to every such edge.
Space behind the target as seen from the observer (its shadow) is unknown, not free.
'''

import math
from dataclasses import dataclass, field

import numpy as np

# hard limits: no setting, goal field or option reaches below / above them
EDGE_MARGIN_FLOOR = 0.04    # m, the object keeps at least this much from the table edge
MAX_PUSH_DISTANCE = 0.30    # m, longest push
POSE_ERROR_FLOOR = 0.02     # m, the measured footprint may be off by this much
TOO_TALL = 'would tip over: the gripper has to stand near the top to clear it'
CLEAR_HEIGHT_MAX = 0.03     # m, how far above the TCP the lowest thicker part of the gripper is at the opening where it is lowest
CLEAR_HEIGHT_FLOOR = 0.01   # m, the contact is always at least this far below the top of the object
REASONS = ('table edge', 'blocked by an object', 'unknown space', 'contact side blocked', 'slanted contact side',
           'too flat to push', 'would tip over', TOO_TALL, 'requested distance too short', 'out of reach')


# ---------------------------------------------------------------- 2-D helpers

def convex_hull(points):
    '''counter-clockwise hull (N, 2) of 2-D points (monotone chain), fewer points when they are collinear'''
    pts = np.unique(np.asarray(points, dtype=float).reshape(-1, 2), axis=0)
    if len(pts) < 3:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and _turn(out[-2], out[-1], p) <= 1e-12:
                out.pop()
            out.append(p)
        return out
    lower, upper = half(pts), half(pts[::-1])
    return np.array(lower[:-1] + upper[:-1])


def _turn(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def polygon_area(poly):
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def polygon_centroid(poly):
    a = polygon_area(poly)
    if abs(a) < 1e-12:
        return poly.mean(axis=0)
    c = np.roll(poly, -1, axis=0)
    cross = poly[:, 0] * c[:, 1] - c[:, 0] * poly[:, 1]
    return ((poly + c) * cross[:, None]).sum(axis=0) / (6.0 * a)


def half_planes(poly):
    '''(normals (N, 2) outward unit, offsets (N,)) of a counter-clockwise convex polygon: inside is n.p <= c'''
    e = np.roll(poly, -1, axis=0) - poly
    n = np.stack([e[:, 1], -e[:, 0]], axis=1)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return n, np.einsum('ij,ij->i', n, poly)


def polygon_distance(a, b):
    '''smallest distance between two convex polygons, 0 when they touch or overlap (separating axis over both edge sets,
    exact distance from the closest vertex-edge pair when apart)'''
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    if _overlap(a, b):
        return 0.0
    return min(_vertices_to_edges(a, b), _vertices_to_edges(b, a))


def _overlap(a, b):
    for poly in (a, b):
        if len(poly) < 3:
            continue
        n, _ = half_planes(poly)
        for axis in n:
            pa, pb = a @ axis, b @ axis
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def _vertices_to_edges(a, b):
    p0, p1 = b, np.roll(b, -1, axis=0)
    d = p1 - p0
    length2 = np.maximum((d ** 2).sum(axis=1), 1e-12)
    best = math.inf
    for v in a:
        t = np.clip(((v - p0) * d).sum(axis=1) / length2, 0.0, 1.0)
        best = min(best, float(np.sqrt((((p0 + t[:, None] * d) - v) ** 2).sum(axis=1)).min()))
    return best


def min_area_box(points):
    '''(center (2,), size (2,), yaw) of the smallest rectangle around 2-D points; size[0] >= size[1], yaw of its long axis in
    (-pi/2, pi/2]'''
    hull = convex_hull(points)
    if len(hull) < 3:
        c = hull.mean(axis=0)
        d = hull[-1] - hull[0] if len(hull) == 2 else np.zeros(2)
        return c, np.array([np.linalg.norm(d), 0.0]), float(math.atan2(d[1], d[0])) if np.linalg.norm(d) else 0.0
    best = None
    for e in np.roll(hull, -1, axis=0) - hull:
        if np.linalg.norm(e) < 1e-9:
            continue
        yaw = math.atan2(e[1], e[0])
        u, v = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
        pu, pv = hull @ u, hull @ v
        size = np.array([pu.max() - pu.min(), pv.max() - pv.min()])
        area = size[0] * size[1]
        if best is None or area < best[0] - 1e-12:
            best = (area, (pu.max() + pu.min()) / 2 * u + (pv.max() + pv.min()) / 2 * v, size, yaw)
    _, c, size, yaw = best
    if size[1] > size[0]:
        size, yaw = size[::-1].copy(), yaw + math.pi / 2
    return c, size, (yaw + math.pi / 2) % math.pi - math.pi / 2


def box_footprint(center, size, yaw):
    '''counter-clockwise corners of a rectangle'''
    u, v = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
    c, hx, hy = np.asarray(center, dtype=float), size[0] / 2.0, size[1] / 2.0
    return np.array([c - hx * u - hy * v, c + hx * u - hy * v, c + hx * u + hy * v, c - hx * u + hy * v])


# ---------------------------------------------------------------- objects and the table

@dataclass
class Prism:
    '''an object on the table: convex footprint (N, 2) counter-clockwise, bottom and top height, optional name'''
    footprint: np.ndarray
    bottom: float
    top: float
    name: str = ''

    @property
    def center(self):
        return polygon_centroid(self.footprint)

    @property
    def height(self):
        return self.top - self.bottom


def prism_from_box(center, size, yaw, name=''):
    '''a Prism from an oriented box: center (x, y, z), size (x, y, z) and yaw'''
    return Prism(box_footprint(center[:2], size[:2], yaw), center[2] - size[2] / 2.0, center[2] + size[2] / 2.0, name)


def prism_from_points(points, name=''):
    '''a Prism around a cluster of 3-D points (convex hull of their footprint); None for fewer than 3 distinct points'''
    points = np.asarray(points, dtype=float)
    hull = convex_hull(points[:, :2])
    if len(hull) < 3:
        return None
    return Prism(hull, float(points[:, 2].min()), float(points[:, 2].max()), name)


def merged_prism(prisms, name=''):
    '''one Prism around several'''
    pts = np.vstack([p.footprint for p in prisms])
    return Prism(convex_hull(pts), min(p.bottom for p in prisms), max(p.top for p in prisms), name)


def fit_plane(points, iterations=200, threshold=0.01, seed=0, up_min=0.95):
    '''
    the dominant horizontal plane of 3-D points: (normal with nz > 0, offset d with n.p = d, inlier mask) by RANSAC and a
    least-squares fit on the inliers; None when no plane tilted less than acos(up_min) has at least 10 % of the points
    '''
    points = np.asarray(points, dtype=float)
    if len(points) < 10:
        return None
    rng, best = np.random.RandomState(seed), None
    for _ in range(iterations):
        p0, p1, p2 = points[rng.choice(len(points), 3, replace=False)]
        n = np.cross(p1 - p0, p2 - p0)
        length = np.linalg.norm(n)
        if length < 1e-9:
            continue
        n = n / length * (1.0 if n[2] >= 0 else -1.0)
        if n[2] < up_min:
            continue
        mask = np.abs(points @ n - n @ p0) < threshold
        if best is None or mask.sum() > best.sum():
            best = mask
    if best is None or best.sum() < 0.1 * len(points):
        return None
    c = points[best].mean(axis=0)
    n = np.linalg.svd(points[best] - c, full_matrices=False)[2][2]
    n = n if n[2] >= 0 else -n
    mask = np.abs(points @ n - n @ c) < threshold
    return n, float(n @ c), mask


def table_polygon(points, seed, radius=0.05, min_points=50):
    '''the convex hull (counter-clockwise) of the plane inliers of the one table piece around `seed` (x, y): the inliers are
    split into connected pieces first, so two tables with a gap between them never become one table across the gap and
    single stray points are dropped; None without a piece within 2 x radius of the seed'''
    points = np.asarray(points, dtype=float)
    seed = np.asarray(seed, dtype=float)[:2]
    flat = np.column_stack([points[:, :2], np.zeros(len(points))])
    for piece in cluster_points(flat, radius=radius, min_points=min_points):
        if np.min(np.linalg.norm(piece[:, :2] - seed, axis=1)) < 2 * radius:
            return convex_hull(piece[:, :2])
    return None


def shrink_polygon(poly, margin):
    '''convex polygon with every edge moved inwards; None when nothing is left'''
    poly = np.asarray(poly, dtype=float)
    if margin <= 0:
        return poly
    n, c = half_planes(poly)
    big = [np.array(p) for p in poly]
    for nk, ck in zip(n, c - margin):
        big = _clip(big, nk, ck)
        if len(big) < 3:
            return None
    return convex_hull(np.array(big))


def _clip(poly, n, c):
    out = []
    for k, p in enumerate(poly):
        q = poly[(k + 1) % len(poly)]
        ip, iq = n @ p <= c + 1e-12, n @ q <= c + 1e-12
        if ip:
            out.append(p)
        if ip != iq:
            t = (c - n @ p) / (n @ (q - p))
            out.append(p + t * (q - p))
    return out


def points_above(points, plane, low=0.01, high=0.6):
    '''the points between low and high above a fit_plane() plane'''
    n, d = plane[0], plane[1]
    h = np.asarray(points) @ n - d
    return np.asarray(points)[(h > low) & (h < high)]


def cluster_points(points, radius=0.02, min_points=30):
    '''connected clusters of 3-D points (voxel grid of `radius`, 26-neighbourhood) with at least min_points, largest first'''
    points = np.asarray(points, dtype=float)
    if not len(points):
        return []
    keys = np.floor(points / radius).astype(np.int64)
    cells = {}
    for i, k in enumerate(map(tuple, keys)):
        cells.setdefault(k, []).append(i)
    offsets = [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)]
    seen, clusters = set(), []
    for start in cells:
        if start in seen:
            continue
        seen.add(start)
        stack, members = [start], []
        while stack:
            k = stack.pop()
            members.extend(cells[k])
            for o in offsets:
                q = (k[0] + o[0], k[1] + o[1], k[2] + o[2])
                if q in cells and q not in seen:
                    seen.add(q)
                    stack.append(q)
        if len(members) >= min_points:
            clusters.append(points[members])
    return sorted(clusters, key=len, reverse=True)


# ---------------------------------------------------------------- the field

def phobic_field(point, sources):
    '''F(p) = sum over obstacle points q of (p - q) / |p - q|^3: points away from everything around `point` (2,); zero without
    sources; a source nearer than 0.02 m counts as 0.02 m away'''
    sources = np.asarray(sources, dtype=float).reshape(-1, 2)
    if not len(sources):
        return np.zeros(2)
    away = np.asarray(point, dtype=float)[:2] - sources
    distance = np.maximum(np.linalg.norm(away, axis=1), 0.02)
    return (away / distance[:, None] ** 3).sum(axis=0)


def edge_sources(polygon, spacing=0.05):
    '''points along the edges of the table polygon, as sources of the field (the table boundary repels, too)'''
    out = []
    for p, q in zip(polygon, np.roll(polygon, -1, axis=0)):
        n = max(1, int(np.linalg.norm(q - p) / spacing))
        out += [p + (q - p) * k / n for k in range(n)]
    return np.array(out)


def footprint_sources(prism, spacing=0.03):
    '''points along the outline of an object, as sources of the field'''
    return edge_sources(prism.footprint, spacing)


def field_grid(table, sources, step=0.05):
    '''the field on a grid over the table, for the RViz arrows: (points (N, 2), vectors (N, 2))'''
    table = np.asarray(table, dtype=float)
    lo, hi = table.min(axis=0), table.max(axis=0)
    n, c = half_planes(table)
    pts = np.array([(x, y) for x in np.arange(lo[0], hi[0] + 1e-9, step) for y in np.arange(lo[1], hi[1] + 1e-9, step)])
    pts = pts[(pts @ n.T <= c + 1e-9).all(axis=1)]
    return pts, np.array([phobic_field(p, sources) for p in pts])


# ---------------------------------------------------------------- the push

@dataclass
class PushSettings:
    edge_margin: float = 0.05         # hard rule: at least this far inside the table (a smaller value is raised to the floor)
    pose_error: float = 0.02          # m, added to the circle around the footprint
    obstacle_clearance: float = 0.03  # m, free space around the circle
    direction_count: int = 16
    min_distance: float = 0.05
    max_distance: float = 0.25        # capped at MAX_PUSH_DISTANCE
    default_distance: float = 0.10    # when the caller gives none and the purpose is not 'reveal'
    reveal_extra: float = 0.03        # 'reveal': target width across the view ray + this
    standoff: float = 0.04            # m, the tool stands behind the contact point before the push
    max_opening: float = 0.10         # m, finger opening
    opening_ratio: float = 0.8        # of the target width across the direction
    pad_thickness: float = 0.02       # m, each finger outside the opening
    finger_depth: float = 0.03        # m, the fingers behind the contact line
    tip_thickness: float = 0.007      # m, a fingertip along the closing axis
    min_target_height: float = 0.03
    contact_low: float = 0.02         # m, lowest contact height above the table; a contact that must be lower 'would tip over'
    clear_height: float = 0.025       # m above the TCP, at every opening only fingertips down to there: the object's top stays below it
    max_face_angle_deg: float = 30.0  # push direction against the pushed side's normal, else the object turns
    shadow_depth: float = 0.40
    shadow_gap: float = 0.01          # the shadow starts this far (plus the pose error) behind the target
    allow_side_collisions: bool = False   # not supported: refused
    allow_unknown_space: bool = False
    weights: tuple = (0.4, 0.3, 0.2, 0.1)   # field, reach, length, purpose

    def checked(self):
        '''the settings with the hard limits applied; ValueError for values that mean nothing'''
        numbers = [v for k, v in self.__dict__.items() if isinstance(v, (int, float)) and not isinstance(v, bool)] + list(self.weights)
        if not np.isfinite(np.array(numbers, dtype=float)).all():
            raise ValueError('push settings must be finite numbers')
        if self.allow_side_collisions:
            raise ValueError('pushing objects beside the path along is not supported yet')
        out = PushSettings(**self.__dict__)
        out.edge_margin = max(self.edge_margin, EDGE_MARGIN_FLOOR)
        out.pose_error = max(self.pose_error, POSE_ERROR_FLOOR)
        out.obstacle_clearance = max(self.obstacle_clearance, 0.0)
        out.max_distance = min(self.max_distance, MAX_PUSH_DISTANCE)
        out.min_distance = max(self.min_distance, 0.0)
        out.clear_height = max(self.clear_height, CLEAR_HEIGHT_FLOOR)
        return out


def valid_table(polygon, min_side=0.2):
    '''whether a table polygon can be used: at least 3 corners, counter-clockwise, convex enough to have an inside, both
    sides of its bounding box at least min_side'''
    if polygon is None:
        return False
    poly = np.asarray(polygon, dtype=float)
    if poly.ndim != 2 or poly.shape[1] != 2 or len(poly) < 3 or not np.isfinite(poly).all():
        return False
    return bool(polygon_area(poly) > 0 and (poly.max(axis=0) - poly.min(axis=0) >= min_side).all())


def footprint_circle(footprint):
    '''(centre (2,), radius): the circle that contains the footprint however it turns about its centre'''
    c = polygon_centroid(np.asarray(footprint, dtype=float))
    return c, float(np.linalg.norm(np.asarray(footprint, dtype=float) - c, axis=1).max())


def edge_radius(target):
    '''the radius of the circle the table edge rule uses: every turn of the footprint, and for a slender target (higher than
    twice its smallest footprint width) also its height, which it would reach if it fell over'''
    _, radius = footprint_circle(target.footprint)
    _, size, _ = min_area_box(target.footprint)
    return max(radius, target.height) if target.height > 2.0 * size[1] else radius


def _unit(direction):
    d = np.asarray(direction, dtype=float)[:2]
    length = np.linalg.norm(d) if np.isfinite(d).all() else 0.0
    return d / length if length > 1e-9 else None


def edge_free_distance(center, radius, direction, table, margin):
    '''how far a circle (radius) around center can move along direction with every point inside the table minus margin. An
    edge the circle is already over only lets it move in directions that clearly increase the distance (0 otherwise).
    Unknown table, direction or number: 0'''
    d = _unit(direction)
    if d is None or not valid_table(table) or not np.isfinite([radius, margin]).all() or not np.isfinite(center).all():
        return 0.0
    n, c = half_planes(np.asarray(table, dtype=float))
    slack, speed = c - margin - n @ np.asarray(center, dtype=float)[:2] - radius, n @ d
    best = math.inf
    for k, v in zip(slack, speed):
        if k < -1e-9:
            if v > -0.1:   # not clearly inward: at least 6 degrees
                return 0.0
        elif v > 1e-9:
            best = min(best, k / v)
    return max(0.0, best) if math.isfinite(best) else 10.0   # no edge in this direction: no limit


def edge_stop(prism, direction, table, settings):
    '''during a push, with the object (Prism) as measured now: how much further the object may move along direction (m), 0 = stop.
    Never more than what the table edge rule leaves, whatever the settings'''
    s = settings.checked()
    if not isinstance(prism, Prism):   # without its height the rule would be weaker
        return 0.0
    c, _ = footprint_circle(prism.footprint)
    return edge_free_distance(c, edge_radius(prism) + s.pose_error, direction, table, s.edge_margin)


def inside_margin(footprint, table, settings):
    '''whether a footprint lies completely inside the table minus the edge margin (the check after a push)'''
    s = settings.checked()
    if not valid_table(table):
        return False
    n, c = half_planes(np.asarray(table, dtype=float))
    return bool((c - s.edge_margin - (np.asarray(footprint, dtype=float) @ n.T).max(axis=0) >= -1e-9).all())


def shadow_polygon(target, view, settings):
    '''the table area behind the target as seen from view (x, y): unknown space, a convex polygon from just behind the target
    to shadow_depth, between the two tangent rays; None without a view or when the view is inside the target'''
    if view is None:
        return None
    s = settings.checked()
    view = np.asarray(view, dtype=float)[:2]
    f = target.footprint
    rays = f - view
    dist = np.linalg.norm(rays, axis=1)
    if (dist < 1e-6).any() or _inside(f, view):
        return None
    sight = _unit(target.center - view)
    angle = np.arctan2(np.array([_cross2(sight, r) for r in rays]), rays @ sight)
    lo, hi = angle.min(), angle.max()
    near = float((f @ sight).max() - view @ sight) + s.pose_error + s.shadow_gap
    far = near + s.shadow_depth
    left, right = _turned(sight, hi), _turned(sight, lo)
    corner = lambda direction, depth: view + direction * (depth / max(direction @ sight, 1e-3))
    return convex_hull([corner(left, near), corner(right, near), corner(right, far), corner(left, far)])


def _turned(v, angle):
    return np.array([math.cos(angle) * v[0] - math.sin(angle) * v[1], math.sin(angle) * v[0] + math.cos(angle) * v[1]])


def _inside(poly, p):
    n, c = half_planes(poly)
    return bool((n @ p <= c + 1e-9).all())


def _cross2(a, b):
    return a[0] * b[1] - a[1] * b[0]


@dataclass
class PushScene:
    '''what a push is planned in. obstacles: Prisms (known objects on the table, without the target); points: (N, 2) more
    occupied points (octomap leaves); unknown_objects: True when something could not be turned into a footprint'''
    target: Prism
    table: np.ndarray
    obstacles: list = field(default_factory=list)
    points: np.ndarray = None
    view: tuple = None
    unknown_objects: bool = False

    def obstacle_points(self):
        out = [footprint_sources(o) for o in self.obstacles]
        if self.points is not None and len(self.points):
            out.append(np.asarray(self.points, dtype=float).reshape(-1, 2))
        return np.vstack(out) if out else np.zeros((0, 2))


@dataclass
class PushCandidate:
    direction: np.ndarray                # unit (2,)
    contact: np.ndarray                  # (3,) on the object's side
    approach: np.ndarray                 # (3,) the tool's place before the push, standoff behind the contact
    opening: float                       # finger opening, m
    distance: float = 0.0                # m, the push after the contact
    free_distance: float = 0.0           # m, L_free: until an object or unknown space
    edge_distance: float = 0.0           # m, L_edge: until the table edge rule
    score: float = 0.0
    reason: str = ''                     # why it is rejected, '' = feasible
    terms: dict = field(default_factory=dict)

    @property
    def feasible(self):
        return not self.reason

    @property
    def end(self):
        return self.contact + np.array([self.direction[0], self.direction[1], 0.0]) * self.distance


def contact_of(target, direction, settings):
    '''(point (3,), angle between the push direction and the inward normal of the side, width of the target across the
    direction, contact height above the bottom): the point where the line through the footprint's centre against the direction leaves it'''
    s = settings
    n, c = half_planes(target.footprint)
    center, back = target.center, -np.asarray(direction, dtype=float)
    hits = [((ck - nk @ center) / (nk @ back), k) for k, (nk, ck) in enumerate(zip(n, c)) if nk @ back > 1e-9]
    t, k = min(hits)
    xy = center + back * t
    side = np.array([-direction[1], direction[0]])
    width = float((target.footprint @ side).max() - (target.footprint @ side).min())
    h = target.height
    # a low contact: pushing a narrow object higher than half its depth along the push would tip it over
    depth = float((target.footprint @ direction).max() - (target.footprint @ direction).min())
    # and not so low that the gripper's parts above the fingertips, which are thicker, stand beside the object and touch it first
    z = target.bottom + max(min(h / 2.0, depth / 2.0, h - 0.01), h - s.clear_height)
    return np.array([xy[0], xy[1], z]), float(math.acos(max(-1.0, min(1.0, float(-n[k] @ direction))))), width, z - target.bottom


def free_distance(center, radius, direction, points, limit):
    '''how far the circle can move along direction before a point of `points` enters it, at most limit; points that are
    already inside the circle only stop it when they lie ahead'''
    if not len(points):
        return limit
    rel = np.asarray(points, dtype=float) - center
    along, lat = rel @ direction, np.abs(rel @ np.array([-direction[1], direction[0]]))
    ahead = (along > 0) & (lat < radius)
    if not ahead.any():
        return limit
    reach = along[ahead] - np.sqrt(np.maximum(radius ** 2 - lat[ahead] ** 2, 0.0))
    return max(0.0, min(limit, float(reach.min())))


def grown(footprint, r):
    '''the convex footprint grown by r on every side (a 16-sided circle)'''
    f = np.asarray(footprint, dtype=float)
    angles = np.arange(16) * 2 * math.pi / 16
    ring = np.stack([np.cos(angles), np.sin(angles)], axis=1) * r
    return convex_hull((f[:, None, :] + ring[None, :, :]).reshape(-1, 2))


def shadow_free_distance(footprint, direction, shadow, limit, step=0.005):
    '''how far the footprint moves along direction before it enters the unknown space behind the target'''
    if shadow is None:
        return limit
    t = step
    while t <= limit + 1e-9:
        if _overlap(np.asarray(footprint) + direction * t, shadow):
            return max(0.0, t - step)
        t += step
    return limit


def _rect(center, direction, back, forward, half_width):
    '''rectangle around center: `back` behind, `forward` ahead along direction, half_width to each side'''
    d = np.asarray(direction)
    mid = center + d * (forward - back) / 2.0
    return box_footprint(mid, (back + forward, 2 * half_width), math.atan2(d[1], d[0]))


def finger_sweep(candidate, settings):
    '''the rectangle the fingers cover from the approach to the end of the push, with the clearance on its sides'''
    s = settings
    half = candidate.opening / 2.0 + s.pad_thickness + s.obstacle_clearance
    return _rect(candidate.contact[:2], candidate.direction, s.standoff + s.finger_depth + slant_offset(candidate, s), candidate.distance, half)


def slant_offset(candidate, settings):
    '''m the TCP stays back more on a side the push meets at an angle, so that the fingertip that reaches it first only touches'''
    angle = math.radians(candidate.terms.get('face_angle_deg', 0.0))
    return (candidate.opening / 2.0 + settings.tip_thickness) * math.tan(angle)


def finger_column(candidate, settings):
    '''the rectangle the fingers stand in before the push (where they come down)'''
    s = settings
    half = candidate.opening / 2.0 + s.pad_thickness + s.obstacle_clearance
    return _rect(candidate.contact[:2], candidate.direction, s.standoff + s.finger_depth + slant_offset(candidate, s), 0.0, half)


def _points_inside(points, poly):
    if not len(points):
        return False
    n, c = half_planes(poly)
    return bool(((np.asarray(points) @ n.T) <= c + 1e-9).all(axis=1).any())


def _blocked(points, prisms, rect):
    '''whether a point of points or a box of prisms touches rect'''
    return _points_inside(points, rect) or any(_overlap(rect, p.footprint) for p in prisms)


def directions(settings, hint=None, target=None, view=None):
    '''unit vectors to try: direction_count evenly spaced, the inward normals of the target's longer sides (a push straight
    onto a flat side turns it least), the two directions across the line of sight from view, plus the caller's hint'''
    out = [np.array([math.cos(a), math.sin(a)]) for a in np.arange(settings.direction_count) * 2 * math.pi / settings.direction_count]
    if target is not None:
        n, _ = half_planes(target.footprint)
        edges = np.linalg.norm(np.roll(target.footprint, -1, axis=0) - target.footprint, axis=1)
        for normal, length in zip(n, edges):
            if length > 0.02 and not any(-normal @ d > math.cos(math.radians(1.0)) for d in out):
                out.append(-normal)
    sight = _unit(target.center - np.asarray(view, dtype=float)[:2]) if target is not None and view is not None else None
    if sight is not None:
        for d in (np.array([-sight[1], sight[0]]), np.array([sight[1], -sight[0]])):
            if not any(d @ o > math.cos(math.radians(1.0)) for o in out):
                out.append(d)
    h = _unit(hint) if hint is not None else None
    if h is not None and not any(h @ d > math.cos(math.radians(0.5)) for d in out):
        out.append(h)
    return out


def wanted_distance(target, settings, distance=None, purpose='reposition', direction=None, view=None):
    '''D: the caller's distance, else for 'reveal' the target width across the view ray + reveal_extra, else default_distance'''
    if distance is not None:
        return float(distance)
    if purpose == 'reveal' and view is not None:
        sight = _unit(target.center - np.asarray(view, dtype=float)[:2])
        if sight is not None:
            across = np.array([-sight[1], sight[0]])
            return float((target.footprint @ across).max() - (target.footprint @ across).min()) + settings.reveal_extra
    return settings.default_distance


def evaluate(scene, direction, settings, distance=None, purpose='reveal', reach=None, points=None, shadow=None):
    '''one PushCandidate for one direction: edge, free space, distance, contact, score (the first failure rejects)'''
    s, t, d = settings, scene.target, direction
    center, radius = footprint_circle(t.footprint)
    contact, face_angle, width, height = contact_of(t, d, s)
    opening = min(s.max_opening, s.opening_ratio * width)
    cand = PushCandidate(d, contact, contact - np.array([d[0], d[1], 0.0]) * s.standoff, opening)
    cand.terms['face_angle_deg'] = math.degrees(face_angle)
    table = np.asarray(scene.table, dtype=float)
    # 1 the table edge (hard, every step)
    cand.edge_distance = min(edge_free_distance(center, edge_radius(t) + s.pose_error, d, table, s.edge_margin), MAX_PUSH_DISTANCE)
    # 2 free space: other objects, unknown space
    limit = s.max_distance
    cand.free_distance = free_distance(center, radius + s.obstacle_clearance, d, points, limit)
    blocked = 'blocked by an object' if cand.free_distance < limit else ''
    if not s.allow_unknown_space and shadow is not None:
        free = shadow_free_distance(grown(t.footprint, s.pose_error), d, shadow, cand.free_distance)
        if free < cand.free_distance:
            cand.free_distance, blocked = free, 'unknown space'
    wanted = wanted_distance(t, s, distance, purpose, d, scene.view)
    cand.distance = min(wanted, cand.free_distance, cand.edge_distance, s.max_distance)
    if cand.distance < s.min_distance:
        if wanted < s.min_distance <= min(cand.free_distance, cand.edge_distance):
            cand.reason = 'requested distance too short'
        else:
            cand.reason = 'table edge' if cand.edge_distance <= cand.free_distance else (blocked or 'blocked by an object')
        return cand
    # 4 the contact and the pusher
    if t.height < s.min_target_height:
        cand.reason = 'too flat to push'
        return cand
    depth = float((t.footprint @ d).max() - (t.footprint @ d).min())
    if min(height, depth / 2.0) < s.contact_low - 1e-9:
        cand.reason = 'would tip over'
        return cand
    if height > depth / 2.0 + 1e-9:   # raised for the fingers above what the tipping rule allows
        cand.reason = TOO_TALL
        return cand
    if face_angle > math.radians(s.max_face_angle_deg) + 1e-9:
        cand.reason = 'slanted contact side'
        return cand
    column, sweep = finger_column(cand, s), finger_sweep(cand, s)
    if _blocked(points, scene.obstacles, sweep) or _blocked(points, scene.obstacles, column):   # the fingers come down there
        cand.reason = 'contact side blocked'
        return cand
    if not s.allow_unknown_space and shadow is not None and _overlap(column, shadow):
        cand.reason = 'unknown space'
        return cand
    # 5 score
    samples = [center + d * cand.distance * k / 4.0 for k in range(5)]
    cosines = [float(d @ f) / np.linalg.norm(f) if np.linalg.norm(f) > 1e-9 else 0.0 for f in
               (phobic_field(p, points) for p in samples)]
    cand.terms['field'] = float(np.mean(cosines)) if len(points) else 0.5
    cand.terms['length'] = min(1.0, cand.distance / wanted) if wanted > 0 else 1.0
    if purpose == 'reveal' and scene.view is not None:
        sight = _unit(center - np.asarray(scene.view, dtype=float)[:2])
        cand.terms['purpose'] = abs(float(_cross2(d, sight))) if sight is not None else 0.0
    else:
        cand.terms['purpose'] = 1.0
    reach_score = 0.5
    if reach is not None:
        r = reach(cand.approach, cand.end)
        if r is None or not np.isfinite(r) or r <= 0.0:
            cand.reason = 'out of reach'
            return cand
        reach_score = min(1.0, float(r))
    cand.terms['reach'] = reach_score
    w = s.weights
    cand.score = (w[0] * cand.terms['field'] + w[1] * reach_score + w[2] * cand.terms['length'] + w[3] * cand.terms['purpose'])
    return cand


def candidate_pushes(scene, settings=None, distance=None, purpose='reveal', hint=None, reach=None):
    '''
    every PushCandidate of scene.target, the feasible ones first by falling score, then the rejected ones.
    reach: callable(approach (3,), end (3,)) -> the line's score 0..1 (the minimum along it) or None / 0 = cannot be reached
    ValueError when the table is unknown (no push is planned without it) or a setting is not a finite number
    '''
    s = (settings or PushSettings()).checked()
    if not valid_table(scene.table):
        raise ValueError('the table is unknown: no push without a table polygon')
    t = scene.target
    if t is None or t.footprint is None or len(t.footprint) < 3 or not np.isfinite(t.footprint).all() \
            or not np.isfinite([t.bottom, t.top]).all() or t.top <= t.bottom:
        raise ValueError('the object has no known shape: no push')
    if not s.allow_unknown_space and (scene.view is None or not np.isfinite(scene.view).all()
                                      or _inside(t.footprint, np.asarray(scene.view, dtype=float)[:2])):
        raise ValueError('where the scene was observed from is unknown: the space behind the object counts as unknown, no push')
    if scene.unknown_objects:
        raise ValueError('an object on the table has no known footprint: no push past unknown objects')
    if distance is not None and (not np.isfinite(distance) or distance <= 0):
        raise ValueError('the push distance must be a positive number')
    points = scene.obstacle_points()
    if len(points) and not np.isfinite(points).all():
        raise ValueError('an obstacle point is not a finite number')
    shadow = shadow_polygon(scene.target, scene.view, s)
    out = [evaluate(scene, d, s, distance, purpose, reach, points, shadow) for d in directions(s, hint, scene.target, scene.view if purpose == 'reveal' else None)]
    return sorted(out, key=lambda c: (not c.feasible, -c.score))


def reject_counts(candidates):
    '''{reason: count} of the rejected candidates, {} when all are feasible'''
    out = {}
    for c in candidates:
        if c.reason:
            out[c.reason] = out.get(c.reason, 0) + 1
    return out


def displacement(before, after, direction):
    '''(distance along the push direction, distance sideways, total) between two centres (x, y)'''
    v = np.asarray(after, dtype=float)[:2] - np.asarray(before, dtype=float)[:2]
    d = np.asarray(direction, dtype=float)[:2] / np.linalg.norm(np.asarray(direction, dtype=float)[:2])
    return float(v @ d), float(abs(_cross2(d, v))), float(np.linalg.norm(v))
