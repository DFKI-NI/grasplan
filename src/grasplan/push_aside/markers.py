#!/usr/bin/env python3

'''RViz markers of a planned push (visualization_msgs/MarkerArray): the target's footprint, the table, obstacles, every candidate
(rejected red with the reason, feasible green), the object-phobic field, the chosen contact point, approach and push line.'''

import math

import numpy as np

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from grasplan.push_aside import geometry as geo


def color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def point(p, z):
    return Point(x=float(p[0]), y=float(p[1]), z=float(z))


class PushMarkers:
    def __init__(self, frame):
        self.frame, self.id = frame, 0

    def marker(self, kind, ns, scale, rgba, points=(), text='', pose=None):
        self.id += 1
        m = Marker(type=kind, action=Marker.ADD, ns=ns, id=self.id, color=rgba, points=list(points), text=text)
        m.header.frame_id = self.frame
        m.scale.x, m.scale.y, m.scale.z = scale
        m.pose.orientation.w = 1.0
        if pose is not None:
            m.pose.position = pose
        return m

    def outline(self, ns, footprint, z, rgba, width=0.004):
        ps = [point(p, z) for p in footprint] + [point(footprint[0], z)]
        return self.marker(Marker.LINE_STRIP, ns, (width, 0, 0), rgba, ps)

    def build(self, scene, table, candidates, chosen, settings=None):
        out = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = self.frame
        out.markers.append(clear)
        top = table[2]
        z = top + 0.004
        out.markers.append(self.outline('target', scene.target.footprint, z, color(0.1, 0.4, 1.0)))
        out.markers.append(self.outline('table', table[1], top + 0.002, color(0.5, 0.5, 0.5)))
        margin = geo.EDGE_MARGIN_FLOOR if settings is None else settings.edge_margin
        inner = geo.shrink_polygon(np.asarray(table[1]), margin)
        if inner is not None:
            out.markers.append(self.outline('table margin', inner, top + 0.002, color(1.0, 0.6, 0.0)))
        for o in scene.obstacles:
            out.markers.append(self.outline('obstacles', o.footprint, top + 0.004, color(0.6, 0.0, 0.6)))
        shadow = geo.shadow_polygon(scene.target, scene.view, settings or geo.PushSettings())
        if shadow is not None:
            out.markers.append(self.outline('unknown space', shadow, top + 0.004, color(0.2, 0.2, 0.2)))
        points = scene.obstacle_points()
        if len(points):
            pts, vec = geo.field_grid(np.asarray(table[1]), points)
            for p, v in zip(pts, vec):
                n = np.linalg.norm(v)
                if n > 1e-9:
                    out.markers.append(self.arrow('field', p, p + v / n * 0.04, z, color(0.4, 0.8, 1.0, 0.7), 0.006))
        for c in candidates:
            ok = c.feasible
            a, b = c.contact[:2], c.contact[:2] + c.direction * max(c.distance, 0.05)
            out.markers.append(self.arrow('candidates', a, b, z + 0.01, color(0.0, 0.8, 0.1) if ok else color(0.9, 0.1, 0.1, 0.5), 0.01))
            if not ok:
                p = point(b, z + 0.03)
                out.markers.append(self.marker(Marker.TEXT_VIEW_FACING, 'rejected', (0.0, 0.0, 0.018), color(1, 1, 1, 0.8), text=c.reason, pose=p))
        if chosen is not None:
            c = chosen
            out.markers.append(self.arrow('push line', c.approach[:2], c.end[:2], z + 0.02, color(1.0, 0.9, 0.0), 0.02))
            out.markers.append(self.marker(Marker.SPHERE, 'contact', (0.02, 0.02, 0.02), color(1.0, 0.0, 1.0), pose=point(c.contact, c.contact[2])))
            out.markers.append(self.marker(Marker.SPHERE, 'approach', (0.02, 0.02, 0.02), color(0.0, 1.0, 1.0), pose=point(c.approach, c.contact[2])))
        return out

    def arrow(self, ns, a, b, z, rgba, width):
        m = self.marker(Marker.ARROW, ns, (width, width * 2, width * 2), rgba, [point(a, z), point(b, z)])
        return m
