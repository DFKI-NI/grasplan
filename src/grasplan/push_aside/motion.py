#!/usr/bin/env python3

'''Pure helpers (numpy) of the push motion: where the tool stands, how fast the planned trajectory runs.'''

import math

import numpy as np

PUSH_SPEED_MAX = 0.05   # m/s, hard cap of any push speed setting


def tool_rotation(direction, flip=False):
    '''
    3x3 rotation of the tool (TCP: x = approach, y = closing axis) for a push along direction (unit (2,), in the table plane):
    approach straight down, the closing axis across the direction, so both open fingers stand side by side behind the object and
    the tool's z axis is the push direction (flip: turned half a turn about the vertical, its z axis points back)
    '''
    d = np.asarray(direction, dtype=float)
    side = np.array([-d[1], d[0], 0.0]) * (-1.0 if flip else 1.0)
    x = np.array([0.0, 0.0, -1.0])
    z = np.cross(x, side)
    return np.stack([x, side, z], axis=1)


def rotation_matrix_to_quaternion(m):
    '''(x, y, z, w) of a 3x3 rotation matrix'''
    m = np.asarray(m, dtype=float)
    t = np.trace(m)
    if t > 0:
        s = 2.0 * math.sqrt(t + 1.0)
        return np.array([(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s])
    i = int(np.argmax(np.diag(m)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(max(1.0 + m[i, i] - m[j, j] - m[k, k], 1e-12))
    q = np.zeros(4)
    q[i], q[j], q[k], q[3] = 0.25 * s, (m[j, i] + m[i, j]) / s, (m[k, i] + m[i, k]) / s, (m[k, j] - m[j, k]) / s
    return q


def quaternion_to_rotation(q):
    '''3x3 rotation matrix of an (x, y, z, w) quaternion (an unset one is the identity)'''
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if n < 1e-9:
        return np.eye(3)
    x, y, z, w = q / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def box_corners(center, orientation, size):
    '''(8, 3) corners of an oriented box: center (3,), orientation quaternion (x, y, z, w), side lengths (3,)'''
    signs = np.array([(a, b, c) for a in (-0.5, 0.5) for b in (-0.5, 0.5) for c in (-0.5, 0.5)])
    return np.asarray(center, dtype=float) + (signs * np.asarray(size, dtype=float)) @ quaternion_to_rotation(orientation).T


def tool_pose(point, direction, flip=False):
    '''4x4 tool pose with the TCP at point'''
    out = np.eye(4)
    out[:3, :3] = tool_rotation(direction, flip)
    out[:3, 3] = np.asarray(point, dtype=float)
    return out


def tcp_heights(contact_z, table_z, lowest, floor=0.01):
    '''(TCP height, whether the fingertips had to be raised): the TCP at the contact height, but never so low that the
    fingertips (lowest: their lowest point below the TCP, a negative number) come nearer than `floor` to the table'''
    z = max(contact_z, table_z + floor - lowest)
    return z, z > contact_z + 1e-9


def time_scale(points, times, speed, cap=PUSH_SPEED_MAX):
    '''
    the factor (>= 1) by which a trajectory has to be slowed down so that the TCP path (N, 3) sampled at times (N,) nowhere
    moves faster than min(speed, cap) m/s; None when the points or times are not usable
    '''
    p, t = np.asarray(points, dtype=float), np.asarray(times, dtype=float)
    if p.ndim != 2 or len(p) < 2 or len(p) != len(t) or not (np.isfinite(p).all() and np.isfinite(t).all()):
        return None
    dt = np.diff(t)
    if (dt <= 0).any() or not speed or not np.isfinite(speed) or speed <= 0:
        return None
    return max(1.0, float((np.linalg.norm(np.diff(p, axis=0), axis=1) / dt).max()) / min(speed, cap))


def travelled(start, now, direction):
    '''(distance along the push direction, distance sideways) of the tool from start to now'''
    v = np.asarray(now, dtype=float) - np.asarray(start, dtype=float)
    d = np.append(np.asarray(direction, dtype=float)[:2], 0.0)
    along = float(v @ d)
    return along, float(np.linalg.norm(v - along * d))


def pose_difference(a, b):
    '''largest difference of two point lists (N, 3)'''
    return float(np.abs(np.asarray(a) - np.asarray(b)).max())
