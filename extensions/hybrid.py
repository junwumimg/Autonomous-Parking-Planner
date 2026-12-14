"""Weighted Hybrid A* experiment. Input consists only of scene JSON data."""
from heapq import heappush, heappop
from math import sin, cos, tan, pi, hypot, ceil, radians
import sys

import numpy as np

from parking.scene import goal_pose, box
from parking.vehicle import L, LF, LB, WIDTH, MAX_STEER, is_park, move
from .spatial import Quad

OFFSET = (LF-LB)/2
MARGIN = 0.04  # metres on every side during search only
A, B = (LF+LB)/2 + MARGIN, WIDTH/2 + MARGIN
RADIUS = hypot(A, B)
RES = 0.1


class World:
    """A bit mask per cell encodes obstacle candidates for the car centre."""
    def __init__(self, scene, tree):
        b = scene["bounds"]
        self.x0, self.y0 = b["x_min"], b["y_min"]
        self.x1, self.y1 = b["x_max"], b["y_max"]
        size = ceil(max(self.x1-self.x0, self.y1-self.y0)/RES)
        mask = np.zeros((1 << (size-1).bit_length(),)*2, dtype=np.uint8 if len(scene["obstacles"]) <= 8 else np.uint64)
        self.obstacles = []
        self.checks = 0
        if len(scene["obstacles"]) > 63:
            raise ValueError("this benchmark supports up to 63 obstacles")
        for i, obj in enumerate(scene["obstacles"]):
            x, y = obj["center"]
            t = radians(obj["yaw"])
            self.obstacles.append((x, y, cos(t), sin(t), obj["length"]/2, obj["width"]/2))
            # Minkowski bound: if centres are outside the dilated AABB, SAT cannot overlap.
            corners = box(obj) - [self.x0, self.y0]
            lo = np.maximum(0, np.floor((corners.min(0)-RADIUS)/RES).astype(int)-1)
            hi = np.ceil((corners.max(0)+RADIUS)/RES).astype(int)+1
            mask[lo[1]:hi[1], lo[0]:hi[0]] |= 1 << i
        self.index = Quad(mask) if tree else mask
        self.storage = self.index.storage if tree else sys.getsizeof(mask)

    def blocked(self, x, y, yaw):
        self.checks += 1
        c, s = cos(yaw), sin(yaw)
        x, y = x+OFFSET*c, y+OFFSET*s
        u, v = A*abs(c)+B*abs(s), A*abs(s)+B*abs(c)
        if x-u < self.x0 or y-v < self.y0 or x+u > self.x1 or y+v > self.y1:
            return True
        bits = int(self.index[int((y-self.y0)/RES), int((x-self.x0)/RES)])
        while bits:
            i = bits.bit_length()-1
            bits ^= 1 << i
            ox, oy, p, q, a, b = self.obstacles[i]
            dx, dy = x-ox, y-oy
            # SAT in the two local frames, equivalent to projecting the four corners.
            m, n = abs(c*p+s*q), abs(c*q-s*p)
            if (abs(dx*c+dy*s) <= A+a*m+b*n+1e-9 and
                    abs(dy*c-dx*s) <= B+a*n+b*m+1e-9 and
                    abs(dx*p+dy*q) <= a+A*m+B*n+1e-9 and
                    abs(dy*p-dx*q) <= b+A*n+B*m+1e-9):
                return True
        return False


def advance(pose, distance, steer, world):
    x, y, t = pose
    count = ceil(abs(distance)/0.05)
    ds = distance/count
    half = ds*tan(steer)/(2*L)
    chord = ds*sin(half)/half if half else ds
    for _ in range(count):
        x += chord*cos(t+half)
        y += chord*sin(t+half)
        t += 2*half
        if world.blocked(x, y, t):
            return None
    return x, y, (t+pi) % (2*pi)-pi


def plan(scene, world, adaptive, budget=1200):
    start = scene["start_rear_axle_pose"]
    initial = start["x"], start["y"], radians(start["yaw"])
    gx, gy, gt = map(float, goal_pose(scene))
    slot = box(scene["target_slot"])
    if world.blocked(*initial) or world.blocked(gx, gy, gt):
        return "blocked", 0, []

    def key(p, gear):
        return round(p[0]/.2), round(p[1]/.2), round(p[2]*36/pi) % 72, gear

    def errors(p):
        return hypot(p[0]-gx, p[1]-gy), abs((p[2]-gt+pi) % (2*pi)-pi)

    queue = [(0, 0, 0, initial, 0, ())]
    best = {key(initial, 0): 0}
    expanded = seq = 0
    while queue and expanded < budget:
        _, _, cost, pose, gear, path = heappop(queue)
        if cost > best[key(pose, gear)]:
            continue
        d, angle = errors(pose)
        if d <= .25 and angle <= radians(5) and is_park(*pose, slot):
            return "ok", expanded, path
        expanded += 1
        step = (.4 if d < 2 else 1.6 if d > 6 else .8) if adaptive else .8
        for sign in (-1, 1):
            for steer in (0., float(MAX_STEER), -float(MAX_STEER)):
                pt = advance(pose, sign*step, steer, world)
                if pt is None:
                    continue
                g = cost + step + (1.5 if gear and gear != sign else 0)
                k = key(pt, sign)
                if g >= best.get(k, float("inf")):
                    continue
                best[k] = g
                dist, yaw = errors(pt)
                # Non-admissible guidance for the bounded experiment, no optimality claim.
                lateral = abs((pt[0]-gx)*sin(gt)-(pt[1]-gy)*cos(gt))
                f = g + 2*(dist + 2.5*yaw + lateral*min(1, 3/max(dist, .01)))
                seq += 1
                heappush(queue, (f, seq, g, pt, sign, path+((sign*step, steer),)))
    return "budget" if queue else "exhausted", expanded, []


def replay(scene, commands):
    start = scene["start_rear_axle_pose"]
    pose = start["x"], start["y"], radians(start["yaw"])
    points = [pose]
    for distance, steer in commands:
        count = ceil(abs(distance)/.025)
        for _ in range(count):
            pose = move(*pose, distance/count, steer)
            points.append(pose)
    return points
