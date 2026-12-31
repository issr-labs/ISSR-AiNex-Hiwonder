# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Seeing through the head camera: colour detection, head tracking, distance on the floor, line finding.

Only the camera picture and the head servo positions are used. Processing at 160 x 120, the enclosing circle
for a ball and the horizontal bands for a line follow Hiwonder's color_detection, color_track and
visual_patrol nodes (github.com/Hiwonder/ainex, MIT). Head pan is positive to the right, head tilt upwards.
"""
import math
from typing import NamedTuple

import cv2
import mujoco
import numpy as np

SIZE = (160, 120)
HZ = 20  # pictures per second
HUES = {'red': [(0, 9), (171, 180)], 'green': [(45, 85)], 'blue': [(100, 128)], 'yellow': [(22, 34)]}
TILT_RANGE = (-0.9, 0.52)  # rad; upper end from Hiwonder's color_track
PAN_RANGE = (-1.57, 1.57)
BODY_HEIGHT = 0.219  # m, body frame above the floor in the walking stance


class Blob(NamedTuple):
    x: float  # pixels
    y: float
    radius: float
    area: float
    right: float  # rad from the middle of the picture
    up: float


def look(robot, size=SIZE):
    """A picture from the head camera, without rendered shadows (halves the time on a small GPU)."""
    image = robot.camera(width=size[0], height=size[1])
    flags = robot._renderers[size].scene.flags
    if flags[mujoco.mjtRndFlag.mjRND_SHADOW]:
        flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        image = robot.camera(width=size[0], height=size[1])
    return image


def focal(robot, height=SIZE[1]):
    """Focal length in pixels."""
    return height / 2 / math.tan(math.radians(robot.model.camera('head_camera').fovy[0]) / 2)


def set_field_of_view(robot, horizontal_degrees):
    w, h = SIZE
    fovy = 2 * math.atan(math.tan(math.radians(horizontal_degrees) / 2) * h / w)
    robot.model.camera('head_camera').fovy[0] = math.degrees(fovy)


def colour_mask(image, colour, saturation=110, value=25):
    hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in HUES[colour]:
        mask |= cv2.inRange(hsv, (low, saturation, value), (high, 255, 255))
    return mask


def find_blob(image, colour, f, min_area=4):
    """The largest patch of a colour, or None."""
    contours, _ = cv2.findContours(colour_mask(image, colour), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    best = max(contours, key=lambda c: cv2.contourArea(c) + len(c) / 2)
    area = cv2.contourArea(best) + len(best) / 2
    if area < min_area:
        return None
    (x, y), radius = cv2.minEnclosingCircle(best)
    h, w = image.shape[:2]
    return Blob(x, y, radius, area, math.atan2(x + .5 - w / 2, f), -math.atan2(y + .5 - h / 2, f))


class HeadTracker:
    """Keeps a coloured object in the middle of the picture. Call `update` HZ times per second."""

    def __init__(self, robot, colour='red', lead=0.10, size=SIZE):
        self.robot, self.colour, self.lead, self.size = robot, colour, lead, size
        self.f = focal(robot, size[1])
        self.blob, self.seen, self.rate, self.missed = None, None, np.zeros(2), 0

    def update(self):
        joints = self.robot.joints_now()
        head = np.array([joints['head_pan'], joints['head_tilt']])
        self.image = look(self.robot, self.size)
        self.blob = find_blob(self.image, self.colour, self.f)
        if self.blob is None:
            self.missed += 1
            self.rate *= 0.8
            if self.seen is not None and self.missed < HZ // 2:
                self.seen = self.seen + self.rate / HZ
                self._point(self.seen)
            else:
                self.seen = None
            return None
        now = head + (self.blob.right, self.blob.up)  # direction of the object from the body
        if self.seen is not None:
            self.rate = 0.6 * self.rate + 0.4 * np.clip((now - self.seen) * HZ / (1 + self.missed), -4, 4)
        self.seen, self.missed = now, 0
        self._point(now + self.lead * self.rate)
        return self.blob

    def _point(self, direction):
        self.robot.set_joints({'head_pan': np.clip(direction[0], *PAN_RANGE),
                               'head_tilt': np.clip(direction[1], *TILT_RANGE)})


def on_floor(robot, right, up, height=0.0):
    """Where a point `height` above the floor is, in metres ahead and to the left of the body.

    right, up: direction in the picture, rad (as in Blob). Uses the head servo angles, the IMU's
    gravity direction and the lengths of the neck; assumes the robot stands on the floor.
    """
    joints = robot.joints_now()
    pan, tilt = joints['head_pan'], joints['head_tilt']
    down = robot.imu()[1]
    forward, side, rise = 1.0, math.tan(right), math.tan(up)

    def body(f, r, u):  # head frame to body frame
        f, u = f * math.cos(tilt) - u * math.sin(tilt), f * math.sin(tilt) + u * math.cos(tilt)
        return np.array([f * math.cos(pan) - r * math.sin(pan), -(f * math.sin(pan) + r * math.cos(pan)), u])

    ray = body(forward, side, rise)
    camera = np.array([0.0, 0.0, 0.136]) + body(0.038, 0.0, 0.0164) + (0.005, 0, 0)
    drop = BODY_HEIGHT - height - camera @ down
    slope = ray @ down
    if slope < 0.05:
        return None  # at or above the horizon
    point = camera + ray * drop / slope
    return point[:2]


def find_line(image, dark=70, bands=((0.80, 0.98), (0.60, 0.78), (0.40, 0.58))):
    """Middle of a dark line in horizontal bands of the picture, near band first.

    Returns a list of (x, y) in pixels, None where a band shows no line. As in Hiwonder's visual_patrol,
    the line is searched for band by band; each band looks close to the band below it.
    """
    h, w = image.shape[:2]
    mask = (image.max(axis=2) < dark).astype(np.uint8)
    found, last = [], None
    for low, high in bands:
        y0, y1 = int(low * h), int(high * h)
        n, _, stats, centres = cv2.connectedComponentsWithStats(mask[y0:y1])
        best = None
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < 12 or stats[i, cv2.CC_STAT_WIDTH] > 0.6 * w:
                continue
            x, y = centres[i]
            cost = abs(x - last) if last is not None else abs(x - w / 2)
            if best is None or cost < best[0]:
                best = (cost, x, y + y0)
        found.append(best and (best[1], best[2]))
        last = best[1] if best else last
    return found


def draw_blob(image, colour, f=None):
    """The picture with the detected object circled."""
    image = np.ascontiguousarray(image)
    blob = find_blob(image, colour, f or 1.0, min_area=4)
    h, w = image.shape[:2]
    cv2.drawMarker(image, (w // 2, h // 2), (40, 40, 40), cv2.MARKER_CROSS, 12, 1)
    if blob:
        cv2.circle(image, (round(blob.x), round(blob.y)), round(blob.radius) + 4, (0, 200, 0), 2)
        cv2.putText(image, colour, (max(0, round(blob.x) - 14), max(12, round(blob.y - blob.radius) - 9)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 140, 0), 1, cv2.LINE_AA)
    return image


def draw_line(image):
    image = np.ascontiguousarray(image)
    for point in find_line(image):
        if point:
            cv2.circle(image, (round(point[0]), round(point[1])), 6, (0, 200, 0), 2)
    return image
