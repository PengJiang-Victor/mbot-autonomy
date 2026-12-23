"""Simulated AprilTags: placement, visibility and camera-frame poses.

Mirrors what mbot_vision's apriltag_ros pipeline produces on the robot:
  /detections                       apriltag_msgs/AprilTagDetectionArray (every camera frame)
  TF camera -> tagCustom48h12:<id>  tag pose in the camera (optical) frame

Tag frame convention (apriltag_ros "pnp" pose): seen from the camera, x points
right, y points up and z points out of the tag face, toward the camera.

Tags file format (YAML):
  family: tagCustom48h12      # optional
  size: 0.054                 # optional default tag edge length (m)
  tags:
    - id: 1
      x: 1.20                 # tag centre, world frame (m)
      y: 0.50
      yaw_deg: 180            # direction the tag FACES (its outward normal), world frame
      z: 0.06                 # optional, height of tag centre (m)
      box: 0.10               # optional: tag is on a face of a cube this size; the cube is
                              #   added to the world as an obstacle (0/omitted = on a wall)
"""
import math

import numpy as np
import yaml


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return rot_z(yaw) @ ry @ rx


def make_tf(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def inv_tf(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def quat_from_rot(R):
    """Rotation matrix -> (x, y, z, w)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


class Tag:
    def __init__(self, tid, x, y, z, yaw, size, box):
        self.id, self.x, self.y, self.z, self.yaw, self.size, self.box = tid, x, y, z, yaw, size, box
        # Tag frame in the world: z = outward normal, y = up, x = y cross z
        # (= the viewer's right when looking at the tag).
        n = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        up = np.array([0.0, 0.0, 1.0])
        R = np.column_stack([np.cross(up, n), up, n])
        self.T_world_tag = make_tf(R, np.array([x, y, z]))
        self.normal = n

    def box_obstacle(self):
        """(cx, cy, yaw, size) of the crate behind the tag, or None."""
        if self.box <= 0:
            return None
        return (self.x - self.normal[0] * self.box / 2, self.y - self.normal[1] * self.box / 2,
                self.yaw, self.box)


def load_tags(path):
    with open(path, 'r') as f:
        meta = yaml.safe_load(f) or {}
    family = meta.get('family', 'tagCustom48h12')
    default_size = float(meta.get('size', 0.054))
    tags = []
    for t in meta.get('tags', []) or []:
        tags.append(Tag(int(t['id']), float(t['x']), float(t['y']), float(t.get('z', 0.06)),
                        math.radians(float(t.get('yaw_deg', 0.0))),
                        float(t.get('size', default_size)), float(t.get('box', 0.0))))
    ids = [t.id for t in tags]
    if len(ids) != len(set(ids)):
        raise RuntimeError(f'Duplicate tag ids in {path}: {ids}')
    return family, tags


class Camera:
    """Pinhole camera model for visibility checks and pixel coordinates."""

    def __init__(self, width, height, hfov, vfov, min_range, max_range, max_incidence):
        self.width, self.height = width, height
        self.hfov, self.vfov = hfov, vfov
        self.min_range, self.max_range = min_range, max_range
        self.max_incidence = max_incidence
        self.fx = (width / 2) / math.tan(hfov / 2)
        self.fy = (height / 2) / math.tan(vfov / 2)
        self.cx, self.cy = width / 2, height / 2

    def project(self, p):
        return (self.cx + self.fx * p[0] / p[2], self.cy + self.fy * p[1] / p[2])

    def visible(self, tag, T_world_cam, world):
        """Return (T_cam_tag, distance) if the camera can see the tag, else None."""
        T_cam_tag = inv_tf(T_world_cam) @ tag.T_world_tag
        p = T_cam_tag[:3, 3]
        dist = float(np.linalg.norm(p))
        if p[2] <= 0 or not (self.min_range <= dist <= self.max_range):
            return None
        if abs(math.atan2(p[0], p[2])) > self.hfov / 2 or abs(math.atan2(p[1], p[2])) > self.vfov / 2:
            return None
        # The tag face must point at the camera
        to_cam = T_world_cam[:3, 3] - tag.T_world_tag[:3, 3]
        cos_inc = float(np.dot(tag.normal, to_cam) / max(np.linalg.norm(to_cam), 1e-9))
        if cos_inc < math.cos(self.max_incidence):
            return None
        # Line of sight in 2D: nothing solid between camera and tag. The ray may end
        # on the tag's own wall / crate, so allow a small margin.
        cam = T_world_cam[:3, 3]
        dx, dy = tag.x - cam[0], tag.y - cam[1]
        d2 = math.hypot(dx, dy)
        if d2 > 1e-6:
            hit = world.raycast(cam[0], cam[1], np.array([math.atan2(dy, dx)]), d2 + 0.05)[0]
            if hit < d2 - 0.03:
                return None
        # All four corners must land inside the image
        h = tag.size / 2
        for cx, cy in ((-h, -h), (h, -h), (h, h), (-h, h)):
            q = T_cam_tag @ np.array([cx, cy, 0.0, 1.0])
            if q[2] <= 0:
                return None
            u, v = self.project(q[:3])
            if not (0 <= u < self.width and 0 <= v < self.height):
                return None
        return T_cam_tag, dist

    def pixels(self, tag, T_cam_tag):
        """Centre and corners in pixels, in apriltag_ros object-point order."""
        h = tag.size / 2
        corners = []
        for cx, cy in ((-h, -h), (h, -h), (h, h), (-h, h)):
            q = T_cam_tag @ np.array([cx, cy, 0.0, 1.0])
            corners.append(self.project(q[:3]))
        centre = self.project(T_cam_tag[:3, 3])
        return centre, corners
