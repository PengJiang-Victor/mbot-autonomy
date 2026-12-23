"""Static 2D world for the MBot simulator, loaded from a map_server-style YAML + image.

The world is "ground truth": walls are the occupied cells of the map image. Space
outside the image is empty (rays leaving the map return no hit).
"""
import os

import cv2
import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt


class World:
    # Sphere-tracing safety margin, in cells. A sample point can be up to
    # sqrt(2)/2 cells from its cell centre, so stepping (clearance - 1.5 cells)
    # can never jump over a wall.
    _STEP_MARGIN_CELLS = 1.5
    _MAX_RAY_ITERS = 4000

    def __init__(self, yaml_path: str, unknown_is_obstacle: bool = False):
        with open(yaml_path, 'r') as f:
            meta = yaml.safe_load(f)

        image_path = meta['image']
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image_path)
        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise RuntimeError(f'Could not read map image: {image_path}')

        self.resolution = float(meta['resolution'])
        origin = meta.get('origin', [0.0, 0.0, 0.0])
        self.origin_x, self.origin_y = float(origin[0]), float(origin[1])
        if len(origin) > 2 and abs(float(origin[2])) > 1e-6:
            raise RuntimeError('Rotated map origins are not supported by the simulator')

        negate = int(meta.get('negate', 0))
        occupied_thresh = float(meta.get('occupied_thresh', 0.65))
        free_thresh = float(meta.get('free_thresh', 0.196))

        # Same interpretation as nav2 map_server (trinary). Image row 0 is the TOP
        # of the map, so flip so that row index increases with y.
        shade = img.astype(np.float64) / 255.0
        occ = shade if negate else 1.0 - shade
        occ = np.flipud(occ)

        self.occupied = occ > occupied_thresh
        self.free = occ < free_thresh
        self.unknown = ~(self.occupied | self.free)
        self.solid = self.occupied | self.unknown if unknown_is_obstacle else self.occupied.copy()
        self.height, self.width = self.solid.shape
        self._rebuild_clearance()

    def _rebuild_clearance(self):
        # Distance (m) from each cell centre to the nearest solid cell centre.
        if self.solid.any():
            self.clearance_grid = distance_transform_edt(~self.solid) * self.resolution
        else:
            self.clearance_grid = np.full(self.solid.shape, np.inf)

    def add_boxes(self, boxes):
        """Add square obstacles (e.g. AprilTag crates): iterable of (cx, cy, yaw, size)."""
        boxes = list(boxes)
        if not boxes:
            return
        ys, xs = np.mgrid[0:self.height, 0:self.width]
        wx = self.origin_x + (xs + 0.5) * self.resolution
        wy = self.origin_y + (ys + 0.5) * self.resolution
        for cx, cy, yaw, size in boxes:
            c, s = np.cos(yaw), np.sin(yaw)
            # cell centre in the box frame
            u = c * (wx - cx) + s * (wy - cy)
            v = -s * (wx - cx) + c * (wy - cy)
            inside = (np.abs(u) <= size / 2) & (np.abs(v) <= size / 2)
            self.occupied |= inside
            self.free &= ~inside
            self.unknown &= ~inside
            self.solid |= inside
        self._rebuild_clearance()

    # ------------------------------------------------------------------ grid helpers
    def to_cell(self, x, y):
        gx = np.floor((np.asarray(x) - self.origin_x) / self.resolution).astype(np.int64)
        gy = np.floor((np.asarray(y) - self.origin_y) / self.resolution).astype(np.int64)
        return gx, gy

    def in_bounds(self, gx, gy):
        return (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)

    def clearance(self, x: float, y: float) -> float:
        """Distance (m) from point (x, y) to the nearest wall. Outside the map: inf."""
        gx, gy = self.to_cell(x, y)
        if not self.in_bounds(gx, gy):
            return float('inf')
        return float(self.clearance_grid[gy, gx])

    # ------------------------------------------------------------------ ray casting
    def raycast(self, ox, oy, angles, max_range: float) -> np.ndarray:
        """Cast rays from (ox[i], oy[i]) along angles[i] (world frame).

        Returns the distance to the first solid cell, or inf if nothing is hit
        within max_range (or the ray leaves the map). Uses sphere tracing on the
        clearance grid, so rays cross open space in a few large steps.
        """
        angles = np.asarray(angles, dtype=np.float64)
        n = angles.size
        ox = np.broadcast_to(np.asarray(ox, dtype=np.float64), (n,))
        oy = np.broadcast_to(np.asarray(oy, dtype=np.float64), (n,))
        dx, dy = np.cos(angles), np.sin(angles)

        r = np.zeros(n)
        out = np.full(n, np.inf)
        idx = np.arange(n)
        min_step = 0.5 * self.resolution
        margin = self._STEP_MARGIN_CELLS * self.resolution

        for _ in range(self._MAX_RAY_ITERS):
            if idx.size == 0:
                break
            gx, gy = self.to_cell(ox[idx] + dx[idx] * r[idx], oy[idx] + dy[idx] * r[idx])

            # The map is a rectangle and rays start inside it, so a ray that
            # leaves it can never hit anything: done, no return.
            inside = self.in_bounds(gx, gy)
            idx, gx, gy = idx[inside], gx[inside], gy[inside]

            hit = self.solid[gy, gx]
            out[idx[hit]] = r[idx[hit]]
            idx, gx, gy = idx[~hit], gx[~hit], gy[~hit]

            r[idx] += np.maximum(self.clearance_grid[gy, gx] - margin, min_step)
            idx = idx[r[idx] <= max_range]

        return out

    # ------------------------------------------------------------------ export
    def occupancy_data(self) -> np.ndarray:
        """Row-major int8 data for a nav_msgs/OccupancyGrid (100 / 0 / -1)."""
        data = np.full(self.solid.shape, -1, dtype=np.int8)
        data[self.free] = 0
        data[self.occupied] = 100
        return data.ravel()
