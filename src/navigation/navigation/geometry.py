"""Pure (ROS-free) navigation geometry: approach-pose candidates, footprint-vs-costmap collision
checks and scan-to-map match ratio (localization quality). Unit-tested in tests/unit."""
import math

import cv2
import numpy as np

LETHAL = 254          # nav2 costmap: lethal obstacle
NO_INFO = 255         # nav2 costmap: unknown


class Grid:
    """A 2D grid (costmap or occupancy map): data[row=y, col=x], origin = world of cell (0,0)."""

    def __init__(self, data, resolution, origin_x, origin_y):
        self.data = np.asarray(data)
        self.res = float(resolution)
        self.ox, self.oy = float(origin_x), float(origin_y)

    @property
    def shape(self):
        return self.data.shape

    def world_to_cell(self, x, y):
        return (np.floor((np.asarray(x) - self.ox) / self.res).astype(int),
                np.floor((np.asarray(y) - self.oy) / self.res).astype(int))


def footprint_at(footprint, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    fp = np.asarray(footprint, float)
    return np.column_stack([x + c * fp[:, 0] - s * fp[:, 1], y + s * fp[:, 0] + c * fp[:, 1]])


def footprint_cost(grid, footprint, x, y, yaw):
    """Max cost over the cells covered by the footprint polygon; NO_INFO if it leaves the grid."""
    poly = footprint_at(footprint, x, y, yaw)
    cx, cy = grid.world_to_cell(poly[:, 0], poly[:, 1])
    h, w = grid.shape
    if cx.min() < 0 or cy.min() < 0 or cx.max() >= w or cy.max() >= h:
        return NO_INFO
    mask = np.zeros(grid.shape, np.uint8)
    cv2.fillPoly(mask, [np.column_stack([cx, cy]).astype(np.int32)], 1)
    vals = grid.data[mask.astype(bool)]
    return int(vals.max()) if vals.size else NO_INFO


def footprint_collides(grid, footprint, x, y, yaw):
    """Polygon footprint is in collision if any covered cell is lethal or unknown.
    (Cells of cost 253 'inscribed' are fine for a polygon footprint.)"""
    return footprint_cost(grid, footprint, x, y, yaw) >= LETHAL


def approach_candidates(target_xy, standoff, step_deg=15.0, preferred_heading=None):
    """Poses facing the target at distance `standoff`: robot at target - standoff*(cos a, sin a),
    heading a. Sorted by deviation from `preferred_heading` (if given)."""
    tx, ty = target_xy
    out = []
    for a in np.deg2rad(np.arange(0.0, 360.0, step_deg)):
        dev = 0.0 if preferred_heading is None else abs(math.atan2(
            math.sin(a - preferred_heading), math.cos(a - preferred_heading)))
        out.append((tx - standoff * math.cos(a), ty - standoff * math.sin(a), float(a), dev))
    out.sort(key=lambda c: c[3])
    return out


def preferred_heading_from_surface(target_xy, surface_center_xy, surface_size_xy):
    """Approach across the surface edge nearest to the target: the robot heading points from the
    outside of that edge towards the target (axis-aligned surface)."""
    tx, ty = target_xy
    cx, cy = surface_center_xy
    hx, hy = surface_size_xy[0] / 2, surface_size_xy[1] / 2
    # distance from the target to each edge -> robot heading when approaching across that edge
    d = {math.pi: (cx + hx) - tx,       # +x edge: robot comes from +x, heads -x
         0.0: tx - (cx - hx),           # -x edge: robot comes from -x, heads +x
         -math.pi / 2: (cy + hy) - ty,  # +y edge: robot comes from +y, heads -y
         math.pi / 2: ty - (cy - hy)}   # -y edge: robot comes from -y, heads +y
    return min(d, key=d.get)


def select_approach(grid, footprint, target_xy, standoff, step_deg=15.0, preferred_heading=None,
                    max_dev=math.pi):
    """Collision-free candidates (best first) as (x, y, yaw, deviation, cost)."""
    good = []
    for x, y, a, dev in approach_candidates(target_xy, standoff, step_deg, preferred_heading):
        if dev > max_dev:
            continue
        cost = footprint_cost(grid, footprint, x, y, a)
        if cost < LETHAL:
            good.append((x, y, a, dev, cost))
    good.sort(key=lambda c: (round(c[3] / math.radians(step_deg)), c[4]))
    return good


def occupied_distance(map_grid, occupied_threshold=65):
    """Distance (m) from every cell to the nearest occupied cell of an OccupancyGrid-like map."""
    occ = (map_grid.data >= occupied_threshold).astype(np.uint8)
    dist = cv2.distanceTransform((1 - occ).astype(np.uint8), cv2.DIST_L2, 3)
    return dist * map_grid.res


def scan_match_ratio(ranges, angle_min, angle_inc, range_max, laser_pose, map_grid, dist_m,
                     tol=0.15, min_beams=20):
    """Fraction of valid scan endpoints within `tol` of an occupied map cell, using the laser
    pose (x, y, yaw) in the map frame. Returns (ratio, n_valid) or (None, n) if too few beams."""
    r = np.asarray(ranges, float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.05) & (r < range_max * 0.98)
    if ok.sum() < min_beams:
        return None, int(ok.sum())
    lx, ly, lyaw = laser_pose
    ex = lx + r[ok] * np.cos(lyaw + a[ok])
    ey = ly + r[ok] * np.sin(lyaw + a[ok])
    cx, cy = map_grid.world_to_cell(ex, ey)
    h, w = map_grid.shape
    inside = (cx >= 0) & (cy >= 0) & (cx < w) & (cy < h)
    d = np.full(len(ex), np.inf)
    d[inside] = dist_m[cy[inside], cx[inside]]
    return float((d <= tol).mean()), int(ok.sum())


# ---------------------------------------------------------------- free place spots along an edge
EDGES = {   # edge name -> (outward normal heading of the ROBOT when placing across that edge)
    '-x': 0.0, '+x': math.pi, '-y': math.pi / 2, '+y': -math.pi / 2}


def required_clearance(other_radius, cfg):
    """Centre distance needed between the place point and another object: the placed object must
    not touch it, and neither may the OPEN gripper fingers (they straddle the object along the
    edge), plus a margin for the base's lateral approach error."""
    obj = cfg['place_radius'] + other_radius + cfg['object_gap']
    fingers = cfg['finger_half_span'] + other_radius + cfg['finger_gap']
    return max(obj, fingers) + cfg['lateral_margin']


def free_place_spots(center, size, others, cfg):
    """Free place points on an axis-aligned surface (map frame).
    center (cx, cy), size (sx, sy); others: [(x, y, radius)] objects ON this surface.
    Returns [(x, y, robot_heading, edge, offset)] for every edge, points `inset` inside the edge,
    sampled every `step` along it (keeping `end_margin` from the ends), each at least
    required_clearance() from every other object, sorted per edge by |offset| from the midpoint."""
    cx, cy = center
    hx, hy = size[0] / 2, size[1] / 2
    inset, step, margin = cfg['inset'], cfg['step'], cfg['end_margin']
    out = []

    def offsets(half):          # midpoint first, then outwards: 0, +-step, +-2 step, ...
        n = int(max(0.0, half) / step + 1e-9)
        return [0.0] + [s * k * step for k in range(1, n + 1) for s in (1, -1)]
    for edge, heading in EDGES.items():
        if edge in ('-x', '+x'):
            px = cx - hx + inset if edge == '-x' else cx + hx - inset
            half = hy - margin
            pts = [(px, cy + o, o) for o in offsets(half)]
        else:
            py = cy - hy + inset if edge == '-y' else cy + hy - inset
            half = hx - margin
            pts = [(cx + o, py, o) for o in offsets(half)]
        free = [(x, y, heading, edge, float(o)) for x, y, o in pts
                if all(math.hypot(x - ox, y - oy) >= required_clearance(r, cfg)
                       for ox, oy, r in others)]
        out += sorted(free, key=lambda p: abs(p[4]))
    return out
