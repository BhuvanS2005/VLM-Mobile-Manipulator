"""Pure (ROS-free) RGB-D perception: colour segmentation, 3D back-projection, shape features,
horizontal-surface extraction. All 3D inputs are numpy arrays; frames are handled by the caller."""
from dataclasses import dataclass, field

import cv2
import numpy as np


# ------------------------------------------------------------------ geometry
def backproject(us, vs, depth, K):
    """Pixels (u, v) with planar depth -> Nx3 points in the camera optical frame."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    z = depth
    return np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], axis=-1)


def transform(T, pts):
    return pts @ T[:3, :3].T + T[:3, 3]


def project(T_cam_from_world, K, p_world, shape):
    """World point -> (u, v, z_cam) or None if behind the camera / outside the image."""
    pc = T_cam_from_world[:3, :3] @ p_world + T_cam_from_world[:3, 3]
    if pc[2] <= 0.05:
        return None
    u = K[0, 0] * pc[0] / pc[2] + K[0, 2]
    v = K[1, 1] * pc[1] / pc[2] + K[1, 2]
    h, w = shape[:2]
    if not (0 <= u < w and 0 <= v < h):
        return None
    return u, v, pc[2]


def in_box(pts, box):
    xmin, xmax, ymin, ymax, zmin, zmax = box
    return ((pts[:, 0] > xmin) & (pts[:, 0] < xmax) & (pts[:, 1] > ymin) & (pts[:, 1] < ymax)
            & (pts[:, 2] > zmin) & (pts[:, 2] < zmax))


# ------------------------------------------------------------------ colour
def hsv_mask(hsv, ranges):
    """ranges: flat list of [h_lo, h_hi, s_min, v_min] * n."""
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for i in range(0, len(ranges), 4):
        lo = np.array([ranges[i], ranges[i + 2], ranges[i + 3]], np.uint8)
        hi = np.array([ranges[i + 1], 255, 255], np.uint8)
        mask |= cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))


def color_purity(hsv, comp_mask, ranges):
    """0..1: mean saturation margin of the blob above the threshold (low = washed out / borderline)."""
    s = hsv[..., 1][comp_mask > 0].astype(float)
    s_min = min(ranges[i + 2] for i in range(0, len(ranges), 4))
    if s.size == 0:
        return 0.0
    return float(np.clip((np.median(s) - s_min) / max(1.0, 255 - s_min), 0, 1) * 0.5 + 0.5)


@dataclass
class Blob:
    color: str
    mask: np.ndarray          # full-image uint8 mask of this component
    bbox: tuple               # x, y, w, h
    area: int
    color_conf: float


def find_blobs(rgb, color_ranges, min_px):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    blobs = []
    for color, ranges in color_ranges.items():
        mask = hsv_mask(hsv, ranges)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < min_px:
                continue
            comp = (labels == i).astype(np.uint8)
            blobs.append(Blob(color, comp, (x, y, w, h), int(area),
                              color_purity(hsv, comp, ranges)))
    return blobs, hsv


# ------------------------------------------------------------------ objects
@dataclass
class ObjectObservation:
    color: str
    object_type: str
    type_scores: dict
    color_conf: float
    position: np.ndarray       # object centre estimate (world)
    size: np.ndarray           # width, depth, height
    depth_valid: bool
    n_points: int
    bbox: tuple = (0, 0, 0, 0)
    features: dict = field(default_factory=dict)


def blob_points(blob, depth, K, min_d, max_d):
    vs, us = np.nonzero(blob.mask)
    d = depth[vs, us]
    ok = np.isfinite(d) & (d > min_d) & (d < max_d)
    frac = ok.mean() if d.size else 0.0
    if ok.sum() < 10:
        return None, frac
    us, vs, d = us[ok], vs[ok], d[ok]
    # mask edges can bleed onto the background: keep the dominant depth layer
    med = np.median(d)
    keep = np.abs(d - med) < 0.12
    return backproject(us[keep].astype(float), vs[keep].astype(float), d[keep], K), frac


def circle_fit(u, w):
    """Algebraic (Kasa) circle fit; returns (radius, rms residual)."""
    A = np.column_stack([u, w, np.ones_like(u)])
    b = -(u**2 + w**2)
    try:
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    except np.linalg.LinAlgError:
        return np.inf, np.inf
    cu, cw = -sol[0] / 2, -sol[1] / 2
    r2 = cu**2 + cw**2 - sol[2]
    if r2 <= 0:
        return np.inf, np.inf
    r = np.sqrt(r2)
    res = np.sqrt(np.mean((np.hypot(u - cu, w - cw) - r) ** 2))
    return r, res


def two_line_residual(u, w):
    """Best rms residual of a 1- or 2-segment piecewise-linear fit of w(u) (box faces)."""
    order = np.argsort(u)
    u, w = u[order], w[order]
    best = np.inf
    n = len(u)
    for k in range(3, n - 2, max(1, n // 12)):
        res = 0.0
        for a, b in ((u[:k], w[:k]), (u[k:], w[k:])):
            p = np.polyfit(a, b, 1)
            res += np.sum((np.polyval(p, a) - b) ** 2)
        best = min(best, np.sqrt(res / n))
    p = np.polyfit(u, w, 1)
    return min(best, np.sqrt(np.mean((np.polyval(p, u) - w) ** 2)))


def classify_object(pts_world, cam_pos, cfg):
    """Shape features from world-frame surface points of one blob -> (type, scores, centre, size)."""
    z = pts_world[:, 2]
    z_lo, z_hi = np.percentile(z, 1), np.percentile(z, 99)
    height = z_hi - z_lo
    c = np.median(pts_world, axis=0)
    view = c[:2] - cam_pos[:2]
    view /= max(np.linalg.norm(view), 1e-6)
    lat = np.array([-view[1], view[0]])
    u = (pts_world[:, :2] - c[:2]) @ lat           # lateral coordinate
    w = (pts_world[:, :2] - c[:2]) @ view          # along the viewing direction
    width = np.percentile(u, 98) - np.percentile(u, 2)
    rel = (z - z_lo) / max(height, 1e-6)
    body = (rel > 0.2) & (rel < 0.55)
    top = rel > 0.85
    w_body = (np.percentile(u[body], 98) - np.percentile(u[body], 2)) if body.sum() > 5 else width
    w_top = (np.percentile(u[top], 98) - np.percentile(u[top], 2)) if top.sum() > 5 else w_body
    neck_ratio = w_top / max(w_body, 1e-6)
    feats = {'height': float(height), 'width': float(width), 'neck_ratio': float(neck_ratio)}

    scores = {'bottle': 0.0, 'box': 0.0, 'cylinder': 0.0}
    if height >= cfg['bottle_min_height']:
        scores['bottle'] = 0.6 + (0.4 if neck_ratio < cfg['neck_width_ratio'] else 0.0)
    else:
        mid = (rel > 0.2) & (rel < 0.8)
        r, cres = circle_fit(u[mid], w[mid]) if mid.sum() >= 8 else (np.inf, np.inf)
        lres = two_line_residual(u[mid], w[mid]) if mid.sum() >= 8 else np.inf
        rlo, rhi = cfg['cylinder_radius_range']
        feats.update({'circle_r': float(r), 'circle_res': float(cres), 'line_res': float(lres)})
        curved = rlo <= r <= rhi and cres < 0.8 * lres
        hcue = height > cfg['box_cyl_height_split']
        scores['cylinder'] = 0.6 * curved + 0.4 * hcue
        scores['box'] = 0.6 * (not curved) + 0.4 * (not hcue)
    otype = max(scores, key=scores.get)
    if scores[otype] < 0.5:
        otype = 'unknown'
    # visible surface centroid is biased towards the camera: shift by ~2r/pi along the view
    r_est = (w_body if otype == 'bottle' else width) / 2
    centre = c.copy()
    centre[:2] += view * (2 * r_est / np.pi)
    centre[2] = (z_lo + z_hi) / 2
    depth_ext = np.percentile(w, 98) - np.percentile(w, 2)
    return otype, scores, centre, np.array([width, depth_ext, height]), feats


# ------------------------------------------------------------------ surfaces
@dataclass
class SurfaceObservation:
    surface_type: str
    color: str
    center: np.ndarray
    size: np.ndarray
    area: float
    free_fraction: float
    free_spot: np.ndarray
    free_spot_radius: float
    hsv: tuple


def classify_surface_hsv(h, s, cfg):
    for stype in cfg['surface_types']:
        hlo, hhi, smin, smax = cfg[f'{stype}_hsv']
        if hlo <= h <= hhi and smin <= s <= smax:
            return stype
    return None


def find_surfaces(pts, hsv_px, cfg):
    """pts: Nx3 world points (robot removed); hsv_px: Nx3 matching HSV values.
    Returns SurfaceObservation list for horizontal patches matching a colour signature."""
    zlo, zhi = cfg['surface_z_range']
    cell, tol = cfg['surface_cell'], cfg['surface_z_tol']
    sel = (pts[:, 2] > zlo) & (pts[:, 2] < zhi)
    if sel.sum() < 50:
        return []
    zs = pts[sel, 2]
    hist, edges = np.histogram(zs, bins=np.arange(zlo, zhi + 0.01, 0.01))
    out = []
    used = np.zeros(len(hist), bool)
    for b in np.argsort(hist)[::-1]:
        if hist[b] < 60:
            break
        if used[b]:
            continue
        used[max(0, b - 3):b + 4] = True
        z0 = np.median(zs[(zs >= edges[b]) & (zs < edges[b + 1])])
        on = np.abs(pts[:, 2] - z0) < tol
        if on.sum() < 60:
            continue
        xy = pts[on, :2]
        o = xy.min(axis=0) - cell
        ij = np.floor((xy - o) / cell).astype(int)
        grid = np.zeros(ij.max(axis=0) + 3, np.uint8)
        grid[ij[:, 0], ij[:, 1]] = 1
        n, labels = cv2.connectedComponents(grid, connectivity=8)
        for k in range(1, n):
            # close 1-cell gaps left by pixel subsampling at range
            comp = cv2.morphologyEx((labels == k).astype(np.uint8), cv2.MORPH_CLOSE,
                                    np.ones((3, 3), np.uint8)).astype(bool)
            area = comp.sum() * cell * cell
            if area < cfg['surface_min_area']:
                continue
            cell_of_pt = (labels == k)[ij[:, 0], ij[:, 1]]
            hsv_sel = hsv_px[on][cell_of_pt]
            h, s = float(np.median(hsv_sel[:, 0])), float(np.median(hsv_sel[:, 1]))
            stype = classify_surface_hsv(h, s, cfg)
            if stype is None:
                continue
            # occupancy: points 2..40 cm above the patch inside its cells
            def cells_with(sel):
                m = np.zeros_like(comp)
                if sel.any():
                    aij = np.floor((pts[sel, :2] - o) / cell).astype(int)
                    okk = ((aij >= 0) & (aij < np.array(comp.shape))).all(axis=1)
                    m[aij[okk, 0], aij[okk, 1]] = True
                return m
            above = (pts[:, 2] > z0 + 0.02) & (pts[:, 2] < z0 + 0.40)
            occ = cells_with(above)
            # a vertical structure (wall) sliced at z0 has points above AND below in the same cells
            below = cells_with((pts[:, 2] < z0 - 0.03) & (pts[:, 2] > z0 - 0.30))
            vert = (comp & occ & below).sum() / max(1, comp.sum())
            if vert > cfg.get('surface_max_vertical_fraction', 0.4):
                continue
            free = comp & ~occ
            dist = cv2.distanceTransform(np.pad(free, 1).astype(np.uint8), cv2.DIST_L2, 3)[1:-1, 1:-1]
            fi, fj = np.unravel_index(np.argmax(dist), dist.shape)
            # extent from the patch's own points (cell bounds overestimate by up to one cell per
            # side - measured 9 cm on the placement area in M4); 1-99 percentiles reject strays
            own = xy[cell_of_pt]
            lo = np.percentile(own, 1, axis=0)
            hi = np.percentile(own, 99, axis=0)
            # a vertical wall sliced at z0 gives a long thin strip; real surfaces are 2D
            if min(hi - lo) < cfg.get('surface_min_width', 0.2):
                continue
            out.append(SurfaceObservation(
                surface_type=stype, color=stype if stype != 'table' else 'wood',
                center=np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, z0]),
                size=np.array([hi[0] - lo[0], hi[1] - lo[1], 0.0]), area=float(area),
                free_fraction=float(free.sum() / max(1, comp.sum())),
                free_spot=np.array([*(o + (np.array([fi, fj]) + 0.5) * cell), z0]),
                free_spot_radius=float(max(0.0, dist[fi, fj] - 0.5) * cell), hsv=(h, s)))
    # one physical surface can produce patches in adjacent z bins: keep the largest
    out.sort(key=lambda s: -s.area)
    merged = []
    for s in out:
        if not any(abs(s.center[2] - m.center[2]) < 0.05 and
                   np.all(np.abs(s.center[:2] - m.center[:2]) < (m.size[:2] + s.size[:2]) / 2)
                   for m in merged):
            merged.append(s)
    out = merged
    # a patch with another patch stacked above it (same footprint) is a shelf level
    for a in out:
        for b in out:
            if b is not a and b.center[2] > a.center[2] + 0.2 and \
                    np.linalg.norm(b.center[:2] - a.center[:2]) < 0.3 and a.surface_type == 'table':
                a.surface_type = 'shelf'
    return out
