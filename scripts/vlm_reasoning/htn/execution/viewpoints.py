"""Where the simulated robot stops in a room to take its camera views.

A small room is searched from one point: navbim's room centre, or the
nearest point with enough clearance when the centre is blocked (free_goal).
One point cannot cover a large open-plan room (the IDAC Workspace is
156 m²: from its centre, the kitchen alcove behind the Printer room wall is
out of sight), so a room larger than `area_per_viewpoint` gets
k = ceil(area / area_per_viewpoint) viewpoints:

  1. the cells of the room's navbim map with at least `min_clearance` to
     anything not free are the places the robot can stand;
  2. these cells are split into k groups of nearby cells (k-means on the
     cell positions, deterministic start: the cell nearest the room centre,
     then each time the cell farthest from those chosen), so every group
     covers a similar share of the room's free floor;
  3. each group's viewpoint is its cell nearest the group's mean position
     (for an L-shaped group the mean itself may lie outside it).

Only the free-space map is used: furniture that the navbim map does not
contain (e.g. objects added to the Gazebo world only) is unknown here, so a
viewpoint can land on it; the robot then cannot reach that viewpoint and
the camera backend skips it.

No ROS imports, so the tests can use it.

Status: not used by the pipeline yet (the camera backend still searches every
room from one point); no tests yet.
"""

import math
from pathlib import Path

GOAL_CLEARANCE_M = 0.45          # wanted distance from a stop point to the nearest non-free map cell
DEFAULT_AREA_PER_VIEWPOINT = 40.0  # m²; a larger room gets ceil(area / this) viewpoints


def load_clearance(map_yaml):
    """Room map (map_server yaml + image) -> (clearance array in m, resolution,
    origin (x, y), height in cells). clearance = distance of each free cell to
    the nearest non-free (occupied or unknown) cell; 0 for non-free cells."""
    import cv2
    import numpy as np
    import yaml

    meta = yaml.safe_load(Path(map_yaml).read_text())
    img = cv2.imread(str(Path(map_yaml).parent / meta["image"]), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(Path(map_yaml).parent / meta["image"])
    occ = (255.0 - img) / 255.0 if not meta.get("negate", 0) else img / 255.0
    free = (occ < meta["free_thresh"]).astype(np.uint8)
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    return cv2.distanceTransform(free, cv2.DIST_L2, 5) * res, res, (ox, oy), img.shape[0]


def _cell_xy(rows, cols, res, origin, height):
    return origin[0] + (cols + 0.5) * res, origin[1] + (height - rows - 0.5) * res


def free_goal(xy, map_yaml, min_clearance=GOAL_CLEARANCE_M):
    """Goal in a room map: `xy` itself if its cell is free and at least
    `min_clearance` from every non-free cell, else the nearest cell that is;
    if no cell is, the cell with the most clearance.
    -> ((x, y), clearance_m, moved)"""
    import numpy as np

    clear, res, (ox, oy), h = load_clearance(map_yaml)
    w = clear.shape[1]
    c, r = int((xy[0] - ox) / res), h - 1 - int((xy[1] - oy) / res)
    here = clear[r, c] if 0 <= r < h and 0 <= c < w else 0.0
    if here >= min_clearance:
        return tuple(xy), float(here), False
    rows, cols = np.nonzero(clear >= min(min_clearance, clear.max()))
    xs, ys = _cell_xy(rows, cols, res, (ox, oy), h)
    k = int(np.argmin(np.hypot(xs - xy[0], ys - xy[1])))
    return (float(xs[k]), float(ys[k])), float(clear[rows[k], cols[k]]), True


def viewpoint_count(area_m2, area_per_viewpoint=DEFAULT_AREA_PER_VIEWPOINT):
    """ceil(area / area_per_viewpoint), at least 1; 1 when either is unknown
    or area_per_viewpoint <= 0 (= one viewpoint per room)."""
    if not area_m2 or not area_per_viewpoint or area_per_viewpoint <= 0:
        return 1
    return max(1, math.ceil(area_m2 / area_per_viewpoint - 1e-9))


def split_viewpoints(points, k, start, iterations=50):
    """k viewpoints for standing positions `points` (N x 2 array): k-means
    with a deterministic farthest-point start from the point nearest
    `start`; each viewpoint is the member point nearest its group's mean.
    -> list of k (x, y), or fewer if there are fewer points."""
    import numpy as np

    pts = np.asarray(points, float)
    k = min(k, len(pts))
    if k <= 0:
        return []
    first = int(np.argmin(np.hypot(*(pts - np.asarray(start, float)).T)))
    centres = [pts[first]]
    dist = np.hypot(*(pts - centres[0]).T)
    while len(centres) < k:
        nxt = int(np.argmax(dist))
        centres.append(pts[nxt])
        dist = np.minimum(dist, np.hypot(*(pts - pts[nxt]).T))
    centres = np.array(centres)
    for _ in range(iterations):
        label = np.argmin(((pts[:, None, :] - centres[None, :, :]) ** 2).sum(-1), axis=1)
        new = np.array([pts[label == j].mean(0) if np.any(label == j) else centres[j] for j in range(k)])
        if np.allclose(new, centres):
            break
        centres = new
    label = np.argmin(((pts[:, None, :] - centres[None, :, :]) ** 2).sum(-1), axis=1)
    out = []
    for j in range(k):
        members = pts[label == j]
        if len(members):
            m = members[int(np.argmin(np.hypot(*(members - centres[j]).T)))]
            out.append((float(m[0]), float(m[1])))
    return out


def room_viewpoints(map_yaml, goal, area_m2, area_per_viewpoint=DEFAULT_AREA_PER_VIEWPOINT,
                    min_clearance=GOAL_CLEARANCE_M, max_points=20000):
    """Viewpoints of one room: [goal] for a room of at most
    area_per_viewpoint (unchanged single stop), else viewpoint_count(area)
    points from split_viewpoints over the room map's cells with at least
    min_clearance (or, if there are none, the cells with the most
    clearance). `goal` is the room's single stop point (free_goal of the
    centre); it seeds the split."""
    import numpy as np

    k = viewpoint_count(area_m2, area_per_viewpoint)
    if k == 1:
        return [tuple(goal)]
    clear, res, origin, h = load_clearance(map_yaml)
    rows, cols = np.nonzero(clear >= min(min_clearance, clear.max()))
    if len(rows) > max_points:                        # thin out very large maps, evenly
        step = math.ceil(len(rows) / max_points)
        rows, cols = rows[::step], cols[::step]
    xs, ys = _cell_xy(rows, cols, res, origin, h)
    return split_viewpoints(np.column_stack([xs, ys]), k, goal) or [tuple(goal)]


def polygon_area(polygon):
    """Area of a polygon [(x, y), ...] (shoelace)."""
    return abs(sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]))) / 2


def visit_order(points, start):
    """`points` in nearest-neighbour order from `start` (the robot's position)."""
    left, here, out = list(points), tuple(start), []
    while left:
        nxt = min(left, key=lambda p: math.dist(here, p))
        left.remove(nxt)
        out.append(nxt)
        here = nxt
    return out
