"""Frontier detection: where should the robot go next to see something new? No ROS.

A **frontier** is the border between space the robot knows is free and space it hasn't seen:
a free cell with an unknown neighbour. Driving to one lets the LiDAR see into the unknown
part, so the map grows; when no reachable frontier is left, the map is complete.

`find_frontiers()` works on an occupancy grid as `/map` publishes it (row i = y, column
j = x, values -1 unknown or 0-100 % occupied) and:

1. **marks frontier cells**: free cells (< `free_threshold`) with an unknown 4-neighbour
   (4, not 8, so unknown space seen only diagonally past a wall corner doesn't count),
   ignoring **holes**: unknown regions smaller than `min_unknown_area_m2` that don't reach
   the edge of the grid (cells inside a room the laser happened to miss, not unexplored
   space);
2. **groups** touching frontier cells into clusters (8-connectivity, `scipy.ndimage.label`);
3. **drops small clusters**: narrower than `min_size_m` (about the robot's width), usually
   holes in the laser data rather than real openings;
4. computes the **driving distance** from the robot to every free cell (Dijkstra on an
   8-connected grid of free cells whose centre is at least `robot_radius` from the nearest
   wall cell's edge, so a frontier behind a wall is as far as the way round it, and one
   behind a gap the robot can't fit through is unreachable);
5. picks a **goal** per cluster: the reachable cluster cell nearest the cluster's centroid;
6. **scores** each cluster: `gain_weight · size − distance_weight · distance` (size and
   distance in metres): big openings close by first.

The grid may grow and move between calls (the SLAM map grows while the robot drives), so
nothing here keeps state: each call is independent, and positions go in and out in metres.
"""
from dataclasses import dataclass, field
import math

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra


@dataclass
class FrontierConfig:
    # % occupancy below which a cell counts as free. Not the grid's own free_p (25 %): one
    # laser pass only takes a cell from 50 % to 40 %, so the edge of what was just seen,
    # where frontiers are, stays above 25 % and none were found (an empty map looked
    # "complete"). Below 50 % = more free evidence than wall evidence. Nav2's static layer
    # treats everything below occupied_threshold as free anyway.
    free_threshold: int = 50
    occupied_threshold: int = 65      # % from which a cell is a wall (grid occupied_p)
    # m; clearance the robot's centre needs from walls: a little more than Nav2's planner
    # requires (half the 0.22 m width + its 2 cm footprint padding = 0.13), so the explorer
    # never picks a frontier the planner can't reach. (0.20, the circumscribed radius, i.e.
    # room to turn anywhere, marked everything behind the boxes' 0.33-0.40 m gaps
    # unreachable: 77 % coverage; 0.17 still closed maze_3's 0.375 m gaps beside a box,
    # because the SLAM map's walls are thicker than the real ones: 73 %.)
    robot_radius: float = 0.15
    min_size_m: float = 0.25          # m; clusters smaller than this (cells · resolution) dropped
    min_unknown_area_m2: float = 0.1  # enclosed unknown regions smaller than this are holes
    gain_weight: float = 1.0          # per m of frontier
    distance_weight: float = 1.0      # per m of driving
    start_search_m: float = 0.5       # robot cell blocked (near a wall): nearest passable cell
    blacklist_radius: float = 0.5     # m; goals this close to a blacklisted point are skipped


@dataclass
class Frontier:
    cells: np.ndarray                 # (N, 2) grid indices (i, j) of the cluster's cells
    size: float                       # m: number of cells · resolution
    centroid: tuple                   # (x, y) m
    goal: tuple = None                # (x, y) m: reachable cell nearest the centroid
    distance: float = math.inf        # m of driving to the goal; inf = unreachable
    score: float = -math.inf
    blacklisted: bool = False

    @property
    def reachable(self):
        return math.isfinite(self.distance)


@dataclass
class FrontierResult:
    frontiers: list = field(default_factory=list)   # best first: reachable, then the rest
    frontier_mask: np.ndarray = None                # frontier cells before size filtering
    passable: np.ndarray = None                     # cells the robot's centre may occupy
    distance: np.ndarray = None                     # m from the robot, inf = unreachable
    start: tuple = None                             # (i, j) Dijkstra started from, or None

    @property
    def best(self):
        """Best reachable, non-blacklisted frontier, or None: mapping complete."""
        for f in self.frontiers:
            if f.reachable and not f.blacklisted:
                return f
        return None


def cell_center(i, j, resolution, origin):
    return (origin[0] + (np.asarray(j) + 0.5) * resolution,
            origin[1] + (np.asarray(i) + 0.5) * resolution)


def frontier_cells(grid, cfg, resolution=0.05):
    """Boolean mask: free cells next to unknown space that is not a small enclosed hole.

    Outside the grid counts as unknown, and an unknown region touching the grid's edge is
    never a hole (it continues beyond what the map holds).
    """
    four = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]])
    labels, n = ndimage.label(np.pad(grid < 0, 1, constant_values=True), structure=four)
    # The padding ring is one region (label 1 at the corner): everything touching the edge.
    area = np.bincount(labels.ravel(), minlength=n + 1) * resolution ** 2
    big = area >= cfg.min_unknown_area_m2
    big[labels[0, 0]] = True
    big[0] = False                                   # label 0 = known cells
    unknown = big[labels]
    free = (grid >= 0) & (grid < cfg.free_threshold)
    near_unknown = (unknown[:-2, 1:-1] | unknown[2:, 1:-1] |
                    unknown[1:-1, :-2] | unknown[1:-1, 2:])
    return free & near_unknown


def passable_cells(grid, resolution, cfg):
    """Free cells whose centre is at least robot_radius from the edge of every wall cell."""
    free = (grid >= 0) & (grid < cfg.free_threshold)
    walls = grid >= cfg.occupied_threshold
    if not walls.any():
        return free
    # Distance between cell centres, minus half a cell: to the wall cell's edge.
    clearance = (ndimage.distance_transform_edt(~walls) - 0.5) * resolution
    return free & (clearance >= cfg.robot_radius)


def grid_distances(passable, resolution, start):
    """Driving distance (m) from `start` (i, j) to every cell through passable cells.

    8-connected: straight steps cost one resolution, diagonal steps √2 of it.
    """
    h, w = passable.shape
    index = -np.ones((h, w), dtype=np.int64)
    ii, jj = np.nonzero(passable)
    index[ii, jj] = np.arange(len(ii))
    rows, cols, costs = [], [], []
    for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):        # each undirected edge once
        ni, nj = ii + di, jj + dj
        ok = (ni >= 0) & (ni < h) & (nj >= 0) & (nj < w)
        ok[ok] = passable[ni[ok], nj[ok]]
        rows.append(index[ii[ok], jj[ok]])
        cols.append(index[ni[ok], nj[ok]])
        costs.append(np.full(int(ok.sum()), resolution * math.hypot(di, dj)))
    n = len(ii)
    graph = coo_matrix((np.concatenate(costs), (np.concatenate(rows), np.concatenate(cols))),
                       shape=(n, n)).tocsr()
    d = dijkstra(graph, directed=False, indices=index[start])
    out = np.full((h, w), np.inf)
    out[ii, jj] = d
    return out


def _start_cell(passable, robot_ij, resolution, cfg):
    """The robot's cell, or the nearest passable cell within start_search_m."""
    i, j = robot_ij
    h, w = passable.shape
    if 0 <= i < h and 0 <= j < w and passable[i, j]:
        return (i, j)
    r = int(math.ceil(cfg.start_search_m / resolution))
    i0, i1, j0, j1 = max(0, i - r), min(h, i + r + 1), max(0, j - r), min(w, j + r + 1)
    if i0 >= i1 or j0 >= j1:
        return None
    pi, pj = np.nonzero(passable[i0:i1, j0:j1])
    if len(pi) == 0:
        return None
    d = np.hypot(pi + i0 - i, pj + j0 - j)
    k = int(np.argmin(d))
    if d[k] > r:
        return None
    return (int(pi[k] + i0), int(pj[k] + j0))


def find_frontiers(grid, resolution, origin, robot_xy, cfg=None, blacklist=()):
    """Frontier clusters of `grid`, best first, with a goal and driving distance each.

    grid: (H, W) int array, -1 unknown, 0-100 occupancy (row i = y, column j = x).
    origin: (x, y) of the lower-left corner of cell (0, 0). robot_xy: (x, y) in the same
    frame. blacklist: (x, y) points (e.g. goals that failed); clusters whose goal is within
    blacklist_radius of one are kept but marked and never returned by `best`.
    """
    cfg = cfg or FrontierConfig()
    grid = np.asarray(grid)
    result = FrontierResult()
    result.frontier_mask = frontier_cells(grid, cfg, resolution)
    result.passable = passable_cells(grid, resolution, cfg)
    robot_ij = (int(math.floor((robot_xy[1] - origin[1]) / resolution)),
                int(math.floor((robot_xy[0] - origin[0]) / resolution)))
    result.start = _start_cell(result.passable, robot_ij, resolution, cfg)
    if result.start is not None:
        result.distance = grid_distances(result.passable, resolution, result.start)
    else:
        result.distance = np.full(grid.shape, np.inf)

    labels, n = ndimage.label(result.frontier_mask, structure=np.ones((3, 3)))
    blacklist = [tuple(p) for p in blacklist]
    for k in range(1, n + 1):
        cells = np.argwhere(labels == k)
        size = len(cells) * resolution
        if size < cfg.min_size_m:
            continue
        cx, cy = cell_center(cells[:, 0], cells[:, 1], resolution, origin)
        f = Frontier(cells=cells, size=size, centroid=(float(cx.mean()), float(cy.mean())))
        d = result.distance[cells[:, 0], cells[:, 1]]
        ok = np.isfinite(d)
        if ok.any():
            # Reachable cell nearest the centroid (straight-line), not the nearest one to
            # the robot: the middle of an opening sees most of what lies behind it.
            gx, gy = cx[ok], cy[ok]
            m = int(np.argmin(np.hypot(gx - f.centroid[0], gy - f.centroid[1])))
            f.goal = (float(gx[m]), float(gy[m]))
            f.distance = float(d[ok][m])
            f.score = cfg.gain_weight * size - cfg.distance_weight * f.distance
            f.blacklisted = any(math.hypot(f.goal[0] - bx, f.goal[1] - by)
                                < cfg.blacklist_radius for bx, by in blacklist)
        result.frontiers.append(f)
    result.frontiers.sort(key=lambda f: (not f.reachable, f.blacklisted, -f.score))
    return result
