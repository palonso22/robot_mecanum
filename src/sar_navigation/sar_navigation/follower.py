"""Path follower for a mecanum robot, checked against the raw LiDAR points. No ROS.

Why our own: Nav2's Regulated Pure Pursuit only drives forward and turns, so with its heading
off it turns on the spot first; in the 0.33-0.55 m gaps beside the boxes there is no room for
that (a turning 0.32 x 0.22 m rectangle sweeps a 0.39 m circle) and it got stuck. DWB could
move sideways but stalled on its Oscillation critic and checks a 2.5 cm costmap. This
follower moves the way a mecanum robot can, and checks every command against the LiDAR
points themselves.

Every cycle, `follow()`:

1. **carrot**: walks `lookahead` metres along the path from the path point nearest the robot
   (the goal itself near the end);
2. **wish**: translate straight toward the carrot (forward *and* sideways speed, so no turn
   is needed to change direction), at `max_speed`, slower within `approach_dist` of the
   goal; turn toward the path's direction at the carrot (so the camera looks where the robot
   goes), proportional to the heading error, but at most `max_turn_speed` / speed while
   translating (the drive can't swing a fast robot-frame velocity round with the turn);
3. **candidates**, most to least like the wish: the wish; the same translation turning half
   as much, and not turning; then the same at 60 % and 30 % speed; then **hugging the path**:
   toward carrots only `close_lookaheads` ahead, and along the path's direction at the
   nearest point (a carrot 0.4 m ahead cuts corners: round a wall's tip the straight line to
   it crosses the tip, while the planned path bends round it); then **lining up**: turning
   on the spot toward the path's direction (so the robot enters a narrow gap straight, not
   corners first); then sliding 45 degrees either side of the wish; finally, if the heading
   is far off, turning on the spot as fast as allowed;
4. **check**: each candidate is held for `horizon` seconds; at every `dt` along it, the
   footprint (plus `margin`) must not contain a LiDAR point. With the robot's velocity
   known, the candidate is reached from it at the drive's acceleration limit and braked
   from after the horizon (`trajectory_clearance`): the robot can't stop at once, and a
   stop checked as instant let it reach a wall end. If the robot is already closer
   than `margin` to something (it squeezed through a gap), a candidate is still fine as long
   as it never gets closer than it is now;
5. the **first candidate that passes** is the command;
6. **holonomic fan** (none passed): translations without turning, fanned out from the carrot
   direction in `fan_step` steps up to `fan_max` either side (sliding along a wall, edging
   diagonally back from a corner), nearest the wish first, at 60 % and 30 % speed. In the
   recorded runs the robot stopped 2-3 cm from a wall corner with every listed move passing
   closer than the margin, while a slide parallel to the wall was free. None passes: blocked.

**Turning near walls** (ideas from the jar_challenge's narrow-passage manoeuvre):

- *no room to turn* (the nearest point closer to the robot's centre than its corners reach
  when turning, plus `margin`): the wish doesn't turn, the robot only translates; turning
  with corners 2 cm from a wall corner is how it got stuck;
- *tight* (less than `tight_turn_room` of room): the heading lines up with the path's
  **axis, front or back**, whichever is nearer, with `axis_hysteresis` (the footprint is
  symmetric and a mecanum robot drives backwards as well), so it never turns much more
  than 90 degrees there; and a
  candidate that turns must leave the robot **able to go on**: from where the turn ends, a
  `continue_check` m translation toward the carrot must keep the margin. A turn that hits
  nothing can still leave the robot diagonal in a gap with no way out (the jar_challenge's
  note: a 0.43 m box-wall gap, a free turn, then 0.39 m across and stuck). Turn outside the
  gap, not inside. Away from walls the robot faces where it goes (the camera looks ahead).

**Gap mode** (narrow passages, measured from the LiDAR): `find_gap()` walks the path from
just behind the robot to `gap_lookahead` ahead and, at each point, takes the nearest LiDAR
point on each side within a thin band across the path. The narrowest such pair is the gap:
its width is their distance, its centre their midpoint, its axis the direction through
it (perpendicular to the line joining them). Below `gap_width`, instead of the carrot:

- *approach* (not lined up): go to an entry point `gap_entry` before the centre, on the
  axis, turning to face along the axis on the way (there is room to turn before the gap, not
  inside it);
- *pass* (lined up, within `gap_align`, wherever it is before the gap): drive along the axis
  at `gap_speed` and use sideways speed to stay on the centre line, heading held on the axis;
- the gap is left behind once the robot's centre is `gap_exit` past it.

The footprint check stays the last guard: a gap command that fails it falls back to the
normal candidates.

Positions: path and pose in the map frame; LiDAR points in the robot's frame
(base_footprint: x forward, y left).
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class FollowerConfig:
    length: float = 0.32              # m, footprint (x)
    width: float = 0.22               # m, footprint (y)
    # m kept between the footprint and any LiDAR point. 2 cm: the boxes leave gaps of 0.275 m
    # to the walls (2.75 cm a side for the 0.22 m robot); the global costmap's footprint is
    # padded by the same 2 cm (nav2.yaml) so the planner only uses gaps this follower drives.
    margin: float = 0.02
    # The scan is up to ~0.1 s old when a command is checked: the robot has moved that much
    # further than the check knows. Above `near_max_speed` (the speed near walls, where 2 cm
    # was tested in every run) the margin needed grows by this x the extra speed: 3 cm at
    # 0.25 m/s, 5.5 at 0.5. At 0.5 m/s with a flat 2 cm a maze_4 run passed a wall corner at
    # 0.8 cm. Growing from zero speed instead pushed tight spots into sideways dithering.
    scan_latency: float = 0.1         # s
    lookahead: float = 0.4            # m along the path
    close_lookaheads: tuple = (0.2, 0.1)   # m; nearer carrots tried when the wish is blocked
    max_speed: float = 0.5            # m/s, translation (any direction), in the open
    min_speed: float = 0.05           # m/s, slowest useful translation
    approach_dist: float = 0.4        # m from the goal where the speed starts to drop
    max_turn: float = 1.0             # rad/s
    # Turning while translating: at most this speed x turn rate (m/s x rad/s), so at 0.5 m/s
    # at most 0.5 rad/s. The command is in the robot's frame and the drive changes it at
    # ~1 m/s^2: turning at 1 rad/s at 0.5 m/s the actual motion swung round with the robot,
    # up to opposite the command, and the robot curled off the path in loops (generated maze
    # 2, the return home: 3600 deg turned in 34 m). Turning on the spot is not limited.
    max_turn_speed: float = 0.25
    # Near walls the heading lines up with the path's axis, front or back (`tight`); the
    # side chosen only changes once the other one is this much nearer (hysteresis; follow's
    # `memory`): at 90 deg off, the target used to jump 180 deg back and forth.
    axis_hysteresis: float = 0.35     # rad (20 deg)
    turn_gain: float = 1.5            # rad/s per rad of heading error
    face_path_until: float = 0.3      # m from the goal; nearer, heading is left alone
    # The heading aims at the path's direction this far ahead (further than the carrot): the
    # robot is then already turned the right way when it reaches a narrow gap, instead of
    # arriving diagonally with no room left to turn (0.30 m gaps need it within ~10 deg).
    face_lookahead: float = 0.8
    # Heading off by more than this while the wish would come within `tight` of something:
    # line up on the spot first, while there is still room to turn.
    align_first_error: float = 0.35   # rad (20 deg)
    tight: float = 0.10               # m
    # Within `near` of anything, cap turning and speed: the scan is up to ~0.1 s old when
    # used, and at 1 rad/s a corner (0.19 m from the centre) moves 1.9 cm in that time,
    # nearly the whole margin (maze_3: a turn near a wall end came within 1 mm).
    near: float = 0.06                # m
    near_max_turn: float = 0.4        # rad/s
    near_max_speed: float = 0.15      # m/s
    spin_heading_error: float = 1.2   # rad; above this, turning on the spot is a candidate
    horizon: float = 0.6              # s each candidate is projected ahead
    # The drive's acceleration limit (the simulator's MecanumDrive: 1 m/s^2; turning, from the
    # recorded runs, ~1 rad/s^2). Used when the current velocity is known: a command is checked
    # as reached from it at this rate, then braked from (trajectory_clearance).
    accel: float = 1.0                # m/s^2
    turn_accel: float = 1.0           # rad/s^2
    dt: float = 0.1                   # s between checked poses
    check_radius: float = 1.0         # m; LiDAR points farther than this are ignored
    # Gap mode
    gap_width: float = 0.45           # m; narrower = gap mode (11 cm a side for the robot)
    gap_lookahead: float = 1.0        # m of path searched ahead
    gap_behind: float = 0.25          # m of path searched behind (while inside the gap)
    gap_band: float = 0.04            # m; half-thickness of the band across the path
    gap_side_max: float = 0.4         # m; side points farther than this don't make a gap
    gap_entry: float = 0.35           # m before the gap's centre where the robot lines up
    gap_exit: float = 0.25            # m past the gap's centre where gap mode ends
    gap_align: float = 0.15           # rad (~9 deg) lined up enough to pass
    gap_speed: float = 0.15           # m/s through the gap
    gap_center_gain: float = 2.0      # 1/s, sideways speed per m off the centre line
    # Holonomic fan (when every candidate is blocked)
    fan_step: float = 0.26            # rad (15 deg)
    # rad either side of the carrot direction (105 deg). Not all the way round as in the
    # jar_challenge: backing straight out of a dead end made the follower dither (back, then
    # forward again) until the progress timeout; backing out is the navigator's recovery.
    fan_max: float = 1.83
    # Turning near walls
    tight_turn_room: float = 0.10     # m of room to turn; less: axis heading, turn check
    # ... and at most this speed: the narrow-gap behaviour was tuned at 0.25 m/s, and the
    # scan is up to ~0.1 s old when used (5 cm at 0.5 m/s, more than the margin).
    tight_max_speed: float = 0.25
    continue_check: float = 0.15      # m translated toward the carrot after a turn


@dataclass
class Gap:
    """A narrow passage, in the robot frame."""
    width: float                      # m between the two side points
    center: tuple                     # (x, y)
    axis: float                       # rad, direction through the gap (along the path)
    left: tuple                       # (x, y) nearest point on the left
    right: tuple                      # (x, y) nearest point on the right

    def frame(self):
        """(distance of the robot past the centre along the axis, robot's offset left of
        the centre line), both m."""
        ax, ay = math.cos(self.axis), math.sin(self.axis)
        cx, cy = self.center
        return -(cx * ax + cy * ay), -(-cx * ay + cy * ax)


@dataclass
class Command:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    blocked: bool = False
    carrot: tuple = None              # (x, y) map
    reason: str = ""
    clearance: float = math.inf       # m, footprint to nearest point now
    gap: Gap = None                   # the gap being passed, if in gap mode

    @property
    def stop(self):
        return self.vx == 0.0 and self.vy == 0.0 and self.wz == 0.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def nearest_index(path, xy, start=0):
    """Index of the path point nearest `xy`, searching from `start` on (progress only goes
    forward, so a path that comes back near itself doesn't make the robot jump back)."""
    d = np.hypot(path[start:, 0] - xy[0], path[start:, 1] - xy[1])
    return start + int(np.argmin(d))


def carrot_point(path, index, lookahead):
    """(point, path heading there, distance left to the goal along the path)."""
    seg = np.hypot(*np.diff(path[index:], axis=0).T) if len(path) - index > 1 else np.zeros(0)
    left = float(seg.sum())
    acc, k = 0.0, index
    while k < len(path) - 1 and acc + seg[k - index] < lookahead:
        acc += seg[k - index]
        k += 1
    if k >= len(path) - 1:
        p = path[-1]
        a, b = (path[-2], path[-1]) if len(path) > 1 else (path[-1], path[-1])
    else:
        t = (lookahead - acc) / max(seg[k - index], 1e-9)
        p = path[k] + t * (path[k + 1] - path[k])
        a, b = path[k], path[k + 1]
    heading = math.atan2(b[1] - a[1], b[0] - a[0]) if np.any(a != b) else None
    return (float(p[0]), float(p[1])), heading, left


def footprint_clearance(points, cfg, pose=(0.0, 0.0, 0.0)):
    """Smallest distance (m) from the footprint at `pose` (in the robot's current frame) to
    the points; 0 when a point is inside."""
    if len(points) == 0:
        return math.inf
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    px, py = points[:, 0] - x, points[:, 1] - y
    lx, ly = c * px + s * py, -s * px + c * py              # into the footprint's frame
    dx = np.maximum(np.abs(lx) - cfg.length / 2, 0.0)
    dy = np.maximum(np.abs(ly) - cfg.width / 2, 0.0)
    return float(np.hypot(dx, dy).min())


def _step(x, y, th, vx, vy, wz, dt):
    """Exact constant-twist motion over dt (velocities in the moving robot frame)."""
    if abs(wz) > 1e-6:
        th2 = th + wz * dt
        x += (vx * (math.sin(th2) - math.sin(th)) + vy * (math.cos(th2) - math.cos(th))) / wz
        y += (-vx * (math.cos(th2) - math.cos(th)) + vy * (math.sin(th2) - math.sin(th))) / wz
        return x, y, th2
    c, s = math.cos(th), math.sin(th)
    return x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt, th


def _ramp(v, target, rate):
    return v + max(-rate, min(rate, target - v))


def trajectory_clearance(points, vx, vy, wz, cfg, velocity=None):
    """Smallest footprint clearance over the poses reached holding (vx, vy, wz) for
    `horizon` s.

    velocity: the robot's current (vx, vy, wz), or None for an instant change. Given, the
    robot gets there the way it really does: from `velocity` toward the command at `accel` /
    `turn_accel` (the drive's limit), held to the horizon, then **braking** to a stop at the
    same rate, so whatever is chosen, a stop that keeps clear is still possible after it.
    Without this the robot came within 2 and 6 mm of a wall end: checked as instant, a stop
    at 7 cm took 0.4 s and the 7 cm at 0.45 m/s (generated mazes 3 and 4)."""
    x = y = th = 0.0
    worst = math.inf
    n = int(round(cfg.horizon / cfg.dt))
    if velocity is None:
        for _ in range(n):
            x, y, th = _step(x, y, th, vx, vy, wz, cfg.dt)
            worst = min(worst, footprint_clearance(points, cfg, (x, y, th)))
        return worst
    v = [float(c) for c in velocity]
    rates = (cfg.accel * cfg.dt, cfg.accel * cfg.dt, cfg.turn_accel * cfg.dt)
    target = (vx, vy, wz)
    k = 0
    while k < n or any(abs(c) > 1e-6 for c in v):
        if k == n:
            target = (0.0, 0.0, 0.0)                        # horizon over: brake
        new = [_ramp(v[i], target[i], rates[i]) for i in range(3)]
        mid = [(a + b) / 2 for a, b in zip(v, new)]
        x, y, th = _step(x, y, th, *mid, cfg.dt)
        v = new
        worst = min(worst, footprint_clearance(points, cfg, (x, y, th)))
        k += 1
    return worst


def candidates(dir_robot, speed, wz, heading_error, cfg, close_dirs=()):
    """(vx, vy, wz, label) from most to least like the wish. close_dirs: (direction, label)
    of path-hugging alternatives, in the robot frame."""
    out = []
    for scale in (1.0, 0.6, 0.3):
        v = max(speed * scale, cfg.min_speed)
        for wfac in (1.0, 0.5, 0.0):
            out.append((v * dir_robot[0], v * dir_robot[1], wz * wfac,
                        f"toward carrot {int(100 * scale)} % turn {int(100 * wfac)} %"))
    for d, label in close_dirs:
        for scale in (0.6, 0.3):
            v = max(speed * scale, cfg.min_speed)
            out.append((v * d[0], v * d[1], 0.0, f"{label} {int(100 * scale)} %"))
    if abs(heading_error) > 0.05:                          # line up with the path
        w = math.copysign(max(abs(cfg.turn_gain * heading_error), 0.3), heading_error)
        out.append((0.0, 0.0, max(-cfg.max_turn, min(cfg.max_turn, w)), "line up"))
    for side in (1, -1):                                   # slide past an obstacle
        a = math.atan2(dir_robot[1], dir_robot[0]) + side * math.pi / 4
        v = max(0.6 * speed, cfg.min_speed)
        out.append((v * math.cos(a), v * math.sin(a), 0.0,
                    f"slide {'left' if side > 0 else 'right'}"))
    if abs(heading_error) > cfg.spin_heading_error and wz != 0.0:
        out.append((0.0, 0.0, wz, "turn on the spot"))
    return out


def fan(dir_robot, speed, cfg):
    """Translations without turning, fanned out from `dir_robot`, nearest first."""
    out = []
    base = math.atan2(dir_robot[1], dir_robot[0])
    n = int(round(cfg.fan_max / cfg.fan_step))
    for k in range(1, n + 1):
        for side in (1, -1):
            a = base + side * k * cfg.fan_step
            for scale in (0.6, 0.3):
                v = max(speed * scale, cfg.min_speed)
                out.append((v * math.cos(a), v * math.sin(a), 0.0,
                            f"fan {side * math.degrees(k * cfg.fan_step):+.0f} deg "
                            f"{int(100 * scale)} %"))
    return out


def can_go_on(points, vx, vy, wz, direction, cfg, need, heading_error=0.0):
    """Whether, after the turn of (vx, vy, wz), the robot can still translate
    `continue_check` m toward `direction` (unit vector in the current robot frame) keeping
    `need`. A turn toward the target heading is judged where it ends, lined up (halfway
    through, the robot is diagonal and can't go anywhere, which is why it is turning);
    any other turn, after the horizon."""
    if abs(wz) < 1e-6:
        return True
    th = wz * cfg.horizon
    if heading_error * wz > 0 and abs(heading_error) > abs(th):
        th = heading_error                                  # judged once lined up
    x, y = vx * cfg.horizon, vy * cfg.horizon           # small-angle end point (enough here)
    steps = max(int(round(cfg.continue_check / 0.03)), 1)
    for k in range(1, steps + 1):
        d = cfg.continue_check * k / steps
        pose = (x + direction[0] * d, y + direction[1] * d, th)
        if footprint_clearance(points, cfg, pose) < need:
            return False
    return True


def turn_room(points, cfg):
    """m between the circle the footprint's corners sweep when turning on the spot (plus
    `margin`) and the nearest point; negative: no room to turn."""
    if len(points) == 0:
        return math.inf
    reach = math.hypot(cfg.length / 2, cfg.width / 2) + cfg.margin
    return float(np.hypot(points[:, 0], points[:, 1]).min() - reach)


def find_gap(path, index, pose, points, cfg):
    """The narrowest passage along the path near the robot (Gap, robot frame), or None if
    nothing is narrower than gap_width."""
    if len(points) == 0 or len(path) < 2:
        return None
    c, s = math.cos(pose[2]), math.sin(pose[2])
    rel = path - np.asarray(pose[:2])
    local = np.stack([c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]], 1)
    seg = np.hypot(*np.diff(local, axis=0).T)
    along = np.concatenate([[0.0], np.cumsum(seg)]) - np.concatenate([[0.0], np.cumsum(seg)])[index]
    ks = np.nonzero((along >= -cfg.gap_behind) & (along <= cfg.gap_lookahead))[0]
    if len(ks) == 0:
        return None
    # All path samples at once: tangent and left normal at each, every point's position
    # along / across the path there (K samples x M points).
    t = local[np.minimum(ks + 1, len(local) - 1)] - local[np.maximum(ks - 1, 0)]
    norm = np.hypot(t[:, 0], t[:, 1])
    ok = norm > 1e-9
    ks, t = ks[ok], t[ok] / norm[ok, None]
    nrm = np.stack([-t[:, 1], t[:, 0]], 1)
    d = points[None, :, :] - local[ks][:, None, :]
    lon = np.einsum("kmi,ki->km", d, t)
    lat = np.einsum("kmi,ki->km", d, nrm)
    band = (np.abs(lon) <= cfg.gap_band) & (np.abs(lat) <= cfg.gap_side_max)
    lat_l = np.where(band & (lat > 0), lat, np.inf)
    lat_r = np.where(band & (lat < 0), -lat, np.inf)
    il, ir = np.argmin(lat_l, axis=1), np.argmin(lat_r, axis=1)
    rows = np.arange(len(ks))
    both = np.isfinite(lat_l[rows, il]) & np.isfinite(lat_r[rows, ir])
    if not both.any():
        return None
    widths = np.where(both, np.hypot(*(points[il] - points[ir]).T), np.inf)
    # Narrower than the robot is not a passage: at a sharp bend of the path both "sides"
    # can be points of the same wall (seen across the diagonal tangent).
    widths[widths < cfg.width] = np.inf
    j = int(np.argmin(widths))
    if widths[j] >= cfg.gap_width:
        return None
    width, pl, pr, t = float(widths[j]), points[il[j]], points[ir[j]], t[j]
    across = pl - pr                                       # right -> left
    axis = math.atan2(-across[0], across[1])               # perpendicular, ...
    if math.cos(axis - math.atan2(t[1], t[0])) < 0:        # ... pointing along the path
        axis = wrap(axis + math.pi)
    center = (pl + pr) / 2
    return Gap(width=width, center=(float(center[0]), float(center[1])), axis=axis,
               left=(float(pl[0]), float(pl[1])), right=(float(pr[0]), float(pr[1])))


def gap_command(gap, cfg):
    """(vx, vy, wz, label) to approach / pass the gap, or None once it is behind."""
    past, offset = gap.frame()
    if past > cfg.gap_exit:
        return None
    ax, ay = math.cos(gap.axis), math.sin(gap.axis)
    wz = max(-cfg.max_turn, min(cfg.max_turn, cfg.turn_gain * gap.axis))
    lined_up = abs(gap.axis) <= cfg.gap_align
    if not lined_up:
        # Approach: toward the entry point on the axis, turning on the way.
        ex, ey = gap.center[0] - ax * cfg.gap_entry, gap.center[1] - ay * cfg.gap_entry
        dist = math.hypot(ex, ey)
        if dist < 0.03 or past > -cfg.gap_entry:           # at (or past) the entry point
            return 0.0, 0.0, wz, "gap: line up at the entry"
        v = min(cfg.max_speed, max(cfg.min_speed, dist))
        return v * ex / dist, v * ey / dist, wz, "gap: approach"
    # Lined up: pass, wherever before the gap the robot is (sliding sideways onto the centre
    # line). It used to return "nothing to do" when lined up near the entry point: the normal
    # candidates then turned toward the path's heading 0.8 m ahead, off the gap's axis, gap
    # mode turned it back, and so on: 30 s wiggling on the spot in a maze_1 mission run.
    # Pass: along the axis, sideways back onto the centre line.
    side = -cfg.gap_center_gain * offset
    vx = cfg.gap_speed * ax - side * ay
    vy = cfg.gap_speed * ay + side * ax
    return vx, vy, wz, f"gap: pass ({100 * gap.width:.0f} cm)"


def _cap(vx, vy, vmax):
    v = math.hypot(vx, vy)
    return (vx, vy) if v <= vmax else (vx * vmax / v, vy * vmax / v)


def needed(now, vx, vy, cfg):
    """Clearance a command must keep: the margin plus what the robot travels while the scan
    is old; already closer than the margin (squeezed through a gap): not getting closer."""
    need = cfg.margin + cfg.scan_latency * max(math.hypot(vx, vy) - cfg.near_max_speed, 0.0)
    return need if now >= need else max(min(now, need) - 0.002, 0.005)


def is_safe(points, vx, vy, wz, cfg, velocity=None):
    """Whether holding (vx, vy, wz) keeps the needed clearance (`needed`): the same test
    `follow()` applies to its candidates (velocity: as in trajectory_clearance)."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts):
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) <= cfg.check_radius]
    now = footprint_clearance(pts, cfg)
    return trajectory_clearance(pts, vx, vy, wz, cfg, velocity) >= needed(now, vx, vy, cfg)


def follow(path, pose, points, cfg=None, start_index=0, velocity=None, memory=None):
    """One control step. Returns (Command, nearest path index to start from next time).
    velocity: the robot's current (vx, vy, wz) in its frame, for the checks (see
    trajectory_clearance); None: commands are checked as if reached at once.
    memory: a dict kept by the caller between steps of one goal (the axis side chosen near
    walls, for its hysteresis); None: no memory."""
    cfg = cfg or FollowerConfig()
    path = np.asarray(path, dtype=float)
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts):
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) <= cfg.check_radius]
    index = nearest_index(path, pose[:2], start_index)
    carrot, _, left = carrot_point(path, index, cfg.lookahead)
    _, path_heading, _ = carrot_point(path, index, cfg.face_lookahead)
    now = footprint_clearance(pts, cfg)

    # Wish, in the robot frame.
    dx, dy = carrot[0] - pose[0], carrot[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    rx, ry = c * dx + s * dy, -s * dx + c * dy
    norm = math.hypot(rx, ry)
    if norm < 1e-6:
        return Command(carrot=carrot, reason="at the carrot", clearance=now), index
    direction = (rx / norm, ry / norm)
    to_goal = math.hypot(path[-1, 0] - pose[0], path[-1, 1] - pose[1])
    speed = cfg.max_speed * min(1.0, max(left, to_goal) / cfg.approach_dist)
    room = turn_room(pts, cfg)
    tight = room < cfg.tight_turn_room
    if path_heading is None or to_goal < cfg.face_path_until:
        heading_error, wz = 0.0, 0.0
    else:
        heading_error = wrap(path_heading - pose[2])
        if tight:                                           # the axis, front or back
            backwards = (memory or {}).get("backwards", False)
            switch = math.pi / 2 + (cfg.axis_hysteresis if memory is not None else 0.0)
            if backwards:
                backwards = abs(heading_error) >= math.pi - switch
            else:
                backwards = abs(heading_error) > switch
            if memory is not None:
                memory["backwards"] = backwards
            if backwards:
                heading_error -= math.copysign(math.pi, heading_error)
        elif memory is not None:
            memory["backwards"] = False                     # away from walls: face ahead
        wz = max(-cfg.max_turn, min(cfg.max_turn, cfg.turn_gain * heading_error))

    # Path-hugging directions: nearer carrots, and the path's own direction where we are.
    def to_robot(vx_map, vy_map):
        rx_, ry_ = c * vx_map + s * vy_map, -s * vx_map + c * vy_map
        n_ = math.hypot(rx_, ry_)
        return (rx_ / n_, ry_ / n_) if n_ > 1e-6 else None
    close_dirs = []
    for la in cfg.close_lookaheads:
        p, _, _ = carrot_point(path, index, la)
        d = to_robot(p[0] - pose[0], p[1] - pose[1])
        if d:
            close_dirs.append((d, f"carrot {la:.1f} m"))
    if index < len(path) - 1:
        d = to_robot(*(path[index + 1] - path[index]))
        if d:
            close_dirs.append((d, "along the path"))

    # Already inside the margin (squeezed through a gap): accept moves that don't get closer.
    need = cfg.margin if now >= cfg.margin else max(now - 0.002, 0.005)
    if now < cfg.near:
        speed = min(speed, cfg.near_max_speed)
        wz = max(-cfg.near_max_turn, min(cfg.near_max_turn, wz))
    if tight:
        speed = min(speed, cfg.tight_max_speed)
    if room < 0:
        wz = 0.0                                            # no room to turn: translate
    if speed > 1e-6:                                        # turning while translating
        cap = cfg.max_turn_speed / speed
        wz = max(-cap, min(cap, wz))
    options = candidates(direction, speed, wz, heading_error, cfg, close_dirs)
    if abs(heading_error) > cfg.align_first_error:
        wish = options[0]
        if trajectory_clearance(pts, wish[0], wish[1], wish[2], cfg, velocity) < cfg.tight:
            options = [o for o in options if o[3] == "line up"] + options
    gap = find_gap(path, index, pose, pts, cfg)
    if gap is not None:
        g = gap_command(gap, cfg)
        if g is not None:
            options = [g] + options
    if now < cfg.near:
        options = [(_cap(vx, vy, cfg.near_max_speed) + (max(-cfg.near_max_turn,
                    min(cfg.near_max_turn, w)), label)) for vx, vy, w, label in options]
    options += fan(direction, speed, cfg)
    for vx, vy, w, label in options:
        if tight and not can_go_on(pts, vx, vy, w, direction, cfg, need, heading_error):
            continue                                        # a turn that leaves it stuck
        if trajectory_clearance(pts, vx, vy, w, cfg, velocity) >= needed(now, vx, vy, cfg):
            return Command(vx, vy, w, carrot=carrot, reason=label, clearance=now,
                           gap=gap), index
    tried = ", ".join(
        f"{label}: {100 * trajectory_clearance(pts, vx, vy, w, cfg, velocity):.1f}"
        for vx, vy, w, label in candidates(direction, speed, wz, heading_error, cfg,
                                           close_dirs)[::3])
    return Command(blocked=True, carrot=carrot, clearance=now, gap=gap,
                   reason=f"no safe command (need {100 * need:.1f} cm; cm reached by {tried})"
                   ), index


def back_off_direction(points, cfg=None, distance=0.3, directions=8):
    """Direction (rad, robot frame) to translate `distance` that ends with the most
    clearance, or None if every direction is blocked on the way."""
    cfg = cfg or FollowerConfig()
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    best, best_clear = None, -1.0
    for k in range(directions):
        a = 2 * math.pi * k / directions
        worst = math.inf
        for t in np.linspace(0.05, distance, 6):
            worst = min(worst, footprint_clearance(pts, cfg, (t * math.cos(a), t * math.sin(a), 0.0)))
        if worst > 0.005 and worst > best_clear:
            best, best_clear = a, worst
    return best


def path_end_decision(to_goal, to_end, has_heading, waited, goal_tolerance=0.15,
                      end_tolerance=0.08, short_goal_tolerance=0.30, patience=2.0):
    """What to do about a path that ends short of the goal (Smac stops where the footprint
    fits): None (not at its end: follow on), "succeed", "abort" or "wait" (keep following
    while a replan may still extend the path).

    to_goal / to_end: m from the robot to the goal / to the path's end; waited: s at the end.
    A goal with no heading (a frontier) within `short_goal_tolerance` is reached as soon as the
    robot is at the path's end. It used to wait `patience` first, following on to an end a
    few cm away; in a tight corner (2-3 cm to the walls, no room to turn) that end couldn't be
    reached, the follower slid back and forth at 5 cm/s, in and out of a 5 cm tolerance, and
    the wait kept starting over (generated maze 2: 6 s on the spot). Anything else at the
    end for `patience`: abort (the goal can't be reached along this path)."""
    if to_goal <= goal_tolerance or to_end > end_tolerance:
        return None
    if not has_heading and to_goal <= short_goal_tolerance:
        return "succeed"
    return "abort" if waited >= patience else "wait"
