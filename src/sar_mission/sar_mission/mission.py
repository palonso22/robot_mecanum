"""The mission's decisions (Stage 7). No ROS: inputs in, one action out, unit-tested.

States: MAPPING (frontier exploration, driven by the node with sar_exploration's logic) <->
INSPECTING -> RETURNING -> DONE. `Mission.step()` is called about once a second (7b adds
SEARCHING, 7c the time limit). Perception's list of candidates that need a look
(`update_targets`) is worked through by **inspecting** them: drive to a pose that sees the
candidate from a new place ("goto"), face it, then **look** for `look_s` while perception
gets frames from there.

- **During mapping**, a candidate whose inspection pose is at most `near_drive` metres of
  driving away is inspected **right away** (the robot is next to it: a short detour, and
  victims are confirmed early); then mapping resumes ("resume"). Farther ones wait. With no
  pose yet the candidate just waits too: the map is still growing.
- **After mapping**, the rest, nearest first, wherever they are; no pose at all (nowhere
  reachable sees it) gives a candidate up; nothing left: **return** to the start, then DONE.

A target that drops off the list (confirmed, decided, or merged into another) is settled;
one still there after the look gets another pose (away from the poses already tried, whether
or not perception got a viewpoint from them), up to `max_attempts`, then it is given up. A
failed drive counts as an attempt. If the target is settled while the robot drives there
(seen on the way), the drive is cancelled.

The node does the driving and reports back with `arrived(ok)`.
"""
from dataclasses import dataclass, field

MAPPING, INSPECTING, RETURNING, DONE = "mapping", "inspecting", "returning", "done"


@dataclass
class MissionConfig:
    look_s: float = 2.0               # s at an inspection pose, for frames from there
    max_attempts: int = 2             # inspection poses per target
    near_drive: float = 2.0           # m; during mapping, only candidates this close


@dataclass
class Target:
    key: tuple                        # (kind, perception id)
    xy: tuple
    viewpoints: list = field(default_factory=list)
    tried: list = field(default_factory=list)       # (x, y) of our inspection poses for it
    detections: int = 0
    attempts: int = 0
    status: str = "open"              # open / settled / given up


@dataclass
class Action:
    kind: str                         # "goto", "cancel", "resume" (to mapping), "return"
    pose: object = None               # inspection.InspectionPose for "goto"
    target: Target = None
    why: str = ""


class Mission:
    def __init__(self, cfg=None):
        self.cfg = cfg or MissionConfig()
        self.state = MAPPING
        self.mapping_finished = False
        self.targets = {}             # key -> Target
        self.current = None           # Target being inspected
        self.phase = None             # "driving" / "looking"
        self.look_start = None
        self.log = []                 # (time, text) of decisions, for the summary

    # --- inputs ---------------------------------------------------------------------------

    def update_targets(self, items):
        """Perception's current list: dicts with kind, id, xy, viewpoints, detections. A
        known target missing from it is settled."""
        listed = set()
        for it in items:
            key = (it["kind"], it["id"])
            listed.add(key)
            t = self.targets.get(key)
            if t is None:
                t = self.targets[key] = Target(key=key, xy=tuple(it["xy"]))
            t.xy = tuple(it["xy"])
            t.viewpoints = [tuple(v) for v in it.get("viewpoints", [])]
            t.detections = it.get("detections", 0)
        for key, t in self.targets.items():
            if t.status == "open" and key not in listed:
                t.status = "settled"

    def mapping_done(self):
        self.mapping_finished = True
        if self.state == MAPPING:
            self.state = INSPECTING

    def arrived(self, ok, now):
        """The drive the last "goto" / "return" asked for ended (ok: reached the pose)."""
        if self.state == RETURNING:
            self.state = DONE
            return
        if self.current is None or self.phase != "driving":
            return
        if ok:
            self.phase, self.look_start = "looking", now
        else:
            self._attempt_over(now, "could not drive there")

    # --- the decision ---------------------------------------------------------------------

    def step(self, now, plan):
        """One decision. plan(target) -> InspectionPose or None (the node's map search).
        Returns an Action, or None (keep doing what you are doing)."""
        if self.state == MAPPING:
            if not self.open_targets:
                return None
            action = self._next(now, plan)
            return action if action.kind == "goto" else None
        if self.state != INSPECTING:
            return None
        cur = self.current
        if cur is not None:
            if cur.status == "settled":
                self._note(now, f"{cur.key[0]} #{cur.key[1]} settled")
                self.current = None
                if self.phase == "driving":
                    self.phase = None
                    return Action("cancel", target=cur, why="settled on the way")
                self.phase = None
            elif self.phase == "driving":
                return None
            elif self.phase == "looking":
                if now - self.look_start < self.cfg.look_s:
                    return None
                self._attempt_over(now, "still unconfirmed after the look")
        return self._next(now, plan)

    def _attempt_over(self, now, why):
        cur = self.current
        cur.attempts += 1
        if cur.attempts >= self.cfg.max_attempts:
            cur.status = "given up"
            self._note(now, f"{cur.key[0]} #{cur.key[1]} given up: {why}")
        else:
            self._note(now, f"{cur.key[0]} #{cur.key[1]}: {why}, trying another view")
        self.current, self.phase = None, None

    def _next(self, now, plan):
        best = None
        for t in self.open_targets:
            pose = plan(t)
            if pose is None:
                if self.mapping_finished:     # the map is complete: it won't appear later
                    t.status = "given up"
                    self._note(now, f"{t.key[0]} #{t.key[1]} given up: no pose to see it "
                                    "from")
                continue
            if not self.mapping_finished and pose.drive > self.cfg.near_drive:
                continue                      # too far for a detour: after mapping
            if best is None or pose.drive < best[1].drive:
                best = (t, pose)
        if best is not None:
            best[0].tried.append((best[1].x, best[1].y))
            self.current, self.phase = best[0], "driving"
            self.state = INSPECTING
            return Action("goto", pose=best[1], target=best[0],
                          why=f"inspect {best[0].key[0]} #{best[0].key[1]}")
        if not self.mapping_finished:
            self.state = MAPPING
            return Action("resume", why="no candidate near enough")
        self.state = RETURNING
        return Action("return", why="nothing left to inspect")

    def _note(self, now, text):
        self.log.append((now, text))

    # --- reporting ------------------------------------------------------------------------

    @property
    def open_targets(self):
        return [t for t in self.targets.values() if t.status == "open"]

    def counts(self):
        out = {"open": 0, "settled": 0, "given up": 0}
        for t in self.targets.values():
            out[t.status] += 1
        return out
