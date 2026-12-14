"""Pulling over at the curb: the geometry and the low-speed steering for it, without CARLA.

The AV (autosim/simulation_carla.py) finds the nearest free stretch of curb and
parks there like a driver:

* **drive-in** -- a long enough gap (or an empty curb): a gentle S-curve forward
  from its lane to the curb;
* **parallel park** -- a single space between parked cars: it stops beside the car
  in front of the space, reverses in (wheel toward the curb, then the other way)
  and straightens up.

Everything here works in a straight *road frame* at the spot: ``s`` metres along
the road (forward), ``d`` metres across it (to the right, from the centre of the
lane next to the curb), headings ``psi`` in degrees relative to the road (clockwise
+, i.e. turned right).  CARLA's map coordinates have the same handedness (+y is to
the right of +x), so outlines turn the same way in both.
"""

import math
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]

STATIC_CLEARANCE_M = 0.3        # to parked cars / props / the curb, planning a path
PARK_CLEARANCE_M = 0.25         # ... while parking (reversing in, straightening up)
MOVING_CLEARANCE_M = 1.0        # to anything moving (traffic, people)


# =============================================================================
# Outlines
# =============================================================================

def box_corners(x: float, y: float, yaw_deg: float, half_length: float, half_width: float) -> List[Point]:
    """The four corners of a car (or any box) seen from above."""
    h = math.radians(yaw_deg)
    c, s = math.cos(h), math.sin(h)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in ((half_length, half_width), (half_length, -half_width),
                           (-half_length, -half_width), (-half_length, half_width))]


def _projections_overlap(a: Sequence[Point], b: Sequence[Point]) -> bool:
    for polygon in (a, b):
        for i in range(len(polygon)):
            x1, y1 = polygon[i]
            x2, y2 = polygon[(i + 1) % len(polygon)]
            nx, ny = y1 - y2, x2 - x1                    # an edge's normal
            pa = [nx * px + ny * py for px, py in a]
            pb = [nx * px + ny * py for px, py in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False                             # a separating axis: no overlap
    return True


def _point_to_segment(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length_sq = dx * dx + dy * dy or 1e-12
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length_sq))
    return math.hypot(p[0] - ax - dx * t, p[1] - ay - dy * t)


def box_gap(a: Sequence[Point], b: Sequence[Point]) -> float:
    """Smallest distance between two outlines (convex polygons); 0 if they overlap."""
    if _projections_overlap(a, b):
        return 0.0
    best = float("inf")
    for p, polygon in [(p, b) for p in a] + [(p, a) for p in b]:
        for i in range(len(polygon)):
            best = min(best, _point_to_segment(p, polygon[i], polygon[(i + 1) % len(polygon)]))
    return best


class Frame:
    """The straight road frame at a spot: origin on the curb lane's centre line, ``s`` along
    the lane, ``d`` to its right."""

    def __init__(self, x: float, y: float, yaw: float) -> None:
        self.x, self.y, self.yaw = x, y, yaw
        h = math.radians(yaw)
        self.fx, self.fy = math.cos(h), math.sin(h)

    def local(self, x: float, y: float) -> Tuple[float, float]:
        dx, dy = x - self.x, y - self.y
        return dx * self.fx + dy * self.fy, -dx * self.fy + dy * self.fx

    def world(self, s: float, d: float) -> Tuple[float, float]:
        return self.x + s * self.fx - d * self.fy, self.y + s * self.fy + d * self.fx

    def heading(self, yaw: float) -> float:
        return (yaw - self.yaw + 180.0) % 360.0 - 180.0


class Obstacle:
    """Something to keep clear of, in the road frame: an outline and whether it moves."""

    __slots__ = ("s", "d", "psi", "half_length", "half_width", "moving", "name", "corners", "radius",
                 "vs", "vd", "kind")

    def __init__(self, s: float, d: float, psi: float, half_length: float, half_width: float,
                 moving: bool = False, name: str = "", vs: float = 0.0, vd: float = 0.0,
                 kind: str = "scenery") -> None:
        self.s, self.d, self.psi = s, d, psi
        self.half_length, self.half_width = half_length, half_width
        self.moving, self.name, self.vs, self.vd = moving, name, vs, vd
        self.kind = kind            # "vehicle" / "person": may move off; "scenery" (parked car, prop) / "curb": stays
        self.corners = box_corners(s, d, psi, half_length, half_width)
        self.radius = math.hypot(half_length, half_width)

    def at(self, t: float) -> "Obstacle":
        """Where it will be in ``t`` seconds, going on as it is."""
        return Obstacle(self.s + self.vs * t, self.d + self.vd * t, self.psi, self.half_length,
                        self.half_width, self.moving, self.name, self.vs, self.vd, self.kind)


class Car:
    """The AV's size and steering (the rear axle is what turns about)."""

    def __init__(self, half_length: float, half_width: float, wheelbase: float,
                 max_wheel_deg: float, park_wheel_deg: float = 35.0) -> None:
        self.half_length, self.half_width = half_length, half_width
        self.wheelbase = wheelbase
        self.max_wheel_deg = max_wheel_deg              # the wheels' turn at steer = 1
        self.park_wheel_deg = min(park_wheel_deg, max_wheel_deg)
        self.radius = wheelbase / math.tan(math.radians(self.park_wheel_deg))   # rear axle, full lock

    def centre(self, s: float, d: float, psi: float) -> Tuple[float, float]:
        """The middle of the car for a rear-axle pose."""
        h = math.radians(psi)
        return s + 0.5 * self.wheelbase * math.cos(h), d + 0.5 * self.wheelbase * math.sin(h)

    def rear_axle(self, s: float, d: float, psi: float) -> Tuple[float, float]:
        """The rear axle for the middle of the car."""
        h = math.radians(psi)
        return s - 0.5 * self.wheelbase * math.cos(h), d - 0.5 * self.wheelbase * math.sin(h)

    def outline(self, s: float, d: float, psi: float, grow: float = 0.0) -> List[Point]:
        """Its corners for a rear-axle pose (optionally a little bigger all round)."""
        cs, cd = self.centre(s, d, psi)
        return box_corners(cs, cd, psi, self.half_length + grow, self.half_width + grow)

    def right_wheels(self, s: float, d: float, psi: float) -> List[Point]:
        """Where the right-hand wheels touch the road (rear, front) for a rear-axle pose."""
        h = math.radians(psi)
        track = max(0.5, self.half_width - 0.15)
        rear = (s - track * math.sin(h), d + track * math.cos(h))
        return [rear, (rear[0] + self.wheelbase * math.cos(h), rear[1] + self.wheelbase * math.sin(h))]

    def steer_for(self, wheel_deg: float) -> float:
        """CARLA's steer value (-1..1) for a wheel angle, never beyond the parking lock."""
        wheel_deg = max(-self.park_wheel_deg, min(self.park_wheel_deg, wheel_deg))
        return wheel_deg / self.max_wheel_deg


def curb_clear(car: "Car", s: float, d: float, psi: float, curb_d: float, wheel_gap: float = 0.1,
               overhang: float = 0.25) -> bool:
    """Is the car clear of the curb (``curb_d`` metres right of the lane centre)?  Its wheels
    must keep ``wheel_gap`` from it; its body may overhang it a little, as a real car's corner
    does while it is still at an angle."""
    if max(corner[1] for corner in car.outline(s, d, psi)) > curb_d + overhang:
        return False
    return all(wheel[1] <= curb_d - wheel_gap for wheel in car.right_wheels(s, d, psi))


def clearance(outline: Sequence[Point], obstacles: Sequence[Obstacle], moving: Optional[bool] = None,
              enough: float = 5.0) -> Tuple[float, Optional[Obstacle]]:
    """(smallest gap, the obstacle) between an outline and the obstacles (only the moving /
    only the standing ones if ``moving`` is given).  Gaps beyond ``enough`` are not measured."""
    cx = sum(p[0] for p in outline) / len(outline)
    cy = sum(p[1] for p in outline) / len(outline)
    reach = max(math.hypot(p[0] - cx, p[1] - cy) for p in outline)
    best, which = float("inf"), None
    for obstacle in obstacles:
        if moving is not None and obstacle.moving != moving:
            continue
        if math.hypot(obstacle.s - cx, obstacle.d - cy) - obstacle.radius - reach > min(best, enough):
            continue
        gap = box_gap(outline, obstacle.corners)
        if gap < best:
            best, which = gap, obstacle
    return best, which


def path_clear(car: Car, poses: Sequence[Tuple[float, float, float]], obstacles: Sequence[Obstacle],
               gap: float, curb_d: Optional[float] = None) -> bool:
    """Do all these rear-axle poses keep ``gap`` from every standing obstacle (and clear of the curb)?"""
    for s, d, psi in poses:
        if curb_d is not None and not curb_clear(car, s, d, psi, curb_d):
            return False
        if clearance(car.outline(s, d, psi), obstacles, moving=False, enough=gap)[0] < gap:
            return False
    return True


# =============================================================================
# Paths
# =============================================================================

def smoothstep(u: float) -> float:
    """0 -> 1 with zero slope at both ends (a lane-change-like S)."""
    u = max(0.0, min(1.0, u))
    return u * u * (3.0 - 2.0 * u)


def pull_in_lateral(s: float, start_s: float, end_s: float, from_d: float, to_d: float) -> float:
    """Sideways position along a forward pull-in from ``from_d`` (at ``start_s``) to ``to_d``
    (at ``end_s``)."""
    if end_s <= start_s:
        return to_d
    return from_d + (to_d - from_d) * smoothstep((s - start_s) / (end_s - start_s))


def pull_in_pose(s: float, start_s: float, end_s: float, from_d: float, to_d: float) -> Tuple[float, float]:
    """(d, heading in degrees) of the rear axle at ``s`` on a forward pull-in."""
    if end_s <= start_s or s >= end_s:
        return to_d, 0.0
    if s <= start_s:
        return from_d, 0.0
    length = end_s - start_s
    u = (s - start_s) / length
    slope = (to_d - from_d) * 6.0 * u * (1.0 - u) / length
    return pull_in_lateral(s, start_s, end_s, from_d, to_d), math.degrees(math.atan(slope))


def pull_in_length(car: Car, shift: float) -> float:
    """Shortest S-curve that moves the car ``shift`` metres sideways using at most about
    60 % of full steering (its sharpest bend, at both ends, is 6 * shift / length^2)."""
    return max(4.0, math.sqrt(6.0 * abs(shift) * car.radius / 0.6))


def pull_in_poses(start_s: float, end_s: float, from_d: float, to_d: float,
                  step: float = 0.5) -> List[Tuple[float, float, float]]:
    """Rear-axle poses (s, d, psi) along a forward pull-in, ending straight at ``end_s``."""
    poses, length = [], max(0.01, end_s - start_s)
    count = max(2, int(length / step))
    for k in range(count + 1):
        s = start_s + length * k / count
        u = (s - start_s) / length
        slope = (to_d - from_d) * 6.0 * u * (1.0 - u) / length
        poses.append((s, pull_in_lateral(s, start_s, end_s, from_d, to_d), math.degrees(math.atan(slope))))
    return poses


def parallel_park_arc_angle(radius: float, shift: float) -> float:
    """The heading change (radians) of each of the two equal arcs of a parallel park that
    moves the rear axle ``shift`` metres sideways; raises ValueError if impossible."""
    if shift <= 0.0 or shift >= 2.0 * radius:
        raise ValueError("cannot shift {:.2f} m sideways with a {:.2f} m turning radius".format(shift, radius))
    return math.acos(1.0 - shift / (2.0 * radius))


def parallel_park_length(radius: float, shift: float) -> float:
    """How far back along the road the rear axle travels during the two arcs."""
    return 2.0 * radius * math.sin(parallel_park_arc_angle(radius, shift))


def parallel_park_poses(start_s: float, start_d: float, radius: float, shift: float,
                        step: float = 0.25) -> List[Tuple[float, float, float]]:
    """Rear-axle poses reversing into a space ``shift`` metres to the right: first arc with
    the wheels turned toward the curb (the rear swings in, the nose out), then the other
    way until straight again."""
    theta = parallel_park_arc_angle(radius, shift)
    count = max(2, int(radius * theta / step))
    poses = []
    for k in range(count + 1):                            # first arc: wheels toward the curb
        phi = theta * k / count
        poses.append((start_s - radius * math.sin(phi), start_d + radius * (1.0 - math.cos(phi)),
                      -math.degrees(phi)))
    for k in range(1, count + 1):                         # second arc: wheels the other way
        phi = theta * (1.0 - k / count)
        poses.append((start_s - 2.0 * radius * math.sin(theta) + radius * math.sin(phi),
                       start_d + shift - radius * (1.0 - math.cos(phi)), -math.degrees(phi)))
    return poses


# =============================================================================
# Low-speed control (the AV steers itself for the last metres)
# =============================================================================

def follow_pull_in(car: Car, s: float, d: float, psi: float, speed: float,
                   start_s: float, end_s: float, from_d: float, to_d: float) -> float:
    """Wheel angle (degrees) to follow a pull-in path forward (pure pursuit on the rear axle)."""
    look = max(2.0, min(4.0, 1.5 + 0.6 * speed), min(8.0, 0.8 * speed))     # (further ahead when faster)
    target_d = pull_in_lateral(s + look, start_s, end_s, from_d, to_d)
    alpha = math.atan2(target_d - d, look) - math.radians(psi)
    return math.degrees(math.atan2(2.0 * car.wheelbase * math.sin(alpha), look))


def straighten_up(car: Car, forward: bool, s: float, d: float, psi: float, target_d: float) -> float:
    """Wheel angle (degrees) that brings the car onto the line ``target_d`` and straight,
    going forward (steering by the front axle) or back (by the rear axle)."""
    h = math.radians(psi)
    if forward:
        error = target_d - (d + car.wheelbase * math.sin(h))      # front axle, to the line
        wanted = max(-20.0, min(20.0, math.degrees(math.atan(1.2 * error))))   # nose toward the line
        return max(-car.park_wheel_deg, min(car.park_wheel_deg, 2.0 * (wanted - psi)))
    error = target_d - d                                           # rear axle, to the line
    wanted = max(-20.0, min(20.0, -math.degrees(math.atan(1.2 * error))))      # reversing: tail toward it
    return max(-car.park_wheel_deg, min(car.park_wheel_deg, 2.0 * (psi - wanted)))


def speed_control(speed: float, wanted: float) -> Tuple[float, float]:
    """(throttle, brake) to creep at ``wanted`` m/s (0 = stop and hold)."""
    if wanted <= 0.05:
        return 0.0, 1.0
    if speed > wanted + 0.4:
        return 0.0, min(1.0, 0.3 + 0.5 * (speed - wanted))
    if speed > wanted + 0.1:
        return 0.0, 0.0
    return min(0.55, 0.3 + 0.4 * (wanted - speed)), 0.0
