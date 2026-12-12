"""Turning at an intersection keeps the car's lane: right lane -> right lane, left lane ->
left lane.

A small T-intersection like many in Town10: the road going east ends at a cross road.
The right lane can turn right into EITHER lane of the road going south (two ways
through), the left lane can turn left into either lane of the road going north.  The
wide turn into the far lane bends least at first; choosing "the least heading change"
used to take the AV from the right lane into the left lane at such intersections --
every time at the same one.
"""

import math
import types

import fake_carla
from fake_carla import Agent, Location, Rotation, Transform, World

fake = fake_carla.install()
from autosim import simulation_carla as sc  # noqa: E402
from autosim.scene import RouteSpec  # noqa: E402

STEP = sc.ROUTE_STEP_METERS


class Lane:
    """A lane as a polyline of waypoints 2 m apart, with its neighbours and successors."""

    def __init__(self, name, points, lane_id, junction=False):
        self.name, self.points, self.lane_id, self.junction = name, points, lane_id, junction
        self.left = self.right = None
        self.successors = []

    def waypoint(self, index):
        return WP(self, max(0, min(index, len(self.points) - 1)))


class WP:
    lane_type, lane_width, road_id = "driving", 3.5, 1

    def __init__(self, lane, index):
        self.lane, self.index = lane, index
        x, y, yaw = lane.points[index]
        self.transform = Transform(Location(x, y), Rotation(yaw=yaw))
        self.lane_id, self.is_junction = lane.lane_id, lane.junction

    def next(self, d):
        steps = max(1, int(round(d / STEP)))
        lane, index = self.lane, self.index
        found = [(lane, index)]
        for _ in range(steps):
            following = []
            for lane, index in found:
                if index + 1 < len(lane.points):
                    following.append((lane, index + 1))
                else:
                    following += [(successor, 0) for successor in lane.successors]
            found = following
        return [WP(lane, index) for lane, index in found]

    def get_left_lane(self):
        return self.lane.left.waypoint(self.index) if self.lane.left else None

    def get_right_lane(self):
        return self.lane.right.waypoint(self.index) if self.lane.right else None

    def __repr__(self):
        return "WP({}, {})".format(self.lane.name, self.index)


def straight(x0, y0, yaw, length):
    h = math.radians(yaw)
    return [(x0 + math.cos(h) * k * STEP, y0 + math.sin(h) * k * STEP, yaw) for k in range(int(length / STEP) + 1)]


def arc(x0, y0, radius, right):
    """A quarter turn from (x0, y0) heading east, sampled 2 m apart (the first point 2 m in)."""
    points, k = [], 1
    while k * STEP < radius * math.pi / 2.0:
        phi = k * STEP / radius
        if right:       # centre at (x0, y0 + r): heading turns toward +y (right in CARLA)
            points.append((x0 + radius * math.sin(phi), y0 + radius - radius * math.cos(phi), math.degrees(phi)))
        else:           # centre at (x0, y0 - r)
            points.append((x0 + radius * math.sin(phi), y0 - radius + radius * math.cos(phi), -math.degrees(phi)))
        k += 1
    return points


def t_junction(connector_order="wide first"):
    """East road (lanes -1 left y=1.75, -2 right y=5.25) ending at x=100; south road after a
    right turn (right lane x=106, left lane x=109.5); north road after a left turn (left
    lane x=110, right lane x=113.5).  Oncoming lanes are +1 (their lane ids are positive)."""
    east_left = Lane("east-left", straight(0.0, 1.75, 0.0, 100.0), -1)
    east_right = Lane("east-right", straight(0.0, 5.25, 0.0, 100.0), -2)
    oncoming = Lane("east-oncoming", straight(100.0, -1.75, 180.0, 100.0), 1)
    east_left.right, east_right.left, east_left.left = east_right, east_left, oncoming
    south_right = Lane("south-right", straight(106.0, 11.25, 90.0, 100.0), -2)
    south_left = Lane("south-left", straight(109.5, 14.75, 90.0, 100.0), -1)
    south_right.left, south_left.right = south_left, south_right
    north_left = Lane("north-left", straight(110.0, -8.25, -90.0, 100.0), -1)
    north_right = Lane("north-right", straight(113.5, -11.75, -90.0, 100.0), -2)
    north_left.right, north_right.left = north_right, north_left
    right_tight = Lane("right->right", arc(100.0, 5.25, 6.0, True), -2, junction=True)
    right_wide = Lane("right->left", arc(100.0, 5.25, 9.5, True), -2, junction=True)
    left_tight = Lane("left->left", arc(100.0, 1.75, 10.0, False), -1, junction=True)
    left_wide = Lane("left->right", arc(100.0, 1.75, 13.5, False), -1, junction=True)
    right_tight.successors, right_wide.successors = [south_right], [south_left]
    left_tight.successors, left_wide.successors = [north_left], [north_right]
    if connector_order == "wide first":
        east_right.successors, east_left.successors = [right_wide, right_tight], [left_wide, left_tight]
    else:
        east_right.successors, east_left.successors = [right_tight, right_wide], [left_tight, left_wide]
    return types.SimpleNamespace(east_left=east_left, east_right=east_right, south_right=south_right,
                                 south_left=south_left, north_left=north_left, north_right=north_right,
                                 right_wide=right_wide, right_tight=right_tight)


def lane_after_junction(waypoints):
    seen = False
    for waypoint in waypoints:
        seen = seen or waypoint.is_junction
        if seen and not waypoint.is_junction:
            return waypoint.lane.name
    return None


def route_from(lane, **kwargs):
    sim = sc.CarlaSimulation()
    return sc.CarlaSimulation._plan_route(sim, lane.waypoint(30), RouteSpec({"length_m": 120.0}), **kwargs)


def test_the_wide_turn_bends_least_at_first():
    """Why the old choice went wrong: 2 m in, the turn into the far lane has turned less."""
    road = t_junction()
    entry = road.east_right.waypoint(len(road.east_right.points) - 1)
    tight, wide = road.right_tight.waypoint(0), road.right_wide.waypoint(0)
    assert abs(sc._yaw_change(entry, wide)) < abs(sc._yaw_change(entry, tight))


def test_right_turn_from_the_right_lane_ends_in_the_right_lane():
    for order in ("wide first", "tight first"):
        road = t_junction(order)
        assert lane_after_junction(route_from(road.east_right)) == "south-right", order


def test_left_turn_from_the_left_lane_ends_in_the_left_lane():
    for order in ("wide first", "tight first"):
        road = t_junction(order)
        assert lane_after_junction(route_from(road.east_left)) == "north-left", order
        assert lane_after_junction(route_from(road.east_left, turn_at_first_junction="left")) == "north-left"


def make_sim(route_waypoints, speed=8.0):
    world = World()
    sim = sc.CarlaSimulation()
    sim._RoadOption = types.SimpleNamespace(LANEFOLLOW="follow")
    sim.agent = Agent(world)
    sim.route = sc._Route(route_waypoints)
    sim.route_index = 0
    sim.state.speed_mps = speed
    return sim


def test_the_plan_turns_into_the_matching_lane_in_any_lane():
    """The car's plan through the intersection (whatever lane it is in relative to the
    route) keeps its place: from the right lane into the right lane."""
    road = t_junction()
    # A route that turns from the left lane into the left lane of the south road (as if
    # planned that way); the car is one lane to the right of it.
    left_turner = Lane("left-lane right turn", arc(100.0, 1.75, 13.0, True), -1, junction=True)
    left_turner.successors = [road.south_left]
    road.east_left.successors = [left_turner]
    route = route_from(road.east_left)
    assert lane_after_junction(route) == "south-left"
    sim = make_sim(route)
    sim.lane_offset = 1
    sim._shift_plan(1)
    assert lane_after_junction(sim.agent.plan) == "south-right", [w.lane.name for w in sim.agent.plan[30:60]]
    assert sim._offset_changes == [], sim._offset_changes     # still one lane right of the route


def test_in_the_routes_lane_the_car_takes_its_own_lanes_way_through():
    """A route (e.g. from CARLA's route planner) that turns from the right lane into the
    LEFT lane: the car turns into the right lane, and is then one lane right of the route."""
    road = t_junction()
    route = [road.east_right.waypoint(i) for i in range(30, len(road.east_right.points))]
    route += [road.right_wide.waypoint(i) for i in range(len(road.right_wide.points))]
    route += [road.south_left.waypoint(i) for i in range(len(road.south_left.points))]
    sim = make_sim(route)
    sim._follow_route_lane()
    assert lane_after_junction(sim.agent.plan) == "south-right"
    assert [lanes for _, lanes in sim._offset_changes] == [1]


def test_a_lane_jump_in_the_route_is_not_followed():
    """The route planner's own lane change (its line jumps a lane over, as CARLA's does
    right after an intersection): the car stays in its lane."""
    road = t_junction()
    route = [road.south_right.waypoint(i) for i in range(0, 10)]
    route += [road.south_left.waypoint(i) for i in range(15, 40)]     # jumps left (and 10 m on)
    sim = make_sim(route)
    sim._follow_route_lane()
    assert {w.lane.name for w in sim.agent.plan} == {"south-right"}
    assert [lanes for _, lanes in sim._offset_changes] == [1]
