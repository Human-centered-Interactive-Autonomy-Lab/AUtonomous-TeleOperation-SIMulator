"""A road-following route never drives the same street twice, so it never passes its
own end and then comes back to it.

The heavy-traffic scene asks for an 800 m route that "follows the road, straight on at
junctions".  Town10's outer ring is about 600 m around, so the route lapped it: the car
drove past the trip's end (the blue circle on the map) and went round the block again
to get there.  The fixture here is a small ring like that: a 730 m loop of one-way
streets with one side street turning off to the right.
"""

import math
import types

import fake_carla
from fake_carla import Location, Rotation, Transform

fake = fake_carla.install()
from autosim import simulation_carla as sc  # noqa: E402
from autosim.scene import RouteSpec  # noqa: E402

STEP = sc.ROUTE_STEP_METERS


class Lane:
    def __init__(self, name, road_id, points, junction=False):
        self.name, self.road_id, self.points, self.junction = name, road_id, points, junction
        self.successors = []

    def waypoint(self, index):
        return WP(self, max(0, min(index, len(self.points) - 1)))


class WP:
    lane_type, lane_width, lane_id = "driving", 3.5, -1

    def __init__(self, lane, index):
        self.lane, self.index, self.road_id = lane, index, lane.road_id
        x, y, yaw = lane.points[index]
        self.transform = Transform(Location(x, y), Rotation(yaw=yaw))
        self.is_junction = lane.junction

    def next(self, d):
        found = [(self.lane, self.index)]
        for _ in range(max(1, int(round(d / STEP)))):
            following = []
            for lane, index in found:
                if index + 1 < len(lane.points):
                    following.append((lane, index + 1))
                else:
                    following += [(successor, 0) for successor in lane.successors]
            found = following
        return [WP(lane, index) for lane, index in found]

    def get_left_lane(self):
        return None

    def get_right_lane(self):
        return None

    def __repr__(self):
        return "WP({}, {})".format(self.lane.name, self.index)


class Turtle:
    """Lays out lanes one after another, each starting where the last one ended."""

    def __init__(self, x, y, heading):
        self.x, self.y, self.heading = x, y, heading

    def straight(self, name, road_id, length, junction=False):
        h = math.radians(self.heading)
        points = [(self.x + math.cos(h) * k * STEP, self.y + math.sin(h) * k * STEP, self.heading)
                  for k in range(1, int(length / STEP) + 1)]
        self.x, self.y = self.x + math.cos(h) * length, self.y + math.sin(h) * length
        return Lane(name, road_id, points, junction)

    def right_turn(self, name, road_id, radius, junction=False):
        h0 = math.radians(self.heading)
        cx, cy = self.x - math.sin(h0) * radius, self.y + math.cos(h0) * radius     # centre on the right (+y)
        points, k = [], 1
        while k * STEP < radius * math.pi / 2.0:
            h = h0 + k * STEP / radius
            points.append((cx + math.sin(h) * radius, cy - math.cos(h) * radius, math.degrees(h)))
            k += 1
        h = h0 + math.pi / 2.0
        self.x, self.y, self.heading = cx + math.sin(h) * radius, cy - math.cos(h) * radius, self.heading + 90.0
        return Lane(name, road_id, points, junction)


def ring(side_street_m=900.0):
    """Street A (east, 100 m) to a junction: straight on into A2 and round the ring (B south,
    C west, D north, back into A) -- or right into side street X (going south)."""
    t = Turtle(0.0, 0.0, 0.0)
    a = t.straight("A", 10, 100.0)
    straight_on = t.straight("junction straight on", 101, 10.0, junction=True)
    a2 = t.straight("A2", 11, 90.0)
    corner1 = t.right_turn("corner 1", 12, 20.0)
    b = t.straight("B", 13, 100.0)
    corner2 = t.right_turn("corner 2", 14, 20.0)
    c = t.straight("C", 15, 200.0)
    corner3 = t.right_turn("corner 3", 16, 20.0)
    d = t.straight("D", 17, 100.0)
    corner4 = t.right_turn("corner 4", 18, 20.0)
    t = Turtle(100.0, 0.0, 0.0)
    turn_right = t.right_turn("junction right turn", 102, 6.0, junction=True)
    x = t.straight("X", 90, side_street_m)
    a.successors = [straight_on, turn_right]
    straight_on.successors, turn_right.successors = [a2], [x]
    for lane, after in ((a2, corner1), (corner1, b), (b, corner2), (corner2, c), (c, corner3), (corner3, d),
                        (d, corner4), (corner4, a)):
        lane.successors = [after]
    return types.SimpleNamespace(a=a, a2=a2, x=x)


def streets(route):
    """The streets a route drives, in order (intersections left out)."""
    names = []
    for waypoint in route:
        if not waypoint.is_junction and (not names or names[-1] != waypoint.lane.name):
            names.append(waypoint.lane.name)
    return names


def plan(start, length_m):
    return sc.CarlaSimulation._plan_route(sc.CarlaSimulation(), start, RouteSpec({"length_m": length_m}))


def passes_its_end_before(route, end_index):
    """True if the route comes within 10 m of its end point well before getting there."""
    end = route[end_index].transform.location
    travelled = 0.0
    for earlier, following in zip(route[:end_index], route[1:end_index + 1]):
        travelled += earlier.transform.location.distance(following.transform.location)
        if (end_index - route.index(following)) * STEP > 40.0 and \
                following.transform.location.distance(end) < 10.0:
            return True
    return False


def test_a_long_route_takes_the_side_street_instead_of_lapping_the_ring():
    road = ring()
    route = plan(road.a.waypoint(10), 800.0)
    assert len(route) * STEP >= 800.0
    names = streets(route)
    assert len(names) == len(set(names)), names          # no street twice
    assert names == ["A", "X"], names                   # straight on would lap the ring
    assert not passes_its_end_before(route, len(route) - 1)


def test_a_route_that_does_not_come_back_still_goes_straight_on():
    road = ring()
    route = plan(road.a.waypoint(10), 150.0)
    assert streets(route)[:2] == ["A", "A2"], streets(route)


def test_no_way_long_enough_ends_before_it_would_drive_a_street_twice(capsys):
    road = ring(side_street_m=60.0)                     # the side street is a short dead end
    route = plan(road.a.waypoint(10), 800.0)
    names = streets(route)
    assert len(names) == len(set(names)), names
    assert names[-1] == "corner 4", names               # round the ring, up to (not into) A again
    assert len(route) * STEP < 800.0
    assert "Route:" in capsys.readouterr().out


def test_a_trip_ends_where_asked_and_its_road_on_past_the_end_is_new_road_too():
    road = ring()
    sim = sc.CarlaSimulation()
    sc.CarlaSimulation._set_trip_route(sim, road.a.waypoint(10), RouteSpec({"length_m": 600.0}))
    route = sim.route
    assert 600.0 <= route.destination_m < 640.0
    assert route.end_distance >= route.destination_m + 90.0     # room to look for a curb spot past the end
    assert route.loop_free_m == route.end_distance
    names = streets(route.waypoints)
    assert len(names) == len(set(names)), names
    end_index = route.index_at(route.destination_m)
    assert not passes_its_end_before(route.waypoints, end_index)
