"""Reroute: the operator clicks points on the map -- one is enough -- and the route goes
through them, in order, the shortest way by road, to where the trip ends (the waiting
passenger stays where they are).  Planned with CARLA's route planner; here a stand-in
that searches the fake roads the same way."""

import math
import types

import pytest

import fake_carla
from fake_carla import Location, Waypoint
from test_route_no_laps import STEP, WP, ring, streets

fake = fake_carla.install()
from autosim import simulation_carla as sc  # noqa: E402
from autosim.simulation import DrivingMode  # noqa: E402
from test_realistic_driving import make  # noqa: E402


@pytest.fixture(autouse=True)
def fake_carla_module(monkeypatch):
    monkeypatch.setattr(sc, "carla", fake)
    clock = [1000.0]
    monkeypatch.setattr(sc, "time", types.SimpleNamespace(monotonic=lambda: clock[0]))
    return clock


# --- a ring of one-way streets with a side street (tests/test_route_no_laps.py) -------------

class RingMap:
    """The ring's lanes; get_waypoint: the nearest lane point (like CARLA's map)."""

    def __init__(self, lanes):
        self.lanes = lanes

    def get_waypoint(self, location, project_to_road=True, lane_type=None):
        return min((WP(lane, i) for lane in self.lanes for i in range(len(lane.points))),
                   key=lambda w: math.hypot(w.transform.location.x - location.x, w.transform.location.y - location.y))


class RingPlanner:
    """Shortest way along the lanes (breadth first: every step is 2 m), like trace_route."""

    def __init__(self, road_map):
        self.map = road_map

    def trace_route(self, a, b):
        start, goal = self.map.get_waypoint(a), self.map.get_waypoint(b)
        key = lambda w: (w.lane.name, w.index)       # noqa: E731
        came, frontier = {key(start): None}, [start]
        found = None
        while frontier and found is None:
            following = []
            for waypoint in frontier:
                if key(waypoint) == key(goal):
                    found = waypoint
                    break
                for after in waypoint.next(STEP):
                    if key(after) not in came:
                        came[key(after)] = waypoint
                        following.append(after)
            frontier = following
        if found is None:
            raise RuntimeError("no path")             # (networkx.NetworkXNoPath in CARLA)
        path = [found]
        while came[key(path[-1])] is not None:
            path.append(came[key(path[-1])])
        return [(w, None) for w in reversed(path)]


class StandingCar:
    def __init__(self, waypoint):
        self.transform = waypoint.transform
        self.bounding_box = types.SimpleNamespace(extent=Location(2.3, 1.0, 0.75))

    def get_transform(self):
        return self.transform

    def get_location(self):
        return self.transform.location


def lanes_of(r):
    lanes, todo = [], [r.a]
    while todo:
        lane = todo.pop()
        if lane not in lanes:
            lanes.append(lane)
            todo += lane.successors
    return lanes


def ring_trip(speed=8.0):
    """The car on street A; its trip turns right into side street X and ends 100 m down it."""
    r = ring(side_street_m=300.0)
    sim = sc.CarlaSimulation()
    sim.map = RingMap(lanes_of(r))
    sim._route_planner = lambda: RingPlanner(sim.map)
    sim._follow_route_lane = lambda: None
    turn_right = r.a.successors[1]
    route = [r.a.waypoint(i) for i in range(10, len(r.a.points))] + \
        [turn_right.waypoint(i) for i in range(len(turn_right.points))] + [r.x.waypoint(i) for i in range(120)]
    sim.route = sc._Route(route)
    end_index = len(route) - 70                               # 100 m into X
    sim.route.destination_m = sim.route.cumulative[end_index]
    sim.ego = StandingCar(route[0])
    sim.state.speed_mps = speed
    sim.mode = DrivingMode.AUTONOMOUS
    sim.route_end_action = "pickup"
    return sim, r, route[end_index].transform.location


def named(route):
    """The streets a route drives (the ring's corners left out)."""
    return [name for name in streets(route) if not name.startswith("corner")]


def middle(lane):
    x, y, _ = lane.points[len(lane.points) // 2]
    return x, y


def trip_end(sim):
    return sim.route.waypoints[sim.route.index_at(sim.destination_m)].transform.location


def test_one_point_is_enough_the_rest_of_the_route_is_found():
    """One click on street C (the far side of the ring): the route goes round the ring
    through C, then back to the side street and on to where the passenger waits."""
    sim, r, end = ring_trip()
    c = next(lane for lane in sim.map.lanes if lane.name == "C")
    plan = sim.plan_route_via([middle(c)], 8.0)
    assert plan.ok, plan.message
    route = sim._via_route([middle(c)], 8.0)[1]
    assert named(route) == ["A", "A2", "B", "C", "D", "A", "X"]
    assert math.hypot(plan.polyline[-1][0] - end.x, plan.polyline[-1][1] - end.y) < 2.5, "ends at the trip's end"
    assert math.hypot(plan.points[0][0] - middle(c)[0], plan.points[0][1] - middle(c)[1]) < 2.5
    assert "1 point" in plan.message and "waiting passenger" in plan.message and not plan.turn_around
    assert abs(plan.length_m - sc._path_length(route)) < 1.0


def test_go_follows_it_and_the_trip_still_ends_at_the_passenger():
    sim, r, end = ring_trip()
    c = next(lane for lane in sim.map.lanes if lane.name == "C")
    assert sim.reroute_via([middle(c)], 8.0)
    assert named(sim.route.waypoints)[:7] == ["A", "A2", "B", "C", "D", "A", "X"]
    assert trip_end(sim).distance(end) < 2.5, "the passenger's spot"
    assert sim.route.end_distance - sim.destination_m > 50.0, "road past it to find a curb spot"
    polyline = sim.route_polyline()
    assert math.hypot(polyline[-1][0] - end.x, polyline[-1][1] - end.y) < 2.5


def test_points_are_taken_in_the_order_clicked():
    """C, then B: B comes before C on the ring, so the route goes round twice."""
    sim, r, _ = ring_trip()
    b, c = (next(lane for lane in sim.map.lanes if lane.name == name) for name in ("B", "C"))
    route = sim._via_route([middle(c), middle(b)], 8.0)[1]
    assert named(route) == ["A", "A2", "B", "C", "D", "A", "A2", "B", "C", "D", "A", "X"]
    route = sim._via_route([middle(b), middle(c)], 8.0)[1]
    assert named(route) == ["A", "A2", "B", "C", "D", "A", "X"]


def test_a_point_off_the_roads_or_out_of_reach_is_refused():
    sim, r, _ = ring_trip()
    x, y = middle(next(lane for lane in sim.map.lanes if lane.name == "B"))
    plan = sim.plan_route_via([(x + 40.0, y)], 8.0)            # in a block, not on a road
    assert not plan.ok and "Point 1 is not on a road" in plan.message
    assert not sim.reroute_via([(x + 40.0, y)], 8.0)
    sim.mode = DrivingMode.PICKING_UP
    assert not sim.plan_route_via([(x, y)], 8.0).ok
    sim.mode = DrivingMode.ROUTE_COMPLETE
    assert "trip is over" in sim.plan_route_via([(x, y)], 8.0).message


# --- the straight two-way road of tests/fake_carla.py, closed into a loop at its ends -------

class LoopPlanner:
    """The fake road (lanes -1/-2 east, +1/+2 west) turns round at x = +-END into the other
    direction: going back the other way means driving to an end (round the block)."""
    END = 1000.0

    def __init__(self, road_map):
        self.map = road_map

    def trace_route(self, a, b):
        current, goal = self.map.get_waypoint(a), self.map.get_waypoint(b)
        gx, east = goal.transform.location.x, goal.lane_id < 0
        path = [current]
        for _ in range(int(4 * self.END / STEP) + 10):
            x, going_east = current.transform.location.x, current.lane_id < 0
            if going_east == east and (0.0 <= gx - x < STEP if east else 0.0 <= x - gx < STEP):
                return [(w, None) for w in path + [goal]]
            if (going_east and x >= self.END) or (not going_east and x <= -self.END):
                current = Waypoint(-current.lane_id, x)      # round the end
            else:
                current = current.next(STEP)[0]
            path.append(current)
        raise RuntimeError("no path")


def straight_trip(clock, speed):
    sim, world, ego = make(clock, av_x=0.0, speed=speed)
    sim._route_planner = lambda: LoopPlanner(sim.map)
    sim.route.destination_m = sim.route.project(400.0, 5.25)[0]
    sim.route_end_action = "dropoff"
    sim.state.speed_mps = speed
    return sim, world, ego


def test_a_stopped_car_turns_around_for_a_point_behind_it(fake_carla_module):
    sim, _, _ = straight_trip(fake_carla_module, 0.0)
    plan = sim.plan_route_via([(-80.0, 5.25)], 8.0)
    assert plan.ok and plan.turn_around, plan
    assert plan.length_m < 2600.0 and "turning around first" in plan.message
    assert sim.reroute_via([(-80.0, 5.25)], 8.0)
    assert sim._turnaround is not None and sim._turnaround["via"] == ([(-80.0, 5.25)], 8.0)
    # Turned (facing west in the near lane the other way): the route through the point.
    sim._turnaround["turned"] = 180.0
    sim.ego.yaw, sim.ego.loc = 180.0, fake.Location(0.0, -1.75)
    sim._finish_turn_around()
    xs = [w.transform.location.x for w in sim.route.waypoints]
    assert min(xs) < -79.0, "went back past the point"
    assert abs(trip_end(sim).x - 400.0) < 2.5 and trip_end(sim).y > 0.0, "and on to the destination"


def test_a_moving_car_goes_on_round_the_block_instead(fake_carla_module):
    sim, _, _ = straight_trip(fake_carla_module, 9.0)
    plan = sim.plan_route_via([(-80.0, 5.25)], 8.0)
    assert plan.ok and not plan.turn_around
    assert plan.length_m > 4000.0
    assert sim.reroute_via([(-80.0, 5.25)], 8.0) and sim._turnaround is None
    assert abs(trip_end(sim).x - 400.0) < 2.5


def test_a_point_ahead_on_the_way_keeps_the_trip(fake_carla_module):
    sim, _, _ = straight_trip(fake_carla_module, 9.0)
    plan = sim.plan_route_via([(200.0, 6.0)], 8.0)
    assert plan.ok and abs(plan.length_m - 400.0) < 6.0, plan
    assert sim.reroute_via([(200.0, 6.0)], 8.0)
    assert abs(sim.destination_m - sim.state.route_traveled_m - 400.0) < 6.0


def test_a_new_way_during_a_pickup_still_ends_where_the_passenger_waits():
    """The AV cannot get into the lane for the right turn into X (traffic): it goes straight
    on, the way its lane goes -- and then round the ring and back into X, to where the
    passenger waits.  The trip's end does not move; the passenger stays."""
    sim, r, end = ring_trip()
    passenger = types.SimpleNamespace(id=9001, type_id="walker.pedestrian.0003")
    sim._curb_trip = True
    sim.pickup = {"walker": passenger, "boarding": False}
    sim._spawn_waiting_passenger = lambda look="": pytest.fail("the waiting passenger was replaced")
    straight = [r.a.waypoint(i) for i in range(10, len(r.a.points))]
    lane = r.a.successors[0]                                  # straight on through the junction
    while len(straight) < 150:
        straight += [lane.waypoint(i) for i in range(len(lane.points))]
        lane = lane.successors[0]
    sc.CarlaSimulation._set_route(sim, straight)
    assert named(sim.route.waypoints[:sim.route.index_at(sim.destination_m) + 1]) == ["A", "A2", "B", "C", "D", "A", "X"]
    here = trip_end(sim)
    assert math.hypot(here.x - end.x, here.y - end.y) < 2.5, "the trip still ends where the passenger waits"
    assert sim.pickup["walker"] is passenger and sim.passengers_moved == 0
