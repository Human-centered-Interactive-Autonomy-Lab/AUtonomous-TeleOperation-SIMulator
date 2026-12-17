"""The AV among parked cars and background traffic (fake CARLA: tests/fake_carla.py).

Checks the behaviours operators reported as unrealistic: pulling over into parked
cars, crashing into slower cars, background cars being deleted or driving into
cones.  Nothing here needs CARLA; tools/carla_selftest.py checks the same in CARLA.
"""

import math
import types

import pytest

import fake_carla
from fake_carla import Agent, EnvObject, Ego, Map, TrafficManager, Vehicle, Waypoint, World, outline_gap

fake = fake_carla.install()
from autosim import parking, settings  # noqa: E402
from autosim import simulation_carla as sc  # noqa: E402
from autosim.simulation import DrivingMode  # noqa: E402

DT = 0.05


@pytest.fixture(autouse=True)
def fake_carla_module(monkeypatch):
    monkeypatch.setattr(sc, "carla", fake)
    clock = [1000.0]
    monkeypatch.setattr(sc, "time", types.SimpleNamespace(monotonic=lambda: clock[0]))
    return clock


def make(clock, av_x=0.0, speed=9.0, parked=(), npcs=(), props=(), lane=-2):
    world = World()
    sim = sc.CarlaSimulation()
    sim._RoadOption = types.SimpleNamespace(LANEFOLLOW="follow")
    sim.world, sim.map = world, Map()
    sim.agent = Agent(world)
    ego = Ego(world, lane, av_x, speed)
    world.actors.append(ego)
    sim.ego = ego
    world.env = [EnvObject(9000 + i, x, 8.0, along_y=(i % 2 == 0)) for i, x in enumerate(parked)]
    sim._cache_traffic_controls()
    sim._park_map_cars()
    sim.route = sc._Route([Waypoint(lane, x) for x in range(int(av_x) - 20, int(av_x) + 900, 2)])
    sim.route_index = 0
    sim.mode = DrivingMode.AUTONOMOUS
    sim.target_speed_mph = 25.0
    sim._follow_route_lane()
    sim._update_state()
    sim._traffic_manager = TrafficManager()
    for lane, x, v in npcs:
        car = Vehicle(world, lane, x, v)
        world.actors.append(car)
        sim._npc_cars.append(car)
    for x, y in props:
        prop = Vehicle(world, -2, x, 0.0, "static.prop.constructioncone")
        prop.loc = fake.Location(x, y)
        prop.static = True
        prop.bounding_box = types.SimpleNamespace(extent=fake.Location(0.3, 0.3, 0.4))     # a cone's size
        world.props.append(prop)
        sim.spawned.append(prop)
        sim.scene_actor_ids.add(prop.id)
    sim._passenger_ids = lambda: set()
    sim._start_dropoff = lambda: False
    sim.set_hazard_lights = lambda on, by_pull_over=False: setattr(sim.state, "hazard_lights_on", on)
    return sim, world, ego


def run(sim, world, ego, clock, seconds, until=None):
    """Advance; returns the closest outline gap between the AV and any vehicle."""
    closest = 99.0
    for _ in range(int(seconds / DT)):
        clock[0] += DT
        sim._tick_count += 1
        sim._update_state()
        control = sim._control_for_mode()
        ego.step_av(sim, control, DT)
        for car in world.vehicles():
            if car is not ego:
                car.step(DT)
                closest = min(closest, outline_gap(ego, car))
        for car in sim._parked_cars:            # the map's parked cars (stand-ins) count too
            closest = min(closest, outline_gap(ego, car))
        if sim._tick_count % 2 == 0:
            sim._referee_intersection()
            sim._keep_traffic_off_obstacles()
        if until is not None and until():
            break
    return closest


def test_map_parked_cars_become_real_parked_vehicles(fake_carla_module, monkeypatch):
    monkeypatch.setattr(sc.settings, "REPLACE_MAP_PARKED_CARS", True)     # optional (off by default)
    sim, world, ego = make(fake_carla_module, parked=(40, 60, 80))
    assert len(sim._parked_actors) == 3 and not sim._parked_cars
    assert world.hidden == {9000, 9001, 9002}               # the map's own cars are hidden meanwhile
    assert all(a.role == "parked" and abs(a.bounding_box.extent.x - 2.3) < 1e-6 for a in sim._parked_actors)
    sim._restore_map_cars()
    assert not world.hidden


def test_pull_over_beside_a_parked_row_only_into_a_free_gap(fake_carla_module):
    clock = fake_carla_module
    row = [30, 37, 44, 51, 58, 65] + [100, 107, 114, 121]       # one gap, 65..100
    sim, world, ego = make(clock, av_x=0.0, parked=row)
    run(sim, world, ego, clock, 10.0, until=lambda: ego.loc.x >= 40.0)    # beside the parked cars
    sc.CarlaSimulation.pull_over(sim)
    closest = run(sim, world, ego, clock, 60.0, until=lambda: sim.mode != DrivingMode.PULLING_OVER)
    assert sim.mode == DrivingMode.PULLED_OVER, (sim.mode, sim.stop_reason)
    assert closest > 0.5, closest
    assert 65 + 2.3 < ego.loc.x - 2.3 and ego.loc.x + 2.3 < 100 - 2.3, ego.loc.x
    curb = 5.25 + 1.75 + 2.5                        # right lane + the parking lane: the curb at y = 9.5
    assert curb - 1.0 - 0.6 < ego.loc.y < curb - 1.0, ("right at the curb, not in the lane", ego.loc.y)


def test_pull_over_with_the_curb_full_drives_on_and_stops_after_the_row(fake_carla_module):
    clock = fake_carla_module
    row = list(range(25, 160, 7))
    sim, world, ego = make(clock, parked=row)
    run(sim, world, ego, clock, 10.0, until=lambda: ego.loc.x >= 35.0)    # beside the parked cars
    sc.CarlaSimulation.pull_over(sim)
    closest = run(sim, world, ego, clock, 90.0, until=lambda: sim.mode != DrivingMode.PULLING_OVER)
    # (closest: 3-circle outlines -- 0.5 m is the car in its lane beside the parked row)
    assert sim.mode == DrivingMode.PULLED_OVER and closest > 0.45, (sim.mode, sim.stop_reason, closest)
    assert ego.loc.x - 2.3 > row[-1] + 2.3


def test_follows_a_slow_car_smoothly_then_passes_it_in_the_left_lane(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, speed=11.0, npcs=[(-2, 40.0, 2.0)])
    slow = sim._npc_cars[0]
    closest = run(sim, world, ego, clock, 45.0, until=lambda: ego.loc.x > slow.loc.x + 25)
    assert closest > 1.0, closest
    assert ego.loc.x > slow.loc.x + 10, "passed it"
    assert sim.lane_offset in (-1, 0)


def test_does_not_change_lanes_into_a_car(fake_carla_module):
    clock = fake_carla_module
    # Stopped car ahead in our lane; a stream of cars in the left lane.
    npcs = [(-2, 30.0, 0.0)] + [(-1, x, 9.0) for x in (-60, -40, -20, 0, 20)]
    sim, world, ego = make(clock, speed=6.0, npcs=npcs)
    closest = run(sim, world, ego, clock, 30.0)
    assert closest > 0.5, closest


def test_background_cars_are_never_deleted_and_are_ordinary_cars(fake_carla_module):
    sim, world, ego = make(fake_carla_module)
    ids = [b.id for b in sim._npc_car_blueprints()]
    assert not any(word in i for i in ids for word in ("police", "firetruck", "fusorosa"))
    sim._npc_spawn_points = lambda away: [fake.Transform(fake.Location(300, 5.25))]
    assert sim._spawn_npc_car(away_from_ego=10.0)
    assert sim._npc_cars[-1].role == "hero"                  # CARLA's Traffic Manager never deletes these


def test_background_car_stops_before_a_cone_in_its_lane(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-200.0, speed=0.0, npcs=[(1, 120.0, 9.0)], props=[(40.0, -1.75)])
    sim.mode = DrivingMode.HOLDING
    car = sim._npc_cars[0]
    for _ in range(int(25 / DT)):
        clock[0] += DT
        sim._tick_count += 1
        car.step(DT)
        if sim._tick_count % 2 == 0:
            sim._keep_traffic_off_obstacles()
    # It either changed into the free lane and passed, or waits before the cone.
    assert car.lane == 2 or car.loc.x > 40.0 + 2.3 + 3.0, (car.lane, car.loc.x)


def test_following_speed_keeps_a_safe_gap():
    for gap, lead, ours in ((3.0, 0.0, 0.0), (2.0, 5.0, 5.0)):
        assert sc._following_speed(gap, lead, ours) == 0.0
    assert sc._following_speed(60.0, 10.0, 10.0) > 10.0      # far behind: catch up
    assert sc._following_speed(12.0, 8.0, 10.0) < 8.0        # too close: drop back


class JunctionWaypoint(Waypoint):
    """The road with an intersection between x = 200 and x = 222 (straight through)."""

    def __init__(self, lane, x):
        super().__init__(lane, x)
        self.is_junction = 200.0 <= x <= 222.0

    def get_junction(self):
        return types.SimpleNamespace(id=1, bounding_box=types.SimpleNamespace(
            location=fake.Location(211.0, 0.0), extent=fake.Location(11.0, 11.0, 1.0)))

    def next(self, d):
        step = d if self.lane_id < 0 else -d
        return [JunctionWaypoint(self.lane_id, self.transform.location.x + step)]

    def _neighbour(self, right):
        other = Waypoint._neighbour(self, right)
        return None if other is None else JunctionWaypoint(other.lane_id, other.transform.location.x)


def junction_road(sim, start):
    sim.route = sc._Route([JunctionWaypoint(-2, x) for x in range(int(start) - 20, int(start) + 600, 2)])
    sim.route_index = 0
    sim._junctions_route = None
    sim._follow_route_lane()
    sim._update_state()


def test_no_lane_change_in_or_near_an_intersection(fake_carla_module):
    """Passing a stopped car before an intersection: any lane change happens more than
    15 m before it (or after it) -- never in it or right next to it."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=150.0, speed=0.0, npcs=[(-2, 175.0, 0.0)])   # stopped car before it
    junction_road(sim, 150.0)
    sideways_at = []
    last_y = ego.loc.y
    for _ in range(int(30 / DT)):
        run(sim, world, ego, clock, DT)
        if abs(ego.loc.y - last_y) > 0.01:
            sideways_at.append(ego.loc.x + 2.4)          # front bumper while moving sideways
        last_y = ego.loc.y
    bad = [x for x in sideways_at if 200.0 - 15.0 < x < 222.0 + 2.0]
    assert not bad, bad[:5]


def drive_left_lane_toward_junction(clock, start):
    sim, world, ego = make(clock, av_x=start, speed=9.0)
    junction_road(sim, start)
    sim._shift_plan(-1)                       # already in the left lane (e.g. after passing) ...
    sim.lane_target = 0                       # ... and would like to go back right
    ego.loc = fake.Location(start, 1.75)
    lanes, changed_at = set(), None
    for _ in range(int(20 / DT)):
        run(sim, world, ego, clock, DT)
        if changed_at is None and abs(ego.loc.y - 1.75) > 1.0:
            changed_at = ego.loc.x
        if 196.0 <= ego.loc.x <= 226.0:
            lanes.add(round(ego.loc.y, 0))
    return lanes, changed_at


def test_stays_in_the_left_lane_through_the_intersection(fake_carla_module):
    lanes, changed_at = drive_left_lane_toward_junction(fake_carla_module, 180.0)   # 20 m before it
    assert lanes == {2.0}, lanes             # y = 1.75: the left lane, all the way through
    assert changed_at is None or changed_at > 222.0 + 2.0, changed_at


def test_goes_back_right_only_well_before_the_intersection(fake_carla_module):
    lanes, changed_at = drive_left_lane_toward_junction(fake_carla_module, 110.0)
    assert changed_at is not None and changed_at < 200.0 - 20.0, changed_at
    assert lanes == {5.0}, lanes             # then straight through in the right lane


def test_parked_car_replacement_never_lands_on_a_vehicle(fake_carla_module, monkeypatch):
    monkeypatch.setattr(sc.settings, "REPLACE_MAP_PARKED_CARS", True)     # optional (off by default)
    monkeypatch.setattr(sc.settings, "REMOVE_PARKED_CARS_IN_DRIVING_LANES", False)
    """A map car where our car starts, and a map car made of two overlapping objects:
    no vehicle is spawned on top of another (that caused collisions at the start)."""
    world = World()
    sim = sc.CarlaSimulation()
    sim.world, sim.map = world, Map()
    ego = Ego(world, -2, 0.0, 0.0)
    world.actors.append(ego)
    sim.ego = ego
    world.env = [EnvObject(9100, 0.5, 5.25),                       # right where our car is
                 EnvObject(9101, 40.0, 8.0), EnvObject(9102, 40.6, 8.0),   # one car, two objects
                 EnvObject(9103, 60.0, 8.0)]
    sim._cache_traffic_controls()
    sim._park_map_cars()
    spots = sorted(round(a.loc.x) for a in sim._parked_actors)
    assert spots == [40, 60], spots
    assert 9100 in world.hidden and {9101, 9102} <= world.hidden     # left out / replaced, never shown inside a car
    for a in world.vehicles():
        for b in world.vehicles():
            if a is not b:
                assert a.loc.distance(b.loc) > 4.0


def test_background_cars_are_never_pushed_into_the_av(fake_carla_module):
    """A background car standing beside the AV for a long time (CARLA's forced lane
    change would move it over without looking): it must not be shoved into the AV."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0, npcs=[(-1, 1.0, 0.0), (-1, 30.0, 0.0)])
    sim.mode = DrivingMode.HOLDING
    sim._wanted_cars = len(sim._npc_cars)
    for car in sim._npc_cars:
        car.cruise = 0.0
    for _ in range(int(60 / DT)):
        clock[0] += DT
        sim._manage_traffic()
    beside = sim._npc_cars[0]
    assert beside.lane == -1 and outline_gap(ego, beside) > 0.3, (beside.lane, outline_gap(ego, beside))


def test_background_car_goes_around_a_cone_on_the_correct_side(fake_carla_module):
    clock = fake_carla_module
    # Westbound car in its right lane (2); a cone ahead in that lane: it must move LEFT (to lane 1).
    sim, world, ego = make(clock, av_x=-300.0, speed=0.0, npcs=[(2, 120.0, 9.0)], props=[(40.0, -5.25)])
    sim.mode = DrivingMode.HOLDING
    car = sim._npc_cars[0]
    for _ in range(int(20 / DT)):
        clock[0] += DT
        sim._tick_count += 1
        car.step(DT)
        if sim._tick_count % 2 == 0:
            sim._keep_traffic_off_obstacles()
    assert car.lane == 1 and car.loc.x < 40.0 - 5.0, (car.lane, car.loc.x)


def test_av_never_starts_among_parked_cars(fake_carla_module, monkeypatch):
    monkeypatch.setattr(sc.settings, "REMOVE_PARKED_CARS_IN_DRIVING_LANES", False)   # the fallback check
    """CARLA's spawn points ignore the map's parked cars; Town10 has some in the right
    driving lane: the AV must start clear of them (next lane or further on)."""
    world = World()
    sim = sc.CarlaSimulation()
    sim.world, sim.map = world, Map()
    world.env = [EnvObject(9200 + i, x, 5.25) for i, x in enumerate((-12.0, -6.0, 0.0, 6.0, 12.0))]
    sim._cache_traffic_controls()
    spawn = fake.Transform(fake.Location(0.0, 5.25, 0.5))
    start = sim._clear_start(spawn)
    for car in sim._parked_cars:            # none in its lane within 3 m of its bumpers
        spot = car.get_location()
        assert abs(spot.y - start.location.y) > 2.6 or abs(spot.x - start.location.x) > 2.3 + 2.4 + 3.0 - 1e-6
    assert abs(start.location.y - 1.75) < 0.01, "the next lane over, right there"
    free = fake.Transform(fake.Location(200.0, 5.25, 0.5))
    assert sim._clear_start(free) is free


def test_parked_cars_in_driving_lanes_are_removed_and_nothing_is_spawned(fake_carla_module):
    """The default: map parked cars standing in a driving lane (where the AV starts and
    traffic drives) are removed; those at the curb stay; no vehicle is spawned for them."""
    world = World()
    sim = sc.CarlaSimulation()
    sim.world, sim.map = world, Map()
    world.env = [EnvObject(9300, 0.0, 5.25), EnvObject(9301, 6.0, 5.6),      # in the right lane
                 EnvObject(9302, 40.0, 8.0), EnvObject(9303, 47.0, 8.0)]     # in the parking lane
    sim._cache_traffic_controls()
    sim._park_map_cars()
    assert world.hidden == {9300, 9301}
    assert sorted(car.map_object_id for car in sim._parked_cars) == [9302, 9303]
    assert not sim._parked_actors and not world.vehicles()
    spawn = fake.Transform(fake.Location(0.0, 5.25, 0.5))
    assert sim._clear_start(spawn) is spawn                  # the lane is clear now
    sim._restore_map_cars()
    assert not world.hidden                                  # shown again after the scenario


def test_leftovers_of_killed_runs_are_cleared_at_start(fake_carla_module):
    """CARLA keeps actors of a run that was killed; the next AV was dropped onto them
    (a growing stack of cars at the start point).  They are cleared first."""
    world = World()
    for x in (0.0, 0.5, 1.0):                                     # three old AVs, stacked
        world.actors.append(Ego(world, -2, x, 0.0))
    sensor = Vehicle(world, -2, 0.0, 0.0, "sensor.other.collision")
    sensor.stop = lambda: None
    world.actors.append(sensor)
    world.hidden = {1234}                                         # a map car a crashed run hid
    sim = sc.CarlaSimulation()
    sim.world = world
    sim.client = types.SimpleNamespace(apply_batch_sync=lambda commands, _: [c.destroy() for c in commands])
    world.env = [EnvObject(1234, 40.0, 8.0)]
    sim._clear_leftovers()
    assert not [a for a in world.actors if a.is_alive]
    assert not world.hidden


class TurnLaneWaypoint:
    """Two eastbound lanes into an intersection at x = 40..50: from the right lane (-2)
    one can go straight or right, from the left lane (-1) straight or left (like Town10)."""

    def __init__(self, lane, x, path="", k=0):
        self.lane_id, self.x, self.path, self.k = lane, x, path, k
        self.lane_type, self.lane_width = "driving", 3.5
        self.is_junction = path in ("left", "right") and k < 5 or (path == "straight" and 40 <= x <= 50)
        if path in ("left", "right") and k >= 5:
            yaw = -90.0 if path == "left" else 90.0
        elif path in ("left", "right"):
            yaw = (-90.0 if path == "left" else 90.0) * (k + 1) / 6.0
        else:
            yaw = 0.0
        y = {-1: 1.75, -2: 5.25}[lane]
        self.transform = fake.Transform(fake.Location(x, y), fake.Rotation(yaw=yaw))

    def next(self, d):
        if self.path in ("left", "right"):
            return [TurnLaneWaypoint(self.lane_id, self.x, self.path, self.k + 1)]
        if self.x + d >= 40 and self.x < 40 and not self.path:
            other = "right" if self.lane_id == -2 else "left"
            return [TurnLaneWaypoint(self.lane_id, self.x + d, "straight"), TurnLaneWaypoint(self.lane_id, self.x, other, 0)]
        return [TurnLaneWaypoint(self.lane_id, self.x + d, self.path)]

    def get_left_lane(self):
        return TurnLaneWaypoint(-1, self.x) if self.lane_id == -2 else None

    def get_right_lane(self):
        return TurnLaneWaypoint(-2, self.x) if self.lane_id == -1 else None


def test_detour_turn_uses_the_lane_that_has_the_turn():
    sim = sc.CarlaSimulation()
    spec = sc.RouteSpec({"length_m": 120})
    for start_lane, turn, expect_lanes in ((-2, "left", -1), (-2, "right", 0), (-1, "right", 1), (-1, "left", 0)):
        waypoints, lanes = sim._turn_route(TurnLaneWaypoint(start_lane, 0.0), spec, turn)
        change = sc._first_junction_turn(waypoints)
        assert lanes == expect_lanes, (start_lane, turn, lanes)
        assert change is not None and (change < -30 if turn == "left" else change > 30), (start_lane, turn, change)


def test_stays_in_its_lane_no_random_lane_changes(fake_carla_module):
    """It started in the left lane with nothing in the way: it stays in the left lane."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, lane=-1)
    ys = []
    for _ in range(int(20 / DT)):
        run(sim, world, ego, clock, DT)
        ys.append(ego.loc.y)
    assert max(abs(y - 1.75) for y in ys) < 0.2, (min(ys), max(ys))
    assert sim.lane_offset == 0 and sim.lane_target == 0


def test_after_going_around_a_stopped_car_it_stays_in_the_new_lane(fake_carla_module):
    """A car stands in our (right) lane: the AV goes around it in the left lane and stays
    there -- no lane change back for no reason."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, npcs=[(-2, 50.0, 0.0)])
    stopped = sim._npc_cars[0]
    stopped.cruise = 0.0
    closest = 99.0
    for _ in range(int(40 / DT)):
        run(sim, world, ego, clock, DT)
        closest = min(closest, box_gap(ego, stopped))
        if ego.loc.x > 160.0:
            break
    assert closest > 0.5, closest
    assert ego.loc.x > 160.0, ego.loc.x
    assert abs(ego.loc.y - 1.75) < 0.3 and sim.lane_target == sim.lane_offset == -1, (ego.loc.y, sim.lane_target)


def test_pull_over_from_the_left_lane_never_stops_in_the_street(fake_carla_module):
    """A car beside us in the right lane at first: the AV does not stop in the street; it
    gets over when clear and ends right at the curb."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, lane=-1, npcs=[(-2, 0.0, 9.0)])
    sim._manage_lanes = lambda *a: None                 # (stay left until the pull-over)
    run(sim, world, ego, clock, 1.0)
    sc.CarlaSimulation.pull_over(sim)
    stops_in_street = []

    def watch():
        if ego.v < 0.1 and ego.loc.y < 6.0:
            stops_in_street.append(ego.loc.x)
        return sim.mode != DrivingMode.PULLING_OVER
    closest = run(sim, world, ego, clock, 90.0, until=watch)
    assert sim.mode == DrivingMode.PULLED_OVER, (sim.mode, sim.stop_reason)
    assert not stops_in_street, stops_in_street[:3]
    assert closest > 0.5, closest
    assert ego.loc.y > 9.5 - 1.0 - 0.6, ("at the curb", ego.loc.y)


def test_last_moment_brake_for_a_car_cutting_in(fake_carla_module):
    """A background car cuts in right in front (as if BasicAgent had missed it): the AV's
    safety net brakes -- no collision."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=11.0, npcs=[(-1, 9.0, 6.0)])
    sim.agent.blocked = lambda ego: False             # BasicAgent's own emergency stop misses it
    sim._manage_lanes = lambda *a: None
    car = sim._npc_cars[0]
    run(sim, world, ego, clock, 0.3)
    sim._traffic_manager.force_lane_change(car, True)  # into our lane, ~5 m ahead, slower
    reasons = []
    closest = 99.0
    for _ in range(int(6 / DT)):
        closest = min(closest, run(sim, world, ego, clock, DT))
        reasons.append(sim.state.waiting_for)
    assert closest > 0.0, closest
    assert "vehicle in the way" in reasons


def test_background_cars_get_the_rules(fake_carla_module):
    sim, world, ego = make(fake_carla_module)
    sim._npc_spawn_points = lambda away: [fake.Transform(fake.Location(300, 5.25))]
    calls = sim._traffic_manager.calls
    del calls[:]
    assert sim._spawn_npc_car(away_from_ego=10.0)
    for rule in ("ignore_lights_percentage", "ignore_signs_percentage", "ignore_vehicles_percentage",
                 "ignore_walkers_percentage", "auto_lane_change", "random_left_lanechange_percentage",
                 "random_right_lanechange_percentage", "keep_right_rule_percentage"):
        assert rule in calls, rule


def test_one_collision_per_contact_with_a_description(fake_carla_module):
    sim, world, ego = make(fake_carla_module, speed=0.0, npcs=[(-2, -4.0, 2.0)])
    other = sim._npc_cars[0]
    for _ in range(5):                                # CARLA reports a contact every frame
        sim._on_collision(types.SimpleNamespace(other_actor=other))
    sim._update_state()
    assert sim.state.collision_count == 1
    assert "behind" in sim.state.last_collision_with and "mph" in sim.state.last_collision_with


def test_pull_over_with_a_queue_of_traffic_ahead_ends_at_the_curb(fake_carla_module):
    """Pull Over pressed with cars waiting ahead in our lane (e.g. at a red light): they are
    traffic, not an obstacle -- the AV still gets to the curb, it does not stop in the lane."""
    clock = fake_carla_module
    queue = [(-2, x, 0.0) for x in (40.0, 46.0, 52.0, 58.0)]
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, npcs=queue)
    for car in sim._npc_cars:
        car.cruise = 0.0
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    closest = run(sim, world, ego, clock, 60.0, until=lambda: sim.mode != DrivingMode.PULLING_OVER)
    assert sim.mode == DrivingMode.PULLED_OVER, (sim.mode, sim.stop_reason)
    assert closest > 0.5, closest
    assert ego.loc.y > 9.5 - 1.0 - 0.6, ("at the curb, not in the lane", ego.loc.y)


# --- pulling over into the nearest free spot ------------------------------------------

CURB_Y = 5.25 + 1.75 + 2.5          # the eastbound curb (right lane + the parking lane)
PARKED_Y = CURB_Y - 1.0 - 0.3       # the AV's middle when parked a foot (0.3 m) from it


def box_gap(a, b):
    """True gap between two car outlines (boxes)."""
    def corners(car):
        transform = car.get_transform()
        extent = car.bounding_box.extent
        return parking.box_corners(transform.location.x, transform.location.y, transform.rotation.yaw,
                                   extent.x, extent.y)
    return parking.box_gap(corners(a), corners(b))


def park(sim, world, ego, clock, seconds=90.0, watch=None):
    """Run until the pull-over has ended; (closest box gap to any car, stops in the street)."""
    closest, street_stops = [99.0], []
    others = list(world.vehicles()) + list(sim._parked_cars)

    def check():
        for other in others:
            if other is not ego:
                closest[0] = min(closest[0], box_gap(ego, other))
        if abs(ego.v) < 0.05 and ego.loc.y < 6.5 and sim.mode == DrivingMode.PULLING_OVER:
            street_stops.append((round(ego.loc.x, 1), sim._parking["phase"] if sim._parking else None))
        if watch is not None:
            watch()
        return sim.mode != DrivingMode.PULLING_OVER
    for _ in range(int(seconds / DT)):
        run(sim, world, ego, clock, DT)
        if check():
            break
    return closest[0], street_stops


def assert_at_the_curb(sim, ego):
    assert sim.mode in (DrivingMode.PULLED_OVER, DrivingMode.ROUTE_COMPLETE), (sim.mode, sim.stop_reason)
    assert abs(ego.loc.y - PARKED_Y) < 0.15, ("about a foot from the curb", ego.loc.y)
    assert abs(ego.yaw) < 3.0, ("straight", ego.yaw)
    gap = sim.last_pull_over["curb_gap_m"]
    assert 0.15 <= gap <= 0.45, gap


def test_pull_over_squeezes_into_the_single_free_space_between_parked_cars(fake_carla_module):
    """Parked cars all along the curb with one empty space: the AV parallel parks into it
    (backing in), right at the curb -- it does not drive past the row looking for more room."""
    clock = fake_carla_module
    # Parked cars all along the curb (also beside and behind the AV) with one space: 46.3 .. 53.7 (7.4 m).
    row = list(range(-40, 45, 7)) + [x + 56.0 for x in range(0, 120, 7)]
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, parked=row)
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    closest, street_stops = park(sim, world, ego, clock)
    assert_at_the_curb(sim, ego)
    assert sim.last_pull_over["kind"] == "parallel", sim.last_pull_over
    assert 44 + 2.3 < ego.loc.x - 2.3 and ego.loc.x + 2.3 < 56 - 2.3, ego.loc.x
    assert closest > 0.2, closest
    assert all(phase == "alongside" or phase.startswith("reverse") or phase == "settle"
               for _, phase in street_stops), street_stops      # only stopped beside the space to back in


@pytest.mark.parametrize("space", [7.5, 8.0, 9.0, 11.0])
@pytest.mark.parametrize("lane", [-2, -1])
def test_pull_over_uses_any_single_space_long_enough_from_either_lane(fake_carla_module, space, lane):
    """Whatever the size of the one free space (from about 1.6 car lengths) and whichever lane
    the AV is in, it backs into that space rather than driving on past the row."""
    clock = fake_carla_module
    front = 44 + 4.6 + space
    row = list(range(-40, 45, 7)) + [front + x for x in range(0, 150, 7)]
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, parked=row, lane=lane)
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    closest, _ = park(sim, world, ego, clock)
    assert_at_the_curb(sim, ego)
    assert sim.last_pull_over["kind"] == "parallel", sim.last_pull_over
    assert 44 + 2.3 < ego.loc.x - 2.3 and ego.loc.x + 2.3 < front - 2.3, ego.loc.x
    assert closest > 0.3, closest


def test_pull_over_drives_into_a_long_free_stretch_without_stopping_in_the_street(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=11.0)
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    closest, street_stops = park(sim, world, ego, clock)
    assert_at_the_curb(sim, ego)
    assert sim.last_pull_over["kind"] == "drive_in"
    assert not street_stops, street_stops
    assert ego.loc.x < 80.0, ("the nearest spot, not far on", ego.loc.x)


def test_pull_over_never_parks_in_or_next_to_an_intersection(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=170.0, speed=9.0)
    junction_road(sim, 170.0)
    run(sim, world, ego, clock, 0.2)
    sc.CarlaSimulation.pull_over(sim)
    closest, street_stops = park(sim, world, ego, clock)
    assert_at_the_curb(sim, ego)
    rear, front = ego.loc.x - 2.3, ego.loc.x + 2.3
    assert front < 200.0 - 10.0 or rear > 222.0 + 6.0, (rear, front)
    assert not street_stops, street_stops


def test_pull_over_spot_taken_on_the_way_goes_on_to_the_next_one(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=9.0)
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    run(sim, world, ego, clock, 0.6)
    spot = sim._parking["spot"]
    assert spot is not None
    taken_x = spot["route_m"] - 20.0                    # (the route starts 20 m behind the AV)
    other = Vehicle(world, -3, taken_x, 0.0)            # someone parks there first
    other.loc = fake.Location(taken_x, 8.2)
    other.static = True
    world.actors.append(other)
    closest, street_stops = park(sim, world, ego, clock)
    assert_at_the_curb(sim, ego)
    assert abs(ego.loc.x - taken_x) > 4.6, (ego.loc.x, taken_x)
    assert closest > 0.2, closest
    assert all(phase not in (None, "seek", "drive_in") for _, phase in street_stops), street_stops


def test_pulls_back_out_of_a_tight_spot_when_resumed(fake_carla_module):
    clock = fake_carla_module
    row = list(range(-40, 45, 7)) + [x + 56.0 for x in range(0, 120, 7)]      # one 7.4 m space
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, parked=row)
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    park(sim, world, ego, clock)
    assert sim.mode == DrivingMode.PULLED_OVER
    sc.CarlaSimulation.resume_autonomy(sim)
    closest = 99.0
    for _ in range(int(25 / DT)):
        run(sim, world, ego, clock, DT)
        closest = min([closest] + [box_gap(ego, car) for car in sim._parked_cars])
        if ego.loc.x > 120.0:
            break
    assert closest > 0.2, closest
    assert ego.loc.x > 100.0 and abs(ego.loc.y - 5.25) < 0.3, (ego.loc.x, ego.loc.y)
    assert sim.mode == DrivingMode.AUTONOMOUS and sim._pull_out is None


def test_route_end_stops_at_the_curb_near_the_end(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=9.0)
    sim.route = sc._Route([Waypoint(-2, x) for x in range(-20, 140, 2)])
    sim._follow_route_lane()
    closest, street_stops = park(sim, world, ego, clock)
    for _ in range(int(60 / DT)):
        if sim.mode != DrivingMode.AUTONOMOUS:
            break
        run(sim, world, ego, clock, DT)
    closest, street_stops = park(sim, world, ego, clock)
    assert_at_the_curb(sim, ego)
    assert sim.mode == DrivingMode.ROUTE_COMPLETE
    assert 140.0 - 20.0 - 30.0 - 5.0 < ego.loc.x < 140.0 + 40.0, ego.loc.x


@pytest.mark.parametrize("lane, ahead", [(-2, 10.0), (-2, 20.0), (-1, 15.0), (-1, 25.0)])
def test_pull_over_takes_a_space_just_ahead(fake_carla_module, lane, ahead):
    """Pull Over at 20 mph with a free space between parked cars just ahead: the AV brakes
    (while moving over to the curb lane, from the left lane) and backs into THAT space --
    it does not drive on to the next free curb.  The AV slows like CARLA's BasicAgent
    (gently), so it has to brake for the spot itself."""
    clock = fake_carla_module
    begins = 10.0 + ahead                     # Pull Over is pressed at x=10
    row = list(range(-40, int(begins) - 2, 7)) + [begins + 8.0 + 2.3 + x for x in range(0, 200, 7)]
    space = (max(x for x in row if x < begins) + 2.3, begins + 8.0)
    sim, world, ego = make(clock, av_x=0.0, speed=8.9, parked=row, lane=lane)
    sim.target_speed_mph = 20.0
    run(sim, world, ego, clock, 10.0 / 8.9)
    sc.CarlaSimulation.pull_over(sim)
    closest, _ = park(sim, world, ego, clock)
    assert_at_the_curb(sim, ego)
    assert space[0] < ego.loc.x - 2.3 and ego.loc.x + 2.3 < space[1], (ego.loc.x, space)
    assert closest > 0.3, closest


def test_pull_over_prints_what_its_curb_scan_found(fake_carla_module, capsys):
    clock = fake_carla_module
    row = list(range(-40, 45, 7)) + [x + 56.0 for x in range(0, 120, 7)]
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, parked=row)
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    run(sim, world, ego, clock, 0.2)
    out = capsys.readouterr().out
    assert "Curb scan" in out and "parked car / obstacle" in out and "FREE at" in out, out
    assert "FREE at" in sim.last_curb_scan


def test_pull_over_picks_a_free_space_past_a_car_waiting_in_the_lane(fake_carla_module):
    """Heavy traffic: a background car stands in our lane for a moment (a queue, a light).
    It drives on, so the scan still picks the free space past it at once -- the AV waits
    behind the car like any driver and then parks there, it does not give the space up."""
    clock = fake_carla_module
    row = list(range(-40, 45, 7)) + [x + 56.0 for x in range(0, 120, 7)]      # one 7.4 m space
    sim, world, ego = make(clock, av_x=0.0, speed=9.0, parked=row, npcs=[(-2, 30.0, 0.0)])
    waiting = sim._npc_cars[0]
    waiting.cruise = 0.0
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    run(sim, world, ego, clock, 0.6)
    spot = sim._parking["spot"]
    assert spot is not None, sim.last_curb_scan
    assert 44 + 2.3 < spot["route_m"] - 20.0 < 56 - 2.3, (spot["route_m"] - 20.0, sim.last_curb_scan)
    run(sim, world, ego, clock, 3.0)
    waiting.cruise = 9.0                                 # the queue moves on
    closest, _ = park(sim, world, ego, clock)
    assert_at_the_curb(sim, ego)
    assert 44 + 2.3 < ego.loc.x - 2.3 and ego.loc.x + 2.3 < 56 - 2.3, ego.loc.x
    assert closest > 0.2, closest


@pytest.mark.parametrize("spacing, flow", [(18.0, 3.0), (22.0, 4.0), (26.0, 8.0), (30.0, 8.0)])
def test_pull_over_from_the_left_lane_through_dense_traffic(fake_carla_module, spacing, flow):
    """Heavy traffic in the curb lane (a slow queue, or a steady stream): the AV eases off
    to a gap in it, merges in behind a car and pulls in -- within a block, without stopping
    in the street.  (It used to drive along beside the queue for hundreds of metres.)"""
    clock = fake_carla_module
    stream = [(-2, -60.0 + spacing * k, flow) for k in range(14)]
    sim, world, ego = make(clock, av_x=0.0, speed=8.0, npcs=stream, lane=-1)
    sim.target_speed_mph = 20.0
    run(sim, world, ego, clock, 0.5)
    pressed = ego.loc.x
    sc.CarlaSimulation.pull_over(sim)
    closest, street_stops = park(sim, world, ego, clock, seconds=60.0)
    assert_at_the_curb(sim, ego)
    assert ego.loc.x - pressed < 80.0, ("parked within a block", ego.loc.x - pressed)
    assert not street_stops, street_stops
    assert closest > 0.5, closest


@pytest.mark.parametrize("lane", [-2, -1])
def test_pull_in_is_one_smooth_move(fake_carla_module, lane):
    """From where it starts to steer in to standing at the curb: one smooth move of a few
    seconds -- not a crawl (it used to brake again and again for the curb halfway in)."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=8.0, lane=lane)
    sim.target_speed_mph = 20.0
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    began = []

    def watch():
        if not began and sim._parking is not None and sim._parking["phase"] == "drive_in":
            began.append(clock[0])
    park(sim, world, ego, clock, watch=watch)
    assert_at_the_curb(sim, ego)
    assert began and clock[0] - began[0] < 6.0, clock[0] - began[0]


@pytest.mark.parametrize("free_at", [180.0, 200.0, 240.0])
def test_next_pickup_waits_at_a_free_curb_spot_and_the_av_stops_beside_them(fake_carla_module, free_at):
    """The next trip's pickup is planned 200 m on, but the curb there is full of parked
    cars: the trip ends at the free spot nearest that point instead, the passenger waits
    there, and the AV stops right beside them.  The map shows the route to them -- not
    the road the curb search looked at beyond (it used to drive past the passenger and
    show a route 150 m longer)."""
    clock = fake_carla_module
    row = [x for x in range(30, 420, 7) if not free_at - 6 < x < free_at + 6]
    sim, world, ego = make(clock, av_x=0.0, speed=0.0, parked=row)
    sim.mode = DrivingMode.ROUTE_COMPLETE
    waiting = []
    sim._spawn_waiting_passenger = lambda: waiting.append(
        sim.route.waypoints[sim.route.index_at(sim.destination_m)].transform.location.x)
    sim._start_boarding = lambda: None
    assert sc.CarlaSimulation.start_next_trip(sim, 200.0, 300.0)
    destination = sim.destination_m - 20.0              # (the route starts 20 m behind the AV)
    free = (max(x for x in row if x < free_at) + 2.3, min(x for x in row if x > free_at) - 2.3)
    assert free[0] + 2.3 < destination < free[1] - 2.3, (destination, free)
    assert abs(waiting[0] - destination) < 2.0, (waiting, destination)
    for _ in range(int(90 / DT)):
        run(sim, world, ego, clock, DT)
        if sim.mode == DrivingMode.PICKING_UP:
            break
    assert sim.mode == DrivingMode.PICKING_UP, (sim.mode, sim.stop_reason)
    assert abs(ego.loc.x - waiting[0]) < 3.0, ("beside the passenger", ego.loc.x, waiting[0])
    assert ego.loc.y > 9.5 - 1.0 - 0.6, ("at the curb", ego.loc.y)
    assert abs(sim.state.route_length_m - sim.destination_m) < 0.01, "the trip's length: to the passenger"
    assert abs(sim.route_polyline()[-1][0] - destination) < 2.5, sim.route_polyline()[-1]


def pull_over_at_a_curb_right_beside_the_lane(clock, npcs=()):
    """AV at 25 mph in the right lane of a road whose curb is right at that lane's edge
    (no parking strip): pulling over moves it about half a metre over."""
    sim, world, ego = make(clock, av_x=0.0, speed=11.2, npcs=npcs)
    sim.target_speed_mph = 25.0
    sim._curb_edge = lambda lane: lane.lane_width / 2.0
    run(sim, world, ego, clock, 1.0)
    log = {"x0": ego.loc.x, "t0": clock[0], "moving_over_at": None, "hardest": 0.0, "v": ego.v}

    def watch():
        if log["moving_over_at"] is None and ego.loc.y > 5.25 + 0.1:
            log["moving_over_at"] = clock[0] - log["t0"]
        if ego.v > 2.0:                       # (the last metre: held with the brake)
            log["hardest"] = max(log["hardest"], (log["v"] - ego.v) / DT)
        log["v"] = ego.v
    sc.CarlaSimulation.pull_over(sim)
    closest, street_stops = park(sim, world, ego, clock, watch=watch)
    return sim, world, ego, log, closest, street_stops


def test_pull_over_from_speed_heads_for_the_curb_at_once(fake_carla_module):
    """What operators asked for: press Pull Over and the AV goes for the curb right away --
    steering over gently while it brakes, like a driver -- instead of first slowing down in
    its lane and then turning in.  From 25 mph it stops at the curb within about 25 m."""
    clock = fake_carla_module
    sim, world, ego, log, closest, street_stops = pull_over_at_a_curb_right_beside_the_lane(clock)
    assert sim.mode == DrivingMode.PULLED_OVER, (sim.mode, sim.stop_reason)
    assert log["moving_over_at"] is not None and log["moving_over_at"] < 1.5, log["moving_over_at"]
    assert ego.loc.x - log["x0"] < 26.0, ego.loc.x - log["x0"]
    assert log["hardest"] < 6.0, log["hardest"]                # firm, never a slam on the brakes
    assert abs(ego.loc.y - (5.25 + 1.75 - 1.0 - 0.3)) < 0.15 and abs(ego.yaw) < 3.0, (ego.loc.y, ego.yaw)


def test_pull_over_with_a_car_ahead_in_the_lane_slows_first(fake_carla_module):
    """A car driving ahead in the curb lane: the AV does not swing toward the curb at speed
    behind it (it would close in on it braking less than planned) -- it slows first."""
    clock = fake_carla_module
    sim, world, ego, log, closest, street_stops = pull_over_at_a_curb_right_beside_the_lane(
        clock, npcs=[(-2, 40.0, 9.0)])
    assert sim.mode == DrivingMode.PULLED_OVER, (sim.mode, sim.stop_reason)
    assert sim._parking is None or not sim._parking.get("entry_mps")
    assert closest > 0.5, closest


def real_hazard_lights(sim, ego):
    """The simulation's own hazard-light switch (make() stubs it out)."""
    del sim.set_hazard_lights
    ego.get_light_state, ego.set_light_state = (lambda: 0), (lambda value: None)


@pytest.mark.parametrize("lane", [-2, -1])
def test_quick_pull_over_hazards_at_once_and_at_the_curb_in_seconds(fake_carla_module, monkeypatch, lane):
    """What operators asked for: Pull Over as in an emergency.  The hazard lights come on at
    the press, and from 25 mph the AV brakes firmly while it steers for the first free stretch
    of curb: stopped there within about 6 s (7 s from the lane further out) -- quicker than
    the careful pull-over (kept for a trip's end), and still straight, about a foot from the
    curb, never stopped in the street."""
    clock = fake_carla_module
    seconds = {}
    for quick in (False, True):
        monkeypatch.setattr(sc.settings, "QUICK_PULL_OVER", quick)
        sim, world, ego = make(clock, av_x=0.0, speed=11.2, lane=lane)
        real_hazard_lights(sim, ego)
        run(sim, world, ego, clock, 0.5)
        pressed = clock[0]
        sc.CarlaSimulation.pull_over(sim)
        assert sim.state.hazard_lights_on == quick
        closest, street_stops = park(sim, world, ego, clock)
        assert_at_the_curb(sim, ego)
        assert not street_stops, street_stops
        assert closest > 0.5, closest
        assert sim.state.hazard_lights_on                  # (at the curb: on either way)
        seconds[quick] = clock[0] - pressed
    assert seconds[True] < (6.0 if lane == -2 else 7.0), seconds
    assert seconds[True] < seconds[False] - 0.5, seconds


@pytest.mark.parametrize("resume_in", ["seek", "drive_in", "pulled over"])
@pytest.mark.parametrize("already_on", [False, True])
def test_quick_pull_over_hazards_go_off_once_back_in_the_lane(fake_carla_module, resume_in, already_on):
    """Resume pressed during the quick Pull Over (still looking, part way to the curb) or
    after it: the hazard lights Pull Over switched on go off again once the AV is back in
    its lane -- hazard lights the operator had switched on stay on."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=11.2)
    real_hazard_lights(sim, ego)
    if already_on:
        sim.set_hazard_lights(True)
    run(sim, world, ego, clock, 0.5)
    sc.CarlaSimulation.pull_over(sim)
    assert sim.state.hazard_lights_on
    if resume_in == "pulled over":
        park(sim, world, ego, clock)
        assert sim.mode == DrivingMode.PULLED_OVER and sim.state.hazard_lights_on
    else:
        run(sim, world, ego, clock, 10.0, until=lambda: sim._parking["phase"] == resume_in)
        assert sim.mode == DrivingMode.PULLING_OVER and sim._parking["phase"] == resume_in
    sc.CarlaSimulation.resume_autonomy(sim)
    run(sim, world, ego, clock, 15.0, until=lambda: sim._pull_out is None)
    assert sim.mode == DrivingMode.AUTONOMOUS and sim._pull_out is None
    assert sim.state.hazard_lights_on == already_on


def test_the_pull_over_at_a_trip_end_stays_careful(fake_carla_module):
    """The end of a trip (a pickup, a drop-off) is no emergency: the AV stops beside a
    particular person, so that pull-over is the careful one, hazard lights only at the curb."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=11.2)
    real_hazard_lights(sim, ego)
    run(sim, world, ego, clock, 0.5)
    sim.destination_m = sim.state.route_traveled_m + 120.0
    sim._pull_over_at_route_end()
    assert sim.mode == DrivingMode.PULLING_OVER
    assert sim._parking["quick"] is False and not sim.state.hazard_lights_on


class WaitingPassenger:
    """A pedestrian that walks as CARLA's walker controls tell it to."""
    next_id = 7000

    def __init__(self, x, y):
        WaitingPassenger.next_id += 1
        self.id, self.type_id, self.is_alive = WaitingPassenger.next_id, "walker.pedestrian.0001", True
        self.loc, self.direction, self.speed = fake.Location(x, y), fake.Location(0.0, 0.0), 0.0

    def get_location(self):
        return self.loc

    def apply_control(self, control):            # carla.WalkerControl(direction, speed[, jump])
        self.direction, self.speed = control.throttle, control.steer

    def set_location(self, location):
        self.loc = fake.Location(location.x, location.y)

    def destroy(self):
        self.is_alive = False

    def step(self, dt):
        self.loc = fake.Location(self.loc.x + self.direction.x * self.speed * dt,
                                 self.loc.y + self.direction.y * self.speed * dt)


def next_pickup(clock, row):
    """AV at the curb (trip done), a row of parked cars; the next pickup planned 200 m on."""
    sim, world, ego = make(clock, av_x=0.0, speed=0.0, parked=row)
    sim.mode = DrivingMode.ROUTE_COMPLETE
    sim._passenger_ids = lambda: {trip["walker"].id for trip in (sim.dropoff, sim.pickup) if trip is not None}
    sidewalk = lambda route_m: (fake.Location(sim.route.waypoints[sim.route.index_at(route_m)].transform.location.x,
                                              11.0), None)
    sim._waiting_spot = sidewalk
    walkers = []

    def spawn(look=""):
        spot, _ = sidewalk(sim.destination_m)
        walkers.append(WaitingPassenger(spot.x, spot.y))
        walkers[-1].look = look
        sim.pickup = {"walker": walkers[-1], "boarding": False}
    sim._spawn_waiting_passenger = spawn
    assert sc.CarlaSimulation.start_next_trip(sim, 200.0, 300.0)
    return sim, world, ego, walkers


def test_the_passenger_walks_to_the_car_when_their_spot_is_taken(fake_carla_module):
    """The waiting passenger's spot is taken just before the AV gets there: it stops at the
    next free spot -- and the passenger walks along the sidewalk to it, so they are there
    to get in (they used to stay where they waited: the car stood further on, alone)."""
    clock = fake_carla_module
    row = [x for x in range(30, 420, 7) if not 194 < x < 206 and not 234 < x < 250]
    sim, world, ego, walkers = next_pickup(clock, row)
    waiting = walkers[0]
    start_x = waiting.loc.x
    assert 191 < start_x < 212, start_x
    taken = []

    def step():
        sim._update_pickup()
        waiting.step(DT)
        if not taken and ego.loc.x > start_x - 90.0:         # cars park in the passenger's spot
            for x in (198.0, 205.0):
                blocker = Vehicle(world, -3, x, 0.0)
                blocker.static = True
                world.actors.append(blocker)
                taken.append(blocker)
        return sim.mode == DrivingMode.PICKING_UP
    run(sim, world, ego, clock, 90.0, until=step)
    assert taken and sim.mode == DrivingMode.PICKING_UP, (sim.mode, sim.stop_reason)
    assert ego.loc.x > start_x + 25.0, ("stopped at the next free spot", ego.loc.x)
    assert waiting.loc.x > start_x + 15.0, ("the passenger is walking over to it", waiting.loc.x, ego.loc.x)
    run(sim, world, ego, clock, 40.0, until=lambda: (sim._update_pickup(), waiting.step(DT), sim.pickup is None)[-1])
    assert sim.pickup is None and not waiting.is_alive, "the passenger got in"
    assert abs(waiting.loc.x - ego.loc.x) < 4.0, ("at the car's door", waiting.loc.x, ego.loc.x)
    assert sim.state.trip_leg == "destination"


def stop_sign_ahead(sim, x):
    """An intersection with a stop sign for the AV from x (along the fake road) to x + 20."""
    entry = sim.route.project(x, 5.25)[0]
    junction = {"entry_m": entry, "exit_m": entry + 20.0, "center": fake.Location(x + 10.0, 5.25), "radius": 10.0,
                "id": 77, "entry_yaw": 0.0, "entry_wp": sim.route.waypoints[sim.route.index_at(entry - 2.0)],
                "others_stop": False, "light": None, "red_stop_at": None, "turn": 0.0, "signalized": False,
                "stop_m": entry - settings.STOP_LINE_SETBACK_METERS, "stopped_at": None, "stop_done": False,
                "cleared": False, "waiting_since": None, "arrived_at": None, "arrivals": {}}
    sim._route_junctions = lambda: [junction]
    return junction


@pytest.mark.parametrize("mph", [15.0, 25.0, 35.0])
@pytest.mark.parametrize("agent_decel", [2.0, 1.0])
def test_a_full_stop_at_the_stop_line(fake_carla_module, monkeypatch, mph, agent_decel):
    """At a stop sign the AV comes to a full stop before the intersection and stands there
    -- from any speed, even when CARLA's BasicAgent slows down only gently (it used to roll
    over the line, and once its front was in the intersection it drove on: no stop at all)."""
    clock = fake_carla_module
    monkeypatch.setattr(fake_carla.Ego, "AGENT_DECEL", agent_decel)
    sim, world, ego = make(clock, av_x=0.0, speed=mph * 0.447)
    sim.target_speed_mph = mph
    stop_sign_ahead(sim, 100.0)
    stood, first_stop = 0.0, None
    for _ in range(int(30 / DT)):
        run(sim, world, ego, clock, DT)
        front = ego.loc.x + ego.bounding_box.extent.x
        if ego.v < 0.05:
            stood += DT
            first_stop = front if first_stop is None else first_stop
        if front > 120.0:
            break
    assert first_stop is not None and first_stop < 100.0, ("stopped before the intersection", first_stop)
    assert first_stop > 100.0 - settings.STOP_LINE_SETBACK_METERS - 2.0, ("at the line, not far before", first_stop)
    assert stood >= settings.STOP_SIGN_WAIT_SECONDS, stood
    assert ego.loc.x > 110.0, "then it goes on"


def test_a_traffic_light_near_the_intersection_does_not_hide_its_stop_sign(fake_carla_module):
    """A traffic light standing near an intersection (it is for the next one) and a stop
    sign on the AV's way in: the AV stops at the stop sign (it used to take the intersection
    for one with lights -- and then neither stopped nor found a light for itself)."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=9.0)
    for waypoint in sim.route.waypoints:
        waypoint.is_junction = 100.0 <= waypoint.transform.location.x <= 120.0
    sim._stop_signs = [(fake.Location(96.0, 5.25), 0.0)]          # its zone: just before the line
    sim._light_locations = [fake.Location(128.0, 12.0)]          # the next intersection's light
    sim._light_stops = []
    sim._junctions_route = None
    junction = next(j for j in sim._route_junctions() if j["entry_m"] > sim.state.route_traveled_m)
    assert junction["stop_m"] is not None and not junction["signalized"], junction
    sim._light_stops = [(None, fake.Location(98.0, 5.25), 0.0)]  # a light for our way in after all
    sim._junctions_route = None
    junction = next(j for j in sim._route_junctions() if j["entry_m"] > sim.state.route_traveled_m)
    assert junction["signalized"] and junction["stop_m"] is None, junction


def test_each_intersection_is_described_once_in_the_log(fake_carla_module, capsys):
    """What the AV makes of an intersection (lights, stop sign, none) is in the console log
    once, as it comes up -- to tell why it stopped there, or did not."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=11.0)
    stop_sign_ahead(sim, 100.0)
    run(sim, world, ego, clock, 20.0)
    out = capsys.readouterr().out
    assert out.count("Intersection ") == 1 and "stop sign (stopping at the line); straight on" in out, out


def drive_to_the_pickup(clock, lane=-2, npcs=(), seconds=150.0):
    """From the curb, the next pickup 200 m on (the AV in ``lane``, 25 mph, ``npcs``) until
    it stops for the passenger: (sim, ego, passenger's x, furthest x before that, closest
    gap to any car, seconds standing still in a lane left of the curb lane)."""
    sim, world, ego = make(clock, av_x=0.0, speed=0.0, lane=lane, npcs=npcs)
    sim.mode = DrivingMode.ROUTE_COMPLETE
    sim.target_speed_mph = 25.0
    sim._passenger_ids = lambda: set()
    waiting = []
    sim._spawn_waiting_passenger = lambda look="": waiting.append(
        sim.route.waypoints[sim.route.index_at(sim.destination_m)].transform.location.x)
    sim._start_boarding = lambda: None
    assert sc.CarlaSimulation.start_next_trip(sim, 200.0, 300.0)
    furthest, closest, stood = 0.0, 99.0, 0.0
    for _ in range(int(seconds / DT)):
        closest = min(closest, run(sim, world, ego, clock, DT))
        if sim.mode == DrivingMode.PICKING_UP:
            break
        furthest = max(furthest, ego.loc.x)
        if abs(ego.v) < 0.1 and ego.loc.y < 3.5:
            stood += DT
    return sim, ego, waiting[0], furthest, closest, stood


@pytest.mark.parametrize("spacing, flow", [(18.0, 9.0), (26.0, 9.0), (18.0, 4.0), (40.0, 9.0)])
def test_pickup_through_traffic_in_the_curb_lane_stops_beside_the_passenger(fake_carla_module, spacing, flow):
    """The AV comes along the lane next to the curb lane, which is full of traffic: it gets
    over in time (lining up with a gap), never drives past the waiting passenger, and stops
    right beside them.  (It used to drive on beside the traffic looking for a gap -- the stop
    moving on with it, 300 m past the passenger in dense traffic -- and the passenger then
    "got in" far behind it.)"""
    clock = fake_carla_module
    stream = [(-2, -100.0 + spacing * k, flow) for k in range(20)]
    sim, ego, waiting, furthest, closest, stood = drive_to_the_pickup(clock, lane=-1, npcs=stream)
    assert sim.mode == DrivingMode.PICKING_UP, (sim.mode, sim.stop_reason)
    assert abs(ego.loc.x - waiting) < 3.0, ("beside the passenger", ego.loc.x, waiting)
    assert furthest < waiting + 3.0, ("never past them", furthest, waiting)
    assert closest > 0.5, closest
    assert stood < 10.0, ("hardly standing in the street for a gap", stood)


def test_pickup_behind_slow_traffic_stays_behind_it_and_stops_at_the_passenger(fake_carla_module, capsys):
    """Slow cars in the curb lane just before the pickup: the AV does not pass them on the
    left (it would end up in the wrong lane at the passenger and drive past them) -- it
    stays behind them and stops beside the passenger."""
    clock = fake_carla_module
    queue = [(-2, 60.0 + 9.0 * k, 3.0) for k in range(6)]
    sim, ego, waiting, furthest, closest, stood = drive_to_the_pickup(clock, npcs=queue)
    assert sim.mode == DrivingMode.PICKING_UP, (sim.mode, sim.stop_reason)
    assert abs(ego.loc.x - waiting) < 3.0, ("beside the passenger", ego.loc.x, waiting)
    assert "Passing a stopped / slow" not in capsys.readouterr().out
    assert closest > 0.5, closest


def test_the_av_gets_into_the_curb_lane_before_the_trip_end(fake_carla_module):
    """In the lane next to the curb lane, the AV moves over in good time before the pickup
    (within the last TRIP_END_CURB_LANE_METERS) -- not first when it starts to pull over."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0, lane=-1)
    sim.mode = DrivingMode.ROUTE_COMPLETE
    sim._spawn_waiting_passenger = lambda look="": None
    sim._start_boarding = lambda: None
    assert sc.CarlaSimulation.start_next_trip(sim, 300.0, 300.0)
    destination = sim.destination_m - 20.0              # (the route starts 20 m behind the AV)
    run(sim, world, ego, clock, 60.0, until=lambda: ego.loc.y > 5.0 or sim.mode != DrivingMode.AUTONOMOUS)
    assert ego.loc.y > 5.0 and sim.mode == DrivingMode.AUTONOMOUS, (ego.loc.y, sim.mode)
    assert destination - settings.TRIP_END_CURB_LANE_METERS - 5.0 < ego.loc.x < destination - 80.0, \
        (ego.loc.x, destination)


class StuckWalker:
    """A pedestrian against something they cannot walk through (a pole, a corner)."""

    def __init__(self, x, y):
        self.loc, self.moved_to, self.controls = fake.Location(x, y), [], []

    def get_location(self):
        return self.loc

    def apply_control(self, control):
        self.controls.append(control)

    def set_location(self, location):
        self.moved_to.append(location)
        self.loc = fake.Location(location.x, location.y)


@pytest.mark.parametrize("away, steps_up", [(20.0, False), (2.0, True)])
def test_a_stuck_passenger_steps_round_it_and_never_jumps_far(fake_carla_module, away, steps_up):
    """Stuck on the way to the car: within a step of where they go, they step up onto it
    (a curb, the car's door); further away they step aside and try again -- never put down
    20 m on (that looked like someone getting in by magic, far from where they were)."""
    clock = fake_carla_module
    sim, world, ego = make(clock)
    walker, progress = StuckWalker(0.0, 11.0), {}
    target = fake.Location(away, 11.0)
    for _ in range(int(10.0 / DT)):
        clock[0] += DT
        if sc.CarlaSimulation._walk_step(sim, walker, target, 1.4, progress):
            break
    assert bool(walker.moved_to) == steps_up, walker.moved_to
    if not steps_up:
        sideways = [c for c in walker.controls if abs(c.throttle.y) > 0.5]
        assert sideways, "steps aside to get round it"


def test_a_new_route_while_the_passenger_waits_still_ends_at_them(fake_carla_module):
    """A new way during a pickup (a detour, or the way the AV's lane goes when it cannot get
    into a turn's lane) still ends where the passenger waits: they stay there, and nobody
    new appears.  (The trip used to end wherever the new way ended: the waiting passenger
    vanished and a stranger was put there.)"""
    clock = fake_carla_module
    row = [x for x in range(30, 600, 7) if not 194 < x < 206 and not 344 < x < 356]
    sim, world, ego, walkers = next_pickup(clock, row)
    first = walkers[0]
    end_x = sim.route.waypoints[sim.route.index_at(sim.destination_m)].transform.location.x
    sc.CarlaSimulation._set_route(sim, [Waypoint(-2, x) for x in range(0, 352, 2)])
    assert first.is_alive and len(walkers) == 1 and sim.pickup["walker"] is first, "the same passenger, still there"
    assert abs(sim.route.waypoints[sim.route.index_at(sim.destination_m)].transform.location.x - end_x) < 2.5
    assert sim.passengers_moved == 0
    for _ in range(int(90 / DT)):
        run(sim, world, ego, clock, DT)
        sim._update_pickup()
        first.step(DT)
        if sim.mode == DrivingMode.PICKING_UP:
            break
    assert sim.mode == DrivingMode.PICKING_UP, (sim.mode, sim.stop_reason)
    assert abs(ego.loc.x - first.loc.x) < 4.0, ("stopped by the waiting passenger", ego.loc.x, first.loc.x)


def test_no_road_back_to_the_passenger_they_wait_at_the_new_end_looking_the_same(fake_carla_module):
    """Only where no road leads back to where the passenger waits does the trip end
    somewhere else; the passenger waiting there looks the same (not a stranger)."""
    clock = fake_carla_module
    row = [x for x in range(30, 600, 7) if not 194 < x < 206 and not 120 < x < 136]
    sim, world, ego, walkers = next_pickup(clock, row)
    sim._road_leg = lambda start, end: None
    sc.CarlaSimulation._set_route(sim, [Waypoint(-2, x) for x in range(0, 152, 2)])
    assert not walkers[0].is_alive and len(walkers) == 2 and walkers[1].look == walkers[0].type_id
    assert sim.passengers_moved == 1


class CrossingPedestrian:
    """A pedestrian walking a straight line at a steady pace (like CARLA's walking AI
    crossing at a crosswalk -- it does not look out for cars)."""
    next_id = 7500

    def __init__(self, x, y, vx, vy, start_after=0.0):
        CrossingPedestrian.next_id += 1
        self.id, self.type_id, self.is_alive = CrossingPedestrian.next_id, "walker.pedestrian.0002", True
        self.loc, self.vel, self.wait = fake.Location(x, y), fake.Location(vx, vy), start_after

    def get_location(self):
        return self.loc

    def get_velocity(self):
        return self.vel if self.wait <= 0.0 else fake.Location(0.0, 0.0)

    def step(self, dt):
        if self.wait > 0.0:
            self.wait -= dt
            return
        self.loc = fake.Location(self.loc.x + self.vel.x * dt, self.loc.y + self.vel.y * dt)


def clearance(ego, person):
    """Metres between the pedestrian and the AV's outline (it drives along +x)."""
    extent = ego.bounding_box.extent
    return math.hypot(max(0.0, abs(person.loc.x - ego.loc.x) - extent.x),
                      max(0.0, abs(person.loc.y - ego.loc.y) - extent.y))


def drive_past(sim, world, ego, clock, people, seconds):
    world.actors.extend(people)
    closest, speeds = 99.0, []

    def step():
        nonlocal closest
        for person in people:
            person.step(DT)
            closest = min(closest, clearance(ego, person))
        speeds.append(ego.v)
        return False
    run(sim, world, ego, clock, seconds, until=step)
    return closest, speeds


@pytest.mark.parametrize("pace", [1.4, 2.5])         # walking; hurrying / running
def test_the_av_stops_for_a_pedestrian_stepping_out_in_front(fake_carla_module, pace):
    """At 25 mph a pedestrian steps off the curb a few car lengths ahead and crosses: the AV
    foresees it (they will be in its lane when it gets there) and stops short of them --
    it used to react only once they were in its lane, braking gently, and hit them."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=11.0)
    lane_y = ego.loc.y
    meet = 2.4 + 11.0 * (10.5 - lane_y) / pace           # where the car would be when they reach its lane
    person = CrossingPedestrian(meet, 10.5, 0.0, -pace)   # from the sidewalk (right) across the road
    closest, speeds = drive_past(sim, world, ego, clock, [person], 20.0)
    assert closest > 1.5, ("hit / brushed the pedestrian", closest)
    assert min(speeds) < 3.0, "stopped (or all but) for them"
    assert ego.loc.x > person.loc.x + 10.0 and speeds[-1] > 5.0, "and drove on once they were across"
    assert sim.mode == DrivingMode.AUTONOMOUS


def test_no_braking_for_pedestrians_who_will_be_across_or_stay_on_the_sidewalk(fake_carla_module):
    """Someone crossing far ahead (across long before the car gets there) and people
    walking along the sidewalk, even close to the curb, do not make the AV brake."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=11.0)
    people = [CrossingPedestrian(140.0, 7.0, 0.0, -1.4),           # crossing, almost across already
              CrossingPedestrian(60.0, 9.6, 1.3, 0.0),             # along the sidewalk, our way
              CrossingPedestrian(90.0, 9.6, -1.3, 0.1)]            # coming the other way (drifting a bit)
    closest, speeds = drive_past(sim, world, ego, clock, people, 14.0)
    assert min(speeds[20:]) > 10.0, ("braked for nobody in the way", min(speeds[20:]))
    assert closest > 1.5


def test_a_pedestrian_standing_in_the_lane_stops_the_av_then_it_asks(fake_carla_module):
    """Someone standing in the lane ahead: the AV stops short of them and waits; if they do
    not move it asks the operator (it does not drive into or around them by itself)."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=11.0)
    person = CrossingPedestrian(70.0, ego.loc.y + 0.4, 0.0, 0.0)
    closest, speeds = drive_past(sim, world, ego, clock, [person], 10.0)
    assert closest > settings.PEDESTRIAN_STOP_SHORT_METERS - 1.0, closest
    assert ego.v < 0.1 and sim.state.waiting_for == "pedestrian"
    run(sim, world, ego, clock, settings.AV_BLOCKED_ASK_SECONDS + 2.0)
    assert sim.mode in (DrivingMode.STOPPING, DrivingMode.HOLDING), sim.mode
