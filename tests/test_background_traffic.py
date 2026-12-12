"""Background traffic behaves like drivers (fake CARLA: tests/fake_carla.py).

What operators reported: background cars changing lanes or vanishing while they only
wait in a queue, cars standing for good before cones (gridlock), cross traffic held at
an intersection while the AV was not even about to go.  tools/carla_selftest.py checks
the same in CARLA.
"""

import fake_carla
from test_realistic_driving import DT, fake_carla_module, make  # noqa: F401  (the fixture; installs the fake carla)

from autosim import simulation_carla as sc
from autosim.simulation import DrivingMode

fake = fake_carla.carla


def manage(sim, clock, seconds):
    for _ in range(int(seconds)):
        clock[0] += 1.0
        sim._manage_traffic()


def drive(sim, world, clock, seconds, watch=None):
    """Background cars only (the AV stands far away): the Traffic Manager's cars move,
    AUTOSIM steers them around obstacles."""
    for _ in range(int(seconds / DT)):
        clock[0] += DT
        sim._tick_count += 1
        for car in sim._npc_cars:
            car.step(DT)
        if sim._tick_count % 2 == 0:
            sim._keep_traffic_off_obstacles()
        if watch is not None:
            watch()


def outline_gap(car, other):
    """Bumper/side gap between two axis-aligned outlines (the fake road is straight)."""
    a, b = car.bounding_box.extent, other.bounding_box.extent
    dx = abs(car.loc.x - other.loc.x) - a.x - b.x
    dy = abs(car.loc.y - other.loc.y) - a.y - b.y
    return max(dx, dy)


def test_queued_cars_are_never_moved_or_made_to_change_lanes(fake_carla_module):
    """A queue at a red light (and the AV far away, out of sight): nobody in it changes
    lanes, is re-planned or vanishes, however long the light stays red."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0,
                           npcs=[(-2, 100.0, 0.0), (-2, 91.0, 0.0), (-2, 82.0, 0.0), (-2, 73.0, 0.0)])
    sim.mode = DrivingMode.HOLDING
    sim._wanted_cars = len(sim._npc_cars)
    head = sim._npc_cars[0]
    head.is_at_traffic_light = lambda: True
    head.get_traffic_light_state = lambda: fake.TrafficLightState.Red
    sim._npc_spawn_points = lambda away: [fake.Transform(fake.Location(-900.0, 5.25))]
    for car in sim._npc_cars:
        car.cruise = 0.0
    manage(sim, clock, 180)
    assert [(c.lane, c.loc.x) for c in sim._npc_cars] == [(-2, 100.0), (-2, 91.0), (-2, 82.0), (-2, 73.0)]
    assert all(not c.autopilot_calls for c in sim._npc_cars)


def test_a_car_stuck_for_no_reason_is_moved_only_out_of_sight(fake_carla_module, monkeypatch):
    """Nothing ahead, no light: re-planned by the Traffic Manager first; then moved -- but
    not while the AV's cameras could see it (150 m off, nothing in between), only once a
    building stands between them, and to a spot out of sight too."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0, npcs=[(-2, 150.0, 0.0)])
    sim.mode = DrivingMode.HOLDING
    sim._wanted_cars = 1
    car = sim._npc_cars[0]
    car.cruise = 0.0
    monkeypatch.setattr(sim, "_npc_change_lane_safely", lambda c, to_right: False)
    sim._npc_spawn_points = lambda away: [fake.Transform(fake.Location(-140.0, 1.75)),     # in sight
                                          fake.Transform(fake.Location(600.0, 5.25))]      # far away
    manage(sim, clock, 25)
    assert car.autopilot_calls == [False, True]          # the Traffic Manager plans it afresh
    manage(sim, clock, 100)
    assert car.loc.x == 150.0                             # in sight: never taken away
    world.buildings = [120.0]                             # now a building hides it
    manage(sim, clock, 25)
    assert car.loc.x == 600.0, car.loc.x


def test_lost_cars_are_replaced_out_of_sight(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0)
    sim._npc_spawn_points = lambda away: [fake.Transform(fake.Location(160.0, 5.25)),     # 160 m, in view
                                          fake.Transform(fake.Location(170.0, -5.25)),    # in view
                                          fake.Transform(fake.Location(300.0, 5.25))]     # out of sight
    assert sim._spawn_npc_car(away_from_ego=120.0, hidden=True)
    assert sim._npc_cars[-1].loc.x == 300.0
    world.buildings = [130.0]
    assert sim._spawn_npc_car(away_from_ego=120.0, hidden=True)
    assert sim._npc_cars[-1].loc.x == 160.0


def test_background_car_drives_on_past_a_cone_at_the_side(fake_carla_module):
    """A cone just outside its way: no stopping, no swerving (it used to stop for anything
    within 2 m of its centre line, e.g. a cone at the curb -- and wait there for good)."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0, npcs=[(-2, 0.0, 9.0)], props=[(60.0, 5.25 + 1.95)])
    sim.mode = DrivingMode.HOLDING
    car = sim._npc_cars[0]
    slowest = [9.0]
    drive(sim, world, clock, 10.0, watch=lambda: slowest.__setitem__(0, min(slowest[0], car.v)))
    assert car.loc.x > 75.0 and slowest[0] > 8.5 and abs(car.loc.y - 5.25) < 0.05, (car.loc, slowest)


def test_background_car_moves_over_in_its_lane_past_a_cone_sticking_into_it(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0, npcs=[(-2, 0.0, 9.0)], props=[(60.0, 5.25 + 1.3)])
    sim.mode = DrivingMode.HOLDING
    car, cone = sim._npc_cars[0], world.props[0]
    closest, slowest = [99.0], [9.0]

    def watch():
        closest[0] = min(closest[0], outline_gap(car, cone))
        slowest[0] = min(slowest[0], car.v)
    drive(sim, world, clock, 14.0, watch=watch)
    assert car.loc.x > 90.0 and slowest[0] > 2.0, (car.loc.x, slowest)
    assert closest[0] > 0.3, closest
    assert car.id not in sim._npc_bypass and car.offset == 0.0 and abs(car.loc.y - 5.25) < 0.1


def test_background_car_goes_around_a_closed_road_side_once_the_oncoming_lane_is_clear(fake_carla_module):
    """Both lanes its way closed by cones: it stops before them, waits for the oncoming
    car to pass, goes around through the oncoming lane and back into its lane -- instead of
    standing there for good with a queue (gridlock) behind it."""
    clock = fake_carla_module
    cones = [(100.0, 1.75), (104.0, 1.75), (100.0, 5.25), (104.0, 5.25)]
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0, npcs=[(-1, 0.0, 8.0), (1, 260.0, 8.0)], props=cones)
    sim.mode = DrivingMode.HOLDING
    car, oncoming = sim._npc_cars
    log = {"closest": 99.0, "out_at": None, "stopped": False}

    def watch():
        for other in world.props + [oncoming]:
            log["closest"] = min(log["closest"], outline_gap(car, other))
        if car.v < 0.1 and car.loc.x < 100.0:
            log["stopped"] = True
        if log["out_at"] is None and car.loc.y < 1.0:
            log["out_at"] = (car.loc.x, oncoming.loc.x)
    drive(sim, world, clock, 60.0, watch=watch)
    assert log["stopped"]                                     # it waited before the cones ...
    assert log["out_at"] is not None and log["out_at"][1] < log["out_at"][0] - 15.0, log["out_at"]   # ... for the oncoming car
    assert car.loc.x > 120.0 and abs(car.loc.y - 1.75) < 0.1, car.loc   # past them and back in its lane
    assert log["closest"] > 0.3, log["closest"]
    assert car.id not in sim._npc_bypass and car.desired is None   # its everyday driving again


def test_only_one_car_at_a_time_goes_around(fake_carla_module):
    clock = fake_carla_module
    cones = [(100.0, 1.75), (100.0, 5.25)]
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0, npcs=[(-1, 0.0, 8.0), (-1, -20.0, 8.0)], props=cones)
    sim.mode = DrivingMode.HOLDING
    first, second = sim._npc_cars
    closest = [99.0]
    drive(sim, world, clock, 60.0, watch=lambda: closest.__setitem__(0, min(closest[0], outline_gap(first, second))))
    assert first.loc.x > 110.0 and second.loc.x > 110.0, (first.loc.x, second.loc.x)
    assert closest[0] > 0.5, closest


def test_no_way_around_a_road_closed_in_both_directions(fake_carla_module):
    """Cones across its lanes and the oncoming lane next to them: it stops before them and
    waits -- it never squeezes through."""
    clock = fake_carla_module
    cones = [(100.0, -1.75), (100.0, 1.75), (100.0, 5.25)]
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0, npcs=[(-1, 0.0, 8.0)], props=cones)
    sim.mode = DrivingMode.HOLDING
    car = sim._npc_cars[0]
    drive(sim, world, clock, 40.0)
    assert 85.0 < car.loc.x + 2.3 < 100.0 - 0.3 - 5.0 and car.v < 0.1, (car.loc.x, car.v)
    assert car.offset == 0.0 and car.id not in sim._npc_bypass


def test_cross_traffic_is_not_held_while_the_av_waits_behind_a_car(fake_carla_module, monkeypatch):
    """The AV standing before an intersection behind another car is not about to go:
    cross traffic (here on its green light) must not be stopped for it."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0, npcs=[(1, 60.0, 8.0)])
    car = sim._npc_cars[0]
    front = sim.state.route_traveled_m + ego.bounding_box.extent.x
    junction = {"entry_m": front + 3.0, "exit_m": front + 25.0, "stop_m": None, "stop_done": False,
                "signalized": True}
    monkeypatch.setattr(sim, "_route_junctions", lambda: [junction])
    monkeypatch.setattr(sim, "_our_path", lambda j, f: [(0.0, 0.0, 0.0)])
    monkeypatch.setattr(sim, "_vehicle_paths",
                        lambda c, j: [{"inside": False, "from": "right", "entry_m": 20.0, "points": []}])
    monkeypatch.setattr(sc, "_first_conflict", lambda ours, theirs, width: (0.0, 5.0))
    sim.state.waiting_for = "vehicle ahead"
    sim._referee_intersection()
    assert car.id not in sim._npc_held
    sim.state.waiting_for = ""                                # now it is about to go: they wait
    sim._referee_intersection()
    assert car.id in sim._npc_held
