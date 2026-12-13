"""Background traffic behaves like drivers (fake CARLA: tests/fake_carla.py).

What operators reported: background cars changing lanes or vanishing while they only
wait in a queue, cars standing for good before cones (gridlock), cross traffic held at
an intersection while the AV was not even about to go.  tools/carla_selftest.py checks
the same in CARLA.
"""

import fake_carla
from fake_carla import Vehicle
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


# --- A car that stands for good (a bump, cars waiting for each other) -------------------

def traffic(sim, world, clock, seconds, watch=None):
    """Background cars drive; AUTOSIM manages them as in CARLA: obstacles every other
    frame, the stuck watch once a second."""
    for _ in range(int(seconds / DT)):
        clock[0] += DT
        sim._tick_count += 1
        for car in sim._npc_cars:
            car.step(DT)
        if sim._tick_count % 2 == 0:
            sim._keep_traffic_off_obstacles()
        sim._manage_traffic()
        if watch is not None:
            watch()


def closest_between(cars):
    return min(outline_gap(a, b) for i, a in enumerate(cars) for b in cars[i + 1:])


def test_cars_behind_a_car_that_stands_for_good_change_lanes_past_it(fake_carla_module):
    """What operators saw: one car stopped after a crash and every car behind it queued
    for good ("there was nothing it could do").  Now the car that stands is treated like
    a broken-down car -- left where it is (the AV's cameras can see it), and the cars
    behind it change into the free lane and drive past, one after the other."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-50.0, speed=0.0,
                           npcs=[(-2, 100.0, 0.0), (-2, 80.0, 6.0), (-2, 60.0, 6.0)])
    sim.mode = DrivingMode.HOLDING
    sim._wanted_cars = 3
    stuck, first, second = sim._npc_cars
    stuck.cruise = 0.0
    closest = [99.0]
    traffic(sim, world, clock, 70.0, watch=lambda: closest.__setitem__(0, min(closest[0], closest_between(sim._npc_cars))))
    assert first.loc.x > 130.0 and second.loc.x > 130.0, (first.loc.x, second.loc.x)
    assert first.lane == second.lane == -1
    assert stuck.loc.x == 100.0                               # in view: never taken away
    assert closest[0] > 0.3, closest


def test_a_road_side_blocked_by_cars_standing_for_good_is_driven_around(fake_carla_module):
    """Two cars standing side by side (a collision) block both lanes one way: a car coming
    up stops well before them, waits for the oncoming car to pass, goes around through the
    oncoming lane and back into its lane -- no queue for good."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0,
                           npcs=[(-1, 100.0, 0.0), (-2, 100.5, 0.0), (-1, -120.0, 8.0), (1, 330.0, 8.0)])
    sim.mode = DrivingMode.HOLDING
    sim._wanted_cars = 4
    left, right, car, oncoming = sim._npc_cars
    left.cruise = right.cruise = 0.0
    sim._npc_spawn_points = lambda away: []                  # (nowhere to move them: they stay)
    log = {"closest": 99.0, "out_at": None}

    def watch():
        log["closest"] = min(log["closest"], *(outline_gap(car, other) for other in (left, right, oncoming)))
        if log["out_at"] is None and car.loc.y < 1.0:
            log["out_at"] = (car.loc.x, oncoming.loc.x)
    traffic(sim, world, clock, 100.0, watch=watch)
    assert log["out_at"] is not None and log["out_at"][1] < log["out_at"][0] - 15.0, log["out_at"]
    assert car.loc.x > 120.0 and abs(car.loc.y - 1.75) < 0.1, car.loc
    assert log["closest"] > 0.3, log["closest"]
    assert car.id not in sim._npc_bypass and car.desired is None and not car.ignore


def test_a_car_queued_at_a_red_light_is_not_a_car_standing_for_good(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0, npcs=[(-2, 100.0, 0.0), (-2, 91.0, 0.0)])
    sim.mode = DrivingMode.HOLDING
    head = sim._npc_cars[0]
    head.is_at_traffic_light = lambda: True
    head.get_traffic_light_state = lambda: fake.TrafficLightState.Red
    for car in sim._npc_cars:
        car.cruise = 0.0
    manage(sim, clock, 120)
    assert not sim._npc_stuck


def test_a_car_standing_beside_others_with_its_way_clear_is_let_go_of_them(fake_carla_module):
    """After a bump the Traffic Manager can stay locked on the cars touching its car: a
    car standing for no reason, its own way clear, is let go of the cars right around it
    (never of the AV) for a few seconds; then it watches them again."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=94.0, speed=0.0, npcs=[(-2, 100.0, 0.0), (-1, 101.0, 0.0)])
    sim.mode = DrivingMode.HOLDING
    car, beside = sim._npc_cars
    for c in sim._npc_cars:
        c.cruise = 0.0
    manage(sim, clock, 21)
    assert car.ignore == {beside.id} and ego.id not in car.ignore
    manage(sim, clock, 9)
    assert not car.ignore and not beside.ignore


def test_no_letting_go_with_a_pedestrian_in_front(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0, npcs=[(-2, 100.0, 0.0), (-1, 101.0, 0.0)])
    sim.mode = DrivingMode.HOLDING
    car, beside = sim._npc_cars
    for c in sim._npc_cars:
        c.cruise = 0.0
    walker = Vehicle(world, -2, 105.0, 0.0, "walker.pedestrian.0001")
    walker.static = True
    world.actors.append(walker)
    manage(sim, clock, 21)
    assert not car.ignore                     # it waits for the pedestrian
    assert beside.ignore == {car.id}          # (the other one's way is clear)


def test_collisions_of_background_cars_are_reported_once_and_help_comes_sooner(fake_carla_module, capsys):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=-400.0, speed=0.0, npcs=[(-2, 100.0, 0.0), (-2, 95.4, 0.0)])
    sim.mode = DrivingMode.HOLDING
    front, back = sim._npc_cars
    for c in sim._npc_cars:
        c.cruise = 0.0
    for _ in range(20):                       # touching: the sensors of both report every frame
        sim._npc_bumps.append((back.id, front, clock[0]))
        sim._npc_bumps.append((front.id, back, clock[0]))
        clock[0] += 0.05
    sim._npc_bumps.append((back.id, ego, clock[0]))           # (the AV reports its own collisions)
    manage(sim, clock, 1)
    assert sim.npc_collisions == 1
    assert "collided with another background car" in capsys.readouterr().out
    manage(sim, clock, 8)
    assert front.id in sim._npc_stuck            # bumped and standing: after 8 s, not 20 s
    clock[0] += 30.0
    sim._npc_bumps.append((back.id, front, clock[0]))
    manage(sim, clock, 1)
    assert sim.npc_collisions == 2


def test_cars_are_added_only_where_no_traffic_comes_up(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0, npcs=[(-2, 280.0, 8.0)])
    sim._npc_spawn_points = lambda away: [fake.Transform(fake.Location(300.0, 5.25)),     # a car 20 m before it
                                          fake.Transform(fake.Location(400.0, 5.25))]
    assert sim._spawn_npc_car(away_from_ego=120.0, hidden=True)
    assert sim._npc_cars[-1].loc.x == 400.0


# --- Lock-step (CARLA's synchronous mode) -----------------------------------------------

def test_lockstep_steps_the_world_at_the_pace_of_the_frames(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0)
    manager = sim._traffic_manager
    sim._set_lockstep(True)
    assert world.settings.synchronous_mode and abs(world.settings.fixed_delta_seconds - 1.0 / 30.0) < 1e-9
    assert manager.synchronous is True
    for _ in range(200):                      # 20 frames a second: the step follows
        clock[0] += 0.05
        sim._step_world()
    assert world.ticks == 200
    assert abs(world.settings.fixed_delta_seconds - 0.05) < 0.006, world.settings.fixed_delta_seconds
    for _ in range(300):                      # a very slow server: never more than the largest step
        clock[0] += 0.3
        sim._step_world()
    assert world.settings.fixed_delta_seconds == sc.settings.CARLA_STEP_MAX_SECONDS
    ticks = world.ticks
    clock[0] += 30.0                          # a pause (a dialog): not taken for a slow frame
    sim._step_world()
    assert world.ticks == ticks + 1 and world.settings.fixed_delta_seconds == sc.settings.CARLA_STEP_MAX_SECONDS


def test_lockstep_falls_back_to_free_running_when_the_server_does_not_answer(fake_carla_module):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0)
    sim._set_lockstep(True)
    world.tick_error = "time-out"
    sim._step_world()
    assert not world.settings.synchronous_mode and world.settings.fixed_delta_seconds is None
    assert sim._traffic_manager.synchronous is False and not sim._lockstep
    waits = world.waits
    sim._step_world()                         # free-running: waits for the server's next frame
    assert world.waits == waits + 1


def test_lockstep_ends_with_the_scenario(fake_carla_module, monkeypatch):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0)
    monkeypatch.setattr(sc.settings, "CARLA_SYNCHRONOUS_MODE", True)
    sim._set_lockstep(True)
    sim.cleanup_scenario()
    assert not world.settings.synchronous_mode and not sim._lockstep


def test_lockstep_can_be_turned_off(fake_carla_module, monkeypatch):
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0)
    monkeypatch.setattr(sc.settings, "CARLA_SYNCHRONOUS_MODE", False)
    sim._set_lockstep(True)
    assert not world.settings.synchronous_mode and not world.applied and not sim._lockstep


def test_pedestrians_start_walking_only_after_a_world_step(fake_carla_module):
    """CARLA's walking AI takes a pedestrian's place from what the client last heard of
    the world: started before a step, it would put a new pedestrian at the map's origin."""
    clock = fake_carla_module
    sim, world, ego = make(clock, av_x=0.0, speed=0.0)
    log = []
    controller = fake_carla.types.SimpleNamespace(is_alive=True, start=lambda: log.append("start"),
                                                  go_to_location=lambda where: log.append("go"),
                                                  set_max_speed=lambda speed: log.append("speed"))
    walker = fake_carla.types.SimpleNamespace(is_alive=True, id=7)
    sim._walkers_to_start.append((walker, controller))
    assert log == []
    sim._step_world()
    assert log == ["start", "go", "speed"] and not sim._walkers_to_start
