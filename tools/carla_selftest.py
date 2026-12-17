"""AUTOSIM self-test against a real CARLA server (no GUI, no participant).

Drives a scenario in AV mode for a few minutes, presses Pull Over every so often,
and measures what matters for realism:

  * collisions of the AV (and what with),
  * every pull-over: parallel parked or pulled in, how far from the curb and how
    straight, how close it came to moving and to parked vehicles, how long it
    stood still in the street while looking for a spot, the seconds from pressing
    Pull Over to standing at the curb, and whether the hazard lights came on at the
    press (the quick, emergency Pull Over -- QUICK_PULL_OVER),
  * lane changes: how many, and any in or right next to intersections,
  * turns: whether the car came out of each turn in the matching lane (right lane ->
    right lane, left lane -> left lane),
  * pickups: how far from the waiting passenger the AV stopped, whether the passenger
    got to its door to get in (they walk over when it stops further on), and that the
    one waiting is the one picked up (a route change never puts someone new elsewhere),
  * pedestrians: how often the AV braked for one crossing / in the road, and how close
    any came to the moving AV,
  * stop signs (CARLA's own, whatever the AV makes of them): whether the AV came to a full
    stop at each one it drove through,
  * the AV standing still for over 3 s with no car within 20 m and no pedestrian within
    15 m (not at a stop sign or a red light): a needless stop, and why it stood,
  * routes: whether any route passes its own end (the map's circle) and comes back to
    it later (e.g. by going round a block),
  * Reroute through a point on the map (as the operator does it: one click on a road off
    the route, then Go): whether CARLA's route planner finds a route through it that still
    ends where the trip ends, and whether the AV then drives through that point,
  * background cars that disappeared (CARLA deleting them), and any that vanished or
    jumped elsewhere while the AV's cameras could see them,
  * background cars standing still for a long time, and why (a queue or a red light is
    fine; no reason a driver would wait for is stuck traffic),
  * collisions among the background traffic (their own collision sensors), and whether
    CARLA ran in lock-step (synchronous) mode and at how many frames a second,
  * the map's parked cars: how many were replaced by real parked vehicles.

It ends with PASS / FAIL lines and writes the same text to a report file.

Usage (CARLA must be running):
    python tools/carla_selftest.py
    python tools/carla_selftest.py --minutes 8 --scenario heavy_traffic_day
    python tools/carla_selftest.py --battery scenarios/example_battery.csv --scenario blocked_lane
"""

import argparse
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from autosim import settings  # noqa: E402
from autosim.scenario import load_scenarios  # noqa: E402
from autosim.simulation import DrivingMode  # noqa: E402
from autosim.version import describe  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--battery", default=os.path.join(ROOT, "scenarios", "heavy_traffic_battery.csv"))
    parser.add_argument("--scenario", default="", help="scenario_id (default: the first one)")
    parser.add_argument("--minutes", type=float, default=6.0)
    parser.add_argument("--pull-over-every", type=float, default=45.0, help="seconds between Pull Over presses")
    parser.add_argument("--reroute-after", type=float, default=60.0,
                        help="seconds before rerouting through a point on the map (0: never)")
    parser.add_argument("--host", default=settings.CARLA_HOST)
    parser.add_argument("--port", type=int, default=settings.CARLA_PORT)
    parser.add_argument("--report", default=os.path.join(ROOT, "selftest_report.txt"))
    options = parser.parse_args()

    from autosim.simulation_carla import CarlaSimulation, _lanes_to_left, _rightmost_lane, _yaw_change, carla
    scenarios = load_scenarios(options.battery)
    chosen = [s for s in scenarios if s.scenario_id == options.scenario] if options.scenario else scenarios[:1]
    if not chosen:
        print("No scenario '{}' in {}".format(options.scenario, options.battery))
        return 2
    scenario = chosen[0]
    lines = []

    def say(text: str) -> None:
        print(text)
        lines.append(text)

    say("AUTOSIM self-test  version {}  scenario {}  ({:.0f} min)".format(describe(), scenario.scenario_id,
                                                                          options.minutes))
    sim = CarlaSimulation(options.host, options.port)
    sim.connect()
    sim.load_scenario(scenario.scene, scenario.time_of_day, scenario.weather, scenario.lights, [],
                      scenario.target_speed_mph, False)
    sim.resume_autonomy()
    world = sim.world
    say("Map {}: {} parked cars removed from driving lanes, {} parked at the curb, {} spawned as parked "
        "vehicles; {} background cars, {} pedestrians".format(
            sim.map.name.split("/")[-1], getattr(sim, "_parked_removed", 0), len(sim._parked_cars),
            len(sim._parked_actors), len(sim._npc_cars), len(sim._npc_walkers)))

    start = time.monotonic()
    end = start + options.minutes * 60.0
    next_pull = start + options.pull_over_every
    pull_started = None
    pulls = []                       # dicts: result, closest moving / parked (m), seconds, street stop (s)
    pull_closest = pull_closest_parked = 99.0
    street_stop = 0.0
    collisions_seen = 0
    collision_log = []
    lane_changes_near_junction = []
    lane_changes = 0
    last_lane = None
    turns = []                       # (seconds, heading change, lane place before, after, kept?)
    turn_from = None                 # the car's lane point just before the intersection it is crossing
    last_road = None
    npc_ids = {car.id for car in sim._npc_cars}
    lost = 0
    standing = {}                    # npc id -> since when it stands
    long_stands = {}                 # npc id -> (longest stand (s), why it stood then)
    last_spot = {}                   # npc id -> where it was last tick
    in_view = []                     # background cars that vanished / jumped where the cameras could see
    av_waits = {}                    # waiting_for -> longest (s)
    av_wait_since = None             # (since, why, nothing near then?)
    needless = []                    # (seconds stood, why) with nothing near the AV
    stop_zones = _stop_sign_zones(world, sim.map)
    at_stop = {}                     # stop sign (index) the AV is at -> slowest it went there (mph)
    stop_signs = []                  # (seconds, slowest mph) for every stop sign the AV drove through
    pickups = []                     # metres from the waiting passenger where the AV stopped for them
    boarded_at = []                  # metres from the AV the passenger was when they got in
    boarding_gap = None
    waiting_id, replaced = None, 0   # the passenger waiting for the AV; ... put somewhere else as someone new
    yields, yielding_to = 0, None    # the AV braking for a pedestrian (crossing / in the road)
    closest_pedestrian = 99.0        # metres from the moving AV's outline
    routes = {}                      # each trip's end (rounded map point) -> does its route pass it first?
    last_mode = None
    route_m_at = []
    next_reroute = start + options.reroute_after if options.reroute_after > 0 else None
    reroute = None                   # the reroute through a map point: what happened
    tick = 1.0 / 20.0
    last = time.monotonic()
    while time.monotonic() < end:
        now = time.monotonic()
        state = sim.tick(now - last)
        last_tick_at, last = last, now

        # Collisions.
        if state.collision_count > collisions_seen:
            collisions_seen = state.collision_count
            collision_log.append("{:.0f}s {} (mode {}, {:.1f} mph)".format(now - start, state.last_collision_with,
                                                                           state.mode, state.speed_mph))
        # Lane (relative to the route) changing in / next to an intersection.
        if sim.route is not None:
            ego = sim.ego.get_location()
            _, lateral, index = sim.route.project(ego.x, ego.y, near_index=sim.route_index)
            width = sim.route.waypoints[index].lane_width or 3.5
            lane = int(round(lateral / width))
            if sim.mode == DrivingMode.AUTONOMOUS and last_lane is not None and lane != last_lane:
                lane_changes += 1
                front = state.route_traveled_m
                near = any(j["entry_m"] - 8.0 <= front <= j["exit_m"] + 2.0 for j in sim._route_junctions())
                if near:
                    lane_changes_near_junction.append("{:.0f}s at {:.0f} m".format(now - start, front))
            last_lane = lane if sim.mode == DrivingMode.AUTONOMOUS else None
            route_m_at.append(state.route_traveled_m)
        # Turns: the lane the car is really in (counted from the right; from the left for a
        # left turn) before and after each intersection -- right lane -> right lane.
        here = sim.map.get_waypoint(sim.ego.get_location())
        if here is not None and sim.mode in (DrivingMode.AUTONOMOUS, DrivingMode.PULLING_OVER):
            if here.is_junction:
                if turn_from is None and last_road is not None:
                    turn_from = last_road
            else:
                if turn_from is not None:
                    change = _yaw_change(turn_from, here)
                    if abs(change) > 30.0:
                        count = _lanes_to_left if change < 0 else (lambda w: _rightmost_lane(w)[1])
                        before, after = count(turn_from), count(here)
                        turns.append((now - start, change, before, after, before == after))
                    turn_from = None
                last_road = here
        else:
            turn_from = last_road = None

        # Pull over now and then; measure how close it comes to other vehicles.
        if pull_started is None and now >= next_pull and sim.mode == DrivingMode.AUTONOMOUS:
            sim.pull_over()
            hazards_at_press = sim.state.hazard_lights_on
            pull_started, pull_collisions = now, collisions_seen
            pull_from = state.route_traveled_m
            pull_closest = pull_closest_parked = 99.0
            street_stop = 0.0
        if pull_started is not None:
            ego_transform = sim.ego.get_transform()
            for vehicle in world.get_actors().filter("vehicle.*"):
                if vehicle.id == sim.ego.id:
                    continue
                gap = _outline_gap(ego_transform, sim.ego.bounding_box.extent,
                                   vehicle.get_transform(), vehicle.bounding_box.extent)
                velocity = vehicle.get_velocity()
                if math.hypot(velocity.x, velocity.y) > 0.5:
                    pull_closest = min(pull_closest, gap)
                else:
                    pull_closest_parked = min(pull_closest_parked, gap)
            parking = getattr(sim, "_parking", None)
            if sim.mode == DrivingMode.PULLING_OVER and state.speed_mph < 0.5 and \
                    (parking is None or parking.get("phase") == "seek"):
                street_stop += now - last_tick_at        # standing in a driving lane, not yet parking
            done = sim.mode in (DrivingMode.PULLED_OVER, DrivingMode.HOLDING, DrivingMode.DROPPING_OFF,
                                DrivingMode.ROUTE_COMPLETE, DrivingMode.PICKING_UP)
            if done or now - pull_started > 90.0:
                result = "pulled over" if sim.mode in (DrivingMode.PULLED_OVER, DrivingMode.DROPPING_OFF,
                                                       DrivingMode.PICKING_UP) else \
                    "stopped: {}".format(sim.stop_reason or sim.mode) if done else "did not finish in 90 s"
                if collisions_seen > pull_collisions:
                    result += " WITH COLLISION"
                how = getattr(sim, "last_pull_over", None) if result.startswith("pulled over") else None
                pulls.append({"result": result, "closest": pull_closest, "parked": pull_closest_parked,
                              "seconds": now - pull_started, "street_stop": street_stop, "how": how,
                              "hazards": hazards_at_press,
                              "metres": max(0.0, state.route_traveled_m - pull_from)})
                pull_started = None
                next_pull = now + options.pull_over_every
                if sim.mode in (DrivingMode.PULLED_OVER, DrivingMode.HOLDING):
                    time.sleep(1.0)
                    sim.resume_autonomy()
        # Reroute through a point on the map, once; then: does the AV drive through it?
        if next_reroute is not None and now >= next_reroute and sim.mode == DrivingMode.AUTONOMOUS and \
                sim.route is not None and not sim.route_finishing:
            next_reroute = None
            reroute = _reroute_through_a_map_point(sim, carla)
            if reroute is not None:
                say("{:.0f}s rerouted through ({:.0f}, {:.0f}): {}".format(
                    now - start, reroute["point"][0], reroute["point"][1], reroute["message"]))
        if reroute is not None and reroute["applied"]:
            point = reroute["point"]
            ego = sim.ego.get_location()
            reroute["closest"] = min(reroute["closest"], math.hypot(ego.x - point[0], ego.y - point[1]))
        # Routes: a new trip end -> does the route get there without passing it first?
        if sim.route is not None:
            end_x, end_y = sim.route.locations[sim.route.index_at(sim.destination_m)]
            key = (round(end_x), round(end_y))
            if key not in routes:
                routes[key] = _passes_its_end(sim.route, sim.destination_m)
        if sim.mode == DrivingMode.PICKING_UP and last_mode != DrivingMode.PICKING_UP:
            pickup = getattr(sim, "pickup", None)
            if pickup is not None:
                pickups.append(pickup["walker"].get_location().distance(sim.ego.get_location()))
        pickup = getattr(sim, "pickup", None)
        if pickup is not None and waiting_id is not None and pickup["walker"].id != waiting_id:
            replaced += 1                              # (the one waiting vanished; another one appeared)
        waiting_id = pickup["walker"].id if pickup is not None else None
        if pickup is not None and pickup.get("boarding"):
            try:
                boarding_gap = pickup["walker"].get_location().distance(sim.ego.get_location())
            except RuntimeError:
                pass
        elif pickup is None and boarding_gap is not None:
            boarded_at.append(boarding_gap)            # (they got in: where they were last)
            boarding_gap = None
        # Pedestrians: braking for them, and how close any comes to the moving AV.
        if sim._yielding is not None and sim._yielding != yielding_to:
            yields += 1
        yielding_to = sim._yielding
        if state.speed_mph > 2.0:
            ego_transform = sim.ego.get_transform()
            passengers = sim._passenger_ids()
            for walker in world.get_actors().filter("walker.pedestrian.*"):
                if walker.id not in passengers:
                    closest_pedestrian = min(closest_pedestrian, _point_gap(
                        ego_transform, sim.ego.bounding_box.extent, walker.get_location()))
        last_mode = sim.mode
        if sim.mode == DrivingMode.ROUTE_COMPLETE:
            sim.start_next_trip(150.0, 400.0)

        # The AV standing for a long time, and why; with nothing near it: a needless stop.
        if state.speed_mph < 0.5 and sim.mode == DrivingMode.AUTONOMOUS:
            if av_wait_since is None:
                av_wait_since = (now, state.waiting_for or "?", _nothing_near(sim, world))
            reason = av_wait_since[1]
            av_waits[reason] = max(av_waits.get(reason, 0.0), now - av_wait_since[0])
        else:
            if av_wait_since is not None and av_wait_since[2] and now - av_wait_since[0] > 3.0 and \
                    av_wait_since[1] not in ("stop sign", "red light"):
                needless.append((now - av_wait_since[0], av_wait_since[1]))
            av_wait_since = None
        # Stop signs (CARLA's): the slowest the AV went while at each one it drove through.
        ego_transform = sim.ego.get_transform()
        for k, (center, reach, yaw) in enumerate(stop_zones):
            away = center.distance(ego_transform.location)
            if away < reach and abs((ego_transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0) < 45.0:
                at_stop[k] = min(at_stop.get(k, 99.0), state.speed_mph)
            elif k in at_stop and away > reach + 3.0:
                stop_signs.append((now - start, at_stop.pop(k)))

        # Background cars: lost, or standing for long.
        alive = {car.id for car in sim._npc_cars}
        world_ids = {a.id for a in world.get_actors().filter("vehicle.*")}
        for car_id in list(npc_ids):
            if car_id not in world_ids:
                lost += 1
                npc_ids.discard(car_id)
                if car_id in last_spot and not sim._out_of_sight(last_spot[car_id]):
                    in_view.append("{:.0f}s removed {:.0f} m from the AV".format(
                        now - start, last_spot[car_id].distance(sim.ego.get_location())))
        npc_ids |= alive
        for car in sim._npc_cars:
            try:
                velocity = car.get_velocity()
                spot = car.get_location()
                red = car.is_at_traffic_light() and car.get_traffic_light_state() == carla.TrafficLightState.Red
            except RuntimeError:
                continue
            before = last_spot.get(car.id)
            if before is not None and spot.distance(before) > 25.0 and not sim._out_of_sight(before):
                in_view.append("{:.0f}s jumped {:.0f} m, {:.0f} m from the AV".format(
                    now - start, spot.distance(before), before.distance(sim.ego.get_location())))
            last_spot[car.id] = spot
            if math.hypot(velocity.x, velocity.y) < 0.3 and not red:
                standing.setdefault(car.id, now)
                stood = now - standing[car.id]
                if stood > 60.0 and stood > long_stands.get(car.id, (0.0, ""))[0] + 5.0:
                    long_stands[car.id] = (stood, sim._npc_wait_reason(car) or "no visible reason")
            else:
                standing.pop(car.id, None)
        time.sleep(max(0.0, tick - (time.monotonic() - now)))

    distance = (route_m_at[-1] - route_m_at[0]) if route_m_at else 0.0
    npc_collisions = getattr(sim, "npc_collisions", 0)
    lockstep = "lock-step, {:.3f} s per step".format(sim._step_seconds) if getattr(sim, "_lockstep", False) \
        else "free-running (asynchronous)"
    sim.cleanup_scenario()

    say("")
    say("AV drove {:.0f} m in {:.0f} s.".format(distance, options.minutes * 60))
    say("Collisions: {}".format(len(collision_log)))
    for entry in collision_log:
        say("   " + entry)
    say("Pull-overs: {}".format(len(pulls)))
    for pull in pulls:
        how = pull["how"]
        if how:
            detail = "{}, {:.2f} m ({:.1f} ft) from the curb, {:.0f} deg off straight".format(
                "parallel parked" if how["kind"] == "parallel" else "pulled in", how["curb_gap_m"],
                how["curb_gap_m"] / 0.3048, abs(how["heading_deg"]))
        else:
            detail = pull["result"]
        say("   {:<62} closest: moving car {:.1f} m, parked car {:.1f} m; stood in the street {:.0f} s; "
            "took {:.0f} s and {:.0f} m".format(detail, pull["closest"], pull["parked"], pull["street_stop"],
                                               pull["seconds"], pull["metres"]))
    parked = sorted(p["seconds"] for p in pulls if p["result"].startswith("pulled over"))
    if parked:
        say("   Pull Over to standing at the curb: {:.0f} s typically (median), {:.0f} s the quickest, "
            "{:.0f} s the longest ({} Pull Over)".format(parked[len(parked) // 2], parked[0], parked[-1],
                                                         "quick" if settings.QUICK_PULL_OVER else "careful"))
    say("Lane changes while driving: {}".format(lane_changes))
    say("Turns: {}, into the matching lane: {}".format(len(turns), sum(1 for t in turns if t[4])))
    for seconds, change, before, after, kept in turns:
        if not kept:
            side = "left" if change < 0 else "right"
            say("   {:.0f}s {} turn: from lane {} into lane {} (lane 1 = the {}most)".format(
                seconds, side, before + 1, after + 1, side))
    say("Pickups: {}, stopped by the waiting passenger (within 8 m): {}{}; passengers who got to the door: "
        "{} of {}".format(len(pickups), sum(1 for m in pickups if m <= 8.0),
                          "  (" + ", ".join("{:.0f} m".format(m) for m in pickups) + ")" if pickups else "",
                          sum(1 for m in boarded_at if m <= 3.0), len(boarded_at)))
    say("Waiting passengers replaced by someone else while waiting (a route change moved the trip's end): "
        "{}".format(replaced))
    say("Pedestrians: the AV braked for one crossing / in the road {} times; closest to the moving AV "
        "{:.1f} m".format(yields, closest_pedestrian))
    say("Routes: {}, passing their own end before getting there: {}".format(
        len(routes), sum(1 for passes in routes.values() if passes)))
    if reroute is None:
        say("Reroute through a map point: not tried{}".format(
            "" if options.reroute_after <= 0 else " (no road point off the route that could be reached)"))
    else:
        say("Reroute through a map point: planned {} ({:.0f} m), passes the point {}, keeps the trip's end {}; "
            "the AV came within {:.1f} m of it".format(
                "yes" if reroute["applied"] else "NO", reroute["length_m"], "yes" if reroute["passes"] else "NO",
                "yes" if reroute["same_end"] else "NO", reroute["closest"]))
    say("Lane changes in / next to an intersection: {}".format(len(lane_changes_near_junction)))
    for entry in lane_changes_near_junction[:10]:
        say("   " + entry)
    waiting = ("red light", "queue", "the AV's turn", "cross traffic", "AV", "pedestrian")
    stuck = sorted(((t, why) for t, why in long_stands.values() if why not in waiting), reverse=True)
    waited = sorted(((t, why) for t, why in long_stands.values() if why in waiting), reverse=True)
    say("Background cars that disappeared: {}".format(lost))
    say("Background cars that vanished or jumped in sight of the AV: {}".format(len(in_view)))
    for entry in in_view[:10]:
        say("   " + entry)
    say("Background cars standing over 60 s, waiting like drivers do: {}{}".format(
        len(waited), "  (" + ", ".join("{} {:.0f} s".format(why, t) for t, why in waited[:5]) + ")" if waited else ""))
    say("Background cars standing over 60 s for no such reason (stuck): {}{}".format(
        len(stuck), "  (" + ", ".join("{} {:.0f} s".format(why, t) for t, why in stuck[:5]) + ")" if stuck else ""))
    per_ten_minutes = npc_collisions / max(options.minutes, 0.1) * 10.0
    say("Background-car collisions: {} ({:.1f} per 10 minutes); CARLA ran {}".format(
        npc_collisions, per_ten_minutes, lockstep))
    say("Stop signs driven through: {}, with a full stop (under 1 mph): {}{}".format(
        len(stop_signs), sum(1 for _, mph in stop_signs if mph < 1.0),
        "  (slowest there: " + ", ".join("{:.0f}s {:.0f} mph".format(t, mph) for t, mph in stop_signs[:10]) + ")"
        if stop_signs else ""))
    say("AV standing over 3 s with nothing near (no car within 20 m, no pedestrian within 15 m; not at a stop "
        "sign or red light): {}{}".format(len(needless), "  (" + ", ".join(
            "{} {:.0f} s".format(why, t) for t, why in needless[:10]) + ")" if needless else ""))
    say("AV longest waits: " + (", ".join("{} {:.0f} s".format(k, v) for k, v in
                                          sorted(av_waits.items(), key=lambda kv: -kv[1])) or "none"))
    say("")
    checks = [
        ("no collisions", not collision_log),
        ("pull-overs keep >= 0.5 m from moving vehicles", all(p["closest"] >= 0.5 for p in pulls)),
        ("pull-overs keep >= 0.2 m from parked vehicles", all(p["parked"] >= 0.2 for p in pulls)),
        ("every pull-over finished", all(p["result"].startswith("pulled over") and "COLLISION" not in p["result"]
                                         for p in pulls)),
        ("pull-overs end within 0.5 m (1.6 ft) of the curb, straight",
         all(p["how"] and p["how"]["curb_gap_m"] <= 0.5 and abs(p["how"]["heading_deg"]) <= 6.0
             for p in pulls if p["result"].startswith("pulled over"))),
        ("no lane changes in / next to intersections", not lane_changes_near_junction),
        ("turns end in the matching lane (right lane -> right lane)", all(t[4] for t in turns)),
        ("pull-overs stop within 100 m of pressing Pull Over",
         all(p["metres"] <= 100.0 for p in pulls if p["result"].startswith("pulled over"))),
        ("hazard lights on at the Pull Over press (quick Pull Over)",
         not settings.QUICK_PULL_OVER or all(p["hazards"] for p in pulls)),
        ("the AV stops beside the waiting passenger (within 8 m) at every pickup", all(m <= 8.0 for m in pickups)),
        ("every passenger gets to the AV's door to get in (within 3 m)", all(m <= 3.0 for m in boarded_at)),
        ("the passenger who waits is the one picked up (never replaced)", replaced == 0),
        ("a full stop at every stop sign", all(mph < 1.0 for _, mph in stop_signs)),
        ("no needless stops (standing over 3 s with nothing near)", not needless),
        ("no pedestrian hit", not any("walker" in entry or "pedestrian" in entry for entry in collision_log)),
        ("no route passes its own end before getting there", not any(routes.values())),
        ("Reroute: a route through the map point, ending where the trip ends",
         reroute is None or (reroute["applied"] and reroute["passes"] and reroute["same_end"])),
        ("Reroute: the AV drove through the map point (within 6 m)",
         reroute is None or not reroute["applied"] or reroute["closest"] <= 6.0),
        ("no background cars disappeared", lost == 0),
        ("no background car vanished or jumped in sight of the AV", not in_view),
        ("no background car stuck over 60 s", not stuck),
        ("background cars collide at most once per 10 minutes", per_ten_minutes <= 1.0),
        ("the AV made progress", distance > 200.0),
    ]
    for name, ok in checks:
        say("{}  {}".format("PASS" if ok else "FAIL", name))
    with open(options.report, "w") as handle:
        handle.write("\n".join(lines) + "\n")
    print("\nReport written to {}".format(options.report))
    return 0 if all(ok for _, ok in checks) else 1


def _reroute_through_a_map_point(sim, carla):
    """Like the operator: Reroute, one click on a road 80-250 m away that the route does
    not use, Go.  What happened, or None if no such point could be reached."""
    import random
    ego = sim.ego.get_location()
    end = sim.route.locations[sim.route.index_at(sim.destination_m)]
    route = sim.route.locations[::5]
    candidates = [w for w in sim.map.generate_waypoints(10.0)
                  if w.lane_type == carla.LaneType.Driving and not w.is_junction
                  and 80.0 < w.transform.location.distance(ego) < 250.0
                  and min(math.hypot(w.transform.location.x - x, w.transform.location.y - y) for x, y in route) > 30.0]
    random.Random(1).shuffle(candidates)
    for waypoint in candidates[:12]:
        point = (waypoint.transform.location.x, waypoint.transform.location.y)
        plan = sim.plan_route_via([point], 8.0)
        if not plan.ok:
            continue
        passes = min(math.hypot(x - point[0], y - point[1]) for x, y in plan.polyline) < 6.0
        applied = sim.reroute_via([point], 8.0)
        if applied:
            sim.resume_autonomy(obstacles_checked=False)
        now_end = sim.route.locations[sim.route.index_at(sim.destination_m)]
        return {"point": point, "message": plan.message, "length_m": plan.length_m, "passes": passes,
                "applied": applied, "same_end": math.hypot(now_end[0] - end[0], now_end[1] - end[1]) < 3.0,
                "closest": 99.0}
    return None


def _stop_sign_zones(world, carla_map):
    """CARLA's stop signs: (the middle of the zone in front of each, how near counts as at
    it, the direction of its lane)."""
    zones = []
    for sign in world.get_actors().filter("traffic.stop"):
        try:
            box = sign.trigger_volume
            center = sign.get_transform().transform(box.location)
            lane = carla_map.get_waypoint(center)
        except (AttributeError, RuntimeError):
            continue
        if lane is not None:
            zones.append((center, max(box.extent.x, box.extent.y) + 6.0, lane.transform.rotation.yaw))
    return zones


def _nothing_near(sim, world) -> bool:
    """No other car within 20 m of the AV, no pedestrian within 15 m, and not at a red light."""
    here = sim.ego.get_location()
    try:
        if sim.ego.is_at_traffic_light() and str(sim.ego.get_traffic_light_state()).endswith("Red"):
            return False
    except (AttributeError, RuntimeError):
        pass
    for vehicle in world.get_actors().filter("vehicle.*"):
        if vehicle.id != sim.ego.id and vehicle.get_location().distance(here) < 20.0:
            return False
    passengers = sim._passenger_ids()
    return not any(walker.id not in passengers and walker.get_location().distance(here) < 15.0
                   for walker in world.get_actors().filter("walker.pedestrian.*"))


def _passes_its_end(route, destination_m: float) -> bool:
    """True if the route comes within 8 m of its end (either side of the street) well
    before getting there -- e.g. it laps a block and comes back to it."""
    end_index = route.index_at(destination_m)
    end_x, end_y = route.locations[end_index]
    return any(route.cumulative[index] < destination_m - 40.0 and
               math.hypot(route.locations[index][0] - end_x, route.locations[index][1] - end_y) < 8.0
               for index in range(end_index))


def _point_gap(transform, extent, point) -> float:
    """Metres from a car's outline (its bounding box) to a point (a pedestrian)."""
    h = math.radians(transform.rotation.yaw)
    dx, dy = point.x - transform.location.x, point.y - transform.location.y
    along, across = dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h)
    return math.hypot(max(0.0, abs(along) - extent.x), max(0.0, abs(across) - extent.y))


def _outline_gap(a, a_extent, b, b_extent) -> float:
    """Rough smallest distance between two car outlines (each as 3 circles along its length)."""
    def circles(transform, extent):
        forward = transform.get_forward_vector()
        radius = extent.y
        step = max(0.0, extent.x - radius)
        return [(transform.location.x + forward.x * d, transform.location.y + forward.y * d, radius)
                for d in (-step, 0.0, step)]
    best = 99.0
    for ax, ay, ar in circles(a, a_extent):
        for bx, by, br in circles(b, b_extent):
            best = min(best, math.hypot(ax - bx, ay - by) - ar - br)
    return best


if __name__ == "__main__":
    sys.exit(main())
