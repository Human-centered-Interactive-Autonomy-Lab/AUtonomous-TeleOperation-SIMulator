"""
simulation_carla.py -- the Simulation interface implemented with CARLA.

What happens for each scenario
------------------------------
1. Load the scene's map (only if a different map is loaded; it is slow).
2. Apply sun, weather and street lights.
3. Spawn the ego vehicle and plan its route (to a destination, or by
   following the road for a given length).
4. Spawn the scene's actors.  Route-relative positions are converted to map
   coordinates along the planned route.
5. Attach the cameras and a collision sensor.

Who drives the ego vehicle
--------------------------
AUTOSIM calls ``apply_control`` on the ego vehicle EVERY tick, choosing the
control from the current driving mode:

  autonomous      CARLA's BasicAgent follows the route (stops for vehicles
                  and red lights), plus AUTOSIM's own check for props and
                  pedestrians in the lane (BasicAgent ignores those).
  stopping/holding/emergency_stop/pulled_over   brakes.
  pulling_over    BasicAgent with a sideways offset at low speed.
  manual          the operator's (delayed) keyboard input.

CARLA's Traffic Manager autopilot is never used for the ego vehicle, because
it re-sends its own controls every tick and would override braking (the
"car accelerates after E-STOP" problem of earlier prototypes).
"""

import atexit
import bisect
import collections
import math
import os
import random
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy

from autosim import parking, settings
from autosim.scene import ActorSpec, Placement, RouteSpec, Scene
from autosim.simulation import CameraRequest, DrivingMode, RoutePlan, Simulation, VehicleState

try:
    import carla
except ImportError:   # reported with a helpful message in connect()
    carla = None

MPH_TO_KMH = 1.609344
MPH_TO_MPS = 0.44704
ROUTE_STEP_METERS = 2.0                   # spacing of route waypoints
CAMERA_SENSOR_TICK_SECONDS = 1.0 / 30.0   # CARLA renders camera images at most this often
OBSTACLE_CHECK_EVERY_TICKS = 3            # obstacle scan cost control
PULL_IN_STOP_DECEL = 1.8                  # m/s^2: the last metres of a pull-in (a free stretch)
LANE_CHANGE_SKIP_METERS = 8.0             # where in the new lane the car aims first
OPPOSITE_LANE_RETURN_AFTER_METERS = 35.0  # leave an oncoming lane again after this
SPAWN_HEIGHT = {"vehicle": 0.3, "walker": 1.0, "prop": 0.1}


def _import_agents():
    """Import CARLA's BasicAgent: from CARLA itself if found, else the bundled copy."""
    candidates = []
    if settings.CARLA_AGENTS_PATH:
        candidates.append(settings.CARLA_AGENTS_PATH)
    if os.environ.get("CARLA_ROOT"):
        candidates.append(os.path.join(os.environ["CARLA_ROOT"], "PythonAPI", "carla"))
    candidates.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "third_party", "carla_agents"))
    for folder in candidates:
        if os.path.isdir(os.path.join(folder, "agents")) and folder not in sys.path:
            sys.path.append(folder)
    from agents.navigation.basic_agent import BasicAgent
    from agents.navigation.global_route_planner import GlobalRoutePlanner
    from agents.navigation.local_planner import RoadOption
    return BasicAgent, GlobalRoutePlanner, RoadOption


class _Route:
    """The ego route: waypoints with cumulative distances, for 'route_m' lookups."""

    def __init__(self, waypoints: List[Any], start_distance: float = 0.0) -> None:
        self.waypoints = waypoints
        self.locations = [(w.transform.location.x, w.transform.location.y) for w in waypoints]
        self.cumulative = [start_distance]
        for (x1, y1), (x2, y2) in zip(self.locations, self.locations[1:]):
            self.cumulative.append(self.cumulative[-1] + math.hypot(x2 - x1, y2 - y1))
        # Where the trip ends: its end, unless set (the route may then go on past it --
        # searched for a curb spot -- but the map, the trip's length and the route-end
        # pull-over go by this).
        self.destination_m = self.cumulative[-1]
        # How far the route drives no road twice (None: all of it, as far as is known):
        # the trip's end is never put past this (see CarlaSimulation._road_route).
        self.loop_free_m: Optional[float] = None

    @property
    def end_distance(self) -> float:
        return self.cumulative[-1]

    def index_at(self, route_m: float) -> int:
        """The first waypoint at or past ``route_m`` (the last one past the end)."""
        return min(bisect.bisect_left(self.cumulative, route_m), len(self.cumulative) - 1)

    def project(self, x: float, y: float, near_index: Optional[int] = None, window: int = 60) -> Tuple[float, float, int]:
        """(route_m, lateral metres to the right, nearest index) of a map point."""
        indices = range(len(self.locations))
        if near_index is not None:
            indices = range(max(0, near_index - 5), min(len(self.locations), near_index + window))
        best = (float("inf"), 0.0, 0.0, 0)
        for index in indices:
            if index + 1 >= len(self.locations):
                continue
            (x1, y1), (x2, y2) = self.locations[index], self.locations[index + 1]
            dx, dy = x2 - x1, y2 - y1
            length_sq = dx * dx + dy * dy or 1e-9
            t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / length_sq))
            px, py = x1 + dx * t, y1 + dy * t
            distance = math.hypot(x - px, y - py)
            if distance < best[0]:
                length = math.sqrt(length_sq)
                lateral = (-(x - px) * dy + (y - py) * dx) / length    # CARLA: +y is to the right of +x
                best = (distance, self.cumulative[index] + t * length, lateral, index)
        if best[0] == float("inf"):
            return self.cumulative[0], 0.0, 0
        return best[1], best[2], best[3]


# Parked vehicles that replace the map's parked cars, by length (short, mid, long).
PARKED_CAR_BLUEPRINTS = (
    ("vehicle.audi.a2", "vehicle.mini.cooper_s_2021", "vehicle.nissan.micra", "vehicle.citroen.c3"),
    ("vehicle.toyota.prius", "vehicle.seat.leon", "vehicle.lincoln.mkz_2020", "vehicle.audi.a2",
     "vehicle.tesla.model3", "vehicle.mercedes.coupe_2020", "vehicle.nissan.patrol_2021"),
    ("vehicle.mercedes.sprinter", "vehicle.volkswagen.t2_2021", "vehicle.ford.crown"),
)


class _ParkedCar:
    """A parked car that belongs to the map (an environment object, not an actor), made
    to look like a standing vehicle actor for the AV's checks."""

    type_id = "vehicle.parked.parked car"

    def __init__(self, ident: int, location, yaw: float, extent) -> None:
        self.id = ident                    # negative: never clashes with an actor id
        self.map_object_id = None          # the map object it stands for (and others of the same car)
        self.map_object_name = ""
        self.twins: List[Any] = []
        self._transform = carla.Transform(carla.Location(location.x, location.y, location.z),
                                          carla.Rotation(yaw=yaw))
        self.bounding_box = _Box(extent)

    def get_location(self):
        return self._transform.location

    def get_transform(self):
        return self._transform

    def get_velocity(self):
        return carla.Vector3D(0.0, 0.0, 0.0)


class _Box:
    def __init__(self, extent) -> None:
        self.extent = extent


class CarlaSimulation(Simulation):
    """See module docstring."""

    def __init__(self, host: str = settings.CARLA_HOST, port: int = settings.CARLA_PORT) -> None:
        self.host, self.port = host, port
        self.client = None
        self.world = None
        self.map = None
        self.route_planner = None
        self.state = VehicleState()
        self.scene: Optional[Scene] = None
        self.ego = None
        self.agent = None
        self.route: Optional[_Route] = None
        self.route_index = 0
        self.mode = DrivingMode.HOLDING
        self.stop_reason = ""
        self.target_speed_mph = settings.AUTONOMOUS_TARGET_SPEED_MPH
        self.manual_input = (0.0, 0.0, settings.MANUAL_COAST_BRAKE, False)
        self.pull_over_end_m = 0.0
        self.route_finishing = False
        self.curb_after_m: Optional[float] = None   # pulling over: steer to the curb only past this (an intersection)
        self.passenger_dropped = False              # the route-end drop-off has happened
        self.passenger_look = ""                    # pedestrian blueprint of the passenger on board ("" = any)
        self.dropoff: Optional[Dict[str, Any]] = None   # the passenger getting out, while it lasts
        self.route_end_action = "dropoff"           # what happens where the route ends: "dropoff" / "pickup"
        self.pickup: Optional[Dict[str, Any]] = None    # the next passenger, waiting or getting in
        self.next_trip_length_m = 0.0               # pickup to drop-off, for the trip being started
        self._curb_trip = False                     # the trip ends at a chosen free curb spot (after the first)
        self.passengers_moved = 0                   # waiting passengers put somewhere else (no road back to them)
        self._hazards_by_pull_over = False          # on by the quick Pull Over (off again if cancelled)
        self.lane_return_at_m: Optional[float] = None
        self.lane_offset = 0                        # lanes right of the route's lane the plan follows (- = left)
        self.lane_target = 0                        # lane the car wants; changed one lane at a time, when safe
        self._overtaking: Optional[int] = None      # id of the stopped vehicle / obstacle being passed
        self._keep_lane_until_m: Optional[float] = None  # an operator's lane change: stay in it until here
        self._stuck_behind_since: Optional[float] = None
        self._hazard_vehicle: Optional[Any] = None   # the vehicle BasicAgent is braking for
        self._resume_when_clear: Optional[bool] = None   # Resume AV asked while a passenger was at the car
        self._blinker: Optional[str] = None          # turn signal now on: "left", "right" or None
        self._lane_changed: Tuple[float, str] = (0.0, "")   # when and to which side the last lane change was
        self._lane_blocker: Optional[Any] = None    # why the lane change asked for waits (object / reason)
        self.ignored_obstacles: set = set()
        self.spawned: List[Any] = []                # everything we must destroy
        self.scene_actor_ids: set = set()           # props/vehicles placed by the scene or tasks
        self.actor_names: Dict[int, str] = {}       # actor id -> name from the scene file
        self.walker_targets: Dict[int, Tuple[Any, float]] = {}   # walker id -> (target location, speed)
        self.walker_progress: Dict[int, Tuple[Any, float]] = {}  # walker id -> (where it last moved, when)
        self._traffic_manager = None
        self._npc_cars: List[Any] = []              # background cars (Traffic Manager autopilot)
        self._npc_walkers: List[Tuple[Any, Any]] = []   # background pedestrians: (walker, its AI controller)
        self._npc_watch: Dict[int, Dict[str, Any]] = {}  # actor id -> where/when it last moved, nudges tried
        self._npc_held: Dict[int, Tuple[Any, str, float]] = {}  # background cars waiting for the AV's turn
        self._npc_held_enough: set = set()          # held the longest allowed at this intersection
        self._referee_for: Optional[Dict[str, Any]] = None   # the intersection where it is the AV's turn
        self._turnaround: Optional[Dict[str, Any]] = None    # a three-point turn in progress (reroute)
        self._npc_blocked: Dict[int, Any] = {}               # background cars stopped before a scene obstacle
        self._npc_obstacle_lane_changed: Dict[int, float] = {}   # next time to ask it to change lanes
        self._npc_obstacle_since: Dict[int, float] = {}      # ... standing behind the obstacle since
        self._npc_bypass: Dict[int, Dict[str, Any]] = {}     # background cars driving around an obstacle
        self._next_npc_spawn = 0.0                           # next try to replace lost background cars
        self._npc_stuck: Dict[int, Any] = {}                 # background cars standing for good (driven around)
        self._npc_untangle: Dict[int, Tuple[float, List[Any], Any]] = {}   # (until, cars let go of, where it stood)
        self._npc_sensors: Dict[int, Any] = {}               # background car id -> its collision sensor
        self._npc_bumps: Any = collections.deque(maxlen=500)  # (car id, other actor, when) from the sensors
        self._npc_bumped: Dict[int, float] = {}              # background car id -> when it last hit something
        self._npc_pairs_reported: Dict[Tuple[int, int], float] = {}
        self.npc_collisions = 0                              # background-car collisions this scenario
        self._walkers_to_start: List[Tuple[Any, Any]] = []   # their walking AI starts after the next step
        self._lockstep = False                      # CARLA synchronous mode: the world steps in tick()
        self._step_seconds = 0.0                    # its fixed step now
        self._step_measured: Optional[float] = None  # real time between steps (smoothed)
        self._last_step_at: Optional[float] = None
        self._next_step_check = 0.0
        self._exit_hook = False
        self._front_hit: Tuple[float, float, bool] = (0.0, 99.0, False)   # front sensors: (when, metres, vehicle?)
        self._offset_changes: List[Tuple[float, int]] = []   # (route_m, lanes): where the plan's lane offset changes
        self._pass_from_lane: Optional[int] = None  # passing a parked car: the lane it is in
        self._parking: Optional[Dict[str, Any]] = None   # pulling over: the spot and how far into it
        self._pull_out: Optional[Dict[str, Any]] = None  # parked: steer back into the lane when leaving
        self.last_pull_over: Optional[Dict[str, Any]] = None   # how the last pull-over ended (curb gap...)
        self.last_curb_scan = ""                                # the last curb scan (console line)
        self._turn_lane_wait_since: Optional[float] = None   # waiting to get into the lane for a turn
        self._agent_offset = 0.0                    # the offset BasicAgent follows now
        self._wanted_cars = 0
        self._wanted_walkers = 0
        self._next_traffic_check = 0.0
        self.cameras: Dict[str, Any] = {}
        self._frames: Dict[str, Tuple[float, Any]] = {}
        self._frame_lock = threading.Lock()
        self._collisions: List[Tuple[int, str]] = []     # (other actor id, its type)
        self._last_contact: Dict[int, float] = {}
        self._tick_count = 0
        self._yielding: Optional[int] = None        # the pedestrian the AV is braking / waiting for
        self._yield_logged: Optional[int] = None    # (the last one reported in the console)
        self._road_cache: Dict[str, List[List[Tuple[float, float]]]] = {}
        self._planner_cache: Dict[str, Any] = {}
        self._stop_signs: List[Tuple[Any, float]] = []     # (stop-sign approach zone, its lane's yaw)
        self._light_locations: List[Any] = []
        self._junctions: List[Dict[str, Any]] = []         # intersections along the current route
        self._junctions_route: Optional[_Route] = None      # the route they were found for
        self._junctions_extended_from: Optional[_Route] = None  # set while a route is being lengthened
        self._junction_asked: Optional[Dict[str, Any]] = None   # blocked intersection the operator was asked about
        self._red_turn: Optional[Dict[str, Any]] = None     # intersection we are turning right on red at
        self._light_stops: List[Tuple[Any, Any, float]] = []    # (traffic light, its stop line, lane yaw)
        self._parked_cars: List["_ParkedCar"] = []          # parked cars that are part of the map (not actors)
        self._parked_actors: List[Any] = []                 # ... replaced by real parked vehicles
        self._parked_actor_ids: set = set()
        self._lead: Optional[Tuple[float, float, Any]] = None   # the car ahead in our path: (gap, speed, it)
        self._hidden_map_cars: set = set()                  # map objects hidden while replaced
        self._blocked_since: Optional[float] = None         # held by a vehicle / pedestrian since (AV mode)
        self._BasicAgent = self._GlobalRoutePlanner = self._RoadOption = None

    # =====================================================================
    # Lifecycle
    # =====================================================================

    def connect(self) -> None:
        if carla is None:
            raise RuntimeError("The 'carla' Python package is not installed. Install the client that matches "
                               "your CARLA server, e.g.  pip install carla==0.9.15")
        try:
            self._BasicAgent, self._GlobalRoutePlanner, self._RoadOption = _import_agents()
        except ImportError as error:
            raise RuntimeError("Could not import CARLA's navigation agents ({}). Install networkx and "
                               "shapely:  pip install networkx shapely".format(error))
        self.client = carla.Client(self.host, self.port)
        self.client.set_timeout(settings.CARLA_TIMEOUT_SECONDS)
        try:
            server_version = self.client.get_server_version()
        except RuntimeError as error:
            raise RuntimeError("Cannot reach the CARLA server at {}:{} ({}). Is CarlaUE4 running?".format(
                self.host, self.port, error))
        client_version = self.client.get_client_version()
        if server_version != client_version:
            print("[carla] Warning: client {} differs from server {}.".format(client_version, server_version))
        self.world = self.client.get_world()
        self._make_asynchronous()
        print("[carla] Connected to CARLA {} at {}:{}.".format(server_version, self.host, self.port))

    def missing_maps(self, map_names: Sequence[str]) -> List[str]:
        available = {_short_map_name(name).lower() for name in self.client.get_available_maps()}
        return sorted({name for name in map_names if name and _short_map_name(name).lower() not in available})

    def load_scenario(self, scene: Scene, time_of_day: str, weather: str, lights: str,
                      cameras: Sequence[CameraRequest], target_speed_mph: float,
                      start_stopped: bool) -> None:
        self.scene = scene
        self._turnaround = None
        self._resume_when_clear = None
        self._turn_lane_wait_since = None
        self._load_map(scene.map_name)
        self._clear_leftovers()
        self._apply_environment(time_of_day, weather, lights)
        self._cache_traffic_controls()
        self.state = VehicleState()
        self._collisions = []
        self.ignored_obstacles = set()
        self.walker_targets = {}
        self.walker_progress = {}
        self._npc_cars, self._npc_walkers, self._npc_watch = [], [], {}
        self._npc_held = {}
        self._npc_blocked = {}
        self._npc_bypass = {}
        self._npc_obstacle_since = {}
        self._npc_obstacle_lane_changed = {}
        self.scene_actor_ids = set()
        self.actor_names = {}
        self._yielding = None
        self.lane_return_at_m = None
        self.route_finishing = False
        self.curb_after_m = None
        self._parking = self._pull_out = None
        self.last_pull_over = None
        self.last_curb_scan = ""
        self.passenger_dropped = False
        self.passenger_look = ""
        self.dropoff = None
        self.route_end_action = "dropoff"
        self.pickup = None
        self._curb_trip = False
        self.target_speed_mph = target_speed_mph

        self._spawn_ego(scene)
        self._park_map_cars()
        self._set_trip_route(self._ego_waypoint(), scene.route)
        self.route_index = 0
        self.agent = self._BasicAgent(self.ego, target_speed=target_speed_mph * MPH_TO_KMH,
                                      opt_dict={"sampling_resolution": ROUTE_STEP_METERS,
                                                # any vehicle whose outline is on our planned path
                                                # (also half in the lane, or at the curb when
                                                # pulling over), not only one centred in our lane
                                                "use_bbs_detection": True,
                                                "detection_speed_ratio": 0.8},
                                      map_inst=self.map, grp_inst=self._route_planner())
        self._follow_route_lane()
        if time_of_day == "night":
            self.ego.set_light_state(carla.VehicleLightState(
                carla.VehicleLightState.Position | carla.VehicleLightState.LowBeam))

        for spec in scene.actors:
            self._spawn_scene_actor(spec)
        self._spawn_traffic(scene.traffic_vehicles, scene.traffic_walkers)
        self._attach_sensors(cameras)

        start_speed = scene.ego_start_speed_mph
        if start_stopped or start_speed == 0:
            self.mode = DrivingMode.HOLDING
        else:
            self.mode = DrivingMode.AUTONOMOUS
            speed = (start_speed if start_speed is not None else target_speed_mph) * MPH_TO_MPS
            lead = self._lead_vehicle()
            if lead is not None:          # something close ahead: start no faster than can follow it
                speed = min(speed, _following_speed(lead[0], lead[1], 0.0))
            forward = self.ego.get_transform().get_forward_vector()
            self.ego.set_target_velocity(carla.Vector3D(forward.x * speed, forward.y * speed, 0.0))
        self._set_lockstep(True)
        self._advance_world()
        print("[carla] Scenario ready: route {:.0f} m, {} actors.".format(self.destination_m, len(scene.actors)))

    def cleanup_scenario(self) -> None:
        self._set_lockstep(False)        # the server runs freely between scenarios (and after AUTOSIM)
        for sensor in list(self.cameras.values()) + list(self._npc_sensors.values()):
            try:
                sensor.stop()
            except RuntimeError:
                pass
        self.cameras = {}
        self._npc_sensors = {}
        for actor in self.spawned:
            if actor.type_id.startswith("controller.ai.walker"):
                try:
                    actor.stop()
                except RuntimeError:
                    pass
        if self.client is not None and self.spawned:
            commands = [carla.command.DestroyActor(actor) for actor in reversed(self.spawned)]
            self.client.apply_batch_sync(commands, False)
        self._restore_map_cars()
        self.spawned = []
        self._npc_cars, self._npc_walkers, self._npc_watch = [], [], {}
        self._npc_held = {}
        self._npc_blocked = {}
        self._npc_bypass = {}
        self._npc_obstacle_since = {}
        self._npc_obstacle_lane_changed = {}
        self._npc_stuck, self._npc_untangle, self._npc_bumped, self._npc_pairs_reported = {}, {}, {}, {}
        self._npc_bumps.clear()
        self._walkers_to_start = []
        self.dropoff = None
        self.pickup = None
        self.ego = None
        self.agent = None
        with self._frame_lock:
            self._frames = {}

    def close(self) -> None:
        if self.client is not None:
            self.cleanup_scenario()

    # =====================================================================
    # Per frame
    # =====================================================================

    def tick(self, dt: float) -> VehicleState:
        if self.ego is None:
            return self.state
        self._tick_count += 1
        self._update_state()
        self._move_walkers()
        self._update_dropoff()
        self._update_pickup()
        self._manage_traffic()
        if self._resume_when_clear is not None and not self._passenger_at_car():
            self.resume_autonomy(self._resume_when_clear)   # Resume AV pressed while the passenger was there
        control = self._control_for_mode()
        self.ego.apply_control(control)
        self._update_turn_signal()
        if self._tick_count % 2 == 0:
            self._referee_intersection()
            self._keep_traffic_off_obstacles()
        self._step_world()
        return self.state

    def camera_frames(self) -> Dict[str, Tuple[float, Any]]:
        with self._frame_lock:
            return dict(self._frames)

    def _control_for_mode(self):
        mode = self.mode
        self.state.waiting_for = ""      # set again below while a traffic rule holds the car
        speed_mph = self.state.speed_mph
        stopped = speed_mph < settings.STOPPED_SPEED_MPH

        if self._turnaround is not None and mode != DrivingMode.AUTONOMOUS:
            self._turnaround = None                  # the operator stopped / took over: turn-around abandoned
        if self._turnaround is not None:
            return self._turn_around_step()

        if mode == DrivingMode.MANUAL:
            throttle, steer, brake, reverse = self.manual_input
            return carla.VehicleControl(throttle=throttle, steer=steer, brake=brake, reverse=reverse)

        if mode == DrivingMode.EMERGENCY_STOP:
            return carla.VehicleControl(throttle=0.0, brake=settings.EMERGENCY_STOP_BRAKE, hand_brake=True)

        if mode in (DrivingMode.STOPPING, DrivingMode.HOLDING, DrivingMode.PULLED_OVER, DrivingMode.DROPPING_OFF,
                    DrivingMode.PICKING_UP, DrivingMode.ROUTE_COMPLETE):
            if mode == DrivingMode.STOPPING and stopped:
                self.mode = DrivingMode.HOLDING
            brake = settings.SOFT_STOP_BRAKE if mode == DrivingMode.STOPPING else 1.0
            return carla.VehicleControl(throttle=0.0, brake=brake, hand_brake=stopped)

        if mode == DrivingMode.PULLING_OVER:
            return self._pull_over_step()
        return self._drive()

    def _drive(self, pulling_over: bool = False):
        """One step of AV driving along the route: lanes, obstacles, traffic rules, following.
        ``pulling_over``: looking for a spot at the curb / driving up to it (slower, no
        route-end pull-over, the route is lengthened rather than ending)."""
        if self._pull_out is not None:
            return self._pull_out_step()       # leaving a parking spot first
        while self._offset_changes and self.state.route_traveled_m >= self._offset_changes[0][0]:
            _, lanes = self._offset_changes.pop(0)    # out of an intersection in another lane
            if self.lane_target == self.lane_offset:
                self.lane_target = lanes
            self.lane_offset = lanes
        if self.lane_return_at_m is not None and self.state.route_traveled_m >= self.lane_return_at_m:
            self.lane_return_at_m = None
            self.lane_target = self._lane_to_keep()     # back to our side of the road (when safe)
        self._update_lane()
        if self._pass_from_lane is not None and self._overtaking is not None:
            if self.lane_offset == self._pass_from_lane:
                # Still behind what we are passing (the next lane is busy): stop short of it, wait for a gap.
                car = (next((c for c in self._parked_cars if c.id == self._overtaking), None) if self._overtaking < 0
                       else self.world.get_actor(self._overtaking))
                if car is not None:
                    spot = car.get_location()
                    box = getattr(car, "bounding_box", None)
                    gap = self.route.project(spot.x, spot.y, near_index=self.route_index)[0] - \
                        self.state.route_traveled_m - self.ego.bounding_box.extent.x - \
                        (box.extent.x if box is not None else 0.5)
                    if gap < self.state.speed_mps ** 2 / (2.0 * 3.0) + 3.0:
                        self.state.waiting_for = "lane change"
                        return carla.VehicleControl(throttle=0.0, brake=settings.SOFT_STOP_BRAKE)
            else:
                self._pass_from_lane = None
        elif self._overtaking is None:
            self._pass_from_lane = None
        if self.lane_target != self.lane_offset and not self._parking_lane_change() and \
                self._turn_ahead_needs_route_lane():
            # Still not in the lane the turn ahead needs: wait for a gap rather than turn from this one.
            front = self.state.route_traveled_m + self.ego.bounding_box.extent.x
            if any(0.0 < junction["entry_m"] - front < self._lane_change_length() + 6.0
                   for junction in self._route_junctions()):
                now = time.monotonic()
                if self._turn_lane_wait_since is None:
                    self._turn_lane_wait_since = now
                elif now - self._turn_lane_wait_since > settings.TURN_LANE_WAIT_SECONDS:
                    # Like a driver who cannot get over in time: take the way this lane goes.
                    print("[carla] Could not get into the lane for the turn; rerouting from this lane.")
                    self._turn_lane_wait_since = None
                    remaining = max(100.0, self.destination_m - self.state.route_traveled_m)
                    self._set_route(self._plan_route(self._ego_waypoint(), RouteSpec({"length_m": remaining})))
                    return self.agent.run_step()
                self.state.waiting_for = "lane change"
                return carla.VehicleControl(throttle=0.0, brake=settings.SOFT_STOP_BRAKE)
        self._turn_lane_wait_since = None
        remaining_m = self.destination_m - self.state.route_traveled_m
        to_destination = self.route.waypoints[self.route_index + 1:self.route.index_at(self.destination_m) + 1]
        if pulling_over:
            if self.route.end_distance - self.state.route_traveled_m < 60.0 or self.agent.done():
                self._extend_route_to(self.state.route_traveled_m + 120.0)   # never runs out while looking
        elif (not self.route_finishing and remaining_m <= self._route_end_start_m()
                and not any(waypoint.is_junction for waypoint in to_destination)):
            self._pull_over_at_route_end()   # not before the last junction: never to the curb inside one
            return self._pull_over_step()
        elif self.agent.done():        # nothing left to follow
            self._pull_over_at_route_end()
            return self._pull_over_step()
        crossing = self._pedestrian_conflict()        # every step: people step out quickly
        if crossing is not None:
            gap, brake, walker = crossing
            if self._yield_logged != walker.id:
                self._yield_logged = walker.id
                print("[carla] Pedestrian {} {:.0f} m ahead: {}.".format(
                    "in the road" if gap < 0.5 or self.state.speed_mps < 0.5 else "crossing", max(0.0, gap),
                    "full stop" if brake >= 1.0 else "slowing to stop short of them"))
            self._yielding = walker.id
            self._note_blocked("pedestrian")
            return carla.VehicleControl(throttle=0.0, brake=brake)
        self._yielding = None
        if self._tick_count % OBSTACLE_CHECK_EVERY_TICKS == 0:
            blocking = self._scan_path()
            if blocking is not None and self._is_parked_car(blocking) and self._pass_parked_car(blocking):
                blocking = None               # a parked car in our lane: pass it in the next lane
            if blocking is not None and blocking.id == self._overtaking and self._pass_from_lane is not None:
                blocking = None               # already on our way around it (waiting for a gap)
            if blocking is not None:
                name = self.actor_names.get(blocking.id) or _describe(blocking)
                self.soft_stop("Obstacle detected ahead: {}".format(name))
                return carla.VehicleControl(throttle=0.0, brake=settings.SOFT_STOP_BRAKE)
        cap_kmh = self._pull_over_speed_cap_kmh() if pulling_over else None
        if not pulling_over and self._curb_lane_before_trip_end() is not None:
            merge = self._merge_speed()         # into the curb lane before the trip end: line up with a gap
            if merge is not None:
                cap_kmh = merge * 3.6
        held = self._traffic_rules(cap_kmh=cap_kmh)
        if held is not None:
            self._blocked_since = None
            return held
        threat = self._imminent_collision()
        if threat is not None:
            self.state.waiting_for = "vehicle in the way"
            return carla.VehicleControl(throttle=0.0, brake=1.0)       # about to collide: brake now
        solid = self._solid_ahead(vehicles=False)
        if solid is not None and self.state.speed_mps > 0.5 and solid < self.state.speed_mps ** 2 / (2.0 * 7.0) + 0.5:
            self.state.waiting_for = "obstacle"
            return carla.VehicleControl(throttle=0.0, brake=1.0)   # about to hit something: brake now
        control = self.agent.run_step()
        reason = self._agent_hazard(control)
        lead = self._lead
        if not reason and lead is not None and lead[0] < 8.0 and self.state.speed_mps < 1.0:
            reason, self._hazard_vehicle = "vehicle ahead", lead[2]     # following it to a stop
        queued = reason == "vehicle ahead" and self._in_queue()
        self._note_blocked(reason, queued)
        slow_ahead = None
        if lead is not None and not queued and not self._lead_waiting(lead[2]):
            gap, lead_speed, vehicle = lead
            wanted = self.target_speed_mph * MPH_TO_MPS
            if (lead_speed < 0.5 and gap < 15.0) or (lead_speed < max(2.0, 0.4 * wanted) and gap < 20.0):
                slow_ahead = vehicle                  # stopped / crawling ahead (not just traffic)
        if self._parking_lane_change():
            slow_ahead = None                         # heading for a curb spot: no passing now
        self._manage_lanes(slow_ahead if slow_ahead is not None else
                           (self._hazard_vehicle if reason == "vehicle ahead" and not queued
                            and not self._parking_lane_change() else None))
        return control

    def _set_speed(self, kmh: float) -> None:
        """Target speed for BasicAgent, capped by the car ahead (smooth following)."""
        self._lead = self._lead_vehicle()
        if self._lead is not None:
            gap, lead_speed, vehicle = self._lead
            # Behind a car standing for no traffic reason (parked, broken down) leave room to
            # steer out and pass it; in a queue, close up like everyone else.
            room = settings.FOLLOW_PASS_GAP_METERS if lead_speed < 0.5 and not self._lead_waiting(vehicle) \
                else settings.FOLLOW_MIN_GAP_METERS
            if self.mode == DrivingMode.PULLING_OVER and lead_speed < 0.5:
                room = max(room, settings.PULL_OVER_FOLLOW_GAP_METERS)    # room to still steer to the curb
            kmh = min(kmh, 3.6 * _following_speed(gap, lead_speed, self.state.speed_mps, room))
        self.agent.set_target_speed(max(0.0, kmh))

    def _imminent_collision(self, horizon: float = 1.2) -> Optional[Any]:
        """A vehicle we would collide with within ``horizon`` seconds (both going on as they
        are: the AV along its planned path, the other straight on) that braking can still
        avoid -- not one closing in from behind.  A safety net for whatever the other checks
        missed (a car cutting in, a car running a light...)."""
        if self.route is None or self.ego is None:
            return None
        transform = self.ego.get_transform()
        here, forward = transform.location, transform.get_forward_vector()
        speed = self.state.speed_mps
        extent = self.ego.bounding_box.extent
        waypoints = self.route.waypoints
        index = min(self.route_index, len(waypoints) - 1)
        shift = self.lane_offset * (waypoints[index].lane_width or 3.5) + self._agent_offset

        def our_position(t: float):
            if speed < 0.2:
                return here.x, here.y, transform.rotation.yaw
            ahead = self.route.index_at(self.state.route_traveled_m + speed * t)
            point = waypoints[min(ahead, len(waypoints) - 1)].transform
            right = point.get_right_vector()
            # (blend from where we are: lane changes / curb offsets are still under way)
            weight = min(1.0, t / 1.0)
            x = point.location.x + right.x * shift
            y = point.location.y + right.y * shift
            return (here.x + forward.x * speed * t) * (1 - weight) + x * weight, \
                (here.y + forward.y * speed * t) * (1 - weight) + y * weight, point.rotation.yaw

        def circles(x, y, yaw, box):
            h = math.radians(yaw)
            step = max(0.0, box.x - box.y)
            return [(x + math.cos(h) * d, y + math.sin(h) * d) for d in (-step, 0.0, step)], box.y + 0.15

        times = [0.2 * k for k in range(1, int(horizon / 0.2) + 1)]
        ours = [our_position(t) for t in times]
        for other in self.world.get_actors().filter("vehicle.*"):
            if other.id == self.ego.id:
                continue
            try:
                location = other.get_location()
                if location.distance(here) > 35.0:
                    continue
                offset = location - here
                if offset.x * forward.x + offset.y * forward.y < -extent.x:
                    continue                       # behind us: braking would not help
                velocity = other.get_velocity()
                yaw = other.get_transform().rotation.yaw
                box = other.bounding_box.extent
            except RuntimeError:
                continue
            if speed < 0.2 and math.hypot(velocity.x, velocity.y) < 0.2:
                continue
            for t, (x, y, our_yaw) in zip(times, ours):
                our_circles, our_radius = circles(x, y, our_yaw, extent)
                their_circles, their_radius = circles(location.x + velocity.x * t, location.y + velocity.y * t, yaw, box)
                if any(math.hypot(a[0] - b[0], a[1] - b[1]) < our_radius + their_radius
                       for a in our_circles for b in their_circles):
                    return other
        return None

    def _pedestrian_conflict(self) -> Optional[Tuple[float, float, Any]]:
        """The nearest pedestrian in the AV's path ahead -- or walking into it, who would be
        there when the car gets there: (metres from the car's front to them, the brake to
        stop short of them, the pedestrian), or None.

        It used to stop only for a pedestrian already inside its lane, and gently: one
        stepping off the curb a few car lengths ahead was seen too late and hit.  Now each
        pedestrian's walk is laid over the route: how far they are from the car's path and
        how fast they walk across it say when they are in it (the car's width plus room on
        both sides, over its lane and any lane it is moving to); the car's speed says when
        it gets there.  If the two overlap (with a margin either way), it brakes -- as hard as
        stopping short of them takes: someone stepping out close in front gets a full stop,
        someone further on a gentle slow-down -- and drives on once they are across (or will
        be across before it gets there)."""
        if self.route is None or self.ego is None:
            return None
        here = self.ego.get_location()
        speed = self.state.speed_mps
        extent = self.ego.bounding_box.extent
        ego_m, ego_lateral, index = self.route.project(here.x, here.y, near_index=self.route_index)
        lane_width = self.route.waypoints[min(index, len(self.route.waypoints) - 1)].lane_width or 3.5
        sides = [ego_lateral] + [lane * lane_width + self._agent_offset for lane in (self.lane_offset, self.lane_target)]
        half = extent.y + settings.PEDESTRIAN_CLEARANCE_METERS
        low, high = min(sides) - half, max(sides) + half
        horizon = settings.PEDESTRIAN_LOOKAHEAD_SECONDS
        margin = settings.PEDESTRIAN_TIME_MARGIN_SECONDS
        reach = max(settings.OBSTACLE_DETECTION_DISTANCE_METERS, speed * horizon) + extent.x
        go_speed = max(speed, 3.0)       # standing: may it go? (it would pull away at about this)
        window = int(reach / ROUTE_STEP_METERS) + 10
        locations = self.route.locations
        passengers = self._passenger_ids()
        nearest = None
        for walker in self.world.get_actors().filter("walker.pedestrian.*"):
            if walker.id in passengers:
                continue
            try:
                location, velocity = walker.get_location(), walker.get_velocity()
            except RuntimeError:
                continue
            if location.distance(here) > reach + 15.0:
                continue
            walker_m, lateral, at = self.route.project(location.x, location.y, near_index=self.route_index,
                                                       window=window)
            gap = walker_m - ego_m - extent.x                  # from the car's front
            if not -0.5 < gap < reach or not low - 12.0 < lateral < high + 12.0:
                continue                   # beside / behind the car, far ahead, or on another street
            (x1, y1), (x2, y2) = locations[at], locations[min(at + 1, len(locations) - 1)]
            length = math.hypot(x2 - x1, y2 - y1) or 1e-9
            across = (-velocity.x * (y2 - y1) + velocity.y * (x2 - x1)) / length   # + = to the right
            inside = _time_inside(lateral, across, low, high)
            if inside is None or inside[0] - margin > horizon:
                continue
            gap = max(0.0, gap)
            arrive, past = gap / go_speed, (gap + 2.0 * extent.x) / go_speed
            if walker.id != self._yielding and (inside[0] - margin > past or inside[1] + margin < arrive):
                continue                   # across before the car gets there / only after it has passed
            # (Once it yields to someone it waits until they are out of its path: slowing down
            # makes it later, so "they will be across by then" would let it go again too soon.)
            if nearest is None or gap < nearest[0]:
                nearest = (gap, walker)
        if nearest is None:
            return None
        gap, walker = nearest
        needed = speed ** 2 / (2.0 * max(0.1, gap - settings.PEDESTRIAN_STOP_SHORT_METERS))
        full = settings.AV_FULL_BRAKE_DECEL_MPS2
        brake = 1.0 if needed > 0.5 * full else max(0.3, min(1.0, 1.5 * needed / full))
        return gap, brake, walker

    def _lead_vehicle(self, reach: float = 50.0) -> Optional[Tuple[float, float, Any]]:
        """(gap in metres bumper to bumper, its speed along our way, vehicle) for the nearest
        vehicle -- moving, standing or parked -- whose outline is in our path ahead."""
        if self.route is None or self.ego is None:
            return None
        ego = self.ego.get_location()
        waypoints = self.route.waypoints
        here = waypoints[min(self.route_index, len(waypoints) - 1)]
        our_lateral = self.lane_offset * (here.lane_width or 3.5) + self._agent_offset
        half = self.ego.bounding_box.extent
        traveled = self.state.route_traveled_m
        others = [v for v in self.world.get_actors().filter("vehicle.*") if v.id != self.ego.id]
        others += self._parked_cars
        best = None
        for vehicle in others:
            try:
                location = vehicle.get_location()
                if location.distance(ego) > reach + 10.0:
                    continue
                route_m, lateral, index = self.route.project(location.x, location.y,
                                                             near_index=self.route_index, window=40)
                ahead = route_m - traveled
                if not 0.0 < ahead < reach:
                    continue
                path_yaw = waypoints[index].transform.rotation.yaw
                its = vehicle.get_transform().rotation.yaw
                turn = math.radians(its - path_yaw)
                extent = vehicle.bounding_box.extent
                along = abs(math.cos(turn)) * extent.x + abs(math.sin(turn)) * extent.y
                across = abs(math.sin(turn)) * extent.x + abs(math.cos(turn)) * extent.y
                if abs(lateral - our_lateral) > half.y + across + 0.3:
                    continue                      # beside our path, not in it
                gap = ahead - half.x - along
                velocity = vehicle.get_velocity()
                heading = waypoints[index].transform.get_forward_vector()
                speed = velocity.x * heading.x + velocity.y * heading.y
            except (RuntimeError, AttributeError):
                continue
            if best is None or gap < best[0]:
                best = (gap, speed, vehicle)
        return best

    def _lead_waiting(self, vehicle) -> bool:
        """Is this car ahead just waiting in traffic (red light, or a car right in front of it)?"""
        try:
            if vehicle.is_at_traffic_light() and vehicle.get_traffic_light_state() != carla.TrafficLightState.Green:
                return True
        except (AttributeError, RuntimeError):
            pass
        try:
            spot, heading = vehicle.get_location(), vehicle.get_transform().get_forward_vector()
        except RuntimeError:
            return False
        for other in self.world.get_actors().filter("vehicle.*"):
            if other.id in (vehicle.id, self.ego.id) or other.id in self._parked_actor_ids:
                continue
            offset = other.get_location() - spot
            along = offset.x * heading.x + offset.y * heading.y
            if 0.0 < along < 10.0 and abs(offset.x * heading.y - offset.y * heading.x) < 2.0:
                return True
        return False

    def _agent_hazard(self, control) -> str:
        """Why CARLA's BasicAgent is braking for a hazard: "red light", "vehicle ahead" or ""."""
        self._hazard_vehicle = None
        if control.throttle > 0.0 or control.brake <= 0.0 or self.state.speed_mph > 3.0:
            return ""
        agent, speed = self.agent, self.state.speed_mps
        try:
            if agent._affected_by_traffic_light(agent._lights_list,
                                                agent._base_tlight_threshold + agent._speed_ratio * speed)[0]:
                return "red light"
            found, vehicle, _ = agent._vehicle_obstacle_detected(self.world.get_actors().filter("*vehicle*"),
                                                                 agent._base_vehicle_threshold + agent._speed_ratio * speed)
            if found:
                self._hazard_vehicle = vehicle
                return "vehicle ahead"
        except (AttributeError, TypeError, RuntimeError):
            pass                       # a different agents version: just no explanation
        return ""

    def _in_queue(self) -> bool:
        """Is the vehicle ahead of us itself waiting (at a red light, or behind another car)?"""
        try:
            found, ahead, _ = self.agent._vehicle_obstacle_detected(
                self.world.get_actors().filter("*vehicle*"), self.agent._base_vehicle_threshold)
        except (AttributeError, TypeError, RuntimeError):
            return False
        if not found or ahead is None:
            return False
        try:
            if ahead.is_at_traffic_light() and ahead.get_traffic_light_state() != carla.TrafficLightState.Green:
                return True
        except (AttributeError, RuntimeError):
            pass
        spot, heading = ahead.get_location(), ahead.get_transform().get_forward_vector()
        for other in self.world.get_actors().filter("*vehicle*"):
            if other.id in (ahead.id, self.ego.id):
                continue
            offset = other.get_location() - spot
            along = offset.x * heading.x + offset.y * heading.y
            if 0.0 < along < 10.0 and abs(offset.x * heading.y - offset.y * heading.x) < 2.0:
                return True                         # something right in front of it too
        return False

    def _note_blocked(self, reason: str, queued: bool = False) -> None:
        """Show why the AV is standing still; if a vehicle or pedestrian keeps it there
        for AV_BLOCKED_ASK_SECONDS, stop and ask the operator (red lights just wait)."""
        if reason:
            self.state.waiting_for = reason
        stopped = self.state.speed_mph < settings.STOPPED_SPEED_MPH
        if reason == "vehicle ahead" and queued:
            self.state.waiting_for = "traffic"     # queued behind a held car: just wait (a long while)
            reason = "traffic"
        if reason not in ("vehicle ahead", "pedestrian", "traffic") or not stopped:
            self._blocked_since = None
            return
        now = time.monotonic()
        limit = settings.AV_QUEUE_ASK_SECONDS if reason == "traffic" else settings.AV_BLOCKED_ASK_SECONDS
        if self._blocked_since is None:
            self._blocked_since = now
        elif reason == "traffic" and now - self._blocked_since >= limit:
            self._blocked_since = None
            print("[carla] The traffic ahead has not moved for {:.0f} s; asking the operator.".format(limit))
            self.soft_stop("Traffic ahead not moving for {:.0f} s".format(limit))
        elif now - self._blocked_since >= limit:
            self._blocked_since = None
            print("[carla] Blocked by a {} for {:.0f} s; asking the operator.".format(
                "stopped vehicle" if reason == "vehicle ahead" else "pedestrian", settings.AV_BLOCKED_ASK_SECONDS))
            self.soft_stop("Blocked by a {} ahead for {:.0f} s".format(
                "stopped vehicle" if reason == "vehicle ahead" else "pedestrian", settings.AV_BLOCKED_ASK_SECONDS))

    # --- traffic rules (AV mode) ----------------------------------------------

    def _cache_traffic_controls(self) -> None:
        """Stop-sign approach zones and traffic-light positions on the current map."""
        self._stop_signs = []
        for sign in self.world.get_actors().filter("traffic.stop"):
            try:
                zone = sign.get_transform().transform(sign.trigger_volume.location)
            except (AttributeError, RuntimeError):
                continue
            lane = self.map.get_waypoint(zone)
            if lane is not None:
                self._stop_signs.append((zone, lane.transform.rotation.yaw))
        lights = list(self.world.get_actors().filter("traffic.traffic_light"))
        self._light_locations = [light.get_location() for light in lights]
        self._light_stops = []
        for light in lights:              # which light controls which lane (for other cars' lights)
            try:
                for stop in light.get_stop_waypoints():
                    self._light_stops.append((light, stop.transform.location, stop.transform.rotation.yaw))
            except (AttributeError, RuntimeError):
                pass
        self._junctions_route = None
        self._junction_asked = None
        self._restore_map_cars()                            # (a previous scenario's, if any)
        self._parked_cars = self._find_parked_cars()
        self._clear_parked_cars_from_lanes()
        print("[carla] Traffic rules: {} stop signs, {} traffic lights, {} parked cars on this map.".format(
            len(self._stop_signs), len(self._light_locations), len(self._parked_cars)))

    def _find_parked_cars(self) -> List["_ParkedCar"]:
        """Parked cars that are part of the map itself (e.g. Town10's), which are not actors:
        CARLA's BasicAgent and the actor checks cannot see them, so the AV would pull
        over (or change lanes) right into them."""
        found: List[_ParkedCar] = []
        labels = [getattr(carla.CityObjectLabel, name) for name in ("Car", "Truck", "Bus", "Motorcycle", "Vehicles")
                  if hasattr(getattr(carla, "CityObjectLabel", None), name)]
        seen = set()
        for label in labels:
            try:
                objects = self.world.get_environment_objects(label)
            except (AttributeError, RuntimeError):
                continue
            for item in objects:
                box = item.bounding_box
                location, yaw = box.location, box.rotation.yaw
                try:                                        # a box given relative to its object
                    base = item.transform.location
                    if location.distance(base) > 30.0 and math.hypot(location.x, location.y) < 15.0:
                        location = base + location
                        yaw += item.transform.rotation.yaw
                except AttributeError:
                    pass
                length, width = box.extent.x, box.extent.y
                if width > length:                          # modelled along its y axis
                    length, width, yaw = width, length, yaw + 90.0
                if item.id in seen or not 1.2 < length < 9.0 or not 0.4 < width < 2.0:
                    continue                                # not a single vehicle (e.g. a merged mesh)
                twin = next((car for car in found if car.get_location().distance(location) < 2.0), None)
                if twin is not None:                        # the same parked car again (another part of it)
                    seen.add(item.id)
                    twin.twins.append(item.id)
                    continue
                seen.add(item.id)
                car = _ParkedCar(-len(found) - 1, location, yaw, carla.Vector3D(length, width, box.extent.z))
                car.map_object_id = item.id
                car.map_object_name = str(getattr(item, "name", "") or "")
                car.twins = []
                found.append(car)
        if not found and labels:
            print("[carla] No parked cars found in the map's objects; relying on the front obstacle sensor.")
        return found

    def _parked_near(self, location, radius: float) -> List[Any]:
        """Parked cars of the map near ``location``: the real parked vehicles that replaced
        them and any that could not be replaced (stand-ins with the same position and size)."""
        near = [car for car in self._parked_cars if car.get_location().distance(location) < radius]
        for actor in self._parked_actors:
            try:
                if actor.get_location().distance(location) < radius:
                    near.append(actor)
            except RuntimeError:
                pass
        return near

    def _is_parked_car(self, actor) -> bool:
        return actor.id < 0 or actor.id in self._parked_actor_ids

    def _clear_parked_cars_from_lanes(self) -> None:
        """Remove (for this scenario) the map's parked cars that stand in or stick into a
        driving lane.  CARLA's spawn points, its Traffic Manager and BasicAgent all ignore
        these scenery cars: the AV and the background traffic were placed into them and
        drove into them.  Parked cars at the curb / in parking lanes stay (scenery the
        AV's own checks see, e.g. when pulling over)."""
        self._parked_removed = 0
        if not settings.REMOVE_PARKED_CARS_IN_DRIVING_LANES or not self._parked_cars:
            return
        in_lane, kept = [], []
        for car in self._parked_cars:
            location = car.get_location()
            try:
                lane = self.map.get_waypoint(location)            # nearest driving lane
            except RuntimeError:
                lane = None
            if lane is None:
                kept.append(car)
                continue
            right = lane.transform.get_right_vector()
            centre = lane.transform.location
            lateral = abs((location.x - centre.x) * right.x + (location.y - centre.y) * right.y)
            yaw = math.radians(car.get_transform().rotation.yaw - lane.transform.rotation.yaw)
            extent = car.bounding_box.extent
            half_width = abs(math.sin(yaw)) * extent.x + abs(math.cos(yaw)) * extent.y
            if lateral - half_width < lane.lane_width / 2.0 - 0.3:
                in_lane.append(car)                               # more than 0.3 m into the lane
            else:
                kept.append(car)
        # CARLA hides a map object's whole owner (enable_environment_objects): cars that are
        # meshes of one shared object (names "<owner>_SM_<n>") are hidden only if all of
        # them are in a driving lane -- never curb cars (or more) along with them.
        def owner(car):
            name = getattr(car, "map_object_name", "")
            return name.rsplit("_SM_", 1)[0] if "_SM_" in name else None
        keep_owners = {owner(car) for car in kept if owner(car) is not None}
        shared = [car for car in in_lane if owner(car) in keep_owners]
        if shared:
            kept += shared
            in_lane = [car for car in in_lane if car not in shared]
            print("[carla] {} parked cars in driving lanes share a map object with curb cars: kept "
                  "(the AV's checks see them).".format(len(shared)))
        self._parked_cars = kept
        if not in_lane:
            return
        ids = {car.map_object_id for car in in_lane} | {i for car in in_lane for i in car.twins}
        try:
            self.world.enable_environment_objects(ids, False)
        except (AttributeError, RuntimeError) as error:
            print("[carla] Could not remove parked cars from the driving lanes ({}).".format(error))
            return
        self._hidden_map_cars |= ids
        self._parked_removed = len(in_lane)
        self._parked_cars = kept
        print("[carla] Removed {} of the map's parked cars standing in driving lanes (they block "
              "traffic); {} parked at the curb stay.".format(len(in_lane), len(kept)))

    def _park_map_cars(self) -> None:
        """Replace the map's parked cars (scenery objects, invisible to CARLA's BasicAgent,
        to the Traffic Manager's cars and to the collision checks) by real parked vehicles
        of about the same size at the same spots: then everything sees and avoids them."""
        self._parked_actors, self._parked_actor_ids = [], set()
        if not settings.REPLACE_MAP_PARKED_CARS or not self._parked_cars:
            return
        ids = {car.map_object_id for car in self._parked_cars} | {i for car in self._parked_cars for i in car.twins}
        try:
            self.world.enable_environment_objects(ids, False)
        except (AttributeError, RuntimeError) as error:
            print("[carla] Could not hide the map's parked cars ({}); using stand-ins.".format(error))
            return
        self._hidden_map_cars = set(ids)
        library = self.world.get_blueprint_library()
        kept = []
        for car in self._parked_cars:
            box = car.bounding_box.extent
            names = PARKED_CAR_BLUEPRINTS[0 if box.x < 2.1 else 1 if box.x < 2.6 else 2]
            names = names[car.map_object_id % len(names):] + names[:car.map_object_id % len(names)]
            blueprint = next((b for b in (_find_blueprint(library, name) for name in names) if b is not None), None)
            if blueprint is None:              # this CARLA version lacks those models: any ordinary car
                fallback = self._npc_car_blueprints()
                blueprint = fallback[car.map_object_id % len(fallback)] if fallback else None
            actor = None
            location = car.get_location()
            occupied = any(other.get_location().distance(location) < box.x + other.bounding_box.extent.x + 0.3
                           and abs(other.get_location().z - location.z) < 3.0
                           for other in self.world.get_actors().filter("vehicle.*"))
            if occupied:
                # Something already stands there (e.g. our own car's start): leave this one out
                # entirely -- showing the map's car again would put it inside that vehicle.
                print("[carla] A map parked car overlaps a vehicle already there; left out.")
                continue
            for lift in (0.15, 0.5):
                if blueprint is None:
                    break
                if blueprint.has_attribute("role_name"):
                    blueprint.set_attribute("role_name", "parked")
                transform = carla.Transform(carla.Location(location.x, location.y, location.z - box.z + lift),
                                            car.get_transform().rotation)
                actor = self.world.try_spawn_actor(blueprint, transform)
                if actor is not None:
                    break
            if actor is None:                      # no room (the curb, a wall): keep the map's car
                kept.append(car)
                try:
                    self.world.enable_environment_objects({car.map_object_id} | set(car.twins), True)
                    self._hidden_map_cars.discard(car.map_object_id)
                    self._hidden_map_cars -= set(car.twins)
                except (AttributeError, RuntimeError):
                    pass
                continue
            try:
                actor.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True))
            except RuntimeError:
                pass
            self.spawned.append(actor)
            self._parked_actors.append(actor)
            self._parked_actor_ids.add(actor.id)
        self._parked_cars = kept
        print("[carla] Parked cars: {} of the map's parked cars replaced by real parked vehicles{}.".format(
            len(self._parked_actors), " ({} kept as stand-ins)".format(len(kept)) if kept else ""))

    def _restore_map_cars(self) -> None:
        if self._hidden_map_cars and self.world is not None:
            try:
                self.world.enable_environment_objects(self._hidden_map_cars, True)
            except (AttributeError, RuntimeError):
                pass
        self._hidden_map_cars = set()
        self._parked_actors, self._parked_actor_ids = [], set()

    def _route_junctions(self) -> List[Dict[str, Any]]:
        """The intersections along the current route (found once per route)."""
        if self._junctions_route is self.route:
            return self._junctions
        route, waypoints = self.route, self.route.waypoints
        junctions, index = [], 0
        while index < len(waypoints):
            if not waypoints[index].is_junction:
                index += 1
                continue
            start = index
            while index < len(waypoints) and waypoints[index].is_junction:
                index += 1
            inside = waypoints[start:index]
            before, after = waypoints[max(0, start - 1)], waypoints[min(index, len(waypoints) - 1)]
            center = carla.Location(sum(w.transform.location.x for w in inside) / len(inside),
                                    sum(w.transform.location.y for w in inside) / len(inside),
                                    inside[0].transform.location.z)
            radius = max(8.0, 0.5 * before.transform.location.distance(after.transform.location))
            junction_id = None
            try:
                junction_id = inside[0].get_junction().id
                box = inside[0].get_junction().bounding_box
                radius = max(box.extent.x, box.extent.y) + 1.0
                if box.location.distance(center) < radius:
                    center = box.location
            except (AttributeError, RuntimeError):
                pass
            entry_m = route.cumulative[start]
            # Traffic lights: one that controls our way in -- or, if none is found for it, any
            # light at this intersection (and no stop sign on our way in: a light standing near
            # it, for the next intersection, used to hide our stop sign).
            lit = self._light_on_approach(before)
            near_light = any(light.distance(center) < radius + 12.0 for light in self._light_locations)
            stop_m = None
            if not lit:
                for zone, lane_yaw in self._stop_signs:
                    if zone.distance(before.transform.location) > 25.0:
                        continue
                    zone_m, lateral, near = route.project(zone.x, zone.y)
                    heading = (lane_yaw - waypoints[near].transform.rotation.yaw + 180.0) % 360.0 - 180.0
                    if entry_m - 25.0 <= zone_m <= entry_m + 1.0 and abs(lateral) < 4.0 and abs(heading) < 45.0:
                        stop_m = entry_m - settings.STOP_LINE_SETBACK_METERS
                        break
            signalized = lit or (near_light and stop_m is None)
            exit_m = route.cumulative[index] if index < len(waypoints) else route.end_distance
            others_stop = not signalized and stop_m is None and any(
                zone.distance(center) < radius + 25.0 for zone, _ in self._stop_signs)
            junctions.append({"entry_m": entry_m, "exit_m": exit_m, "center": center, "radius": radius,
                              "id": junction_id, "entry_yaw": before.transform.rotation.yaw, "entry_wp": before,
                              "others_stop": others_stop, "light": None, "red_stop_at": None,
                              "turn": _yaw_change(before, after), "signalized": signalized, "stop_m": stop_m,
                              "stopped_at": None, "stop_done": False, "cleared": False, "waiting_since": None,
                              "arrived_at": None, "arrivals": {}})
        extended = self._junctions_extended_from is not None and self._junctions_extended_from is self._junctions_route
        previous = {round(j["entry_m"], 1): j for j in self._junctions} if extended else {}
        self._junctions_extended_from = None
        for junction in junctions:          # same intersection after the route was extended: keep its state
            old = previous.get(round(junction["entry_m"], 1))
            if old is not None:
                for key in ("stopped_at", "stop_done", "cleared", "waiting_since", "arrived_at", "arrivals",
                            "light", "red_stop_at", "stopping", "announced"):
                    if key in old:
                        junction[key] = old[key]
        self._junctions, self._junctions_route = junctions, route
        return junctions

    def _light_on_approach(self, before) -> bool:
        """Does a traffic light control the lane(s) leading into an intersection at ``before``
        (its stop line within 15 m, facing the same way)?"""
        location, yaw = before.transform.location, before.transform.rotation.yaw
        return any(stop.distance(location) < 15.0 and abs((stop_yaw - yaw + 180.0) % 360.0 - 180.0) < 45.0
                   for _, stop, stop_yaw in self._light_stops)

    def _traffic_rules(self, cap_kmh: Optional[float] = None) -> Optional[Any]:
        """Speed limit, stop signs and right of way.  A braking control while a rule holds the car, else None.
        ``cap_kmh``: never faster than this (e.g. while pulling over).

        Red lights and vehicles directly ahead are handled by CARLA's BasicAgent."""
        desired_kmh = self.target_speed_mph * MPH_TO_KMH
        if cap_kmh is not None:
            desired_kmh = min(desired_kmh, cap_kmh)
        desired_kmh = min(desired_kmh, self._curve_speed_kmh())    # slow for turns: stay in the lane
        if settings.OBEY_SPEED_LIMITS:
            limit = self.ego.get_speed_limit()
            if limit and limit > 0:
                desired_kmh = min(desired_kmh, limit)
        front = self.state.route_traveled_m + self.ego.bounding_box.extent.x
        speed = self.state.speed_mps
        # The intersection ahead (from far enough to stop at its line gently), or the one we
        # are in (watched until we are out of it).
        lookahead = max(settings.INTERSECTION_LOOKAHEAD_METERS,
                        speed * speed / (2.0 * settings.STOP_SIGN_DECELERATION_MPS2) + 10.0)
        junction = next((j for j in self._route_junctions()
                         if j["entry_m"] <= front + lookahead and front < j["exit_m"] + 1.0), None)
        if self._red_turn is not None and junction is not self._red_turn:
            self._red_turn = None                       # through the right turn on red: obey lights again
            self._agent_ignores_lights(False)
        if junction is None:
            self._set_speed(desired_kmh)
            return None
        now = time.monotonic()
        stopped = self.state.speed_mph < settings.STOPPED_SPEED_MPH
        if not junction.get("announced"):
            junction["announced"] = True                   # (what the AV makes of it, for the log)
            print("[carla] Intersection {:.0f} m ahead: {}; {}.".format(
                max(0.0, junction["entry_m"] - front),
                "traffic lights" if junction["signalized"] else
                "stop sign (stopping at the line)" if junction["stop_m"] is not None and settings.OBEY_STOP_SIGNS else
                "no stop sign for us, the other roads have them" if junction["others_stop"] else
                "no signs or lights (giving way to the right)",
                "turning left" if junction["turn"] < -30.0 else "turning right" if junction["turn"] > 30.0
                else "straight on"))
        if not junction["signalized"]:
            if junction["stop_m"] is not None or not junction["others_stop"] or abs(junction["turn"]) > 30.0:
                desired_kmh = min(desired_kmh, settings.INTERSECTION_APPROACH_SPEED_MPH * MPH_TO_KMH)
            stop_sign = settings.OBEY_STOP_SIGNS and junction["stop_m"] is not None
            # Already in it (e.g. the operator sent it on): no stop.  Coming up to the stop sign
            # and over the line before standing still: a late stop just inside still beats none
            # (it used to drive on as soon as its front was in the intersection: no stop at all).
            late = settings.STOP_SIGN_LATE_STOP_METERS if stop_sign and junction.get("stopping") else 0.0
            if front > junction["entry_m"] + late and not junction["stop_done"]:
                if late and junction["stopped_at"] is None:
                    print("[carla] Could not stop at the stop sign in time ({:.1f} m/s at the intersection).".format(
                        speed))
                junction["stop_done"] = True
            if settings.YIELD_AT_INTERSECTIONS:
                self._track_arrivals(junction, now)     # from the start, so earlier arrivals keep their turn
            if stop_sign and not junction["stop_done"]:
                junction["stopping"] = True
                to_line = junction["stop_m"] - front
                decel = settings.STOP_SIGN_DECELERATION_MPS2
                desired_kmh = min(desired_kmh, max(3.0, math.sqrt(2.0 * decel * max(0.0, to_line)) * 3.6))
                if to_line > 1.0:
                    needed = speed * speed / (2.0 * (to_line - 0.5))
                    if needed > decel and speed > 0.5:
                        # BasicAgent slows down gently (brake <= 0.3) and late: brake for the
                        # line ourselves when it is not slowing down enough to stop there.
                        self.state.waiting_for = "stop sign"
                        return carla.VehicleControl(throttle=0.0, brake=min(1.0, max(0.2, needed / 7.0)))
                elif not stopped:
                    self.state.waiting_for = "stop sign"
                    return carla.VehicleControl(throttle=0.0, brake=settings.SOFT_STOP_BRAKE if to_line > -0.5 else 0.8)
                if to_line <= 1.0:
                    if junction["stopped_at"] is None:
                        junction["stopped_at"] = now
                        print("[carla] Stopped at a stop sign.")
                    if now - junction["stopped_at"] < settings.STOP_SIGN_WAIT_SECONDS:
                        self.state.waiting_for = "stop sign"
                        return carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True)
                    junction["stop_done"] = True
            if stop_sign and not junction["stop_done"]:
                self._set_speed(desired_kmh)
                return None
        if settings.YIELD_AT_INTERSECTIONS:
            held = self._right_of_way(junction, front, now, stopped)
            if held is not None:
                if isinstance(held, float):
                    desired_kmh = min(desired_kmh, held)       # rolling up to the line
                else:
                    return held
        self._set_speed(desired_kmh)
        return None

    def _curve_speed_kmh(self, look_ahead_m: float = 50.0) -> float:
        """Speed for the bends of the route ahead (km/h): CARLA's BasicAgent does not slow for
        turns, took 90-degree corners at cruising speed and swung across lanes.  Like a driver:
        a sideways acceleration of at most CURVE_LATERAL_ACCEL_MPS2 in the bend, slowing down
        for it gently (CURVE_DECEL_MPS2) beforehand."""
        route = self.route
        if route is None:
            return float("inf")
        waypoints, cumulative = route.waypoints, route.cumulative
        traveled = self.state.route_traveled_m
        best = float("inf")
        start = max(0, self.route_index - 1)
        for k in range(start, len(waypoints) - 3):
            if cumulative[k] - traveled > look_ahead_m:
                break
            turn = abs((waypoints[k + 3].transform.rotation.yaw - waypoints[k].transform.rotation.yaw + 180.0)
                       % 360.0 - 180.0)
            if turn < 4.0:
                continue
            radius = (cumulative[k + 3] - cumulative[k]) / math.radians(turn)
            in_bend = math.sqrt(settings.CURVE_LATERAL_ACCEL_MPS2 * radius)
            distance = max(0.0, cumulative[k] - traveled)
            best = min(best, math.sqrt(in_bend * in_bend + 2.0 * settings.CURVE_DECEL_MPS2 * distance))
        return best * 3.6

    def _right_of_way(self, junction: Dict[str, Any], front: float, now: float, stopped: bool):
        """Who may go at this intersection: None = we may (go on); a float = a speed
        limit in km/h (rolling up to the line while giving way); a control = hold / brake.

        Every nearby vehicle's possible paths through the intersection are compared
        with ours; only one that would be where we are going, at about the same
        time, matters (so turning right does not wait for traffic that never comes
        near the right turn).  Whether we give way follows the rules of the road:

        * Anyone already in the intersection, or about to run a stop sign / red light.
        * At a stop sign (and turning right on red): everyone with right of way;
          at an all-way stop, whoever stopped first (same time: the car on the right).
        * Green light: only oncoming traffic when we turn left.
        * No signs at all: traffic from the right; oncoming traffic when we turn left.
        * Never enter without room behind the intersection (do not block it).

        The check goes on inside the intersection: if a car pulls out anyway (as
        CARLA's background cars do, they do not take turns with the AV) and we can
        still stop before its path, we do."""
        to_entry = junction["entry_m"] - front
        speed = self.state.speed_mps
        if to_entry > max(12.0, 3.0 + speed * speed / 6.0):
            return None                 # early enough to stop at the line
        cleared = junction["cleared"]   # the operator checked it and said go: only avoid a collision
        ours = self._our_priority(junction, to_entry, now, stopped)
        if ours == "red":
            return None                 # red light: CARLA's BasicAgent holds the car at the line
        if stopped and to_entry <= 3.5 and junction.get("arrived_at") is None:
            junction["arrived_at"] = junction.get("stopped_at") or junction.get("red_stop_at") or now
        path = self._our_path(junction, front)
        self._track_arrivals(junction, now)
        other, conflict_m = self._must_give_way_to(junction, path, ours, collision_only=cleared)
        reason = "cross traffic"
        if other is None and to_entry > -0.5 and not cleared:      # not in the intersection yet
            if ours in ("stop", "right_on_red"):
                other, conflict_m = self._has_priority_over_us(junction, path), to_entry
            if other is None and to_entry <= 3.5:
                other, reason = self._exit_blocker(junction), "space after intersection"
        if other is None:
            junction["waiting_since"] = None
            if ours == "right_on_red" and to_entry > -0.5 and self._red_turn is not junction:
                self._red_turn = junction                      # all clear after a full stop: turn right on red
                self._agent_ignores_lights(True)
                print("[carla] Turning right on red after a full stop.")
            return None
        if to_entry <= -0.5:
            # Already in the intersection: stop short of the other car's path if we still can;
            # if we cannot, keep going (stopping in its path would be worse).
            if conflict_m - 1.0 < speed * speed / (2.0 * 5.0):
                return None
            self.state.waiting_for = reason
            return carla.VehicleControl(throttle=0.0, brake=0.7 if speed > 2.0 else settings.SOFT_STOP_BRAKE)
        self.state.waiting_for = reason
        if reason in ("cross traffic", "space after intersection") and stopped and not cleared:
            if junction["waiting_since"] is None:
                junction["waiting_since"] = now
                print("[carla] {} {} at an intersection.".format(
                    "Giving way to" if reason == "cross traffic" else "No room after the intersection: waiting for",
                    _describe(other)))
            elif now - junction["waiting_since"] > settings.YIELD_MAX_WAIT_SECONDS:
                self._junction_asked = junction
                self.soft_stop("Intersection blocked by {}".format(_describe(other)))
        if to_entry > 3.0:                             # not at the line yet: roll up to it, then hold
            return max(3.0, math.sqrt(2.0 * settings.STOP_SIGN_DECELERATION_MPS2 * (to_entry - 2.5)) * 3.6)
        return carla.VehicleControl(throttle=0.0, brake=settings.SOFT_STOP_BRAKE)

    def _our_priority(self, junction: Dict[str, Any], to_entry: float, now: float, stopped: bool) -> str:
        """Our standing at this intersection: "green" (light green or yellow), "red" (wait for
        the light), "right_on_red" (after a full stop at red, turning right: lowest priority),
        "stop" (stop sign: lowest priority), "priority" (through road, the others have stop
        signs) or "uncontrolled" (no signs: yield to the right)."""
        if not junction["signalized"]:
            if junction["stop_m"] is not None and settings.OBEY_STOP_SIGNS:
                return "stop"
            return "priority" if junction["others_stop"] else "uncontrolled"
        if self._red_turn is junction:
            return "right_on_red"
        state = self._our_light()
        if state is None and to_entry > 0.0:             # not at it yet: look the light up for our lane
            state = self._approach_control(junction["entry_wp"], junction)[1]
        if state is not None:
            junction["light"] = state                      # remembered while crossing (no longer "at" the light)
        state = junction.get("light")
        if state != "red":
            junction["red_stop_at"] = None
            return "green" if state is not None else "red"
        if not (settings.RIGHT_ON_RED and junction["turn"] > 30.0 and stopped and to_entry <= 6.0):
            junction["red_stop_at"] = None
            return "red"
        if junction.get("red_stop_at") is None:
            junction["red_stop_at"] = now
        return "right_on_red" if now - junction["red_stop_at"] >= settings.STOP_SIGN_WAIT_SECONDS else "red"

    def _our_light(self) -> Optional[str]:
        """Our traffic light while we are at it: "green" (also yellow), "red", or None."""
        try:
            if not self.ego.is_at_traffic_light():
                return None
            return "red" if self.ego.get_traffic_light_state() == carla.TrafficLightState.Red else "green"
        except (AttributeError, RuntimeError):
            return None

    def _agent_ignores_lights(self, ignore: bool) -> None:
        try:
            self.agent.ignore_traffic_lights(ignore)
        except (AttributeError, RuntimeError):
            pass

    def _our_path(self, junction: Dict[str, Any], front: float) -> List[Tuple[float, float, float]]:
        """Our way through the intersection: points (x, y, metres ahead of our front bumper)."""
        route = self.route
        waypoints = route.waypoints
        lane_width = waypoints[min(self.route_index, len(waypoints) - 1)].lane_width or 3.5
        shift = self.lane_offset * lane_width
        points = []
        for index in range(max(0, route.index_at(min(front, junction["entry_m"] - 2.0)) - 1), len(waypoints)):
            route_m = route.cumulative[index]
            if route_m > junction["exit_m"] + 4.0:
                break
            transform = waypoints[index].transform
            x, y = transform.location.x, transform.location.y
            if shift:
                right = transform.get_right_vector()
                x, y = x + right.x * shift, y + right.y * shift
            points.append((x, y, route_m - front))
        return _densify(points)

    def _vehicle_paths(self, vehicle, junction: Dict[str, Any]) -> List[Dict[str, Any]]:
        """Where this vehicle may go through the intersection.  Each path: "points"
        (x, y, metres from the vehicle's centre), "inside" (already in the intersection),
        "entry_m" (metres to the intersection), "control" ("light", "stop" or None) with
        "light" (its light state, if known), "from" ("left", "right", "oncoming", "same")."""
        location = vehicle.get_location()
        lane = self.map.get_waypoint(location)
        if lane is None:
            return []
        velocity = vehicle.get_velocity()
        speed = math.hypot(velocity.x, velocity.y)
        heading = vehicle.get_transform().get_forward_vector()
        if speed > 0.5:
            heading = carla.Vector3D(velocity.x / speed, velocity.y / speed, 0.0)
        if lane.is_junction:
            try:
                if lane.get_junction().id != junction["id"]:
                    return []
            except (AttributeError, RuntimeError):
                return []
            # In the intersection: follow its current motion (lanes overlap here).
            points, yaw = [(location.x, location.y, 0.0)], math.atan2(heading.y, heading.x)
            try:
                yaw_rate = math.radians(vehicle.get_angular_velocity().z)
            except (AttributeError, RuntimeError):
                yaw_rate = 0.0
            x, y, s, step = location.x, location.y, 0.0, 1.0
            while speed > 0.3 and s < max(8.0, speed * 4.0):
                yaw += yaw_rate * step / speed
                x, y, s = x + math.cos(yaw) * step, y + math.sin(yaw) * step, s + step
                points.append((x, y, s))
            if speed <= 0.3:              # standing: its whole body
                extent = vehicle.bounding_box.extent.x
                count = max(2, int(2 * extent / 0.5))
                points = [(location.x + heading.x * d, location.y + heading.y * d, 0.0)
                          for d in (-extent + 2 * extent * k / count for k in range(count + 1))]
            return [{"points": points, "inside": True, "entry_m": 0.0, "control": None, "light": None,
                     "from": self._approach_side(math.degrees(math.atan2(heading.y, heading.x)), junction)}]
        forward = lane.transform.get_forward_vector()
        if heading.x * forward.x + heading.y * forward.y < 0.5:
            return []                     # not driving along this lane (matched to the lane beside it)
        limit = min(settings.YIELD_WATCH_METERS, 15.0 + speed * (settings.YIELD_GAP_SECONDS + 6.0))
        prefix, s, step = [(location.x, location.y, 0.0)], 0.0, 2.0
        while s < limit:
            ahead = lane.next(step)
            if not ahead:
                return []
            if any(w.is_junction for w in ahead):
                if not any(w.is_junction and _junction_id(w) == junction["id"] for w in ahead):
                    return []             # another intersection first
                break
            lane, s = ahead[0], s + step
            prefix.append((lane.transform.location.x, lane.transform.location.y, s))
        else:
            return []                     # does not reach this intersection (soon)
        control, light = self._approach_control(lane, junction)
        side = self._approach_side(lane.transform.rotation.yaw, junction)
        paths = []
        for first in ahead[:4]:
            points, through, d = list(prefix), first, s
            for _ in range(60):
                d += step
                points.append((through.transform.location.x, through.transform.location.y, d))
                if not through.is_junction:
                    break
                following = through.next(step)
                if not following:
                    break
                through = following[0]
            for _ in range(2):            # a little way into the road beyond
                following = through.next(step)
                if not following:
                    break
                through, d = following[0], d + step
                points.append((through.transform.location.x, through.transform.location.y, d))
            paths.append({"points": _densify(points), "inside": False, "entry_m": s, "control": control,
                          "light": light, "from": side, "turn": _yaw_change(lane, through)})
        # A turn signal tells which way it goes (CARLA's traffic sets them).
        try:
            lights = int(vehicle.get_light_state())
            left = bool(lights & int(carla.VehicleLightState.LeftBlinker))
            right = bool(lights & int(carla.VehicleLightState.RightBlinker))
        except (AttributeError, RuntimeError, TypeError):
            left = right = False
        if left and right:
            return paths                  # hazard lights: could go anywhere
        if right:
            signalled = [p for p in paths if p["turn"] > 30.0]
        elif left:
            signalled = [p for p in paths if p["turn"] < -30.0]
        else:                             # no signal: straight on (it is watched once it is in the intersection)
            signalled = [p for p in paths if abs(p["turn"]) <= 30.0]
        return signalled or paths

    def _approach_side(self, yaw: float, junction: Dict[str, Any]) -> str:
        """Which way a vehicle heading ``yaw`` comes from, as seen from our approach."""
        relative = (yaw - junction["entry_yaw"] + 180.0) % 360.0 - 180.0
        if abs(relative) < 45.0:
            return "same"
        if abs(relative) > 135.0:
            return "oncoming"
        return "right" if relative < 0.0 else "left"      # CARLA: yaw grows clockwise

    def _approach_control(self, entry, junction: Dict[str, Any]) -> Tuple[Optional[str], Optional[str]]:
        """(the traffic control on the lane ``entry`` that leads into the intersection, its light state)."""
        location, yaw = entry.transform.location, entry.transform.rotation.yaw
        for light, stop, stop_yaw in self._light_stops:
            if stop.distance(location) < 15.0 and abs((stop_yaw - yaw + 180.0) % 360.0 - 180.0) < 45.0:
                try:
                    return "light", "red" if light.get_state() == carla.TrafficLightState.Red else "green"
                except (AttributeError, RuntimeError):
                    return "light", None
        if junction["signalized"]:
            return "light", None
        for zone, lane_yaw in self._stop_signs:
            if zone.distance(location) < 25.0 and abs((lane_yaw - yaw + 180.0) % 360.0 - 180.0) < 45.0:
                return "stop", None
        return None, None

    def _must_give_way_to(self, junction: Dict[str, Any], path, ours: str,
                          collision_only: bool = False) -> Tuple[Optional[Any], float]:
        """(a vehicle whose path we would cross too close to it in time and that has
        right of way over us, metres from our front bumper to where we would meet it).
        ``collision_only`` (the operator said go): any moving vehicle we would run into,
        whatever the right of way; standing ones are left to the operator."""
        if not path:
            return None, 0.0
        ego = self.ego.get_transform()
        forward = ego.get_forward_vector()
        center, radius = junction["center"], junction["radius"]
        turning_left = junction["turn"] < -30.0
        our_speed = self.state.speed_mps
        our_top = max(our_speed, settings.INTERSECTION_APPROACH_SPEED_MPH / 2.237)
        our_half = self.ego.bounding_box.extent
        margin = settings.YIELD_GAP_SECONDS
        for vehicle in self.world.get_actors().filter("vehicle.*"):
            if vehicle.id == self.ego.id or vehicle.id in self.scene_actor_ids:
                continue   # placed obstacles are handled by the obstacle check
            location = vehicle.get_location()
            if math.hypot(center.x - location.x, center.y - location.y) > radius + settings.YIELD_WATCH_METERS:
                continue
            if (location.x - ego.location.x) * forward.x + (location.y - ego.location.y) * forward.y < -3.0 and \
                    math.hypot(center.x - location.x, center.y - location.y) > radius:
                continue   # behind us
            velocity = vehicle.get_velocity()
            speed = math.hypot(velocity.x, velocity.y)
            to_center = math.hypot(center.x - location.x, center.y - location.y)
            if to_center > radius + 3.0 and (
                    to_center - radius > 25.0 + speed * (settings.YIELD_GAP_SECONDS + 6.0) or
                    (speed > 0.5 and velocity.x * (center.x - location.x) + velocity.y * (center.y - location.y) < 0)):
                continue   # too far to matter yet / driving away from the intersection
            extent = vehicle.bounding_box.extent
            for other in self._vehicle_paths(vehicle, junction):
                if other["from"] == "same" and not other["inside"]:
                    continue                       # queue ahead of / behind us: BasicAgent keeps its distance
                meet = _first_conflict(path, other["points"], our_half.y + extent.y + 0.5)
                if meet is None:
                    continue
                our_in, our_out, their_in, their_out, merging = meet
                if collision_only and speed <= 0.3:
                    continue
                if other["inside"] and speed <= 0.3:
                    # Standing in the intersection: in our way only if we cannot pass it with
                    # room to spare, and only if it is ahead of us (not alongside).
                    tight = _first_conflict(path, other["points"], our_half.y + extent.y + 0.3)
                    if tight is not None and tight[0] > 0.5:
                        return vehicle, tight[0]
                    continue
                if speed <= 0.3:
                    continue                       # waiting at its line: arrival order decides
                will_stop = False
                if other["control"] == "stop" or (other["control"] == "light" and
                                                  (other["light"] == "red" or
                                                   (other["light"] is None and other["from"] in ("left", "right")))):
                    # Can it still stop at its line?  Then it will (it has the stop sign / red light).
                    # A car just moving off from its line has stopped already: it is going.
                    will_stop = other["entry_m"] > 4.0 and speed * speed / (2.0 * 4.5) + 1.0 < other["entry_m"]
                if will_stop and not other["inside"]:
                    continue
                if not other["inside"] and not collision_only and not self._gives_way_to(ours, other, turning_left):
                    continue                       # we have right of way: it must wait for us
                # Same place, same time?
                t_in = _time_to_cover(our_in - 1.0, our_speed, 1.8, our_top)
                t_out = _time_to_cover(our_out + 2.0 * our_half.x + 1.0, our_speed, 1.8, our_top)
                top = speed if speed >= 3.0 else max(speed, 8.0)    # moving off: it speeds up
                o_in = _time_to_cover(their_in - extent.x - 1.0, speed, 2.0, top)
                o_out = _time_to_cover(their_out + extent.x + 1.0, speed, 2.0, top)
                if merging:                        # into the same lane: keep a gap either way
                    lag = margin + max(0.0, speed - our_top) / 2.0
                    clash = t_in - margin < o_in < t_in + lag
                else:
                    clash = o_in < t_out + margin and o_out + margin > t_in
                if clash:
                    return vehicle, our_in
        return None, 0.0

    @staticmethod
    def _gives_way_to(ours: str, other: Dict[str, Any], turning_left: bool) -> bool:
        """The rules of the road: must we let this approaching (not yet stopping) vehicle go first?"""
        side, control = other["from"], other["control"]
        if ours in ("stop", "right_on_red"):
            return True                            # everyone with right of way (stopped cars: arrival order)
        if control in ("stop", "light") and ours in ("priority", "green", "uncontrolled"):
            # It has a stop sign / red light but will not stop in time (or has just pulled out): let it.
            if ours == "green" and side == "oncoming" and other["light"] != "red":
                return turning_left                # oncoming on green: only when we turn left across it
            return True
        if ours == "green":
            return turning_left and side == "oncoming"
        if ours == "priority":
            return turning_left and side == "oncoming"   # both on the through road
        return side == "right" or (turning_left and side == "oncoming")   # no signs: yield to the right

    # --- background traffic gives the AV its turn ----------------------------

    def _referee_intersection(self) -> None:
        """Make CARLA's background cars respect the AV's right of way.

        The Traffic Manager's cars take turns at stop signs only among themselves:
        they stop, then pull out without regard for the AV.  So while it is the AV's
        turn -- the AV has decided to go (its stop made, nobody to give way to), or
        it is in the intersection (in AV mode or driven by the operator) -- every
        background car that could still stop before the intersection and whose way
        would cross the AV's is told to wait (Traffic Manager target speed 0), and is
        let go as soon as the AV is through.  Cars already in the intersection, or
        too close to stop, are not held: the AV gives way to those itself."""
        if self._traffic_manager is None or not settings.NPC_YIELD_TO_AV or self.route is None:
            self._release_npcs()
            return
        front = self.state.route_traveled_m + self.ego.bounding_box.extent.x
        junction = next((j for j in self._route_junctions()
                         if j["entry_m"] <= front + 25.0 and front < j["exit_m"] + 1.0), None)
        if junction is None:
            self._release_npcs()
            return
        to_entry, speed = junction["entry_m"] - front, self.state.speed_mps
        inside = to_entry <= 0.0
        yielding = self.state.waiting_for in ("cross traffic", "space after intersection", "stop sign", "red light")
        # Standing before the intersection for anything else (the car ahead, a queue, a
        # pedestrian...): the AV is not about to go, so nobody waits for it -- holding the
        # cross traffic then (also on its green light) only stopped traffic for nothing.
        held_back = not inside and speed < 1.0 and self.state.waiting_for != ""
        if self.mode in (DrivingMode.AUTONOMOUS, DrivingMode.PULLING_OVER):
            our_turn = inside or (not yielding and not held_back and to_entry < max(6.0, speed * 2.5) and
                                  (junction["stop_m"] is None or junction["stop_done"] or junction["signalized"]))
            if self._referee_for is junction and not yielding and not held_back:
                our_turn = True                       # once it is our turn, it stays ours until we are through
        elif self.mode == DrivingMode.MANUAL:
            our_turn = inside or (speed > 1.0 and to_entry < max(5.0, speed * 2.0))
        else:
            our_turn = False
        if not our_turn:
            self._referee_for = None
            self._release_npcs()
            return
        self._referee_for = junction
        path = self._our_path(junction, front)
        keep, now = set(), time.monotonic()
        half = self.ego.bounding_box.extent
        for car in self._npc_cars:
            try:
                if not car.is_alive:
                    continue
                velocity = car.get_velocity()
                paths = self._vehicle_paths(car, junction)
            except RuntimeError:
                continue
            car_speed = math.hypot(velocity.x, velocity.y)
            held = car.id in self._npc_held
            if car.id in self._npc_held_enough or car.id in self._npc_bypass:
                continue                              # (driving around an obstacle: let it finish)
            for other in paths:
                if other["inside"] or other["from"] == "same" or other["entry_m"] > 30.0:
                    continue                          # (far away: dealt with once it gets near)
                meet = _first_conflict(path, other["points"], half.y + car.bounding_box.extent.y + 0.5)
                if meet is None or meet[1] + 2.0 * half.x < 0.0:
                    continue                          # never meets us / we are past that point already
                # Like a driver who sees the AV take its turn: ease off and stop at the line.
                can_stop = car_speed < 0.5 or car_speed * car_speed / (2.0 * 2.5) + 2.0 < other["entry_m"]
                if held or can_stop:
                    keep.add(car.id)
                    self._hold_npc(car, now, other["entry_m"])
                    break
        self._release_npcs(keep, now)

    def _keep_traffic_off_obstacles(self) -> None:
        """CARLA's background cars only see vehicles, not cones, barriers or debris -- and
        they never drive around anything, not even a vehicle standing in their lane.  For
        every background car with a scene obstacle on its way (along the lane it will
        really follow, by the obstacle's real size):

        * room to pass inside its lane: it moves over a little and drives past;
        * a free lane its way: it changes lanes (only into a lane checked to be free);
        * otherwise it slows to stop before the obstacle and, after a look, goes around it
          through the next lane -- the oncoming one too -- once that is clear well past
          the obstacle (one car at a time), then back into its lane, like a driver at a
          double-parked truck.  It never waits there for good.

        Obstacles beside its way (a cone at the curb) do not stop it at all."""
        if self._traffic_manager is None or not self._npc_cars:
            return
        now = time.monotonic()
        for car_id in list(self._npc_bypass):
            self._continue_npc_bypass(car_id, now)
        obstacles = [a for a in self.spawned if a.id in self.scene_actor_ids and not a.type_id.startswith("walker.")]
        # Background cars standing for good (after a bump, ...): driven around like a
        # broken-down car, not queued behind for good.
        obstacles += [c for c in self._npc_stuck.values() if c.id not in self._npc_bypass and c.is_alive]
        blocked = {}
        for car in self._npc_cars if obstacles else ():
            if car.id in self._npc_held or car.id in self._npc_bypass:
                continue                                  # the intersection referee / a way around has it
            try:
                if not car.is_alive:
                    continue
                here = car.get_location()
                if all(here.distance(obstacle.get_location()) > 50.0 for obstacle in obstacles):
                    continue                              # (nothing near: no need to look closer)
            except RuntimeError:
                continue
            hit = self._npc_obstacle_ahead(car, self._npc_path(car, 45.0), [o for o in obstacles if o.id != car.id])
            if hit is None or hit["near"] > 40.0:
                continue
            blocked[car.id] = car
            self._approach_obstacle(car, hit, now)
        for car_id, car in list(self._npc_blocked.items()):
            if car_id not in blocked and car_id not in self._npc_held and car_id not in self._npc_bypass:
                self._npc_normal_speed(car)
        self._npc_blocked = blocked
        self._npc_obstacle_lane_changed = {i: v for i, v in self._npc_obstacle_lane_changed.items() if i in blocked}
        self._npc_obstacle_since = {i: v for i, v in self._npc_obstacle_since.items() if i in blocked}

    def _approach_obstacle(self, car, hit: Dict[str, Any], now: float) -> None:
        """One background car with a scene obstacle on its way (see _keep_traffic_off_obstacles)."""
        half = car.bounding_box.extent
        lane_width = hit["lane_width"]
        room = max(0.0, lane_width / 2.0 - half.y)       # how far it can move over and stay in its lane
        margin = settings.NPC_OBSTACLE_CLEARANCE_METERS
        left = hit["left"] - half.y - margin              # lane offset (negative: left) passing it on its left
        right = hit["right"] + half.y + margin            # ... on its right
        go_around = settings.NPC_GO_AROUND_OBSTACLES
        # 1. Room inside its own lane: move over a little and drive past.
        if go_around and min(-left, right) <= room:
            if hit["near"] >= 25.0 or self._start_npc_bypass(car, hit, left if -left <= right else right, now,
                                                             around=False):
                return
        # 2. A free lane its way: change lanes -- away from the obstacle first, never into
        #    a lane the obstacle (or the ones next to it) takes up too.
        if now >= self._npc_obstacle_lane_changed.get(car.id, 0.0):
            centre = (hit["left"] + hit["right"]) / 2.0
            for to_right in ((centre < 0.0), (centre >= 0.0)):
                lane = lane_width if to_right else -lane_width
                if hit["left"] < lane + half.y + margin and hit["right"] > lane - half.y - margin:
                    continue                              # that lane is blocked there too
                if self._npc_change_lane_safely(car, to_right=to_right):
                    break
            self._npc_obstacle_lane_changed[car.id] = now + 2.0      # (CARLA may drop it: ask again)
        # 3. Meanwhile slow to a stop well before it (room to steer around it later).
        stop_room = hit["near"] - 8.0
        kmh = 3.6 * math.sqrt(2.0 * 2.5 * max(0.0, stop_room))
        try:
            limit = car.get_speed_limit() * (1.0 - settings.NPC_SPEED_BELOW_LIMIT_PERCENT / 100.0)
            self._traffic_manager.set_desired_speed(car, min(limit, kmh) if kmh > 4.0 else 0.0)
            velocity = car.get_velocity()
        except (AttributeError, RuntimeError, TypeError):
            return
        # 4. Standing right behind it: after a look, go around it through the next lane.
        if math.hypot(velocity.x, velocity.y) > 0.5 or hit["near"] > 12.0:
            self._npc_obstacle_since.pop(car.id, None)
            return
        since = self._npc_obstacle_since.setdefault(car.id, now)
        if go_around and now - since >= settings.NPC_GO_AROUND_WAIT_SECONDS and -left <= lane_width + room \
                and self._npc_can_go_around(car, hit, left):
            self._start_npc_bypass(car, hit, left, now, around=True)

    def _npc_path(self, car, length: float, behind: float = 0.0) -> List[Any]:
        """The waypoints of a background car's lane ahead of it, up to ``length`` metres or
        to the next fork (which way it takes there is not known until it is through);
        ``behind``: starting that far back (if the lane behind it is unambiguous).
        (Not the Traffic Manager's own plan: get_all_actions reads it from another thread
        without a lock, and only gives the points where its manoeuvre changes.)"""
        try:
            points = [self.map.get_waypoint(car.get_location())]
            if points[0] is None:
                return []
            total = 0.0
            while behind > 0.0 and -total < behind:       # back along its own lane, while unambiguous
                before = points[0].previous(2.0)
                if len(before) != 1:
                    break
                points.insert(0, before[0])
                total -= 2.0
            while total < length and len(points) < 400:
                following = points[-1].next(2.0)
                if len(following) != 1:
                    break                                 # a fork: which way it goes is not known yet
                total += 2.0
                points.append(following[0])
        except RuntimeError:
            return []
        return points

    def _npc_obstacle_ahead(self, car, path: List[Any], obstacles: List[Any]) -> Optional[Dict[str, Any]]:
        """The scene obstacle in a background car's way along ``path`` (with any others right
        next to it: a row of cones, barriers and a sign), or None.  Distances are from the
        car's front ("near"/"far" edge), sides in metres right of its lane's centre."""
        if len(path) < 2:
            return None
        route = _Route(path)
        try:
            here = car.get_location()
            half = car.bounding_box.extent
        except RuntimeError:
            return None
        car_m = route.project(here.x, here.y)[0]
        front = car_m + half.x
        margin = settings.NPC_OBSTACLE_CLEARANCE_METERS
        pieces, in_way = [], []
        for actor in obstacles:
            try:
                location = actor.get_location()
                yaw = actor.get_transform().rotation.yaw
            except RuntimeError:
                continue
            along, lateral, index = route.project(location.x, location.y)
            if along <= route.cumulative[0] + 0.01 or along >= route.end_distance - 0.01:
                continue                                  # not beside its way (before or past it)
            along_half = _across(actor, yaw - path[index].transform.rotation.yaw + 90.0)
            across_half = _across(actor, yaw - path[index].transform.rotation.yaw)
            if along + along_half < front - 0.5 or abs(lateral) > 2.5 * path[index].lane_width:
                continue                                  # behind its front already / far off the road
            piece = (along - along_half - front, along + along_half - front,
                     lateral - across_half, lateral + across_half, actor)
            pieces.append(piece)
            if abs(lateral) - across_half < half.y + margin:
                in_way.append(piece)
        if not in_way:
            return None
        in_way.sort(key=lambda piece: piece[0])
        near, far, left, right, first = in_way[0]
        members = [first]
        grew = True
        while grew:                                       # everything right next to it belongs to it
            grew = False
            for piece in pieces:
                if piece[4] not in members and piece[0] <= far + 15.0 and piece[1] >= near - 3.0:
                    near, far = min(near, piece[0]), max(far, piece[1])
                    left, right = min(left, piece[2]), max(right, piece[3])
                    members.append(piece[4])
                    grew = True
        index = route.index_at(front + max(0.0, near))
        return {"near": near, "far": far, "left": left, "right": right, "actors": members,
                "lane_width": path[index].lane_width, "path": path}

    def _npc_can_go_around(self, car, hit: Dict[str, Any], offset: float) -> bool:
        """May this background car (stopped behind the obstacle) go around it through the
        lane on its left now?  Only first in line, not at an intersection, with a driving
        lane there all along, and that lane clear (both directions) well past the obstacle;
        one car at a time per obstacle."""
        members = {actor.id for actor in hit["actors"]}
        if any(state["around"] and (members | {car.id}) & {actor.id for actor in state["actors"]}
               for state in self._npc_bypass.values()):
            return False                                  # someone is going around it (or this car) already
        reach = hit["far"] + settings.NPC_GO_AROUND_CLEAR_METERS
        path = self._npc_path(car, reach + 15.0, behind=25.0)
        if len(path) < 2:
            return False
        route = _Route(path)
        try:
            here, half = car.get_location(), car.bounding_box.extent
        except RuntimeError:
            return False
        car_m = route.project(here.x, here.y)[0]
        front = car_m + half.x
        back_in = front + hit["far"] + 2.0 * half.x + 12.0          # back in its lane by here
        if route.end_distance < back_in:
            return False                                  # an intersection before it is back in its lane
        for waypoint, metres in zip(path, route.cumulative):
            if metres > back_in:
                break
            if metres >= car_m - 2.0 and (waypoint.is_junction or _lanes_over(waypoint, -1, driving_only=True) is None):
                return False                              # at an intersection, or no lane to use
        lane_width = hit["lane_width"]
        band = (offset - half.y - 1.2, -lane_width / 2.0 + 0.3)     # the part of the road it will use
        others = [v for v in self.world.get_actors().filter("vehicle.*") if v.id != car.id] + list(self._parked_cars) \
            + [a for a in self.spawned if a.id in self.scene_actor_ids and not a.type_id.startswith("walker.")]
        for other in others:
            if other.id in members:
                continue
            try:
                location = other.get_location()
                yaw = other.get_transform().rotation.yaw
            except RuntimeError:
                continue
            along, lateral, index = route.project(location.x, location.y)
            width = _across(other, yaw - path[index].transform.rotation.yaw)
            if along >= route.end_distance - 0.01:
                if location.distance(path[-1].transform.location) < 30.0:
                    return False                          # coming up just past the stretch we can see
                continue
            if along <= route.cumulative[0] + 0.01:
                continue                                  # well behind it
            if car_m - 20.0 < along < front + reach and band[0] - width < lateral < band[1] + width:
                return False
            if front < along < front + hit["near"] and abs(lateral) < lane_width / 2.0:
                return False                              # not first in line: just follow
        for walker in self.world.get_actors().filter("walker.*"):
            try:
                location = walker.get_location()
            except RuntimeError:
                continue
            along, lateral, _ = route.project(location.x, location.y)
            if car_m < along < front + hit["far"] + 10.0 and band[0] - 1.0 < lateral < band[1] + 1.0:
                return False
        return True

    def _start_npc_bypass(self, car, hit: Dict[str, Any], offset: float, now: float, around: bool) -> bool:
        """Steer a background car past the obstacle with a sideways offset in its lane (the
        Traffic Manager keeps following its lane and the cars ahead in it).  False: not
        possible here (an intersection before it is past, or a CARLA older than 0.9.14,
        whose Traffic Manager has no lane offset: it would drive straight on)."""
        if not hasattr(self._traffic_manager, "vehicle_lane_offset"):
            return False
        try:
            half = car.bounding_box.extent
            here = car.get_location()
        except RuntimeError:
            return False
        path = self._npc_path(car, hit["far"] + 2.0 * half.x + 30.0)
        if len(path) < 2:
            return False
        route = _Route(path)
        car_m = route.project(here.x, here.y)[0]
        front = car_m + half.x
        until = front + hit["far"] + half.x + 3.0            # its centre this far: back to its lane
        if route.end_distance < until + 8.0:
            return False                                  # (an intersection comes first)
        vehicles = [a for a in hit["actors"] if a.type_id.startswith("vehicle.")]
        for vehicle in vehicles:                          # it brakes for anything in its lane -- not for
            try:                                          # the one it is driving around
                self._traffic_manager.collision_detection(car, vehicle, False)
            except (AttributeError, RuntimeError, TypeError):
                pass
        self._npc_bypass[car.id] = {"car": car, "route": route, "offset": offset, "around": around,
                                    "start": front, "near": front + max(0.0, hit["near"]), "until": until,
                                    "actors": hit["actors"], "vehicles": vehicles, "since": now,
                                    "applied": None, "half": half}
        self._npc_obstacle_since.pop(car.id, None)
        if around:
            print("[carla] A background car goes around a scene obstacle ({}) through the next lane.".format(
                _describe(hit["actors"][0])))
        self._continue_npc_bypass(car.id, now)
        return True

    def _continue_npc_bypass(self, car_id: int, now: float) -> None:
        """Move over gradually before the obstacle, keep the offset past it, then back to the
        lane's centre.  Going around through the next lane it drives slowly and stops for
        anything that comes into that lane (the Traffic Manager does not look there)."""
        state = self._npc_bypass[car_id]
        car, route, half = state["car"], state["route"], state["half"]
        try:
            if not car.is_alive:
                del self._npc_bypass[car_id]
                return
            here = car.get_location()
        except RuntimeError:
            del self._npc_bypass[car_id]
            return
        centre = route.project(here.x, here.y)[0]
        front = centre + half.x
        if centre >= state["until"]:
            share = 1.0 - (centre - state["until"]) / 8.0                       # back over 8 m
        elif state["around"]:
            share = 1.0          # from a standstill: steers over at once (the Traffic Manager aims 3 m ahead)
        else:
            ramp = max(3.0, state["near"] - 1.0 - state["start"])
            share = max(0.25, min(1.0, (front - state["start"]) / ramp))       # fully over at the obstacle
        committed = front > state["near"] - 0.5           # alongside the obstacle: no way back now
        if share <= 0.0 or centre >= route.end_distance - 1.0 or (now - state["since"] > 60.0 and not committed):
            self._end_npc_bypass(car_id)
            return
        offset = state["offset"] * share
        manager = self._traffic_manager
        try:
            if state["applied"] is None or abs(offset - state["applied"]) > 0.05:
                manager.vehicle_lane_offset(car, offset)
                state["applied"] = offset
            if state["around"]:
                velocity = car.get_velocity()
                speed = math.hypot(velocity.x, velocity.y)
                # Something coming into that lane: still behind the obstacle, it gets back into
                # its lane and waits for the next clear moment; alongside it, it drives on out
                # of the other's way (stopping only right in front of it), like a driver.
                reach = front + (3.0 if committed else 6.0 + speed * speed / 8.0)
                taken = self._bypass_lane_taken(car, state, front, reach)
                if taken and not committed:
                    self._end_npc_bypass(car_id)
                    self._npc_obstacle_since[car_id] = now
                    return
                kmh = 0.0 if taken else (settings.NPC_GO_AROUND_SPEED_KMH if committed else 8.0)
                manager.set_desired_speed(car, kmh)
            else:
                limit = car.get_speed_limit() * (1.0 - settings.NPC_SPEED_BELOW_LIMIT_PERCENT / 100.0)
                manager.set_desired_speed(car, min(limit, 2.0 * settings.NPC_GO_AROUND_SPEED_KMH))
        except (AttributeError, RuntimeError, TypeError):
            pass

    def _bypass_lane_taken(self, car, state: Dict[str, Any], front: float, reach: float) -> bool:
        """Is anything (a vehicle, a pedestrian) in the part of the next lane this car is
        about to drive through, between its front and ``reach``?"""
        route, half = state["route"], state["half"]
        lo, hi = min(state["offset"], 0.0) - half.y - 0.8, max(state["offset"], 0.0) + half.y + 0.8
        skip = {car.id} | {actor.id for actor in state["actors"]}
        actors = self.world.get_actors()
        for other in list(actors.filter("vehicle.*")) + list(actors.filter("walker.*")):
            if other.id in skip:
                continue
            try:
                location = other.get_location()
            except RuntimeError:
                continue
            along, lateral, _ = route.project(location.x, location.y)
            if front - 1.0 < along < reach and lo < lateral < hi and abs(lateral) > 1.0:
                return True                               # (straight ahead in its lane: the TM brakes itself)
        return False

    def _end_npc_bypass(self, car_id: int) -> None:
        state = self._npc_bypass.pop(car_id, None)
        if state is None:
            return
        car = state["car"]
        try:
            self._traffic_manager.vehicle_lane_offset(car, 0.0)
            for vehicle in state["vehicles"]:
                self._traffic_manager.collision_detection(car, vehicle, True)
        except (AttributeError, RuntimeError, TypeError):
            pass
        self._npc_normal_speed(car)

    def _npc_normal_speed(self, car) -> None:
        """Back to its everyday speed (NPC_SPEED_BELOW_LIMIT_PERCENT below the limit)."""
        try:
            if car.is_alive:
                self._traffic_manager.vehicle_percentage_speed_difference(car, settings.NPC_SPEED_BELOW_LIMIT_PERCENT)
        except (AttributeError, RuntimeError):
            pass

    def _npc_change_lane_safely(self, car, to_right: bool) -> bool:
        """Ask the Traffic Manager to move a background car one lane over -- but only if
        that lane is really free beside and around it.  (CARLA's force_lane_change does
        not look: it moves the car over even into another car, e.g. the AV.)"""
        try:
            location = car.get_location()
            here = self.map.get_waypoint(location)
        except RuntimeError:
            return False
        if here is None or here.is_junction:
            return False
        target = here.get_right_lane() if to_right else here.get_left_lane()
        if target is None or target.lane_type != carla.LaneType.Driving or (target.lane_id > 0) != (here.lane_id > 0):
            return False
        allowed = getattr(here, "lane_change", None)        # the road markings (CARLA honours them)
        change = getattr(carla, "LaneChange", None)
        if allowed is not None and change is not None and allowed not in (
                change.Both, change.Right if to_right else change.Left):
            return False
        forward = here.transform.get_forward_vector()
        center = target.transform.location
        others = [v for v in self.world.get_actors().filter("vehicle.*") if v.id != car.id] + self._parked_cars
        for other in others:
            try:
                spot = other.get_location()
            except RuntimeError:
                continue
            along = (spot.x - location.x) * forward.x + (spot.y - location.y) * forward.y
            across = abs((spot.x - center.x) * forward.y - (spot.y - center.y) * forward.x)
            near = 25.0 if other.id == self.ego.id else 15.0          # extra room around the AV
            if -near < along < near + 5.0 and across < target.lane_width / 2.0 + 1.2:
                return False
        try:
            self._traffic_manager.force_lane_change(car, to_right)      # CARLA: True = to the right
        except (AttributeError, RuntimeError):
            return False
        return True

    def _hold_npc(self, car, now: float, to_line: float = 0.0) -> None:
        """Slow a background car smoothly to a stop at its line (about 2.5 m/s^2)."""
        method = "speed"
        kmh = 3.6 * math.sqrt(2.0 * 2.5 * max(0.0, to_line - 4.5))   # (its centre stops ~4.5 m before)
        try:                                         # never faster than it would drive anyway
            kmh = min(kmh, car.get_speed_limit() * (1.0 - settings.NPC_SPEED_BELOW_LIMIT_PERCENT / 100.0))
        except (AttributeError, RuntimeError, TypeError):
            pass
        previous = self._npc_held.get(car.id)
        try:
            self._traffic_manager.set_desired_speed(car, kmh if kmh > 5.0 else 0.0)
        except (AttributeError, RuntimeError):
            method = "brake"                         # older Traffic Manager: take the wheel briefly
            try:
                car.set_autopilot(False, self._traffic_manager.get_port())
                car.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
            except RuntimeError:
                return
        self._npc_held[car.id] = (car, method, previous[2] if previous else now)

    def _release_npcs(self, keep=(), now: Optional[float] = None) -> None:
        """Let the held background cars go (all but ``keep``; never held for too long)."""
        now = time.monotonic() if now is None else now
        if not keep:
            self._npc_held_enough = set()               # the AV's turn is over
        for car_id, (car, method, since) in list(self._npc_held.items()):
            if car_id in keep and now - since >= settings.NPC_YIELD_MAX_SECONDS:
                self._npc_held_enough.add(car_id)
            elif car_id in keep:
                if method == "brake":
                    try:
                        car.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
                    except RuntimeError:
                        pass
                continue
            del self._npc_held[car_id]
            try:
                if not car.is_alive:
                    continue
                if method == "speed":
                    self._traffic_manager.vehicle_percentage_speed_difference(car, settings.NPC_SPEED_BELOW_LIMIT_PERCENT)
                else:
                    car.set_autopilot(True, self._traffic_manager.get_port())
            except (AttributeError, RuntimeError):
                pass

    def _update_turn_signal(self) -> None:
        """Signal like a driver must: right while pulling over, the side of a lane
        change (before and while changing), and the turn's side before a turning
        intersection.  Hazard lights, when on, take precedence."""
        if self.ego is None or self.state.hazard_lights_on:
            return
        wanted = None
        if self.mode == DrivingMode.PULLING_OVER and self._parking is not None and \
                (self._parking["spot"] is not None or self._parking["phase"] != "seek"):
            wanted = "right"                       # heading for the curb spot it found
        elif self.mode == DrivingMode.AUTONOMOUS and self._pull_out is not None:
            wanted = "left"                        # leaving the curb
        elif self.mode in (DrivingMode.AUTONOMOUS, DrivingMode.PULLING_OVER) and self.route is not None:
            changed_at, changed_to = self._lane_changed
            if self.lane_target != self.lane_offset:
                wanted = "right" if self.lane_target > self.lane_offset else "left"
            elif time.monotonic() - changed_at < 3.0:
                wanted = changed_to
            else:
                front = self.state.route_traveled_m + self.ego.bounding_box.extent.x
                for junction in self._route_junctions():
                    if junction["entry_m"] - 30.0 <= front <= junction["exit_m"] and abs(junction["turn"]) > 30.0:
                        wanted = "right" if junction["turn"] > 0 else "left"
                        break
        if wanted == self._blinker:
            return
        self._blinker = wanted
        try:
            both = int(carla.VehicleLightState.LeftBlinker) | int(carla.VehicleLightState.RightBlinker)
            lights = int(self.ego.get_light_state()) & ~both
            if wanted is not None:
                lights |= int(carla.VehicleLightState.LeftBlinker if wanted == "left"
                              else carla.VehicleLightState.RightBlinker)
            self.ego.set_light_state(carla.VehicleLightState(lights))
        except (AttributeError, RuntimeError, TypeError):
            pass

    def _waiting_at_line(self, vehicle, junction: Dict[str, Any]) -> bool:
        """Is this vehicle standing in a lane that runs into this intersection, at its line
        (not parked at the side, not in our own lane in front of us)?"""
        lane = self.map.get_waypoint(vehicle.get_location())
        if lane is None or lane.is_junction or junction.get("id") is None:
            return False
        location, center = vehicle.get_location(), lane.transform.location
        right = lane.transform.get_right_vector()
        if abs((location.x - center.x) * right.x + (location.y - center.y) * right.y) > 1.3:
            return False                                   # at the side of the road: parked
        heading = lane.transform.get_forward_vector()
        ours = self.ego.get_transform().get_forward_vector()
        if heading.x * ours.x + heading.y * ours.y > 0.85:
            return False                                   # our own direction: queue ahead / behind us
        return any(ahead.is_junction and ahead.get_junction().id == junction["id"]
                   for distance in (2.0, 4.0, 6.0, 8.0, 10.0) for ahead in lane.next(distance))

    def _track_arrivals(self, junction: Dict[str, Any], now: float) -> None:
        """Remember when each other car came to a stop at its line (for arrival order)."""
        arrivals = junction.setdefault("arrivals", {})
        center, radius = junction["center"], junction["radius"]
        waiting = set()
        for vehicle in self.world.get_actors().filter("vehicle.*"):
            if vehicle.id == self.ego.id or vehicle.id in self.scene_actor_ids:
                continue
            location = vehicle.get_location()
            if math.hypot(center.x - location.x, center.y - location.y) > radius + 15.0:
                continue
            velocity = vehicle.get_velocity()
            if math.hypot(velocity.x, velocity.y) > 0.5 or not self._waiting_at_line(vehicle, junction):
                continue
            waiting.add(vehicle.id)
            arrivals.setdefault(vehicle.id, now)
        for vehicle_id in list(arrivals):
            if vehicle_id not in waiting:
                del arrivals[vehicle_id]                   # it has gone (or moved off: then it is cross traffic)

    def _has_priority_over_us(self, junction: Dict[str, Any], path) -> Optional[Any]:
        """At a stop: a car that stopped at its line before us, or at the same time on our
        right, and that may go where we are going (a car whose every way misses ours,
        e.g. one on our right going straight while we turn right, can go at the same time)."""
        ours = junction.get("arrived_at")
        if ours is None:
            return None                                    # we are not stopped at the line
        ego = self.ego.get_transform()
        right = ego.get_right_vector()
        # Its turn, but it does not take it (stalled, or waving us through): after a while, go.
        # (If it does move off meanwhile, the crossing check gives way to it.)
        ready = junction.get("stopped_at") or ours
        waved = time.monotonic() - max(ready, ours) > settings.STOP_SIGN_WAIT_SECONDS + settings.WAVE_THROUGH_SECONDS
        for vehicle_id, arrived in sorted(junction.get("arrivals", {}).items(), key=lambda item: item[1]):
            vehicle = self.world.get_actor(vehicle_id)
            if vehicle is None:
                continue
            if waved:
                if vehicle_id not in junction.setdefault("waved", set()):
                    junction["waved"].add(vehicle_id)
                    print("[carla] {} is not taking its turn; going.".format(_describe(vehicle)))
                continue
            offset = vehicle.get_location() - ego.location
            first = arrived < ours - 0.5
            tie_on_right = abs(arrived - ours) <= 1.0 and offset.x * right.x + offset.y * right.y > 0
            if not (first or tie_on_right):
                continue
            width = self.ego.bounding_box.extent.y + vehicle.bounding_box.extent.y + 0.5
            if any(_first_conflict(path, other["points"], width) is not None
                   for other in self._vehicle_paths(vehicle, junction)) or not path:
                return vehicle
        return None

    def _exit_blocker(self, junction: Dict[str, Any]) -> Optional[Any]:
        """A standing vehicle just behind the intersection in our lane, leaving no room for us."""
        half = self.ego.bounding_box.extent.x
        lane_width = self.route.waypoints[min(self.route_index, len(self.route.waypoints) - 1)].lane_width
        vehicles = list(self.world.get_actors().filter("vehicle.*")) + self._parked_near(junction["center"],
                                                                                          junction["radius"] + 20.0)
        for vehicle in vehicles:
            if vehicle.id == self.ego.id or vehicle.id in self.ignored_obstacles:
                continue
            velocity = vehicle.get_velocity()
            if math.hypot(velocity.x, velocity.y) > 1.0:
                continue
            location = vehicle.get_location()
            route_m, lateral, _ = self.route.project(location.x, location.y, near_index=self.route_index, window=60)
            if junction["exit_m"] - 1.0 <= route_m <= junction["exit_m"] + 2 * half + 3.0 and \
                    abs(lateral - self.lane_offset * lane_width) < 1.6:
                return vehicle
        return None

    # =====================================================================
    # Commands
    # =====================================================================

    def resume_autonomy(self, obstacles_checked: bool = True) -> None:
        if self.ego is None:
            return
        if self.mode == DrivingMode.MANUAL:
            # The operator is driving (the Resume AV button ends manual control first):
            # an automatic resume -- a task, an answer -- must not take the wheel.
            print("[carla] Resume ignored: the operator is driving manually.")
            return
        if self._passenger_at_car():
            self._resume_when_clear = obstacles_checked
            print("[carla] Waiting for the passenger to be clear of the car before driving off.")
            return
        self._resume_when_clear = None
        # Obstacles the AV is waiting at are now "checked by the operator" -- not after a
        # detour, where the operator said the way ahead is closed.
        if obstacles_checked:
            for actor in self._actors_in_path(settings.RESUME_CLEARS_OBSTACLES_WITHIN_METERS, walkers=False):
                self.ignored_obstacles.add(actor.id)
        self.agent.set_offset(0.0)
        self._agent_offset = 0.0
        self.agent.set_target_speed(self.target_speed_mph * MPH_TO_KMH)
        self._cancel_parking()                # a pull-over in progress is cancelled (part way in: back out)
        if self.mode in (DrivingMode.MANUAL, DrivingMode.PULLED_OVER, DrivingMode.ROUTE_COMPLETE,
                         DrivingMode.EMERGENCY_STOP, DrivingMode.PULLING_OVER, DrivingMode.STOPPING,
                         DrivingMode.HOLDING):
            self._replan_from_here()
        # Interrupted while pulling over at the route end: plan that pull-over again from here.
        self.route_finishing = False
        self.curb_after_m = None
        if self._overtaking is None and self._keep_lane_until_m is None:
            self.lane_target = self._lane_to_keep()   # ... and the car stays in its lane
        self._blocked_since = None
        if self._junction_asked is not None:    # the operator checked the blocked intersection: cross it
            self._junction_asked["cleared"] = True
            self._junction_asked = None
        self.mode = DrivingMode.AUTONOMOUS
        self.stop_reason = ""

    def soft_stop(self, reason: str = "") -> None:
        if self.mode == DrivingMode.MANUAL:
            print("[carla] Stop request ignored: the operator is driving manually ({}).".format(reason or "task"))
            return
        self.mode = DrivingMode.STOPPING
        self.stop_reason = reason

    def emergency_stop(self) -> None:
        self.mode = DrivingMode.EMERGENCY_STOP

    # --- pulling over -----------------------------------------------------------
    #
    # Pull Over (and the end of the route): the AV drives on -- in its lane, by all the
    # rules -- while it looks for the nearest free stretch of curb: not in or next to an
    # intersection, not taken by a parked car, an obstacle or a person.  Once it has one
    # it gets into the lane next to the curb (when safe) and, for the last metres, steers
    # itself (autosim/parking.py): an S-curve forward into a long enough gap, or a parallel
    # park into a single space between parked cars.  It stops only at the curb (or for a
    # moment beside the space it backs into), about a foot from it.

    def pull_over(self) -> None:
        if self.ego is None:
            return
        if self.mode == DrivingMode.MANUAL:
            print("[carla] Pull over ignored: the operator is driving manually.")
            return
        if self.mode in (DrivingMode.PULLING_OVER, DrivingMode.PULLED_OVER, DrivingMode.DROPPING_OFF,
                         DrivingMode.PICKING_UP, DrivingMode.ROUTE_COMPLETE):
            return                                  # already pulling over / at the curb: nothing to do
        if self._pull_out is not None and self._pull_out["phase"] != "out":
            self.mode = DrivingMode.PULLED_OVER     # still in the spot it was about to leave
            return
        if self.mode != DrivingMode.AUTONOMOUS:
            self._replan_from_here()                # e.g. after an E-STOP: continue from where the car is
        self._start_pull_over(quick=settings.QUICK_PULL_OVER)
        if settings.QUICK_PULL_OVER and not self.state.hazard_lights_on:
            self.set_hazard_lights(True, by_pull_over=True)      # (an emergency: everyone sees it at once)

    def _pull_over_at_route_end(self) -> None:
        """Pull over at the curb where the trip ends: the free spot nearest the destination
        (the waiting passenger), before or after it -- only if there is none near it, the
        next one further on."""
        self.route_finishing = True
        self._start_pull_over(not_before_m=self.destination_m - settings.ROUTE_END_SPOT_WINDOW_METERS,
                              near_m=self.destination_m)

    def _route_end_start_m(self) -> float:
        """How far before the destination the route-end pull-over starts: early enough to
        stop at a spot a little before it, from the speed the car is going."""
        speed = self.state.speed_mps
        braking = speed * speed / (2.0 * settings.PULL_OVER_DECEL_MPS2)
        return max(settings.ROUTE_END_PULL_OVER_START_METERS,
                   settings.ROUTE_END_SPOT_WINDOW_METERS + braking + 5.0)

    def _start_pull_over(self, not_before_m: float = 0.0, near_m: Optional[float] = None,
                         quick: bool = False) -> None:
        """``quick``: the operator's Pull Over -- firm braking and a sharper, quicker move to
        the curb (QUICK_PULL_OVER_*); otherwise (a trip's end) the gentle one."""
        self.curb_after_m = None
        self.pull_over_end_m = self.state.route_traveled_m
        self._pull_out = None
        self._parking = {"phase": "seek", "spot": None, "next_search": 0.0, "not_before_m": not_before_m,
                         "near_m": near_m, "skip_to_m": 0.0, "since": time.monotonic(), "searches": 0,
                         "quick": quick}
        self.agent.set_offset(0.0)
        self._agent_offset = 0.0
        self.mode = DrivingMode.PULLING_OVER
        print("[carla] Pulling over: looking for the nearest free spot at the curb.")

    @property
    def destination_m(self) -> float:
        """Where the trip ends (route_m) -- see _Route.destination_m."""
        return self.route.destination_m if self.route is not None else 0.0

    @destination_m.setter
    def destination_m(self, value: float) -> None:
        self.route.destination_m = value

    @property
    def direct_control(self) -> bool:
        """Is the AV steering itself (parking, leaving a spot, turning around) rather than BasicAgent?"""
        if self._turnaround is not None or self._pull_out is not None:
            return True
        return self._parking is not None and self._parking["phase"] != "seek"

    def _parking_lane_change(self) -> bool:
        """Is a pull-over steering the lane choice (heading for a curb spot it has found)?"""
        park = self._parking
        return self.mode == DrivingMode.PULLING_OVER and park is not None and park["spot"] is not None

    def _quick_pull_over(self) -> bool:
        return bool(self._parking is not None and self._parking.get("quick"))

    def _pull_over_decel(self) -> float:
        """Braking while pulling over (m/s^2): firm for the operator's Pull Over."""
        return settings.QUICK_PULL_OVER_DECEL_MPS2 if self._quick_pull_over() else settings.PULL_OVER_DECEL_MPS2

    def _pull_in_mps(self) -> float:
        """The speed (m/s) a pull-in into a free stretch starts at, at most."""
        mph = settings.QUICK_PULL_IN_SPEED_MPH if self._quick_pull_over() else settings.PULL_IN_SPEED_MPH
        return min(self.target_speed_mph, mph) * MPH_TO_MPS

    def _pull_in_lateral_accel(self) -> float:
        return settings.QUICK_PULL_IN_LATERAL_ACCEL_MPS2 if self._quick_pull_over() else \
            settings.PULL_IN_LATERAL_ACCEL_MPS2

    def _pull_in_stop_decel(self) -> float:
        return settings.QUICK_PULL_IN_STOP_DECEL_MPS2 if self._quick_pull_over() else PULL_IN_STOP_DECEL

    def _pull_over_speed_cap_kmh(self) -> float:
        """Looking for a spot: no faster than CURB_SEARCH_SPEED_MPH; with one ahead, slowing
        down (PULL_OVER_DECEL_MPS2) so the car is at its entry speed where it starts to steer in."""
        cap = settings.CURB_SEARCH_SPEED_MPH * MPH_TO_MPS
        park = self._parking
        if park is not None and park["spot"] is not None:
            slow = min(self.target_speed_mph, settings.PULL_OVER_SPEED_MPH) * MPH_TO_MPS
            if park["spot"]["kind"] == "drive_in":
                slow = max(slow, self._pull_in_mps(), park["spot"].get("entry_mps") or 0.0)
            to_start = max(0.0, park["spot"]["start_m"] - self.state.route_traveled_m)
            # A spot found: on toward it at speed and brake for it like a driver (not
            # crawling there at the search speed).
            cap = math.sqrt(slow * slow + 2.0 * settings.PULL_OVER_DECEL_MPS2 * to_start)
            # (begun braking at once and gently; firmer -- up to _pull_over_decel -- only for
            # a spot close ahead: the spots it can still reach are worked out with that)
            merge = self._merge_speed()
            if merge is not None:
                cap = merge                                # (the spot moves on until it is in that lane)
                wait = self._wait_before_trip_end_spot(park)
                if wait is not None:
                    cap = min(cap, wait)                   # (... but not past the waiting passenger)
        return min(self.target_speed_mph * MPH_TO_MPS, cap) * 3.6

    def _wait_before_trip_end_spot(self, park: Dict[str, Any]) -> Optional[float]:
        """Moving over through traffic for the spot beside the waiting passenger (the trip's
        end): the speed (m/s) that stops the car before that spot, with room to move over --
        it waits there with the blinker for a gap (TRIP_END_MERGE_WAIT_SECONDS at most)
        rather than drive on past them.  None: not such a spot, or waited long enough."""
        near, spot = park.get("near_m"), park["spot"]
        lanes_to_go = spot["lanes"] - self.lane_offset
        if near is None or lanes_to_go <= 0 or park.get("merge_wait_over") or \
                abs(spot["route_m"] - near) > settings.ROUTE_END_SPOT_WINDOW_METERS:
            return None
        if self.state.speed_mps < 0.3:
            now = time.monotonic()
            since = park.setdefault("merge_wait_since", now)
            if now - since > settings.TRIP_END_MERGE_WAIT_SECONDS:
                park["merge_wait_over"] = True
                print("[carla] No gap in the curb lane for {:.0f} s: on to the next free spot{}.".format(
                    now - since, " (the passenger walks over to it)" if self.route_end_action == "pickup" else ""))
                return None
            self.state.waiting_for = "a gap in the curb lane"
        stop_at = spot["start_m"] - lanes_to_go * (self._lane_change_length() + 6.0) - 1.0
        return math.sqrt(2.0 * settings.PULL_OVER_DECEL_MPS2 * max(0.0, stop_at - self.state.route_traveled_m))

    def _merge_speed(self) -> Optional[float]:
        """Moving over to the curb lane through traffic, like a driver: the speed (m/s) that
        lines the AV up with a gap in that lane, or None (no car in the way of the lane change).

        It picks the nearest gap long enough to merge into -- preferring one behind, as the
        AV is slowing down to stop anyway -- and eases off (or keeps up) until it is beside
        it.  Without this it drove along beside a slow queue, or stayed beside a car in its
        blind spot, and never got in."""
        blocker = self._lane_blocker
        if blocker is None or isinstance(blocker, str) or self.lane_target <= self.lane_offset:
            return None
        if not self._is_traffic(blocker):
            return None                                    # (a stalled car, an obstacle: the usual rules)
        lanes = self.lane_offset + 1
        traffic = self._lane_traffic(lanes)
        if not traffic:
            return None
        behind_need = settings.LANE_CHANGE_GAP_BEHIND_METERS
        best = None
        cars = [(-1e9, None)] + [(rel, speed) for rel, speed in traffic] + [(1e9, None)]
        for (rear, rear_speed), (front, front_speed) in zip(cars, cars[1:]):
            speed = rear_speed if rear_speed is not None else front_speed
            low = rear + behind_need
            high = front - (6.0 + 0.7 * max(0.0, speed - 1.0))     # (the gaps _vehicle_in_lane wants)
            if high < low:
                continue                                    # too short to merge into
            if low <= 0.0 <= high:
                wanted, cost = speed, 0.0                   # beside it already: keep its pace
            elif high < 0.0:
                wanted, cost = speed - max(1.0, min(3.0, -0.5 * high)), -high      # drop back to it
            else:
                wanted, cost = speed + max(1.0, min(3.0, 0.5 * low)), 1.5 * low    # move up to it
            if best is None or cost < best[1]:
                best = (wanted, cost)
        if best is None:
            return None
        # (never standing in the street for it: in a queue too tight to merge into, the AV
        # rolls on slowly beside it until a gap opens up)
        return max(1.0, min(best[0], self.target_speed_mph * MPH_TO_MPS))

    def _is_traffic(self, actor) -> bool:
        """Background traffic, or any vehicle on the move (not a parked / stalled one)."""
        if any(actor.id == car.id for car in self._npc_cars):
            return True
        try:
            velocity = actor.get_velocity()
        except (AttributeError, RuntimeError):
            return False
        return math.hypot(velocity.x, velocity.y) > 0.5 and actor.type_id.startswith("vehicle.")

    def _lane_traffic(self, lanes: int) -> List[Tuple[float, float]]:
        """(metres ahead of the AV, speed) of the traffic within 60 m in the lane ``lanes``
        right of the route's, from behind to ahead."""
        route, traveled = self.route, self.state.route_traveled_m
        lane_width = route.waypoints[min(self.route_index, len(route.waypoints) - 1)].lane_width
        ego = self.ego.get_location()
        found = []
        for actor in self.world.get_actors().filter("vehicle.*"):
            if actor.id == self.ego.id or not self._is_traffic(actor):
                continue
            try:
                location, velocity = actor.get_location(), actor.get_velocity()
            except RuntimeError:
                continue
            if location.distance(ego) > 70.0:
                continue
            route_m, lateral, _ = route.project(location.x, location.y, near_index=max(0, self.route_index - 15),
                                                window=90)
            if abs(lateral - lanes * lane_width) <= 0.6 * lane_width and abs(route_m - traveled) < 60.0:
                found.append((route_m - traveled, math.hypot(velocity.x, velocity.y)))
        return sorted(found)

    def _pull_over_step(self):
        park = self._parking
        if park is None:
            self._start_pull_over()
            park = self._parking
        if park["phase"] == "seek":
            self._plan_pull_over()
        if park["phase"] == "seek":
            control = self._drive(pulling_over=True)
            if park["spot"] is None and not self.state.waiting_for and self._parking is park:
                self.state.waiting_for = "looking for a free spot"
            elif park["spot"] is not None and self._parking is park and not self.direct_control:
                # BasicAgent slows down gently (brake <= 0.3): brake for the spot ourselves when
                # the car is faster than it should be there.
                excess = self.state.speed_mps - self._pull_over_speed_cap_kmh() / 3.6
                if excess > 0.3:
                    control.throttle = 0.0
                    if self._quick_pull_over():                # (firmly: the operator's Pull Over)
                        control.brake = max(control.brake, min(0.8, 0.25 + 0.3 * excess))
                    else:
                        control.brake = max(control.brake, min(0.6, 0.2 + 0.15 * excess))
            return control
        return self._park_step()

    def _plan_pull_over(self) -> None:
        """Scan the curb ahead for the nearest free spot (again every half second, as things
        move), keep the one found while it stays free and reachable, and take over the
        steering at its start."""
        park = self._parking
        spot = park["spot"]
        traveled = self.state.route_traveled_m
        if spot is not None and traveled >= spot["start_m"] - 0.5:
            if self._begin_parking(spot):
                return
            if traveled >= spot["start_m"] + 1.0:        # (a moment to finish a lane change)
                print("[carla] Not lined up for the curb spot in time (lane {} of {}, {:.1f} m/s); "
                      "looking further on.".format(self.lane_offset, spot["lanes"], self.state.speed_mps))
                park["spot"], park["next_search"] = None, 0.0
                park["skip_to_m"] = spot["route_m"] + 1.0
                spot = None
        now = time.monotonic()
        if now < park["next_search"] or (spot is not None and traveled > spot["start_m"] - 3.0):
            return                                       # (at its start: the parking step takes over)
        park["next_search"] = now + 0.5
        car = self._park_car()
        ready, from_d, lanes_to_go = self._pull_over_start()
        if spot is not None:
            # Still free, and still reachable braking firmly if the car is running late?
            firm, _, _ = self._pull_over_start(decel=max(settings.PULL_OVER_FIRM_DECEL_MPS2,
                                                         self._pull_over_decel() + 1.0))
            obstacles = self._route_obstacles(spot["route_m"] - 40.0, spot["route_m"] + 30.0)
            why: List[str] = []
            plan = self._spot_plan(spot["route_m"], car, obstacles, {k: v - 1.0 for k, v in firm.items()}, from_d,
                                   lanes_to_go, kinds=(spot["kind"],), why=why)
            if plan is None and spot["kind"] == "drive_in":
                # The pull-in chosen (begun from speed) still works? (The ones tried afresh
                # depend on the speed now: they used to drop a spot that was still fine.)
                plan = self._spot_plan(spot["route_m"], car, obstacles, {k: v - 1.0 for k, v in firm.items()},
                                       from_d, lanes_to_go, kinds=("drive_in",), why=why,
                                       fixed=(spot["length"], spot.get("entry_mps")))
            if plan is not None:
                if spot["start_m"] < firm[spot["kind"]] - 1.0:
                    park["spot"] = plan                  # its first start is behind us: a later one
                return
            merging = lanes_to_go > 0 and self._lane_blocker is not None and not isinstance(self._lane_blocker, str)
            if not merging:
                print("[carla] Cannot use the curb spot {:.0f} m ahead any more ({}); looking further on.".format(
                    spot["route_m"] - traveled, why[-1] if why else "?"))
            elif now - park.get("merge_said", 0.0) > 3.0:
                park["merge_said"] = now
                print("[carla] Moving over for the curb: waiting for a gap in the lane to the right ({} in the "
                      "way), at {:.1f} m/s; the spot moves on with the car.".format(
                          self.actor_names.get(getattr(self._lane_blocker, "id", None)) or
                          _describe(self._lane_blocker), self.state.speed_mps))
            park["spot"] = None
            if merging:                                  # (the same scan again: quietly)
                found = self._find_curb_spot(car, ready, from_d, lanes_to_go)
                if found is not None:
                    park["spot"] = found
                    self.pull_over_end_m = found["route_m"]
                    return
        scan: List[Tuple[float, str]] = []
        found = self._find_curb_spot(car, ready, from_d, lanes_to_go, scan)
        park["searches"] += 1
        report = self._scan_report(scan, found)
        self.last_curb_scan = report
        if found is None:
            if park["searches"] == 1 or now - park.get("reported", 0.0) > 5.0:
                print("[carla] Curb scan ({:.1f} m/s, {} lane(s) from the curb lane): {}. No free spot within "
                      "{:.0f} m yet; driving on in this lane and looking.".format(
                          self.state.speed_mps, lanes_to_go, report, settings.CURB_SPOT_SEARCH_METERS))
                park["reported"] = now
            return
        park["spot"] = found
        self.pull_over_end_m = found["route_m"]
        if self.lane_offset != found["lanes"]:
            self.lane_target = found["lanes"]           # into the lane next to the curb (when safe)
            self._overtaking, self._keep_lane_until_m = None, None
        print("[carla] Curb scan ({:.1f} m/s, {} lane(s) from the curb lane): {}.".format(
            self.state.speed_mps, lanes_to_go, report))
        print("[carla] Free curb spot {:.0f} m ahead: {}.".format(
            found["route_m"] - traveled, "pulling in" if found["kind"] == "drive_in" else
            "parallel parking into the space between parked cars"))

    def _pull_over_start(self, decel: Optional[float] = None) -> Tuple[Dict[str, float], float, int]:
        """({way: route_m where the car can start it at the earliest} for "drive_in" (steering
        in at PULL_IN_SPEED_MPH) and "parallel" (stopping beside the space at PULL_OVER_SPEED_MPH),
        the car's place across the curb lane then, lanes it must move right first).

        Like a driver, it brakes while it moves over: the earliest start is the longer of
        the braking distance (at ``decel``, default PULL_OVER_DECEL_MPS2) and the lane changes."""
        decel = decel or self._pull_over_decel()
        traveled, speed = self.state.route_traveled_m, self.state.speed_mps
        slow = min(self.target_speed_mph, settings.PULL_OVER_SPEED_MPH) * MPH_TO_MPS
        entry = max(slow, self._pull_in_mps())
        here = self.route.waypoints[min(self.route_index, len(self.route.waypoints) - 1)]
        _, curb_lanes = _rightmost_lane(here)
        lanes_to_go = max(0, curb_lanes - self.lane_offset)
        moving_over = lanes_to_go * (self._lane_change_length() + 6.0)

        def earliest(end_speed: float) -> float:
            braking = max(0.0, speed * speed - end_speed * end_speed) / (2.0 * decel)
            return traveled + max(braking, moving_over) + 1.0
        ready = {"drive_in": earliest(entry), "parallel": earliest(slow)}
        from_d = 0.0
        if lanes_to_go == 0 and self.lane_target == self.lane_offset:
            ego = self.ego.get_location()
            _, lateral, _ = self.route.project(ego.x, ego.y, near_index=self.route_index)
            lane = _lanes_over(here, curb_lanes, driving_only=True) if curb_lanes else here
            if lane is not None:
                from_d = max(-0.5, min(0.5, lateral - self._lane_lateral(here, lane)))
        return ready, from_d, lanes_to_go

    def _find_curb_spot(self, car, ready: Dict[str, float], from_d: float, lanes_to_go: int,
                        scan: Optional[List[Tuple[float, str]]] = None) -> Optional[Dict[str, Any]]:
        """The nearest spot (route_m of the car's middle when parked) the car can get into,
        scanning the curb ahead metre by metre.  With ``scan``: (route_m, why not) is added
        for every place passed over."""
        park = self._parking
        traveled = self.state.route_traveled_m
        last = traveled + settings.CURB_SPOT_SEARCH_METERS
        self._extend_route_to(last + 40.0)
        obstacles = self._route_obstacles(traveled - 30.0, last + 30.0)
        # From just ahead of the car: a space can be backed into from beside the car in front
        # of it, so its middle may be nearer than where the car can first steer in.
        spot_m = max(traveled + car.half_length + 1.0, park["not_before_m"], park["skip_to_m"])
        tried: set = set()
        near = park.get("near_m")
        if near is not None:
            # The end of a trip: the spot nearest the destination (the waiting passenger),
            # before or after it; only then on along the road.
            window = settings.ROUTE_END_SPOT_WINDOW_METERS
            places = [near + k for k in range(-int(window), int(window) + 1) if near + k >= spot_m]
            for place in sorted(places, key=lambda m: abs(m - near)):
                why = []
                plan = self._spot_plan(place, car, obstacles, ready, from_d, lanes_to_go, tried=tried, why=why)
                if plan is not None:
                    return self._heading_there_at_once(plan, car, obstacles, ready, from_d, lanes_to_go)
                if scan is not None:
                    scan.append((place, why[-1] if why else "?"))
            if scan is not None:
                scan.sort()
            spot_m = max(spot_m, near + window + 1.0)
        while spot_m <= last:
            why: List[str] = []
            plan = self._spot_plan(spot_m, car, obstacles, ready, from_d, lanes_to_go, tried=tried, why=why)
            if plan is not None:
                return self._heading_there_at_once(plan, car, obstacles, ready, from_d, lanes_to_go)
            if scan is not None:
                scan.append((spot_m, why[-1] if why else "?"))
            spot_m += 1.0
        return None

    def _heading_there_at_once(self, plan: Dict[str, Any], car, obstacles, ready: Dict[str, float], from_d: float,
                               lanes_to_go: int) -> Dict[str, Any]:
        """A pull-in found that starts only after slowing down in the lane: if one up to 3 m
        further on can start at once (steering toward the curb while braking), take that --
        the car heads for the curb right away, as the operator expects, for a metre or two more."""
        if plan["kind"] != "drive_in" or plan.get("entry_mps") or \
                self.state.speed_mps <= self._pull_in_mps() + 0.5:
            return plan
        for extra in (1.0, 2.0, 3.0):
            other = self._spot_plan(plan["route_m"] + extra, car, obstacles, ready, from_d, lanes_to_go,
                                    kinds=("drive_in",))
            if other is not None and other.get("entry_mps"):
                return other
        return plan

    def _scan_report(self, scan: List[Tuple[float, str]], found: Optional[Dict[str, Any]]) -> str:
        """The curb scan as one line: stretches ahead and why the car does not stop there."""
        traveled = self.state.route_traveled_m
        runs: List[List[Any]] = []
        for route_m, why in scan:
            if runs and runs[-1][2] == why and route_m - runs[-1][1] <= 1.5:
                runs[-1][1] = route_m
            else:
                runs.append([route_m, route_m, why])
        parts = [("{:.0f}-{:.0f} m {}" if b - a >= 1.0 else "{:.0f} m {}").format(
            *((a - traveled, b - traveled, why) if b - a >= 1.0 else (a - traveled, why))) for a, b, why in runs[:10]]
        if len(runs) > 10:
            parts.append("...")
        if found is not None:
            parts.append("FREE at {:.0f} m ({})".format(
                found["route_m"] - traveled, "pull in" if found["kind"] == "drive_in" else "back into the space"))
        return "; ".join(parts) or "nothing ahead"

    def _route_obstacles(self, from_m: float, to_m: float) -> List[Tuple[float, float, float, float, float, bool, str]]:
        """Everything to keep clear of near the route between ``from_m`` and ``to_m``, as
        (route_m, metres right of the route's lane centre, heading to the route, half length,
        half width, moving, name): vehicles, people, placed props, the map's parked cars.

        Background traffic counts as moving even while it waits (in a queue, at a light, for
        a car to turn): it drives on, so the curb scan does not give up a free spot -- or
        every spot past it -- for it.  The AV waits for it on the way (and in the spot's
        own checks) like any car in the lane."""
        route = self.route
        ego = self.ego.get_location()
        reach = max(abs(from_m - self.state.route_traveled_m), abs(to_m - self.state.route_traveled_m)) + 20.0
        window = int(reach / ROUTE_STEP_METERS) + 20
        near = max(0, self.route_index - int(max(0.0, self.state.route_traveled_m - from_m) / ROUTE_STEP_METERS) - 5)
        passengers = self._passenger_ids()
        traffic = {car.id for car in self._npc_cars}
        found, seen = [], {self.ego.id}
        actors = list(self.world.get_actors().filter("vehicle.*"))
        actors += [a for a in self.world.get_actors().filter("walker.pedestrian.*") if a.id not in passengers]
        actors += [a for a in self.spawned if a.id in self.scene_actor_ids]
        actors += self._parked_near(ego, reach)
        for actor in actors:
            if actor.id in seen:
                continue
            seen.add(actor.id)
            try:
                transform = actor.get_transform()
                velocity = actor.get_velocity()
            except RuntimeError:
                continue
            location = transform.location
            if location.distance(ego) > reach:
                continue
            route_m, lateral, index = route.project(location.x, location.y, near_index=near, window=window)
            if not from_m <= route_m <= to_m or abs(lateral) > 25.0:
                continue
            box = getattr(actor, "bounding_box", None)
            walker = actor.type_id.startswith("walker.")
            if walker or box is None:
                half_length = half_width = 0.4
            else:
                half_length, half_width = max(0.25, box.extent.x), max(0.25, box.extent.y)
            heading = (transform.rotation.yaw - route.waypoints[index].transform.rotation.yaw + 180.0) % 360.0 - 180.0
            moving = math.hypot(velocity.x, velocity.y) > (0.2 if walker else 0.5) or actor.id in traffic
            found.append((route_m, lateral, heading, half_length, half_width, moving,
                          self.actor_names.get(actor.id) or _describe(actor)))
        return found

    def _lane_lateral(self, route_waypoint, lane) -> float:
        """Metres from the route's lane centre to ``lane``'s centre, to the right."""
        right = route_waypoint.transform.get_right_vector()
        offset = lane.transform.location - route_waypoint.transform.location
        return offset.x * right.x + offset.y * right.y

    def _junction_near(self, from_m: float, to_m: float, before: float, after: float) -> bool:
        """Does the stretch from_m..to_m come within ``before`` metres of an intersection (or
        ``after`` metres past one)?"""
        return any(junction["entry_m"] - before < to_m and junction["exit_m"] + after > from_m
                   for junction in self._route_junctions())

    def _pull_in_entry_speed(self, length: float, shift: float) -> float:
        """The fastest the car may start a forward pull-in ``length`` metres long that moves it
        ``shift`` metres sideways: gentle in the bends (PULL_IN_LATERAL_ACCEL_MPS2 where the S
        is sharpest) and able to stop at its end (PULL_OVER_DECEL_MPS2, the last 4 m at
        PULL_IN_STOP_DECEL)."""
        bend = math.sqrt(self._pull_in_lateral_accel() * length * length / (6.0 * max(0.05, abs(shift))))
        stop = math.sqrt(2.0 * self._pull_in_stop_decel() * 4.0 +
                         2.0 * self._pull_over_decel() * max(0.0, length - 4.3))
        return min(bend, stop, self.target_speed_mph * MPH_TO_MPS)

    def _pull_in_length_from(self, speed: float, shift: float) -> float:
        """The shortest pull-in the car can start right away at ``speed`` (see _pull_in_entry_speed)."""
        bend = speed * math.sqrt(6.0 * max(0.05, abs(shift)) / self._pull_in_lateral_accel())
        stop = 4.3 + max(0.0, speed * speed - 2.0 * self._pull_in_stop_decel() * 4.0) / (2.0 * self._pull_over_decel())
        return max(bend, stop) + 0.2

    def _traffic_ahead_near_curb(self, obstacles, spot_m: float, lane_d: float) -> bool:
        """Anything moving (traffic, a pedestrian) in the curb lane between the car and a
        little past ``spot_m``?"""
        traveled = self.state.route_traveled_m
        for m, lateral, _, half_length, half_width, moving, _ in obstacles:
            if moving and traveled < m + half_length and m - half_length < spot_m + 12.0 \
                    and lateral + half_width > lane_d - 2.2:
                return True
        return False

    def _spot_plan(self, spot_m: float, car, obstacles, ready: Dict[str, float], from_d: float, lanes_to_go: int,
                   kinds: Sequence[str] = ("drive_in", "parallel"), tried: Optional[set] = None,
                   why: Optional[List[str]] = None,
                   fixed: Optional[Tuple[float, Optional[float]]] = None) -> Optional[Dict[str, Any]]:
        """How to get into the curb spot with the car's middle at ``spot_m``, or None if it cannot
        (and then, with ``why``, the reason is added to it).  ``ready``: for each way in
        ("drive_in", "parallel"), the route_m where the car can start it at the earliest.
        With ``tried`` (a search), a space between parked cars is checked at the places that
        suit backing in (set by the car in front), once per car in front.  ``fixed`` (length,
        entry speed or None): only that pull-in (the one already chosen)."""
        def no(reason: str) -> None:
            if why is not None:
                why.append(reason)
            return None
        route = self.route
        half = car.half_length
        if spot_m + half + 10.0 > route.end_distance:
            return no("route end")
        if self._junction_near(spot_m - half, spot_m + half, settings.CURB_CLEAR_BEFORE_INTERSECTION_METERS,
                               settings.CURB_CLEAR_AFTER_INTERSECTION_METERS):
            return no("intersection")                      # not in, or right next to, an intersection
        if self._bend(spot_m - half - 6.0, spot_m + half + 4.0) > settings.CURB_SPOT_MAX_BEND_DEG:
            return no("bend")                              # a curve: not a place to park
        index = route.index_at(spot_m)
        waypoint = route.waypoints[index]
        _, lanes = _rightmost_lane(waypoint)
        lane = _lanes_over(waypoint, lanes, driving_only=True) if lanes else waypoint
        if lane is None:
            return no("no curb lane")
        lane_d = self._lane_lateral(waypoint, lane)
        curb_d = self._curb_edge(lane)
        target_d = max(0.0, curb_d - car.half_width - settings.PULL_OVER_EDGE_MARGIN_METERS)
        traveled = self.state.route_traveled_m
        standing = [parking.Obstacle(m - spot_m, lateral - lane_d, heading, hl, hw, name=name)
                    for m, lateral, heading, hl, hw, moving, name in obstacles
                    if not moving and traveled - 15.0 < m < spot_m + 40.0 and lateral - lane_d - hw < curb_d + 0.2]

        def lane_blocked(start_m: float) -> bool:
            # Something standing in the lane before the car gets to start_m (it would never get there).
            low = traveled - spot_m + half
            if lanes_to_go:
                low = max(low, start_m - spot_m + half - 15.0)
            high = start_m - spot_m + half + 1.0
            for o in standing:
                along = [c[0] for c in o.corners]
                across = [c[1] for c in o.corners]
                if max(along) > low and min(along) < high and max(across) > from_d - car.half_width - 0.3 \
                        and min(across) < from_d + car.half_width + 0.3:
                    return True
            return False

        def approach_problem(start_m: float, end_m: float, kind: str,
                             earliest: Optional[float] = None) -> Optional[str]:
            if start_m < (ready[kind] if earliest is None else min(ready[kind], earliest)):
                return "too close to stop for"
            if self._junction_near(start_m - half, end_m + half, 2.0, 2.0):
                return "intersection"
            if self._bend(start_m - half, end_m) > settings.CURB_SPOT_MAX_BEND_DEG:
                return "bend"
            if lane_blocked(start_m):
                return "past an obstacle in the lane"
            if lane_change_room and self._junction_near(start_m - lane_change_room, start_m,
                                                        settings.LANE_CHANGE_CLEAR_OF_INTERSECTION_METERS, 2.0):
                return "no room to change lanes first"
            return None
        end_s = -0.5 * car.wheelbase                       # rear axle when parked (middle at 0)
        if parking.clearance(car.outline(end_s, target_d, 0.0), standing, moving=False)[0] < parking.PARK_CLEARANCE_M:
            return no("parked car / obstacle")             # the spot itself is taken
        lane_change_room = lanes_to_go * (self._lane_change_length() + 6.0)
        plan = {"route_m": spot_m, "lanes": lanes, "target_d": target_d, "curb_d": curb_d, "from_d": from_d}
        reason = None
        if "drive_in" in kinds:
            shift = target_d - from_d
            shortest = parking.pull_in_length(car, shift)
            classic = {round(max(1.4 * shortest, 10.0), 1), round(1.15 * shortest, 1), round(shortest, 1)}
            # Like a driver: steer gently toward the curb while still braking from speed (a
            # longer, flatter S), rather than first slowing to PULL_IN_SPEED_MPH -- the car
            # heads for the curb at once when Pull Over is pressed.  Only with nothing
            # moving ahead in the curb lane (it slows down faster than the traffic there).
            fast = {}
            speed = self.state.speed_mps
            if speed > self._pull_in_mps() + 0.5 and not self._traffic_ahead_near_curb(
                    obstacles, spot_m, lane_d):
                longest = self._pull_in_length_from(speed, shift)
                for share in (1.0, 0.8, 0.65):
                    length = round(longest * share, 1)
                    entry = self._pull_in_entry_speed(length, shift)
                    if length > max(classic) + 1.0 and entry > self._pull_in_mps():
                        braking = max(0.0, speed * speed - entry * entry) / (2.0 * self._pull_over_decel())
                        fast[length] = (entry, traveled + max(braking, lane_change_room) + 1.0)
            if fixed is not None:
                length, entry = fixed
                classic, fast = {length}, {}
                if entry:
                    firm = max(settings.PULL_OVER_FIRM_DECEL_MPS2, self._pull_over_decel() + 1.0)
                    braking = max(0.0, speed * speed - entry * entry) / (2.0 * firm)
                    fast = {length: (entry, traveled + max(braking, lane_change_room))}
            for length in sorted(classic | set(fast), reverse=True):
                start_m = spot_m - length
                entry, earliest = fast.get(length, (None, None))
                problem = approach_problem(start_m, spot_m, "drive_in", earliest)
                if problem is not None:
                    reason = reason or problem
                    continue
                poses = parking.pull_in_poses(end_s - length, end_s, from_d, target_d)
                if parking.path_clear(car, poses, standing, parking.STATIC_CLEARANCE_M, curb_d):
                    plan.update(kind="drive_in", start_m=start_m, length=length, entry_mps=entry)
                    return plan
                reason = "too short to pull in"
        if "parallel" not in kinds or not settings.PARALLEL_PARKING:
            return no(reason or "too short to pull in")
        # A single space between parked cars: back into it from beside the car in front.
        ahead = [o for o in standing if half - 0.1 <= min(c[0] for c in o.corners) <= half + 2.5
                 and max(c[1] for c in o.corners) > target_d - car.half_width + 0.3]
        if not ahead:
            return no(reason or "too short to pull in")
        front = min(ahead, key=lambda o: o.s)
        if tried is not None:
            # Where the car ends up in the space matters more than this 1 m search step: try it
            # with 2.4 m down to 0.7 m left in front (room for the nose to swing in).
            key = (front.name, round(front.s + spot_m, 1))
            if key in tried:
                return no(reason or "too short to pull in")
            tried.add(key)
            nose_room = min(c[0] for c in front.corners) - half
            reasons: List[str] = []
            for room in (2.4, 1.9, 1.4, 1.0, 0.7):
                found = self._spot_plan(spot_m + nose_room - room, car, obstacles, ready, from_d, lanes_to_go,
                                        kinds=("parallel",), why=reasons)
                if found is not None:
                    return found
            # The most telling reason: one that would go away (too close) before "too short".
            for telling in ("too close to stop for", "past an obstacle in the lane", "no room to change lanes first",
                            "intersection", "bend"):
                if telling in reasons:
                    return no(telling)
            return no("space too short to back into")
        left = min(c[1] for c in front.corners)            # the left side of the car in front
        side_d = min(left - 0.75 - car.half_width, target_d - 0.8)
        if side_d < -0.4 or left - side_d - car.half_width < 0.45:
            return no("car in front sticks out")
        shift = target_d - side_d
        try:
            back = parking.parallel_park_length(car.radius, shift)
        except ValueError:
            return no("space too short to back into")
        side_s = end_s + back                              # rear axle beside the car in front
        approach = max(6.0, parking.pull_in_length(car, side_d - from_d)) if abs(side_d - from_d) > 0.15 else 6.0
        start_m = spot_m + (side_s - approach) - end_s
        stop_m = spot_m + side_s - end_s
        problem = approach_problem(start_m, stop_m, "parallel")
        if problem is not None:
            return no(problem)
        if not parking.path_clear(car, parking.pull_in_poses(side_s - approach, side_s, from_d, side_d),
                                  standing, parking.STATIC_CLEARANCE_M, curb_d):
            return no("car in front sticks out")
        if not parking.path_clear(car, parking.parallel_park_poses(side_s, side_d, car.radius, shift),
                                  standing, parking.PARK_CLEARANCE_M, curb_d):
            return no("space too short to back into")
        plan.update(kind="parallel", start_m=start_m, side_s=side_s, side_d=side_d, shift=shift, length=approach)
        return plan

    def _bend(self, from_m: float, to_m: float) -> float:
        """How far (degrees) the route turns between from_m and to_m."""
        route = self.route
        return abs(_yaw_change(route.waypoints[route.index_at(from_m)], route.waypoints[route.index_at(to_m)]))

    def _park_car(self):
        """The AV's size and steering for parking (wheelbase and wheel lock from its physics)."""
        cached = getattr(self, "_park_car_cache", None)
        if cached is not None and cached[0] == self.ego.id:
            return cached[1]
        extent = self.ego.bounding_box.extent
        wheelbase, max_wheel = 1.2 * extent.x, 70.0
        try:
            wheels = self.ego.get_physics_control().wheels
            max_wheel = float(wheels[0].max_steer_angle) or max_wheel
            front = [(wheels[0].position.x + wheels[1].position.x) / 2, (wheels[0].position.y + wheels[1].position.y) / 2]
            rear = [(wheels[2].position.x + wheels[3].position.x) / 2, (wheels[2].position.y + wheels[3].position.y) / 2]
            distance = math.hypot(front[0] - rear[0], front[1] - rear[1])
            if distance > 50.0:
                distance /= 100.0                          # given in centimetres
            if 1.5 < distance < 5.0:
                wheelbase = distance
        except (AttributeError, IndexError, RuntimeError, TypeError, ValueError):
            pass
        car = parking.Car(extent.x, extent.y, wheelbase, max_wheel, settings.PARK_MAX_WHEEL_ANGLE_DEG)
        self._park_car_cache = (self.ego.id, car)
        return car

    def _spot_lane(self, route_m: float, lanes: int):
        """The lane ``lanes`` right of the route's at ``route_m`` (its waypoint)."""
        waypoint = self.route.waypoints[self.route.index_at(route_m)]
        return (_lanes_over(waypoint, lanes, driving_only=True) if lanes else waypoint) or waypoint

    def _spot_frame(self, route_m: float, lanes: int):
        """The straight road frame at a spot: on the centre of the lane ``lanes`` right of the route's."""
        index = self.route.index_at(route_m)
        lane = self._spot_lane(route_m, lanes)
        forward = lane.transform.get_forward_vector()
        shift = route_m - self.route.cumulative[index]
        location = lane.transform.location
        return parking.Frame(location.x + forward.x * shift, location.y + forward.y * shift,
                             lane.transform.rotation.yaw)

    def _rear_axle_pose(self, car, frame) -> Tuple[float, float, float]:
        transform = self.ego.get_transform()
        forward = transform.get_forward_vector()
        location = transform.location
        s, d = frame.local(location.x - forward.x * 0.5 * car.wheelbase, location.y - forward.y * 0.5 * car.wheelbase)
        return s, d, frame.heading(transform.rotation.yaw)

    def _frame_obstacles(self, frame, radius: float = 30.0) -> List[Any]:
        """Everything near the car in a spot's road frame (with how it moves)."""
        ego = self.ego.get_location()
        passengers = self._passenger_ids()
        found, seen = [], {self.ego.id}
        actors = list(self.world.get_actors().filter("vehicle.*"))
        actors += [a for a in self.world.get_actors().filter("walker.pedestrian.*") if a.id not in passengers]
        actors += [a for a in self.spawned if a.id in self.scene_actor_ids]
        actors += self._parked_near(ego, radius)
        for actor in actors:
            if actor.id in seen:
                continue
            seen.add(actor.id)
            try:
                transform = actor.get_transform()
                velocity = actor.get_velocity()
            except RuntimeError:
                continue
            location = transform.location
            if location.distance(ego) > radius:
                continue
            s, d = frame.local(location.x, location.y)
            box = getattr(actor, "bounding_box", None)
            walker = actor.type_id.startswith("walker.")
            if walker or box is None:
                half_length = half_width = 0.4
            else:
                half_length, half_width = max(0.25, box.extent.x), max(0.25, box.extent.y)
            vs = velocity.x * frame.fx + velocity.y * frame.fy
            vd = -velocity.x * frame.fy + velocity.y * frame.fx
            moving = math.hypot(velocity.x, velocity.y) > (0.2 if walker else 0.5)
            kind = "person" if walker else "scenery" if self._is_parked_car(actor) or \
                not actor.type_id.startswith("vehicle.") or actor.id in self.scene_actor_ids else "vehicle"
            found.append(parking.Obstacle(s, d, frame.heading(transform.rotation.yaw), half_length, half_width,
                                          moving, self.actor_names.get(actor.id) or _describe(actor), vs, vd, kind))
        return found

    def _parking_blocked(self, car, pose, wheel: float, forward: bool, obstacles,
                         curb_d: Optional[float] = None, reach: Optional[float] = None,
                         path: Optional[Tuple[float, float, float, float]] = None) -> Optional[Any]:
        """Something the car would come too close to in its next metre or so (moving the way
        it is going, with this steering): the obstacle (or "curb"), or None.

        ``path`` (start_s, end_s, from_d, to_d): the car is following this forward pull-in, so
        it looks ahead along it (which straightens out at the curb) rather than on with the
        wheel as it is now -- that would run into the curb halfway through every pull-in.
        Anything moving only stops the car if going on brings the two closer than staying."""
        s, d, psi = pose
        curb_now = curb_d is None or parking.curb_clear(car, s, d, psi, curb_d, wheel_gap=0.05, overhang=0.3)
        speed = self.state.speed_mps
        reach = 0.4 + 0.8 * speed if reach is None else reach
        sign = 1.0 if forward else -1.0
        curvature = math.tan(math.radians(wheel)) / car.wheelbase
        now_gap = parking.clearance(car.outline(s, d, psi), obstacles, moving=False, enough=1.0)[0]
        if path is not None:
            on_path = parking.pull_in_pose(s, *path)
            off_d, off_psi, from_s = d - on_path[0], psi - on_path[1], s
        travelled, steps = 0.0, max(2, int(reach / 0.2))
        for _ in range(steps):
            step = reach / steps
            travelled += step
            if path is not None and forward:
                s = from_s + travelled                       # on along the path, the error fading out
                fade = max(0.0, 1.0 - travelled / 3.0)
                d, psi = parking.pull_in_pose(s, *path)
                d, psi = d + off_d * fade, psi + off_psi * fade
            else:
                h = math.radians(psi)
                s += sign * step * math.cos(h)
                d += sign * step * math.sin(h)
                psi += math.degrees(sign * step * curvature)
            outline = car.outline(s, d, psi)
            if curb_now and not parking.curb_clear(car, s, d, psi, curb_d, wheel_gap=0.05, overhang=0.3):
                return parking.Obstacle(s, curb_d + 0.5, 0.0, 1.0, 0.25, name="curb", kind="curb")
            gap, which = parking.clearance(outline, obstacles, moving=False, enough=1.0)
            # (never closer than now -- or than a hand's width -- to anything standing)
            if gap < min(parking.PARK_CLEARANCE_M, now_gap - 0.02) or gap < 0.1:
                return which
        t = reach / max(speed, 0.5)
        for obstacle in obstacles:
            if obstacle.moving:
                ahead = obstacle.at(min(1.5, t + 0.5))
                gap = parking.box_gap(car.outline(s, d, psi), ahead.corners)
                if gap < parking.MOVING_CLEARANCE_M:
                    # (a car passing in the lane beside a car pulling in: going on into the spot
                    # gets out of its way; stopping there, half in the lane, would not)
                    staying = parking.box_gap(car.outline(*pose), ahead.corners)
                    if gap < staying + 0.05 or gap < 0.3:
                        return obstacle
        return None

    def _begin_parking(self, spot: Dict[str, Any]) -> bool:
        """At the start of the spot: take over the steering if the car is lined up in the curb lane."""
        if self.lane_offset != spot["lanes"] or self.lane_target != spot["lanes"]:
            return False
        car = self._park_car()
        frame = self._spot_frame(spot["route_m"], spot["lanes"])
        s, d, psi = self._rear_axle_pose(car, frame)
        if abs(d) > 1.2 or abs(psi) > 15.0:
            return False                                   # still changing lanes
        if self._parking.get("quick") and spot["kind"] == "drive_in" and (abs(d) > 0.8 or abs(psi) > 6.0):
            return False      # (quick: a sharp S from mid lane change ends at an angle on the curb)
        end_s = -0.5 * car.wheelbase
        if spot["kind"] == "drive_in":
            stop_s, stop_d, phase = end_s, spot["target_d"], "drive_in"
        else:
            stop_s, stop_d, phase = spot["side_s"], spot["side_d"], "alongside"
        if stop_s - s < max(2.0, 0.85 * parking.pull_in_length(car, stop_d - d)):
            return False                                   # too late to steer in smoothly
        goal = 0.0
        if spot["kind"] == "parallel":                     # end up in the middle of the space
            band = [o for o in self._frame_obstacles(frame) if not o.moving and
                    max(c[1] for c in o.corners) > spot["target_d"] - car.half_width + 0.3]
            behind = [max(c[0] for c in o.corners) for o in band if max(c[0] for c in o.corners) < 0.0]
            ahead = [min(c[0] for c in o.corners) for o in band if min(c[0] for c in o.corners) > 0.0]
            if behind and ahead:
                goal = 0.5 * (max(behind) + min(ahead))
        self._parking.update(phase=phase, frame=frame, start_s=s, from_d=d, stop_s=stop_s, stop_d=stop_d, goal=goal,
                             quick=self._parking.get("quick", False),
                             end_s=end_s, target_d=spot["target_d"], curb_d=spot["curb_d"], kind=spot["kind"],
                             entry_mps=spot.get("entry_mps"),
                             phase_since=time.monotonic(), blocked_since=None, moves=0, direction=0,
                             last_direction=0, segment_from=None)
        try:
            lane = self._spot_lane(spot["route_m"], spot["lanes"])
            layout = self._road_layout(lane)
        except (AttributeError, IndexError, RuntimeError):
            layout = "?"
        print("[carla] {}; road here (to the right): {} -> curb {:.1f} m right of the lane centre.".format(
            "Pulling in to the curb" if phase == "drive_in" else "Stopping beside the space to back into it",
            layout, spot["curb_d"]))
        return True

    def _park_step(self):
        """One step of the AV's own low-speed driving into the spot."""
        park = self._parking
        car, frame = self._park_car(), park["frame"]
        pose = self._rear_axle_pose(car, frame)
        s, d, psi = pose
        speed = self.state.speed_mps
        now = time.monotonic()
        hold = carla.VehicleControl(throttle=0.0, brake=1.0)
        obstacles = self._frame_obstacles(frame)
        phase = park["phase"]
        slow = min(self.target_speed_mph, settings.PULL_OVER_SPEED_MPH) * MPH_TO_MPS

        if phase in ("drive_in", "alongside"):
            remaining = park["stop_s"] - s
            if remaining <= 0.15:
                if speed > 0.05:
                    return hold
                if phase == "drive_in":
                    return self._next_parking_phase("settle")
                # Beside the space: back in only once nothing is (or comes) into the way behind.
                shift = park["target_d"] - d
                try:
                    poses = parking.parallel_park_poses(s, d, car.radius, shift)
                except ValueError:
                    return self._abort_parking("not lined up beside the space")
                road_users = [o for o in obstacles if o.kind in ("vehicle", "person")]
                if any(o.moving and o.s < s and o.vs > 0.3 and -2.5 < o.d < 2.0 and s - o.s < 25.0 for o in road_users) \
                        or not parking.path_clear(car, poses, road_users, 0.5):
                    if park["blocked_since"] is None:
                        park["blocked_since"] = now
                    self.state.waiting_for = "room to back in"
                    if now - park["blocked_since"] > 10.0:
                        return self._abort_parking("traffic behind")
                    return hold
                return self._next_parking_phase("reverse_1", rev_from_d=d, shift=shift)
            wheel = parking.follow_pull_in(car, s, d, psi, speed, park["start_s"], park["stop_s"],
                                           park["from_d"], park["stop_d"])
            blocker = self._parking_blocked(car, pose, wheel, True, obstacles, park["curb_d"],
                                            path=(park["start_s"], park["stop_s"], park["from_d"], park["stop_d"]))
            if blocker is not None:
                shifted = (d - park["from_d"]) / (park["stop_d"] - park["from_d"]) \
                    if abs(park["stop_d"] - park["from_d"]) > 0.3 else 1.0
                if phase == "drive_in" and blocker.kind in ("curb", "scenery") and shifted > 0.7:
                    if speed > 0.05:               # nearly in, at an angle: straighten up from here
                        return hold
                    return self._next_parking_phase("settle")
                return self._parking_wait(blocker, abort_after=10.0)
            park["blocked_since"] = None
            left = max(0.0, remaining - 0.1)
            room = 2.0 * 1.2 * left                       # (stopping gently beside the space)
            if phase == "drive_in":
                # Up to the pull-in speed (QUICK_PULL_IN_SPEED_MPH for the quick Pull Over), but
                # no faster than the S it steers allows (begun late, it is a sharper one).
                length, shift = park["stop_s"] - park["start_s"], park["stop_d"] - park["from_d"]
                bend = math.sqrt(self._pull_in_lateral_accel() * length * length / (6.0 * max(0.05, abs(shift))))
                slow = max(slow, min(self._pull_in_mps(), bend))
                room = 2.0 * self._pull_in_stop_decel() * left   # (no long creep to the end of a free stretch)
                if park.get("entry_mps"):                 # begun while braking from speed: brake on
                    slow = max(slow, park["entry_mps"])
                    room = 2.0 * self._pull_in_stop_decel() * min(left, 4.0) + \
                        2.0 * self._pull_over_decel() * max(0.0, left - 4.0)
            wanted = min(slow, max(0.5, math.sqrt(room)))
            throttle, brake = parking.speed_control(speed, wanted)
            return carla.VehicleControl(throttle=throttle, steer=car.steer_for(wheel), brake=brake)

        if phase in ("reverse_1", "reverse_2"):
            if phase == "reverse_1" and d - park["rev_from_d"] >= 0.5 * park["shift"]:
                phase = park["phase"] = "reverse_2"     # halfway across: the wheel the other way
            if phase == "reverse_2" and psi >= -1.0:
                if speed > 0.05:
                    return hold
                return self._next_parking_phase("settle")
            wheel = car.park_wheel_deg if phase == "reverse_1" else -car.park_wheel_deg
            blocker = self._parking_blocked(car, pose, wheel, False, obstacles, park["curb_d"])
            if blocker is not None:
                if blocker.kind in ("scenery", "curb"):    # closer to the car behind than planned
                    if speed > 0.05:
                        return hold
                    return self._next_parking_phase("settle")
                # Someone in the way (a car stopped behind, a person): wait for them; only just
                # started backing in, give the space up after a while and drive on.
                barely = d - park["rev_from_d"] < 0.3 and abs(psi) < 5.0
                return self._parking_wait(blocker, abort_after=15.0 if barely else None)
            park["blocked_since"] = None
            backing = settings.QUICK_REVERSE_SPEED_MPS if park.get("quick") else 0.6
            throttle, brake = parking.speed_control(speed, backing)
            return carla.VehicleControl(throttle=throttle, steer=car.steer_for(wheel), brake=brake, reverse=True)

        # settle: straighten up on the line about a foot from the curb, forward and back
        target_d = park["target_d"]
        cs, cd = car.centre(s, d, psi)
        quick = park.get("quick", False)
        lined_up = abs(psi) <= 2.5 and abs(target_d - cd) <= 0.12
        goal = park["goal"]                                 # the middle of the space
        if quick and park["kind"] == "drive_in" and lined_up and park["direction"] == 0 and speed <= 0.05:
            return self._finish_parking()     # (a free stretch: no shuffling to its middle in an emergency)
        if now - park["phase_since"] > settings.PARKING_MAX_SECONDS or park["moves"] > settings.PARKING_MAX_MOVES:
            if speed > 0.05:
                return hold
            return self._finish_parking()
        direction = park["direction"]
        if direction == 0:
            if speed > 0.05:
                return hold
            toward = 1 if goal > cs else -1
            options = [toward, -toward] if not park["last_direction"] else [-park["last_direction"],
                                                                             park["last_direction"]]
            if lined_up:
                if abs(goal - cs) <= 0.6:
                    return self._finish_parking()
                options = [toward]
            for option in options:
                wheel = parking.straighten_up(car, option > 0, s, d, psi, target_d)
                if self._parking_blocked(car, pose, wheel, option > 0, obstacles, park["curb_d"]) is None:
                    direction = option
                    break
            if direction == 0:
                return self._finish_parking()              # no room either way: as good as it gets
            park.update(direction=direction, moves=park["moves"] + 1, segment_from=(s, d))
        wheel = parking.straighten_up(car, direction > 0, s, d, psi, target_d)
        blocker = self._parking_blocked(car, pose, wheel, direction > 0, obstacles, park["curb_d"])
        moved = math.hypot(s - park["segment_from"][0], d - park["segment_from"][1])
        past_goal = (cs - goal) * direction > 0.3
        if blocker is not None and blocker.moving:
            return self._parking_wait(blocker, abort_after=None)
        if blocker is not None or moved > 3.0 or (lined_up and (abs(goal - cs) <= 0.6 or past_goal)):
            park["last_direction"], park["direction"] = direction, 0
            return hold
        park["blocked_since"] = None
        throttle, brake = parking.speed_control(speed, 0.8 if quick else 0.5)
        return carla.VehicleControl(throttle=throttle, steer=car.steer_for(wheel), brake=brake, reverse=direction < 0)

    def _next_parking_phase(self, phase: str, **values):
        park = self._parking
        park.update(phase=phase, phase_since=time.monotonic(), blocked_since=None, direction=0, **values)
        if phase == "reverse_1":
            print("[carla] Backing into the space.")
        return carla.VehicleControl(throttle=0.0, brake=1.0)

    def _parking_wait(self, blocker, abort_after: Optional[float]):
        """Something is in the way: wait for it (and, driving in, give the spot up after a while)."""
        park = self._parking
        now = time.monotonic()
        if park["blocked_since"] is None:
            park["blocked_since"] = now
        self.state.waiting_for = "pedestrian" if blocker.name.startswith("walker") or "person" in blocker.name \
            else "vehicle in the way" if blocker.moving else "obstacle"
        if abort_after is not None and now - park["blocked_since"] > abort_after and \
                (not blocker.moving or park["phase"].startswith("reverse")):
            return self._abort_parking("{} in the way".format(blocker.name))
        return carla.VehicleControl(throttle=0.0, brake=1.0)

    def _abort_parking(self, why: str):
        """Give the spot up and drive on in the lane (looking further on); part way to the
        curb, steer back into the lane first."""
        park = self._parking
        spot = park["spot"]
        print("[carla] Cannot get into that curb spot ({}); looking further on.".format(why))
        car = self._park_car()
        _, d, psi = self._rear_axle_pose(car, park["frame"])
        if abs(d) > 0.6 or abs(psi) > 5.0:
            self._pull_out = {"frame": park["frame"], "curb_d": park["curb_d"], "phase": "wait"}
        park.update(phase="seek", spot=None, next_search=0.0, skip_to_m=spot["route_m"] + 2.0 * car.half_length)
        self._replan_from_here()
        return carla.VehicleControl(throttle=0.0, brake=1.0)

    def _finish_parking(self):
        """At the curb: hazard lights, then drop-off / pick-up / wait for the operator."""
        park = self._parking
        car, frame = self._park_car(), park["frame"]
        s, d, psi = self._rear_axle_pose(car, frame)
        _, middle_d = car.centre(s, d, psi)
        if abs(park["target_d"] - middle_d) > 0.6 or abs(psi) > 10.0:
            # Not really in the spot (still partly in the lane / crooked): never left like that.
            return self._abort_parking("ended {:.1f} m off the curb line, {:.0f} deg crooked".format(
                abs(park["target_d"] - middle_d), abs(psi)))
        gap = park["curb_d"] - max(corner[1] for corner in car.outline(s, d, psi))
        self.last_pull_over = {"kind": park["kind"], "curb_gap_m": round(gap, 2), "heading_deg": round(psi, 1),
                               "moves": park["moves"]}
        print("[carla] Pulled over {:.2f} m ({:.1f} ft) from the curb, {:.0f} deg off straight ({}).".format(
            gap, gap / 0.3048, abs(psi), "pulled in" if park["kind"] == "drive_in" else "parallel parked"))
        self._pull_out = {"frame": frame, "curb_d": park["curb_d"], "phase": "wait"}
        self._parking = None
        self.pull_over_end_m = self.state.route_traveled_m
        self.set_hazard_lights(True, by_pull_over=self._hazards_by_pull_over)   # (Pull Over's: off once back out)
        if self.route_finishing and self.route_end_action == "pickup":
            self.route_finishing = False
            self.mode = DrivingMode.PICKING_UP
            self._start_boarding()
        elif self.route_finishing:
            self.route_finishing = False
            self.mode = DrivingMode.DROPPING_OFF if self._start_dropoff() else DrivingMode.ROUTE_COMPLETE
        else:
            self.mode = DrivingMode.PULLED_OVER
        return carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True)

    def _cancel_parking(self) -> None:
        """A pull-over interrupted (operator, E-STOP...): if the car is part way to the curb,
        it steers back into its lane by itself before driving on."""
        park = self._parking
        self._parking = None
        if park is not None and park.get("frame") is not None and park["phase"] != "seek":
            self._pull_out = {"frame": park["frame"], "curb_d": park["curb_d"], "phase": "wait"}
        elif park is not None and self._hazards_by_pull_over:
            self.set_hazard_lights(False)     # (the quick Pull Over's hazards; part way in: once back out)

    def _pull_out_step(self):
        """Leaving the curb: wait for a gap in the traffic, back up a little if parked tight,
        then steer forward into the lane (an S-curve, or out of a tight space the way it
        went in: wheel left, then right) and hand back to normal driving."""
        out = self._pull_out
        car, frame = self._park_car(), out["frame"]
        pose = self._rear_axle_pose(car, frame)
        s, d, psi = pose
        speed = self.state.speed_mps
        hold = carla.VehicleControl(throttle=0.0, brake=1.0)
        if out["phase"] in ("wait", "back") and abs(d) < 0.6 and abs(psi) < 5.0:
            return self._pulled_out()                      # (already in the lane)
        obstacles = self._frame_obstacles(frame)
        curb_d = out["curb_d"]
        lock = car.park_wheel_deg
        if out["phase"] == "back":                         # parked tight: a little room behind first
            behind = self._parking_blocked(car, pose, 0.0, False, obstacles, curb_d, reach=0.15)
            if s > out["back_to"] and behind is None:
                throttle, brake = parking.speed_control(speed, 0.4)
                return carla.VehicleControl(throttle=throttle, brake=brake, reverse=True)
            if speed > 0.05:
                return hold
            out["phase"] = "wait"
        if out["phase"] == "wait":
            if speed > 0.05:
                return hold
            plan = self._pull_out_plan(car, s, d, psi, obstacles, curb_d)
            if plan is None:
                if out.get("tries", 0) < 3 and \
                        self._parking_blocked(car, pose, 0.0, False, obstacles, curb_d, reach=0.3) is None:
                    out.update(tries=out.get("tries", 0) + 1, phase="back", back_to=s - 1.0)
                    return hold
                print("[carla] Parked in too tight to steer out safely; asking the operator.")
                self._pull_out = None
                self.soft_stop("Too tight to pull out of the parking spot: use Manual Control")
                return hold
            if self._traffic_for_pull_out(frame, s, obstacles) is not None:
                self.state.waiting_for = "gap in traffic"
                return hold
            out.update(plan)
            print("[carla] Pulling out of the spot.")
        if out["phase"] == "arcs":
            if out["arc"] == 1 and d <= out["from_d"] - 0.5 * out["shift"]:
                out["arc"] = 2                             # halfway out: the wheel the other way
            if out["arc"] == 2 and psi >= -1.0:
                return self._pulled_out()
            wheel = -lock if out["arc"] == 1 else lock
        else:
            if s >= out["end_s"] - 0.3 or (abs(d) < 0.25 and abs(psi) < 3.0 and s > out["start_s"] + 2.0):
                return self._pulled_out()
            wheel = parking.follow_pull_in(car, s, d, psi, speed, out["start_s"], out["end_s"], out["from_d"], 0.0)
        blocker = self._parking_blocked(car, pose, wheel, True, obstacles, curb_d)
        if blocker is not None:
            self.state.waiting_for = "vehicle in the way" if blocker.moving else "obstacle"
            if not blocker.moving and speed < 0.05:
                out["phase"] = "wait"                      # plan again from here
            return hold
        slow = min(self.target_speed_mph, settings.PULL_OVER_SPEED_MPH) * MPH_TO_MPS
        throttle, brake = parking.speed_control(speed, 0.8 if out["phase"] == "arcs" else slow)
        return carla.VehicleControl(throttle=throttle, steer=car.steer_for(wheel), brake=brake)

    def _pull_out_plan(self, car, s: float, d: float, psi: float, obstacles, curb_d: float) -> Optional[Dict[str, Any]]:
        """How to get from the curb back to the lane centre from here, or None (no room)."""
        shortest = parking.pull_in_length(car, d)
        for length in (max(10.0, 1.3 * shortest), shortest):
            poses = parking.pull_in_poses(s, s + length, d, 0.0)
            if parking.path_clear(car, poses, obstacles, parking.PARK_CLEARANCE_M, curb_d):
                return {"phase": "s", "start_s": s, "end_s": s + length, "from_d": d}
        if d > 0.5 and abs(psi) < 6.0:
            try:
                back = parking.parallel_park_length(car.radius, d)
            except ValueError:
                return None
            poses = list(reversed(parking.parallel_park_poses(s + back, 0.0, car.radius, d)))
            if parking.path_clear(car, poses, obstacles, parking.PARK_CLEARANCE_M, curb_d):
                return {"phase": "arcs", "arc": 1, "from_d": d, "shift": d, "start_s": s}
        return None

    def _pulled_out(self):
        """In the lane again: normal driving from here."""
        self._pull_out = None
        self._replan_from_here()
        if self._hazards_by_pull_over:
            self.set_hazard_lights(False)
        return carla.VehicleControl(throttle=0.0, brake=settings.SOFT_STOP_BRAKE)

    def _traffic_for_pull_out(self, frame, s: float, obstacles) -> Optional[Any]:
        """A vehicle coming along the lane we would pull out into (or just ahead in it)."""
        for obstacle in obstacles:
            if not obstacle.moving or not -2.5 < obstacle.d < 2.0:
                continue
            ahead = obstacle.s - s
            if -40.0 < ahead < 0.0 and obstacle.vs > 0.5:
                return obstacle                            # coming up from behind
            if 0.0 <= ahead < 12.0:
                return obstacle
        return None

    def _extend_route_past_junction(self) -> None:
        """Lengthen the route until its last metres are clear of any junction, so it
        never ends inside one and there is room to pull over after the last one."""
        clear = max(1, int(settings.ROUTE_END_CLEAR_OF_JUNCTION_METERS / ROUTE_STEP_METERS))
        waypoints = list(self.route.waypoints)
        added = 0
        while (added < settings.ROUTE_END_MAX_EXTENSION_METERS / ROUTE_STEP_METERS
               and any(waypoint.is_junction for waypoint in waypoints[-clear:])):
            options = waypoints[-1].next(ROUTE_STEP_METERS)
            if not options:
                break
            waypoints.append(_next_on_road(waypoints[-1], options))
            added += 1
        if added:
            old = self.route
            self.route = _Route(waypoints, old.cumulative[0])
            self.route.loop_free_m = old.loop_free_m
            if old.destination_m < old.end_distance - 0.01:
                self.route.destination_m = old.destination_m     # (a trip end set before the end stays)

    def _extend_route_to(self, route_m: float) -> None:
        """Lengthen the route along the road until it reaches ``route_m`` (and re-plan in the current lane)."""
        waypoints, end, added = list(self.route.waypoints), self.route.end_distance, False
        while end < route_m:
            options = waypoints[-1].next(ROUTE_STEP_METERS)
            if not options:
                break
            waypoints.append(_next_on_road(waypoints[-1], options))
            end += ROUTE_STEP_METERS
            added = True
        if added:
            self._junctions_extended_from = self.route      # same route, longer: keep intersection state
            old = self.route
            self.route = _Route(waypoints, old.cumulative[0])
            self.route.destination_m, self.route.loop_free_m = old.destination_m, old.loop_free_m
            self._shift_plan(self.lane_offset)

    def _pull_over_obstacle(self, reach: float, lane_only: bool = False) -> Optional[Tuple[float, Any]]:
        """(route_m to stop at, actor) for the first placed obstacle or standing car ahead,
        within ``reach``, between our lane and the curb (``lane_only``: in our lane); None if none."""
        if self.route is None:
            return None
        ego = self.ego.get_location()
        ego_m, ego_lateral, _ = self.route.project(ego.x, ego.y, near_index=self.route_index)
        waypoint = self.route.waypoints[min(self.route_index, len(self.route.waypoints) - 1)]
        _, lanes_to_right = _rightmost_lane(waypoint)
        right_band = 1.6 if lane_only else (lanes_to_right - self.lane_offset + 1) * waypoint.lane_width + 1.0
        ego_lateral = self.lane_offset * waypoint.lane_width     # measured from our lane's centre line
        half = self.ego.bounding_box.extent.x
        candidates = [a for a in self.spawned if a.id in self.scene_actor_ids and not a.type_id.startswith("walker.")]
        traffic = {car.id for car in self._npc_cars}      # waiting in traffic, not parked: it will move on
        for vehicle in self.world.get_actors().filter("vehicle.*"):
            velocity = vehicle.get_velocity()
            if vehicle.id != self.ego.id and vehicle.id not in traffic and \
                    math.hypot(velocity.x, velocity.y) < 1.0 and vehicle not in candidates:
                candidates.append(vehicle)
        candidates += self._parked_near(ego, reach + 15.0)
        best = None
        for actor in candidates:
            location = actor.get_location()
            if location.distance(ego) > reach + 15.0:
                continue
            actor_m, lateral, _ = self.route.project(location.x, location.y, near_index=self.route_index, window=60)
            ahead = actor_m - ego_m
            if not 2.0 < ahead < reach or not -1.6 < lateral - ego_lateral < right_band:
                continue
            box = getattr(actor, "bounding_box", None)
            stop_m = actor_m - half - (box.extent.x if box is not None else 0.5) - settings.CURB_SPOT_MARGIN_METERS - 1.0
            if best is None or stop_m < best[0]:
                best = (stop_m, actor)
        return best

    def _passenger_at_car(self) -> bool:
        """Is a passenger getting out (still beside the car / door open) or getting in?"""
        dropoff = self.dropoff
        if dropoff is not None and (dropoff["door_open"] or
                                    dropoff["walker"].get_location().distance(self.ego.get_location()) < 3.5):
            return True
        return self.pickup is not None and self.pickup.get("boarding", False)

    def _curb_edge(self, lane) -> float:
        """Metres from ``lane``'s centre to the curb: past every lane at the road's edge that
        is not for traffic (shoulder, parking, border, bike lane...) up to the sidewalk."""
        edge_types = {getattr(carla.LaneType, name) for name in
                      ("Shoulder", "Parking", "Border", "Biking", "Curb", "Restricted", "Stop")
                      if hasattr(carla.LaneType, name)}
        edge = lane.lane_width / 2.0
        right = lane.get_right_lane()
        for _ in range(5):
            if right is None or right.lane_type not in edge_types or (right.lane_id > 0) != (lane.lane_id > 0):
                break
            edge += right.lane_width
            right = right.get_right_lane()
        return edge

    def _road_layout(self, lane) -> str:
        """E.g. "driving 3.2 m | parking 2.4 m | sidewalk" (from our lane to the right), for the console."""
        parts, current = [], lane
        for _ in range(6):
            if current is None:
                break
            parts.append("{} {:.1f} m".format(str(current.lane_type).split(".")[-1].lower(), current.lane_width))
            if (current.lane_id > 0) != (lane.lane_id > 0):
                break
            current = current.get_right_lane()
        return " | ".join(parts)

    def change_lane(self, direction: str) -> bool:
        if self.ego is None or self.mode == DrivingMode.MANUAL:
            return False
        here = self.map.get_waypoint(self.ego.get_location())
        target = here.get_left_lane() if direction == "left" else here.get_right_lane()
        if target is None or target.lane_type != carla.LaneType.Driving:
            return False
        opposite = (target.lane_id > 0) != (here.lane_id > 0)
        self.lane_target = self.lane_offset + (-1 if direction == "left" else 1)   # made when it is safe
        # Stay in the new lane until past what the operator is going around (or for a while).
        obstacle = self._pull_over_obstacle(60.0, lane_only=True)
        if obstacle is not None:
            self._overtaking = obstacle[1].id
        else:
            self._keep_lane_until_m = self.state.route_traveled_m + OPPOSITE_LANE_RETURN_AFTER_METERS
            if opposite:   # do not stay on the wrong side of the road
                self.lane_return_at_m = self.state.route_traveled_m + OPPOSITE_LANE_RETURN_AFTER_METERS
        self._update_lane()
        return True

    def reroute(self, alternate_index: int) -> bool:
        """Take a detour.  ``alternate_index``: the scene's alternate route (or, without
        any, 0 = next left turn, 1 = next right turn); -1 = turn around.

        A detour never leads through what the car stopped for: it takes the requested
        turn (else the other, else straight on) if the way there is clear; if it is not,
        it passes the blockage in a free lane going our way and then turns; if that is
        not possible either (the road is closed), it turns around (a three-point turn,
        when the road is clear) and takes the turn on the way back."""
        if self.ego is None:
            return False
        routes = self.scene.alternate_routes if self.scene is not None else []
        if alternate_index >= max(2, len(routes)):
            return False
        spec = routes[alternate_index] if 0 <= alternate_index < len(routes) else RouteSpec({})
        preferred = "left" if alternate_index % 2 == 0 else "right"
        if alternate_index < 0:
            return self._start_turn_around(spec, "left")
        start = self._ego_waypoint()
        for turn in (preferred, "right" if preferred == "left" else "left", ""):
            waypoints, lanes = self._turn_route(start, spec, turn)
            blocker = self._obstacle_along(waypoints, settings.DETOUR_CHECK_METERS)
            passing = None if blocker is None else self._free_lane_around(waypoints, blocker)
            if blocker is not None and passing is None:
                continue
            if turn != preferred:
                print("[carla] Detour: the {} turn is blocked; going {} instead.".format(preferred, turn or "straight on"))
            self._set_route(waypoints)
            if lanes:
                # The turn is made from another lane: plan from the lane we are in; the lane
                # change into the turn lane is made when safe, before the intersection.
                print("[carla] Detour: the {} turn is made from the {} lane; changing lanes first.".format(
                    turn, "left" if lanes < 0 else "right"))
                self._replan_from_here()
            if passing is not None:
                print("[carla] Detour: passing the {} in the {} lane first.".format(
                    self.actor_names.get(blocker.id) or _describe(blocker), "left" if passing < 0 else "right"))
                self._overtaking, self._pass_from_lane = blocker.id, 0
                self.lane_target = passing
                self._update_lane()
            return True
        print("[carla] The road ahead is closed; turning around for the detour.")
        return self._start_turn_around(spec, preferred)

    # --- a route through the operator's points on the map (Reroute) -------------------

    def plan_route_via(self, points: Sequence[Tuple[float, float]], snap_m: float = 8.0) -> RoutePlan:
        return self._via_route(points, snap_m)[0]

    def reroute_via(self, points: Sequence[Tuple[float, float]], snap_m: float = 8.0) -> bool:
        plan, waypoints, trip_end = self._via_route(points, snap_m)
        if not plan.ok:
            print("[carla] Reroute through the operator's points: " + plan.message)
            return False
        if plan.turn_around:
            print("[carla] Reroute through {} point(s) of the operator's: turning around first.".format(len(points)))
            return self._start_turn_around(RouteSpec({}), "", via=(list(points), snap_m))
        self._set_route(waypoints + self._room_after(waypoints[-1]), trip_end=trip_end)
        print("[carla] Rerouted through {} point(s) of the operator's: {:.0f} m to {}.".format(
            len(points), plan.length_m, self._trip_end_name()))
        return True

    def _trip_end_name(self) -> str:
        return "the waiting passenger" if self.route_end_action == "pickup" else "the destination"

    def _room_after(self, end) -> List[Any]:
        """Road past a trip's end (TRIP_ROOM_AFTER_END_METERS), where a free curb spot past
        it is looked for."""
        more, _ = self._road_route(end, settings.TRIP_ROOM_AFTER_END_METERS, clear_of_junctions=False,
                                   best_effort=True)
        return more[1:]

    def _via_route(self, points: Sequence[Tuple[float, float]], snap_m: float,
                   allow_turn_around: bool = True) -> Tuple[RoutePlan, List[Any], int]:
        """(the plan, its waypoints from the car to the trip's end, the index of that end):
        from the car through each of ``points`` in order, then to where the trip ends --
        each stretch the shortest way by road (CARLA's route planner).  Each point is on
        the road nearest it, in whichever direction makes the whole route shortest.  A car
        that is (nearly) stopped turns around first if a point is behind it and that is
        REROUTE_TURN_AROUND_SAVES_METERS shorter than going on (and round the block)."""
        def fail(message: str) -> Tuple[RoutePlan, List[Any], int]:
            return RoutePlan(False, message=message), [], 0
        if self.ego is None or self.route is None or self.map is None:
            return fail("There is no route to change right now.")
        if self.mode in (DrivingMode.DROPPING_OFF, DrivingMode.PICKING_UP):
            return fail("Wait until the passenger is {} the car.".format(
                "out of" if self.mode == DrivingMode.DROPPING_OFF else "in"))
        if self.mode == DrivingMode.ROUTE_COMPLETE:
            return fail("The trip is over: there is no route to change.")
        if self._turnaround is not None:
            return fail("The car is turning around: wait until it has turned.")
        if not points:
            return fail("Click a road on the map to go by way of it.")
        if len(points) > settings.REROUTE_MAX_POINTS:
            return fail("At most {} points.".format(settings.REROUTE_MAX_POINTS))
        layers = []
        for number, (x, y) in enumerate(points, 1):
            options = self._roads_at(x, y, snap_m)
            if not options:
                return fail("Point {} is not on a road: click on a road.".format(number))
            layers.append(options)
        trip_end = self.route.waypoints[self.route.index_at(self.destination_m)]
        layers.append([trip_end])
        start = self._ego_waypoint()
        if start is None:
            return fail("The car is not on a road.")
        starts = [(start, False)]
        stopped = self.state.speed_mps < 1.0
        turnable = not start.is_junction and not isinstance(self._turn_around_room(start), str)
        if allow_turn_around and stopped and turnable:
            starts.append((self._turn_around_room(start)[2], True))
        best, unreachable = None, 0
        for origin, turning in starts:
            found = self._shortest_via(origin, layers)
            if isinstance(found, int):
                unreachable = max(unreachable, found)
                continue
            length, waypoints, marks = found
            cost = length + (settings.REROUTE_TURN_AROUND_SAVES_METERS if turning else 0.0)
            if best is None or cost < best[0]:
                best = (cost, length, waypoints, marks, turning)
        if best is None:
            where = "from the car" if unreachable == 0 else "from point {}".format(unreachable)
            what = "Point {}".format(unreachable + 1) if unreachable < len(points) else \
                "The way to {}".format(self._trip_end_name())
            hint = " (stopped, the car could turn around for it)" if allow_turn_around and not stopped and \
                turnable else ""
            return fail("{} cannot be reached by road {}{}.".format(what, where, hint))
        _, length, waypoints, marks, turning = best
        snapped = [(waypoints[m].transform.location.x, waypoints[m].transform.location.y) for m in marks[:-1]]
        polyline = [(w.transform.location.x, w.transform.location.y) for w in waypoints]
        message = "Through {} point{}: {:.1f} mi to {}{}.".format(
            len(points), "" if len(points) == 1 else "s", length / 1609.344, self._trip_end_name(),
            ", turning around first" if turning else "")
        return RoutePlan(True, polyline, snapped, length, message, turning), waypoints, marks[-1]

    def _roads_at(self, x: float, y: float, snap_m: float) -> List[Any]:
        """The lane centres a point on the map stands for: the driving lane nearest it (if
        within ``snap_m`` of the road) and the nearest lane going the other way."""
        spot = carla.Location(x, y, self.ego.get_location().z)
        near = self.map.get_waypoint(spot, project_to_road=True, lane_type=carla.LaneType.Driving)
        if near is None:
            return []
        location = near.transform.location
        if math.hypot(location.x - x, location.y - y) > snap_m + near.lane_width / 2.0:
            return []
        options = [near]
        for lanes in range(1, 7):
            lane = _lanes_over(near, -lanes, driving_only=True)
            if lane is None:
                break
            if (lane.lane_id > 0) != (near.lane_id > 0):
                options.append(lane)
                break
        return options

    def _shortest_via(self, origin, layers: List[List[Any]]) -> Any:
        """The shortest route from ``origin`` through one waypoint of each layer in turn:
        (metres, waypoints, the index in them where each layer was reached) -- or, if a
        layer cannot be reached at all, its number (0 = the first)."""
        paths = [(0.0, [origin], [], origin)]           # (metres, waypoints, marks, at)
        for depth, options in enumerate(layers):
            reached = []
            for target in options:
                best = None
                for length, path, marks, at in paths:
                    piece = self._road_leg(at, target)
                    if piece is None:
                        continue
                    joined = path + (piece[1:] if piece[0].transform.location.distance(
                        path[-1].transform.location) < 1.0 else piece)
                    total = length + _path_length(piece)
                    if best is None or total < best[0]:
                        best = (total, joined, marks + [len(joined) - 1], target)
                if best is not None:
                    reached.append(best)
            if not reached:
                return depth
            paths = reached
        length, waypoints, marks, _ = min(paths, key=lambda path: path[0])
        return length, waypoints, marks

    def _road_leg(self, start, end) -> Optional[List[Any]]:
        """Waypoints the shortest way by road from ``start`` to ``end`` (CARLA's route
        planner), or None if there is no way."""
        a, b = start.transform.location, end.transform.location
        if math.hypot(a.x - b.x, a.y - b.y) < ROUTE_STEP_METERS and \
                (start.lane_id > 0) == (end.lane_id > 0) and start.road_id == end.road_id:
            return [start]                          # (already there)
        try:
            plan = self._route_planner().trace_route(a, b)
        except Exception:                           # (the planner: no path)
            return None
        waypoints = [waypoint for waypoint, _ in plan]
        if not waypoints:
            return None
        last = waypoints[-1].transform.location
        if math.hypot(last.x - b.x, last.y - b.y) > 8.0:
            return None
        return waypoints

    def _turn_route(self, start, spec: RouteSpec, turn: str) -> Tuple[List[Any], int]:
        """(route, lanes over from ``start``'s lane) that really takes ``turn`` at the first
        intersection.  In Town10 a left turn is usually made only from the left lane (and a
        right turn from the right one): planned from our own lane, the "detour" just went
        straight on.  So the lane that has the turn is used (the AV changes into it)."""
        if not turn:
            return self._plan_route(start, spec), 0
        for lanes in (0, -1, 1, -2, 2):
            lane = start if lanes == 0 else _lanes_over(start, lanes, driving_only=True)
            if lane is None or (lane.lane_id > 0) != (start.lane_id > 0):
                continue
            waypoints = self._plan_route(lane, spec, turn_at_first_junction=turn)
            change = _first_junction_turn(waypoints)
            if change is not None and (change < -30.0 if turn == "left" else change > 30.0):
                return waypoints, lanes
        return self._plan_route(start, spec, turn_at_first_junction=turn), 0

    def _set_route(self, waypoints: List[Any], trip_end: Optional[int] = None) -> None:
        """Follow ``waypoints`` from here.  ``trip_end``: the index of the waypoint where the
        trip ends (a route through the operator's points: it still ends where it did)."""
        if self._curb_trip and trip_end is None and self.route is not None:
            # A detour, or the way the car's lane goes when it could not get into a turn's
            # lane: that way through the next intersection, then back round to where the
            # trip ends -- where the passenger is waiting (or the destination).
            kept = self._keep_trip_end(waypoints)
            if kept is not None:
                waypoints, trip_end = kept
                print("[carla] New way: {:.0f} m to where the trip ends (it still ends there).".format(
                    sum(waypoints[i].transform.location.distance(waypoints[i + 1].transform.location)
                        for i in range(trip_end))))
        self.route = _Route(waypoints, self.state.route_traveled_m)
        if trip_end is not None:
            self.route.destination_m = self.route.cumulative[min(trip_end, len(waypoints) - 1)]
        self._extend_route_past_junction()
        self.route_index = 0
        self.lane_return_at_m = None
        self._follow_route_lane()
        if self._curb_trip and trip_end is None:
            # No road back to where the trip ended (rare): it ends somewhere else now -- at a
            # free curb spot there -- and the passenger (looking the same) waits there.
            self._choose_trip_end()
            pickup = self.pickup
            if pickup is not None and not pickup["boarding"] and self.route_end_action == "pickup":
                look = pickup["walker"].type_id
                self.walker_progress.pop(pickup["walker"].id, None)
                self.destroy_actor(pickup["walker"])
                self._spawn_waiting_passenger(look)
                self.passengers_moved += 1
                print("[carla] The route changed and no road leads back to the passenger: they now wait "
                      "where it ends ({:.0f} m ahead).".format(self.destination_m - self.state.route_traveled_m))

    def _keep_trip_end(self, waypoints: List[Any]) -> Optional[Tuple[List[Any], int]]:
        """(route, index where the trip ends) for a new way from here during a trip: the new
        way through its first intersection, then the shortest way by road back to where the
        trip ends now -- so the car still stops where the passenger waits.  (The trip used to
        end wherever the new way ended: the waiting passenger vanished and someone new
        appeared there.)  None if the trip's end is behind the car or no road leads to it."""
        if len(waypoints) < 2 or self.destination_m <= self.state.route_traveled_m:
            return None
        end = self.route.waypoints[self.route.index_at(self.destination_m)]
        target = end.transform.location
        splice, in_junction = None, False
        for index, waypoint in enumerate(waypoints):
            location = waypoint.transform.location
            if math.hypot(location.x - target.x, location.y - target.y) < ROUTE_STEP_METERS and \
                    waypoint.road_id == end.road_id and (waypoint.lane_id > 0) == (end.lane_id > 0):
                return waypoints[:index + 1] + self._room_after(waypoint), index     # (on the new way)
            if waypoint.is_junction:
                in_junction = True
            elif in_junction:
                splice = min(len(waypoints) - 1, index + int(6.0 / ROUTE_STEP_METERS))   # just past it
                break
        if splice is None:                       # no intersection on the new way: from a little ahead
            splice = min(len(waypoints) - 1, int(10.0 / ROUTE_STEP_METERS))
        leg = self._road_leg(waypoints[splice], end)
        if leg is None:
            return None
        route = waypoints[:splice] + leg
        return route + self._room_after(route[-1]), len(route) - 1

    def _free_lane_around(self, waypoints: List[Any], blocker) -> Optional[int]:
        """A lane going our way (left first) in which the stretch past ``blocker`` is clear, or None."""
        location = blocker.get_location()
        path = _Route(waypoints)
        blocker_m = path.project(location.x, location.y)[0]
        stretch = [w for w, m in zip(waypoints, path.cumulative) if m <= blocker_m + 15.0]
        for lanes in (-1, 1, -2, 2):
            shifted = [_lanes_over(w, lanes, driving_only=True) for w in stretch]
            if not shifted or any(w is None or (w.lane_id > 0) != (stretch[0].lane_id > 0) for w in shifted):
                continue
            if self._obstacle_along(shifted, blocker_m + 15.0) is None:
                return lanes
        return None

    # --- turning around (three-point turn) ----------------------------------

    def _turn_around_room(self, here) -> Any:
        """Where the car can turn around from ``here``: (left road edge, right road edge --
        metres from ``here``'s lane centre, + = right --, the nearest lane the other way);
        else why not: "one-way" or "narrow"."""
        ours, lanes, far, first = here.lane_id > 0, -1, None, None
        while lanes >= -8:                           # lanes to our left, up to the far side of the road
            lane = _lanes_over(here, lanes, driving_only=True)
            if lane is None:
                break
            if (lane.lane_id > 0) != ours:
                far, first = (lanes, lane), first or lane
            lanes -= 1
        if far is None:
            return "one-way"
        _, near_right = _rightmost_lane(here)
        right_lane = _lanes_over(here, near_right, driving_only=True) or here
        left_edge = far[0] * far[1].lane_width - far[1].lane_width / 2.0      # lateral, from our lane's centre
        right_edge = near_right * here.lane_width + right_lane.lane_width / 2.0
        if right_edge - left_edge < 6.0:
            return "narrow"
        return left_edge, right_edge, first

    def _start_turn_around(self, spec: RouteSpec, turn: str,
                           via: Optional[Tuple[List[Tuple[float, float]], float]] = None) -> bool:
        """A three-point turn, then the detour ``spec`` / ``turn`` -- or the route through the
        operator's points ``via`` (points, snap metres)."""
        here = self._ego_waypoint()
        if here is None:
            return False
        room = self._turn_around_room(here)
        if room == "one-way":
            print("[carla] No lane in the other direction here: cannot turn around.")
            self.soft_stop("Cannot turn around here (one-way road): use Manual Control")
            return False
        if room == "narrow":
            self.soft_stop("Road too narrow to turn around here: use Manual Control")
            return False
        left_edge, right_edge, _ = room
        transform = here.transform
        self._turnaround = {"origin": transform.location, "right": transform.get_right_vector(),
                            "left_edge": left_edge, "right_edge": right_edge, "phase": "wait",
                            "next": "forward", "turned": 0.0, "yaw": self.ego.get_transform().rotation.yaw,
                            "since": time.monotonic(), "moves": 0, "spec": spec, "turn": turn, "via": via}
        self.mode = DrivingMode.AUTONOMOUS
        print("[carla] Turning around (road {:.1f} m wide).".format(right_edge - left_edge))
        return True

    def _turn_around_step(self):
        """One control step of the three-point turn: forward with full left lock, back
        with full right lock, ... until facing the other way, keeping 0.6 m from both
        road edges; only when nothing is coming."""
        turn = self._turnaround
        now = time.monotonic()
        transform = self.ego.get_transform()
        yaw = transform.rotation.yaw
        turn["turned"] += -((yaw - turn["yaw"] + 180.0) % 360.0 - 180.0)   # left turns lower CARLA's yaw
        turn["yaw"] = yaw
        speed = self.state.speed_mps
        self.state.waiting_for = "turning around"
        brake = carla.VehicleControl(throttle=0.0, brake=1.0)
        if turn["turned"] >= 150.0:
            return self._finish_turn_around()
        if now - turn["since"] > 60.0 or turn["moves"] > 7:
            self._turnaround = None
            self.soft_stop("Could not turn around here: use Manual Control")
            return brake
        traffic = self._turn_around_traffic(waiting=turn["phase"] == "wait")
        if traffic is not None:
            self.state.waiting_for = "gap to turn around"
            return brake
        if turn["phase"] == "wait":
            turn["phase"] = "forward"
        # Where the corners are, across the road (from our lane's centre, + = right).
        forward, right, extent = transform.get_forward_vector(), transform.get_right_vector(), self.ego.bounding_box.extent
        origin, across = turn["origin"], turn["right"]

        def lateral(along, side):
            x = transform.location.x + forward.x * along + right.x * side - origin.x
            y = transform.location.y + forward.y * along + right.y * side - origin.y
            return x * across.x + y * across.y
        front = [lateral(extent.x, -extent.y), lateral(extent.x, extent.y)]
        rear = [lateral(-extent.x, -extent.y), lateral(-extent.x, extent.y)]
        if turn["phase"] == "stop":
            if speed > 0.1:
                return brake
            turn["phase"], turn["moves"] = turn["next"], turn["moves"] + 1
        if turn["phase"] == "forward":
            solid = self._solid_ahead()
            if min(front) < turn["left_edge"] + 0.6 or (solid is not None and solid < 1.2):
                turn["phase"], turn["next"] = "stop", "reverse"
                return brake
            return carla.VehicleControl(throttle=0.35 if speed < 1.5 else 0.0, steer=-1.0, brake=0.0)
        if max(rear) > turn["right_edge"] - 0.6 or self._something_behind():
            turn["phase"], turn["next"] = "stop", "forward"
            return brake
        return carla.VehicleControl(throttle=0.35 if speed < 1.2 else 0.0, steer=1.0, brake=0.0, reverse=True)

    def _turn_around_traffic(self, waiting: bool) -> Optional[Any]:
        """A vehicle or pedestrian that rules out (or pauses) turning around now."""
        ego = self.ego.get_location()
        for vehicle in self.world.get_actors().filter("vehicle.*"):
            if vehicle.id == self.ego.id:
                continue
            location = vehicle.get_location()
            distance = location.distance(ego)
            velocity = vehicle.get_velocity()
            speed = math.hypot(velocity.x, velocity.y)
            closing = speed > 0.5 and (velocity.x * (ego.x - location.x) + velocity.y * (ego.y - location.y)) > 0
            if (closing and distance < (50.0 if waiting else 15.0)) or (speed > 0.5 and distance < 6.0):
                return vehicle                       # coming toward us: let it pass first
        for walker in self.world.get_actors().filter("walker.pedestrian.*"):
            if walker.get_location().distance(ego) < 6.0 and walker.id not in self._passenger_ids():
                return walker
        return None

    def _something_behind(self) -> bool:
        """A vehicle, obstacle or parked car within about a metre of our rear bumper."""
        transform = self.ego.get_transform()
        forward, extent = transform.get_forward_vector(), self.ego.bounding_box.extent
        rear = carla.Location(transform.location.x - forward.x * (extent.x + 1.0),
                              transform.location.y - forward.y * (extent.x + 1.0), transform.location.z)
        others = [a for a in self.world.get_actors().filter("vehicle.*") if a.id != self.ego.id]
        others += [a for a in self.spawned if a.id in self.scene_actor_ids and not a.type_id.startswith("walker.")]
        others += self._parked_near(rear, 10.0)
        for actor in others:
            box = getattr(actor, "bounding_box", None)
            reach = (max(box.extent.x, box.extent.y) if box is not None else 0.5) + 1.2
            if actor.get_location().distance(rear) < reach:
                return True
        return False

    def _finish_turn_around(self):
        turn, self._turnaround = self._turnaround, None
        if turn.get("via") is not None:
            points, snap_m = turn["via"]
            plan, waypoints, trip_end = self._via_route(points, snap_m, allow_turn_around=False)
            if plan.ok:
                self._set_route(waypoints + self._room_after(waypoints[-1]), trip_end=trip_end)
                print("[carla] Turned around; following the route through the operator's points.")
                return self.agent.run_step()
            print("[carla] Turned around, but no route through the operator's points from here: " + plan.message)
            self.soft_stop("No route through your points from here")
            return carla.VehicleControl(throttle=0.0, brake=1.0)
        start = self._ego_waypoint()
        waypoints, lanes = self._turn_route(start, turn["spec"], turn["turn"])
        self._set_route(waypoints)
        if lanes:
            self._replan_from_here()
        print("[carla] Turned around; following the detour.")
        return self.agent.run_step()

    def _obstacle_along(self, waypoints: List[Any], reach: float) -> Optional[Any]:
        """The first placed prop or vehicle within ``reach`` metres along these waypoints, or None."""
        path = _Route(waypoints)
        points = path.locations
        for actor in self.spawned:
            if actor.id not in self.scene_actor_ids or actor.type_id.startswith("walker."):
                continue
            location = actor.get_location()
            for index in range(len(points) - 1):       # true distance to each piece of the path
                if path.cumulative[index] > reach:
                    break
                (x1, y1), (x2, y2) = points[index], points[index + 1]
                dx, dy = x2 - x1, y2 - y1
                t = max(0.0, min(1.0, ((location.x - x1) * dx + (location.y - y1) * dy) / (dx * dx + dy * dy or 1e-9)))
                if math.hypot(location.x - x1 - dx * t, location.y - y1 - dy * t) < \
                        settings.OBSTACLE_LANE_HALF_WIDTH_METERS:
                    return actor
        return None

    def start_next_trip(self, pickup_after_m: float, trip_length_m: float) -> bool:
        if self.ego is None or self.mode != DrivingMode.ROUTE_COMPLETE:
            return False
        self.next_trip_length_m = trip_length_m
        self.route_end_action = "pickup"
        self.state.trip_leg = "pickup"
        self._follow_new_route(pickup_after_m)
        self._spawn_waiting_passenger()
        print("[carla] Driving on to pick up the next passenger ({:.0f} m).".format(
            self.destination_m - self.route.cumulative[0]))
        return True

    def _follow_new_route(self, length_m: float) -> None:
        """Leave the curb in AV mode and follow the road for ``length_m`` from here."""
        self._set_trip_route(self._ego_waypoint(), RouteSpec({"length_m": length_m}), self.state.route_traveled_m)
        self.route_index = 0
        self._curb_trip = True
        self._choose_trip_end()
        self.state.route_length_m = self.destination_m   # the session reads it this frame
        self.lane_return_at_m = None
        self.route_finishing = False
        self.curb_after_m = None
        self.agent.set_offset(0.0)
        self._agent_offset = 0.0
        self._parking = None                   # (a parked car still steers out of its spot first)
        self.agent.set_target_speed(self.target_speed_mph * MPH_TO_KMH)
        self._follow_route_lane()
        self.set_hazard_lights(False)
        self.stop_reason = ""
        self.mode = DrivingMode.AUTONOMOUS

    def _choose_trip_end(self) -> None:
        """End the new trip at a free curb spot the car can pull into (not beside parked cars,
        in an intersection or on a bend), the one nearest the planned end: the waiting
        passenger stands there, and the car stops right beside them.  (The planned end
        was anywhere -- often beside parked cars, so the car drove on past the passenger.)"""
        planned, window = self.route.destination_m, settings.TRIP_END_SPOT_WINDOW_METERS
        self._extend_route_to(planned + window + 40.0)       # (room to look -- and to pull in -- past it)
        last = self.route.loop_free_m if self.route.loop_free_m is not None else float("inf")
        car = self._park_car()
        obstacles = self._route_obstacles(planned - window - 40.0, planned + window + 40.0)
        anywhere = {"drive_in": -1e9, "parallel": -1e9}
        earliest = self.state.route_traveled_m + settings.ROUTE_END_PULL_OVER_START_METERS + 20.0
        exits = [junction["exit_m"] for junction in self._route_junctions()]

        def cramped(route_m: float) -> bool:
            """Too soon after an intersection: the car only starts to pull over for the trip's
            end once past the last one, and needs room to slow down and move over."""
            before = [m for m in exits if m <= route_m]
            return bool(before) and route_m - max(before) < settings.TRIP_END_AFTER_INTERSECTION_METERS
        for delta in sorted(range(-int(window), int(window) + 1), key=lambda d: (cramped(planned + d), abs(d))):
            if planned + delta < earliest or planned + delta > last:
                continue                     # (not where the route would drive a road a second time)
            if self._spot_plan(planned + delta, car, obstacles, anywhere, 0.0, 0, tried=set()) is not None:
                self.destination_m = planned + delta
                if delta:
                    print("[carla] Trip end moved {:+.0f} m to a free curb spot.".format(delta))
                return
        print("[carla] No free curb spot within {:.0f} m of the trip's end; it ends there anyway.".format(window))

    def set_manual_control(self, enabled: bool) -> None:
        if enabled:
            self.mode = DrivingMode.MANUAL
            self.manual_input = (0.0, 0.0, settings.MANUAL_COAST_BRAKE, False)
            self._parking = self._pull_out = None    # the operator drives (into / out of a spot too)
            self._resume_when_clear = None
        elif self.mode == DrivingMode.MANUAL:
            self.mode = DrivingMode.HOLDING
            self._replan_from_here()

    def apply_manual_input(self, throttle: float, steer: float, brake: float, reverse: bool) -> None:
        self.manual_input = (throttle, steer, brake, reverse)

    def set_hazard_lights(self, on: bool, by_pull_over: bool = False) -> None:
        """``by_pull_over``: switched on by the operator's Pull Over itself -- off again once the
        car is back in its lane (hazards the operator switched on stay on)."""
        self._hazards_by_pull_over = on and by_pull_over
        self.state.hazard_lights_on = on
        self._blinker = None                  # hazards own the blinkers; turn signals re-applied after
        if self.ego is None:
            return
        state = self.ego.get_light_state()
        blinkers = carla.VehicleLightState.LeftBlinker | carla.VehicleLightState.RightBlinker
        value = int(state) | int(blinkers) if on else int(state) & ~int(blinkers)
        self.ego.set_light_state(carla.VehicleLightState(value))

    def set_target_speed(self, mph: float) -> None:
        self.target_speed_mph = mph
        if self.agent is not None and self.mode == DrivingMode.AUTONOMOUS:
            self.agent.set_target_speed(mph * MPH_TO_KMH)

    # =====================================================================
    # World access for tasks
    # =====================================================================

    def spawn_actor(self, blueprint: str, at: Placement, name: str = "") -> Optional[Any]:
        spec = ActorSpec({"blueprint": blueprint, "at": at.to_dict(), "name": name or blueprint}, 0)
        return self._spawn_scene_actor(spec)

    def spawn_walker(self, at: Placement, walk_to: Placement, speed_mps: float = 1.4,
                     blueprint: str = "") -> Optional[Any]:
        spec = ActorSpec({"blueprint": blueprint or "walker.pedestrian.0001", "at": at.to_dict(),
                          "walk_to": walk_to.to_dict(), "walk_speed": speed_mps}, 0)
        return self._spawn_scene_actor(spec)

    def destroy_actor(self, handle: Any) -> None:
        if handle is None:
            return
        self.walker_targets.pop(handle.id, None)
        self.scene_actor_ids.discard(handle.id)
        if handle in self.spawned:
            self.spawned.remove(handle)
        try:
            handle.destroy()
        except RuntimeError:
            pass

    def distance_to_route_point(self, route_m: float) -> float:
        return route_m - self.state.route_traveled_m

    def project_to_route(self, x: float, y: float) -> float:
        return self.route.project(x, y)[0] if self.route else 0.0

    def road_polylines(self) -> List[List[Tuple[float, float]]]:
        name = self.map.name
        if name not in self._road_cache:
            polylines = []
            for start, end in self.map.get_topology():
                points = [(start.transform.location.x, start.transform.location.y)]
                waypoint = start
                for _ in range(500):
                    following = waypoint.next(ROUTE_STEP_METERS * 2)
                    if not following:
                        break
                    waypoint = following[0]
                    location = waypoint.transform.location
                    points.append((location.x, location.y))
                    if location.distance(end.transform.location) < ROUTE_STEP_METERS * 2:
                        break
                points.append((end.transform.location.x, end.transform.location.y))
                polylines.append(points)
            self._road_cache[name] = polylines
        return self._road_cache[name]

    def route_polyline(self) -> List[Tuple[float, float]]:
        """The route still to drive, to the destination (or to the curb spot the car is
        heading for, if that is past it) -- not the road searched beyond it."""
        if self.route is None:
            return []
        end_m = self.destination_m
        park = self._parking
        if park is not None and park.get("spot") is not None:
            end_m = max(end_m, park["spot"]["route_m"])
        end = self.route.index_at(end_m) + 1
        return self.route.locations[self.route_index:max(end, self.route_index + 1)]

    def hazard_points(self) -> List[Tuple[float, float]]:
        points = []
        for actor in self.spawned:
            if actor.id in self.scene_actor_ids and not actor.type_id.startswith("walker."):
                location = actor.get_location()
                points.append((location.x, location.y))
        return points

    # =====================================================================
    # Internals: world setup
    # =====================================================================

    def _make_asynchronous(self) -> None:
        """A previous crash may have left the server in synchronous mode (frozen)."""
        world_settings = self.world.get_settings()
        if world_settings.synchronous_mode:
            world_settings.synchronous_mode = False
            world_settings.fixed_delta_seconds = None
            self.world.apply_settings(world_settings)

    def _set_lockstep(self, on: bool) -> None:
        """Lock-step (CARLA's synchronous mode) on or off, for the world and its Traffic
        Manager together (see settings.CARLA_SYNCHRONOUS_MODE).  On: the world advances only
        when tick() steps it, by a fixed step that follows the real frame time."""
        on = bool(on) and settings.CARLA_SYNCHRONOUS_MODE and self.world is not None
        if on == self._lockstep:
            return
        manager = self._traffic_manager
        try:
            if not on and manager is not None:
                manager.set_synchronous_mode(False)     # first: it would wait for steps that never come
            world_settings = self.world.get_settings()
            if on:
                self._step_seconds = self._step_seconds or max(settings.CARLA_STEP_MIN_SECONDS,
                                                               1.0 / max(1, settings.GUI_FRAMES_PER_SECOND))
                world_settings.synchronous_mode = True
                world_settings.fixed_delta_seconds = self._step_seconds
            else:
                world_settings.synchronous_mode = False
                world_settings.fixed_delta_seconds = None
            self.world.apply_settings(world_settings)
            if on and manager is not None:
                manager.set_synchronous_mode(True)
        except (AttributeError, RuntimeError) as error:
            print("[carla] Could not switch {} lock-step mode ({}).".format("to" if on else "out of", error))
            if on:
                try:                                    # stay (or get back) in free-running mode
                    if manager is not None:
                        manager.set_synchronous_mode(False)
                    self._make_asynchronous()
                except (AttributeError, RuntimeError):
                    pass
            self._lockstep = False
            return
        self._lockstep = on
        self._last_step_at = None
        if on and not self._exit_hook:
            atexit.register(self._free_running_at_exit)   # (AUTOSIM ending on an error: never a frozen server)
            self._exit_hook = True
        if on:
            print("[carla] Lock-step mode: the world advances {:.3f} s per frame; the Traffic Manager plans every "
                  "background car for every step.".format(self._step_seconds))

    def _free_running_at_exit(self) -> None:
        try:
            self._set_lockstep(False)
        except Exception:                               # (exiting anyway)
            pass

    def _advance_world(self) -> None:
        """One world step: in lock-step mode tick it, otherwise wait for the server's next
        frame.  (Either one also moves CARLA's pedestrians on: their walking AI runs in
        this client, only when it ticks or waits for the world.)"""
        try:
            if self._lockstep:
                self.world.tick(settings.CARLA_TIMEOUT_SECONDS)
            else:
                self.world.wait_for_tick(settings.CARLA_TIMEOUT_SECONDS)
        except RuntimeError as error:
            if self._lockstep:
                print("[carla] The CARLA server did not answer a step ({}); back to free-running mode.".format(error))
                self._set_lockstep(False)
            return
        self._start_waiting_walkers()

    def _step_world(self) -> None:
        """Once per frame (end of tick): advance the world by one step; in lock-step mode the
        step follows the measured frame time (so simulated time keeps pace with real time)."""
        if not self._lockstep:
            try:
                self.world.wait_for_tick(2.0)       # (pedestrians walk; frames no faster than the server's)
            except RuntimeError:
                pass
            self._start_waiting_walkers()
            return
        now = time.monotonic()
        if self._last_step_at is not None and now - self._last_step_at < 0.5:     # (not across a pause)
            period = now - self._last_step_at
            self._step_measured = period if self._step_measured is None else \
                0.95 * self._step_measured + 0.05 * period
        self._last_step_at = now
        if self._step_measured is not None and now >= self._next_step_check:
            self._next_step_check = now + 2.0
            wanted = min(settings.CARLA_STEP_MAX_SECONDS, max(settings.CARLA_STEP_MIN_SECONDS, self._step_measured))
            if abs(wanted - self._step_seconds) > 0.15 * self._step_seconds:
                try:
                    world_settings = self.world.get_settings()
                    world_settings.fixed_delta_seconds = wanted
                    self.world.apply_settings(world_settings)
                    print("[carla] Lock-step: {:.0f} frames a second; the world now advances {:.3f} s per step{}.".format(
                        1.0 / self._step_measured, wanted,
                        "" if wanted >= self._step_measured - 0.005 else " (slow motion: the server is slower than "
                        "{:.0f} frames a second)".format(1.0 / settings.CARLA_STEP_MAX_SECONDS)))
                    self._step_seconds = wanted
                except RuntimeError:
                    pass
        self._advance_world()

    def _start_waiting_walkers(self) -> None:
        """Start the walking AI of background pedestrians spawned before the last step (as
        CARLA's own generate_traffic.py: before it, the client does not know where they
        stand yet and CARLA would place them at the map's origin)."""
        if not self._walkers_to_start:
            return
        waiting, self._walkers_to_start = self._walkers_to_start, []
        for walker, controller in waiting:
            try:
                if not (walker.is_alive and controller.is_alive):
                    continue
                controller.start()
                self._walk_somewhere(controller)
                controller.set_max_speed(1.0 + random.random() * 0.6)
            except RuntimeError:
                continue

    def _clear_leftovers(self) -> None:
        """Start every scenario from a clean world.  The CARLA server keeps every vehicle,
        pedestrian and sensor until it is restarted: a run that was killed (window or
        terminal closed, a crash) leaves its AV, traffic and sensors behind -- and the
        next AV was placed right into them, at the same start point (a growing stack of
        cars).  Traffic lights and signs are the map's own and stay."""
        if not settings.CLEAR_LEFTOVER_ACTORS_AT_START:
            return
        try:
            leftovers = [a for a in self.world.get_actors()
                         if a.type_id.startswith(("vehicle.", "walker.", "controller.", "sensor."))]
        except RuntimeError:
            return
        for actor in leftovers:
            if actor.type_id.startswith(("controller.ai.walker", "sensor.")):
                try:
                    actor.stop()
                except (AttributeError, RuntimeError):
                    pass
        if leftovers:
            self.client.apply_batch_sync([carla.command.DestroyActor(a) for a in leftovers], False)
            print("[carla] Removed {} vehicles / pedestrians / sensors left over from earlier runs.".format(
                len(leftovers)))
        # Parked cars an earlier run hid and could not show again.
        try:
            labels = [getattr(carla.CityObjectLabel, name) for name in ("Car", "Truck", "Bus", "Motorcycle", "Vehicles")
                      if hasattr(getattr(carla, "CityObjectLabel", None), name)]
            ids = {item.id for label in labels for item in self.world.get_environment_objects(label)}
            if ids:
                self.world.enable_environment_objects(ids, True)
        except (AttributeError, RuntimeError):
            pass
        try:
            self.world.wait_for_tick()
        except RuntimeError:
            pass

    def _load_map(self, map_name: Optional[str]) -> None:
        current = _short_map_name(self.world.get_map().name)
        if map_name and _short_map_name(map_name).lower() != current.lower():
            print("[carla] Loading map {} (this can take a while)...".format(map_name))
            self.world = self.client.load_world(_short_map_name(map_name))
            self._make_asynchronous()
        self.map = self.world.get_map()

    def _route_planner(self):
        name = self.map.name
        if name not in self._planner_cache:
            self._planner_cache[name] = self._GlobalRoutePlanner(self.map, ROUTE_STEP_METERS)
        return self._planner_cache[name]

    def _apply_environment(self, time_of_day: str, weather: str, lights: str) -> None:
        parameters = self.world.get_weather()
        for name, value in settings.WEATHER_PRESETS.get(weather, {}).items():
            setattr(parameters, name, value)
        altitude, azimuth = settings.SUN_PRESETS.get(time_of_day, settings.SUN_PRESETS["day"])
        parameters.sun_altitude_angle, parameters.sun_azimuth_angle = altitude, azimuth
        self.world.set_weather(parameters)
        if lights == "auto":
            on, intensity = (time_of_day == "night"), None
        else:
            on, intensity = settings.LIGHT_PRESETS.get(lights, (False, None))
        manager = self.world.get_lightmanager()
        street_lights = manager.get_all_lights(carla.LightGroup.Street)
        if on:
            manager.turn_on(street_lights)
            if intensity is not None:
                manager.set_intensity(street_lights, float(intensity))
        else:
            manager.turn_off(street_lights)

    def _spawn_ego(self, scene: Scene) -> None:
        library = self.world.get_blueprint_library()
        blueprint = _find_blueprint(library, scene.ego_blueprint) or library.find(settings.DEFAULT_EGO_BLUEPRINT)
        blueprint.set_attribute("role_name", settings.EGO_ROLE_NAME)
        spawn_points = self.map.get_spawn_points()
        if scene.ego_start is not None and not scene.ego_start.is_route_relative:
            start = scene.ego_start
            transform = carla.Transform(carla.Location(start.x, start.y, start.z_m + 0.5), carla.Rotation(yaw=start.yaw))
        else:
            index = scene.ego_spawn_point if scene.ego_spawn_point is not None else 0
            if not 0 <= index < len(spawn_points):
                print("[carla] Spawn point {} does not exist on this map (0-{}); using 0.".format(
                    index, len(spawn_points) - 1))
                index = 0
            transform = spawn_points[index]
        transform = self._clear_start(transform)
        ego = self.world.try_spawn_actor(blueprint, transform)
        if ego is None:   # something is in the way: another free spawn point (never on top of it)
            for candidate in spawn_points:
                ego = self.world.try_spawn_actor(blueprint, candidate)
                if ego is not None:
                    print("[carla] Warning: start position occupied; ego placed elsewhere.")
                    break
        if ego is None:
            raise RuntimeError("Could not spawn the ego vehicle.")
        self.ego = ego
        self.spawned.append(ego)
        self.world.wait_for_tick()

    def _clear_start(self, transform):
        """A start position for the AV that is not among the map's parked cars.  CARLA's
        spawn points ignore them (they are scenery), and in Town10 some stand in the
        rightmost driving lane: the AV would start inside or bumper to bumper with them.
        Then it starts in the next lane going the same way, or a little further on."""
        parked = [(car.get_location(), car.bounding_box.extent.x) for car in self._parked_cars]
        if not parked:
            return transform

        def free(location, forward) -> bool:
            for spot, length in parked:
                along = (spot.x - location.x) * forward.x + (spot.y - location.y) * forward.y
                across = abs((spot.x - location.x) * forward.y - (spot.y - location.y) * forward.x)
                if across < 2.6 and abs(along) < length + 2.4 + settings.START_CLEARANCE_METERS:
                    return False             # in this lane, too close ahead or behind
            return True
        if free(transform.location, transform.get_forward_vector()):
            return transform
        here = self.map.get_waypoint(transform.location)
        if here is None:
            return transform
        for ahead in (0.0, 8.0, 16.0, 24.0, 32.0, 45.0, 60.0, 80.0):
            for lanes in (0, -1, 1, -2, 2):
                lane = _lanes_over(here, lanes, driving_only=True) if lanes else here
                if lane is None or (lane.lane_id > 0) != (here.lane_id > 0):
                    continue
                if ahead:
                    following = lane.next(ahead)
                    if not following:
                        continue
                    lane = following[0]
                if lane.is_junction or not free(lane.transform.location, lane.transform.get_forward_vector()):
                    continue
                location = lane.transform.location
                print("[carla] The start position is among parked cars; starting {}{}.".format(
                    "in the next lane" if lanes else "", " {:.0f} m further on".format(ahead) if ahead else ""))
                return carla.Transform(carla.Location(location.x, location.y, transform.location.z),
                                       lane.transform.rotation)
        print("[carla] Warning: no start position clear of parked cars near the spawn point.")
        return transform

    def _ego_waypoint(self):
        """The lane the car is in and facing along.  ``map.get_waypoint`` returns the
        nearest lane centre, which at the edge of an intersection (e.g. stopped at the
        curb near the corner) is often a turning lane through it -- a route planned from
        there would make a turn the car never meant to, over the corner.  So the lane is
        taken where the car is clearly on the road, a few metres back, and followed up to
        the car, keeping its heading through the intersection."""
        transform = self.ego.get_transform()
        location, yaw = transform.location, transform.rotation.yaw

        def facing(waypoint) -> float:
            return abs((waypoint.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0)

        here = self.map.get_waypoint(location)
        if here is not None and not here.is_junction and facing(here) < 45.0:
            return here
        forward = transform.get_forward_vector()
        for back in (5.0, 10.0, 15.0, 20.0, 30.0):
            behind = self.map.get_waypoint(carla.Location(location.x - forward.x * back, location.y - forward.y * back,
                                                          location.z))
            if behind is None or behind.is_junction or facing(behind) > 45.0:
                continue
            waypoint, left = behind, back
            while left > 0.5:                       # forward to the car, the way it is heading
                options = waypoint.next(min(2.0, left))
                if not options:
                    break
                waypoint = min(options, key=facing)
                left -= 2.0
            return waypoint
        return here

    def _plan_route(self, start, spec: RouteSpec, turn_at_first_junction: str = "") -> List[Any]:
        """Waypoints from ``start``: to the spec's destination, or following the road."""
        destination = None
        if spec.destination is not None and not spec.destination.is_route_relative:
            destination = carla.Location(spec.destination.x, spec.destination.y, spec.destination.z_m)
        elif spec.destination_spawn_point is not None:
            spawn_points = self.map.get_spawn_points()
            if 0 <= spec.destination_spawn_point < len(spawn_points):
                destination = spawn_points[spec.destination_spawn_point].location
        if destination is not None:
            end = self.map.get_waypoint(destination)
            plan = self._route_planner().trace_route(start.transform.location, end.transform.location)
            if plan:
                return [waypoint for waypoint, _ in plan]
            print("[carla] No route to the destination; following the road instead.")
        # Follow the road, going straight at junctions (or turning once, for detours) --
        # never onto a road it has already driven.
        return self._road_route(start, spec.length_m, turn_at_first_junction)[0]

    def _set_trip_route(self, start, spec: RouteSpec, start_distance: float = 0.0) -> None:
        """self.route for a new trip from ``start``: the trip's route, and past its end
        (the destination) up to TRIP_ROOM_AFTER_END_METERS more of road, still driving no
        road twice where the roads allow -- where a curb spot past the end is looked for."""
        if spec.destination is not None or spec.destination_spawn_point is not None:
            self.route = _Route(self._plan_route(start, spec), start_distance)
            self._extend_route_past_junction()
            return
        waypoints, state = self._road_route(start, spec.length_m)
        trip_end = len(waypoints) - 1
        more, _ = self._road_route(waypoints[-1], settings.TRIP_ROOM_AFTER_END_METERS, state=state,
                                   clear_of_junctions=False, best_effort=True)
        self.route = _Route(waypoints + more[1:], start_distance)
        self.route.destination_m = self.route.cumulative[trip_end]
        self.route.loop_free_m = self.route.end_distance
        self._extend_route_past_junction()

    def _road_route(self, start, length_m: float, turn: str = "", state: Optional[Tuple[frozenset, Any]] = None,
                    clear_of_junctions: bool = True, best_effort: bool = False) -> Tuple[List[Any], Tuple[frozenset, Any]]:
        """A route following the road from ``start`` for ``length_m``, ending clear of
        intersections (ROUTE_END_CLEAR_OF_JUNCTION_METERS), and the roads it drove (for
        going on from its end: ``state``).  Straight on at junctions (or the turn asked
        for, once) -- but never onto a road it has already driven: where the way it
        would take leads back onto one, the last junction before that takes another way.
        So a route never passes its own end and then comes back to it.  (It used to go
        straight on everywhere: on Town10 an 800 m route lapped the ~600 m outer ring,
        drove past the destination and went round the block again to reach it.)
        Where no way is long enough (or the search takes too long: ROUTE_SEARCH_MAX_STEPS),
        the longest one found, and a note (not with ``best_effort``)."""
        steps = max(1, int(math.ceil(length_m / ROUTE_STEP_METERS - 1e-6)))
        clear = max(1, int(settings.ROUTE_END_CLEAR_OF_JUNCTION_METERS / ROUTE_STEP_METERS)) if clear_of_junctions else 0
        most = steps + int(settings.ROUTE_END_MAX_EXTENSION_METERS / ROUTE_STEP_METERS)
        budget = [settings.ROUTE_SEARCH_MAX_STEPS]
        best: List[Any] = [([start], state or (frozenset(), _road_key(start)))]

        def done(path) -> bool:
            return len(path) > steps and (len(path) > most or clear == 0 or not any(w.is_junction for w in path[-clear:]))

        def search(path: List[Any], visited: frozenset, current: Any, turn: str):
            while not done(path):
                options = path[-1].next(ROUTE_STEP_METERS)
                budget[0] -= 1
                if not options or budget[0] <= 0:
                    break
                ways = _ways_in_order(path[-1], options, turn) if len(options) > 1 else [(options[0], turn)]
                budget[0] -= 10 * (len(options) - 1)          # (following each way through the intersection)
                if len(ways) > 1:
                    for option, after in ways:
                        entered = _enter_road(option, visited, current)
                        if entered is not None:
                            found = search(path + [option], entered[0], entered[1], after)
                            if found is not None:
                                return found
                    break
                option, turn = ways[0]
                entered = _enter_road(option, visited, current)
                if entered is None:
                    break                              # back onto a road already driven
                visited, current = entered
                path.append(option)
            else:
                return path, (visited, current)
            if len(path) > len(best[0][0]):
                best[0] = (path, (visited, current))
            return None

        visited, current = state or (frozenset(), _road_key(start))
        found = search([start], visited, current, turn)
        if found is not None:
            return found
        path, end_state = best[0]
        if not best_effort and len(path) <= steps:
            print("[carla] Route: {:.0f} m instead of {:.0f} m (the roads from here allow no longer route that "
                  "drives no street twice).".format((len(path) - 1) * ROUTE_STEP_METERS, length_m))
        return path, end_state

    def _set_agent_plan(self, waypoints: List[Any]) -> None:
        self._offset_changes = []
        plan = [(waypoint, self._RoadOption.LANEFOLLOW) for waypoint in waypoints]
        self.agent.set_global_plan(plan, stop_waypoint_creation=True, clean_queue=True)

    def _remaining_route_waypoints(self) -> List[Any]:
        return self.route.waypoints[self.route_index:] if self.route else []

    def _follow_route_lane(self) -> None:
        """Plan along the route in the route's own lane (a new or changed route)."""
        self.lane_offset = self.lane_target = 0
        self._overtaking = None
        self._keep_lane_until_m = None
        self._offset_changes = []
        if not self._shift_plan(0):
            self._set_agent_plan(self.route.waypoints[self.route_index:] or self.route.waypoints)

    def _shift_plan(self, lanes: int) -> bool:
        """Follow the remaining route ``lanes`` lanes to the right (negative = left), 0 = the
        route's own lane.  False if there was nothing left to plan.

        The car keeps to its lane: through an intersection it takes its own lane's way
        through -- the one that comes out heading where the route goes, into the matching
        lane (right lane -> right lane) -- and carries on in the lane it came out in, as
        it does where the route itself jumps to another lane (a planned lane change):
        no lane change happens just because the route's line moves over.  (The lane a
        turn needs is got into separately, before that intersection: _lane_to_keep.)"""
        remaining = self._remaining_route_waypoints()
        changing = lanes != self.lane_offset
        skip = max(1, int(round(self._lane_change_length() / ROUTE_STEP_METERS))) if changing else 1
        start_index = self.route_index + skip
        self.lane_offset = lanes
        shifted, traced, way, changes = [], None, None, []
        for offset_in_list, waypoint in enumerate(remaining[skip:]):
            index = min(start_index + offset_in_list, len(self.route.cumulative) - 1)
            if waypoint.is_junction:
                if way is None:                           # the route enters an intersection
                    way = self._way_through(traced, index) if traced is not None and not traced.is_junction else []
                    if not way and lanes == 0:
                        way = "route"                     # (no way of our own: the route's)
                if way == "route":
                    shifted.append(waypoint)
                    traced = waypoint
                elif way:
                    traced = way.pop(0)
                    shifted.append(traced)
                continue                                  # (our way through may be shorter)
            if way and way != "route":                    # ... or longer than the route's
                shifted.extend(way)
                traced = way[-1]
            way = None
            target = waypoint if lanes == 0 else _lanes_over(waypoint, lanes, driving_only=True)
            if traced is not None and (traced.is_junction or target is None or abs(
                    target.transform.location.distance(traced.transform.location) - ROUTE_STEP_METERS) > 1.0):
                # Out of an intersection, or the route's line jumps lanes here: which lane
                # (relative to the route) is the car in now?  It stays in that one.
                following = traced.next(ROUTE_STEP_METERS)
                if following:
                    spot = following[0].transform.location
                    right = waypoint.transform.get_right_vector()
                    forward = waypoint.transform.get_forward_vector()

                    def miss(k):
                        lane = waypoint if k == 0 else _lanes_over(waypoint, k, driving_only=True)
                        if lane is None:
                            return 1e9
                        dx, dy = spot.x - lane.transform.location.x, spot.y - lane.transform.location.y
                        if abs(dx * forward.x + dy * forward.y) > 15.0:
                            return 1e9
                        return abs(dx * right.x + dy * right.y)
                    best = min(range(-4, 5), key=miss)
                    if best != lanes and miss(best) < 1.5:
                        lanes = best
                        changes.append((self.route.cumulative[index], best))
                        target = waypoint if lanes == 0 else _lanes_over(waypoint, lanes, driving_only=True)
            traced = target if target is not None else waypoint
            shifted.append(traced)
        if not shifted:
            return False
        self._set_agent_plan(shifted)
        self._offset_changes = changes
        return True

    def _way_through(self, entry, route_index: int) -> List[Any]:
        """From lane point ``entry`` just before an intersection: the waypoints of that
        lane's way through it that comes out heading where the route goes, into the lane
        that matches (right lane -> right lane, left lane -> left lane)."""
        waypoints = self.route.waypoints
        exit_index = route_index
        while exit_index < len(waypoints) - 1 and waypoints[exit_index].is_junction:
            exit_index += 1
        way = _choose_way(entry, entry.next(ROUTE_STEP_METERS) or [],
                          exit_yaw=waypoints[exit_index].transform.rotation.yaw)
        return list(way[1]) if way is not None else []

    # --- lane changes (all of them: pull over, operator, passing, returning) ----

    def _update_lane(self) -> None:
        """Move one lane toward ``lane_target`` when that is safe; otherwise keep the lane."""
        self._lane_blocker = None
        if self.lane_target == self.lane_offset or self.route is None:
            return
        step = self.lane_offset + (1 if self.lane_target > self.lane_offset else -1)
        blocker = self._lane_change_blocker(step)
        self._lane_blocker = blocker
        if blocker is None:
            side = "right" if step > self.lane_offset else "left"
            print("[carla] Lane change {}.".format(side))
            self._lane_changed = (time.monotonic(), side)
            self._shift_plan(step)

    def _lane_change_length(self) -> float:
        """Metres a lane change takes: short at a crawl (merging from a stop), 8 m at speed."""
        return max(4.0, min(LANE_CHANGE_SKIP_METERS, 3.0 + 1.2 * self.state.speed_mps))

    def _lane_change_blocker(self, lanes: int) -> Optional[Any]:
        """Why a change to ``lanes`` is not safe now (an object or a reason string), or None."""
        here = self.map.get_waypoint(self.ego.get_location())
        if here is None or here.is_junction:
            return "in an intersection"
        front = self.state.route_traveled_m + self.ego.bounding_box.extent.x
        returning_for_turn = lanes == 0 and self._turn_ahead_needs_route_lane()
        # Getting into the lane a turn needs: allowed as long as it is done before the
        # intersection; any other lane change keeps well clear of intersections.
        clearance = 1.0 if returning_for_turn else settings.LANE_CHANGE_CLEAR_OF_INTERSECTION_METERS
        junctions = self._route_junctions()
        after = settings.LANE_CHANGE_CLEAR_AFTER_INTERSECTION_METERS
        if returning_for_turn and any(0.0 < junction["entry_m"] - front < self._lane_change_length() + 25.0
                                      for junction in junctions):
            after = 2.0                                   # the turn is just ahead: no time to settle first
        rear = front - 2 * self.ego.bounding_box.extent.x
        for junction in junctions:
            if junction["entry_m"] - clearance < front + self._lane_change_length() and junction["exit_m"] + after > rear:
                return "near an intersection"
        index = min(self.route_index, len(self.route.waypoints) - 1)
        ahead = min(index + int((LANE_CHANGE_SKIP_METERS + 10.0) / ROUTE_STEP_METERS), len(self.route.waypoints) - 1)
        for waypoint in (self.route.waypoints[index], self.route.waypoints[ahead]):
            if lanes != 0 and _lanes_over(waypoint, lanes, driving_only=True) is None:
                return "no such lane"
        return self._vehicle_in_lane(lanes)

    def _vehicle_in_lane(self, lanes: int) -> Optional[Any]:
        """A vehicle (or placed obstacle) in the gap the car would change into, or None."""
        route, traveled = self.route, self.state.route_traveled_m
        lane_width = self.route.waypoints[min(self.route_index, len(route.waypoints) - 1)].lane_width
        target_lateral = lanes * lane_width
        my_speed, ego = self.state.speed_mps, self.ego.get_location()
        candidates = [a for a in self.world.get_actors().filter("vehicle.*") if a.id != self.ego.id]
        candidates += [a for a in self.spawned if a.id in self.scene_actor_ids and not a.type_id.startswith("walker.")
                       and a not in candidates]
        candidates += self._parked_near(ego, 70.0)
        # Moving over to pull in at a curb spot (and braking for it): like a driver it merges
        # in behind a car that drives on ahead in that lane -- in heavy traffic there is never
        # the usual gap ahead.
        merging_to_park = self._parking_lane_change() and lanes > self.lane_offset
        for actor in candidates:
            location = actor.get_location()
            if location.distance(ego) > 70.0:
                continue
            route_m, lateral, _ = route.project(location.x, location.y, near_index=max(0, self.route_index - 15),
                                                window=90)
            if abs(lateral - target_lateral) > 0.6 * lane_width:
                continue
            velocity = actor.get_velocity()
            closing = math.hypot(velocity.x, velocity.y) - my_speed      # how fast it catches up from behind
            behind = max(settings.LANE_CHANGE_GAP_BEHIND_METERS, closing * settings.LANE_CHANGE_TIME_GAP_SECONDS + 6.0)
            ahead = settings.LANE_CHANGE_GAP_AHEAD_METERS + my_speed
            if merging_to_park:
                ahead = min(ahead, 6.0 + 0.7 * my_speed + 2.5 * max(0.0, -closing))
            if -behind < route_m - traveled < ahead:
                return actor
        return None

    def _turn_ahead_needs_route_lane(self, lanes: Optional[int] = None) -> bool:
        """Does the route turn at an intersection within 60 m that the car cannot make
        from lane ``lanes`` (default: the one it is in)?  Then it must be back in the
        route's lane first.  A lane that has the same turn keeps the car in it."""
        lanes = self.lane_offset if lanes is None else lanes
        front = self.state.route_traveled_m + self.ego.bounding_box.extent.x
        for junction in self._route_junctions():
            if 0.0 < junction["entry_m"] - front < 60.0 and abs(junction["turn"]) > 30.0:
                if lanes == 0 or not self._lane_can_turn(lanes, junction):
                    return lanes != 0
        return False

    def _lane_can_turn(self, lanes: int, junction: Dict[str, Any]) -> bool:
        """Can a car ``lanes`` lanes over from the route make the route's turn here?"""
        route = self.route
        index = max(0, route.index_at(junction["entry_m"]) - 1)
        lane = _lanes_over(route.waypoints[index], lanes, driving_only=True)
        if lane is None or (lane.lane_id > 0) != (route.waypoints[index].lane_id > 0):
            return False
        for _ in range(5):                       # up to the intersection
            following = lane.next(ROUTE_STEP_METERS)
            if not following or following[0].is_junction:
                break
            lane = following[0]
        return bool(self._way_through(lane, route.index_at(junction["entry_m"])))

    def _lane_to_keep(self) -> int:
        """The lane to drive in (lanes right of the route's lane): the one the car is in --
        unless it is oncoming traffic's, or a turn ahead cannot be made from it; then the
        nearest lane that is right (the route's own lane at worst: it always can).

        With settings.KEEP_RIGHT: the rightmost lane going our way instead (same exceptions)."""
        if self.route is None:
            return 0
        waypoint = self.route.waypoints[min(self.route_index, len(self.route.waypoints) - 1)]
        curb = self._curb_lane_before_trip_end()
        if curb is not None:
            return curb
        if settings.KEEP_RIGHT:
            _, right = _rightmost_lane(waypoint)
            for lanes in range(right, 0, -1):
                if not self._turn_ahead_needs_route_lane(lanes):
                    return lanes
            return 0
        lanes = self.lane_offset
        while lanes != 0:
            lane = _lanes_over(waypoint, lanes, driving_only=True)
            if lane is not None and (lane.lane_id > 0) == (waypoint.lane_id > 0) and \
                    not self._turn_ahead_needs_route_lane(lanes):
                break
            lanes += -1 if lanes > 0 else 1
        return lanes

    def _curb_lane_before_trip_end(self) -> Optional[int]:
        """Near where the trip ends (within TRIP_END_CURB_LANE_METERS, past the last
        intersection before it): the curb lane (lanes right of the route's lane), like a
        driver about to stop for someone waiting at the curb.  Else None."""
        if not settings.TRIP_END_CURB_LANE_METERS or self.route is None or self.route_finishing:
            return None
        traveled = self.state.route_traveled_m
        if not 0.0 < self.destination_m - traveled <= settings.TRIP_END_CURB_LANE_METERS:
            return None
        waypoints = self.route.waypoints
        here = min(self.route_index, len(waypoints) - 1)
        if any(waypoint.is_junction for waypoint in waypoints[here:self.route.index_at(self.destination_m) + 1]):
            return None                                    # (the lane the intersection needs, first)
        return _rightmost_lane(waypoints[here])[1]

    def _manage_lanes(self, hazard_vehicle: Optional[Any]) -> None:
        """AV mode: pass a stopped car in the next lane going our way (and stay in that lane);
        get into the lane a turn ahead needs.  No other lane changes."""
        now = time.monotonic()
        if self._overtaking is not None or self._keep_lane_until_m is not None:
            passed = True
            if self._overtaking is not None:
                actor = (self.world.get_actor(self._overtaking) if self._overtaking >= 0 else
                         next((car for car in self._parked_cars if car.id == self._overtaking), None))
                if actor is not None:
                    location = actor.get_location()
                    actor_m = self.route.project(location.x, location.y, near_index=max(0, self.route_index - 15),
                                                 window=90)[0]
                    passed = actor_m < self.state.route_traveled_m - 2 * self.ego.bounding_box.extent.x - 6.0
            if self._keep_lane_until_m is not None and self.state.route_traveled_m < self._keep_lane_until_m:
                passed = False                        # the operator's lane change: not yet
            if passed or self._turn_ahead_needs_route_lane():
                self._overtaking = None
                self._keep_lane_until_m = None
                self.lane_target = self._lane_to_keep()     # stay in this lane (unless a turn needs another)
        elif not self._parking_lane_change() and self.lane_target == self.lane_offset and self._tick_count % 10 == 0:
            # Only when a turn ahead cannot be made from this lane (or it is oncoming traffic's):
            # into the nearest lane that can -- well before the intersection.
            target = self._lane_to_keep()
            if target != self.lane_target:
                self.lane_target = target
        if hazard_vehicle is None or not settings.OVERTAKE_STOPPED_VEHICLES:
            self._stuck_behind_since = None
            return
        if self._stuck_behind_since is None:
            self._stuck_behind_since = now
            return
        if now - self._stuck_behind_since < settings.OVERTAKE_AFTER_SECONDS or self.lane_target != self.lane_offset:
            return
        if self._curb_lane_before_trip_end() is not None and _speed_of(hazard_vehicle) > 0.5:
            return              # (just before the trip end: stay behind slow traffic in the curb lane)
        waypoint = self.route.waypoints[min(self.route_index, len(self.route.waypoints) - 1)]
        for side in (-1, 1):                          # left lane first, else a free lane on the right
            lane = _lanes_over(waypoint, self.lane_offset + side, driving_only=True)
            if self._turn_ahead_needs_route_lane(self.lane_offset + side):
                continue                              # could not make the turn ahead from there
            if lane is not None and (lane.lane_id > 0) == (waypoint.lane_id > 0):   # same direction only
                if self._lane_change_blocker(self.lane_offset + side) is None:
                    print("[carla] Passing a stopped / slow {} on the {}.".format(_describe(hazard_vehicle),
                                                                          "left" if side < 0 else "right"))
                    self._overtaking = hazard_vehicle.id
                    self.lane_target = self.lane_offset + side
                    self._stuck_behind_since = None
                    self._update_lane()
                    return

    def _pass_parked_car(self, car) -> bool:
        """A parked car (part of the map) stands in our lane: change into a free lane
        going our way to pass it (when safe; until then the car waits behind it).
        False if there is no such lane (then the operator is asked)."""
        if self._overtaking == car.id:
            return True
        waypoint = self.route.waypoints[min(self.route_index, len(self.route.waypoints) - 1)]
        for side in (-1, 1):                          # left lane first
            lanes = self.lane_offset + side
            lane = _lanes_over(waypoint, lanes, driving_only=True)
            if lane is None or (lane.lane_id > 0) != (waypoint.lane_id > 0):
                continue                              # no lane, or oncoming traffic's
            if self._turn_ahead_needs_route_lane(lanes):
                continue
            print("[carla] A parked car blocks our lane: passing it on the {}.".format("left" if side < 0 else "right"))
            self._overtaking, self._pass_from_lane = car.id, self.lane_offset
            self._keep_lane_until_m = None
            self.lane_target = lanes
            self._update_lane()
            return True
        return False

    def _replan_from_here(self, minimum_length: float = 0.0) -> None:
        """New plan from the car's current position along the rest of the route."""
        if self.route is None:
            return
        _, lateral, index = self.route.project(self.ego.get_location().x, self.ego.get_location().y)
        remaining = self.route.waypoints[index + 1:]
        if len(remaining) * ROUTE_STEP_METERS < minimum_length:
            start = self._ego_waypoint()
            remaining = self._plan_route(start, RouteSpec({"length_m": minimum_length}))[1:]
            self.lane_offset = self.lane_target = 0
            if remaining:
                self._set_agent_plan(remaining)
            return
        # Continue in the lane the car is in now (e.g. after manual driving) and stay in it
        # (unless a turn ahead needs another lane, or it is oncoming traffic's).
        waypoint = self.route.waypoints[index]
        lanes = int(round(lateral / max(1.0, waypoint.lane_width)))
        while lanes != 0 and _lanes_over(waypoint, lanes, driving_only=True) is None:
            lanes -= 1 if lanes > 0 else -1
        self.route_index = index
        self.lane_offset = lanes
        self._overtaking = None
        self.lane_target = self._lane_to_keep()
        if lanes == 0:
            if remaining:
                self._set_agent_plan(remaining)
        else:
            self._shift_plan(lanes)

    # --- actors -------------------------------------------------------------

    def _placement_transform(self, at: Placement, kind: str):
        """Map transform for a placement (absolute or along the route)."""
        height = SPAWN_HEIGHT.get(kind, 0.1)
        if not at.is_route_relative:
            return carla.Transform(carla.Location(at.x, at.y, at.z_m + height),
                                   carla.Rotation(pitch=at.pitch, yaw=at.yaw, roll=at.roll))
        route = self.route
        index = route.index_at(at.route_m)
        base = route.waypoints[index]
        # Extrapolate beyond the end of the route if needed.
        overshoot = at.route_m - route.cumulative[index]
        if overshoot > 0.5:
            following = base.next(overshoot)
            base = following[0] if following else base
        waypoint = _lanes_over(base, at.lane) if at.lane != 0 else base
        if waypoint is None:
            waypoint = base
        location = waypoint.transform.location
        if waypoint is base and at.lane != 0:   # no such lane: shift by lane widths instead
            right = base.transform.get_right_vector()
            location = location + carla.Location(right.x * at.lane * base.lane_width, right.y * at.lane * base.lane_width)
        right = base.transform.get_right_vector()
        location = carla.Location(location.x + right.x * at.lateral_m, location.y + right.y * at.lateral_m,
                                  location.z + at.z_m + height)
        yaw = base.transform.rotation.yaw + at.yaw   # relative to the route direction
        return carla.Transform(location, carla.Rotation(pitch=at.pitch, yaw=yaw, roll=at.roll))

    def _spawn_scene_actor(self, spec: ActorSpec) -> Optional[Any]:
        library = self.world.get_blueprint_library()
        blueprint = _find_blueprint(library, spec.blueprint)
        if blueprint is None:
            print("[carla] Warning: blueprint '{}' does not exist; skipped.".format(spec.blueprint))
            return None
        for key, value in spec.attributes.items():
            if blueprint.has_attribute(key):
                blueprint.set_attribute(key, value)
        if blueprint.has_attribute("is_invincible"):
            blueprint.set_attribute("is_invincible", "false")
        kind = "walker" if spec.is_walker else "vehicle" if spec.is_vehicle else "prop"
        transform = self._placement_transform(spec.at, kind)
        actor = self.world.try_spawn_actor(blueprint, transform)
        if actor is None:   # e.g. overlapping something: try a little higher
            transform.location.z += 0.5
            actor = self.world.try_spawn_actor(blueprint, transform)
        if actor is None:
            print("[carla] Warning: could not place '{}' at {}.".format(spec.blueprint, spec.at))
            return None
        self.spawned.append(actor)
        self.scene_actor_ids.add(actor.id)
        self.actor_names[actor.id] = spec.name
        if spec.is_vehicle:
            actor.set_simulate_physics(True)
            light_value = 0
            for name in spec.lights:
                light_value |= int(getattr(carla.VehicleLightState, name, 0))
            if light_value:
                actor.set_light_state(carla.VehicleLightState(light_value))
            actor.apply_control(carla.VehicleControl(hand_brake=True))
        elif spec.is_walker:
            if spec.walk_to is not None:
                target = self._placement_transform(spec.walk_to, "walker").location
                self.walker_targets[actor.id] = (target, spec.walk_speed)
        else:
            actor.set_simulate_physics(spec.simulate_physics)
        return actor

    def _move_walkers(self) -> None:
        """Walk scripted pedestrians in a straight line to their targets
        (CARLA's AI walkers only use sidewalks and crosswalks)."""
        for actor in self.spawned:
            target = self.walker_targets.get(actor.id)
            if target is None:
                continue
            location, speed = target
            if self._walker_stuck(actor):
                actor.apply_control(carla.WalkerControl(carla.Vector3D(0, 0, 0), 0.0))
                print("[carla] Pedestrian '{}' is blocked; it stops there.".format(
                    self.actor_names.get(actor.id) or actor.type_id))
            elif not _walk_towards(actor, location, speed):
                continue
            del self.walker_targets[actor.id]
            self.walker_progress.pop(actor.id, None)

    def _walk_step(self, walker, target, speed: float, progress: Dict[str, Any]) -> bool:
        """Walk ``walker`` toward ``target``; True once there.  Getting no closer for
        WALKER_NO_PROGRESS_SECONDS (a curb, a pole, the car's door): first a jump, then
        -- within a step of the target -- a step straight up onto it, as a person would;
        further away, a few steps to the side (round a pole, a bin) and on again: never
        a jump across the street to it (that looked like someone appearing by magic)."""
        now, here = time.monotonic(), walker.get_location()
        distance = math.hypot(target.x - here.x, target.y - here.y)
        if distance < 0.3:
            walker.apply_control(carla.WalkerControl(carla.Vector3D(0, 0, 0), 0.0))
            return True
        toward = carla.Vector3D((target.x - here.x) / distance, (target.y - here.y) / distance, 0.0)
        if now < progress.get("aside_until", 0.0):
            side = progress["aside"]
            walker.apply_control(carla.WalkerControl(
                carla.Vector3D(0.5 * toward.x - side * toward.y, 0.5 * toward.y + side * toward.x, 0.0), speed))
            return False
        if distance < progress.get("best", float("inf")) - 0.2:
            progress.update(best=distance, since=now)
        elif now - progress.setdefault("since", now) > settings.WALKER_NO_PROGRESS_SECONDS:
            if not progress.get("jumped"):
                progress.update(jumped=True, since=now)
                walker.apply_control(carla.WalkerControl(toward, speed, True))
                return False
            if distance > settings.WALKER_MAX_STEP_UP_METERS:
                side = -progress.get("aside", -1.0)            # (the other side each time)
                progress.update(aside=side, aside_until=now + 1.5, since=now + 1.5, jumped=False,
                                best=float("inf"))
                return False
            walker.set_location(carla.Location(target.x, target.y, target.z + SPAWN_HEIGHT["walker"]))
            walker.apply_control(carla.WalkerControl(carla.Vector3D(0, 0, 0), 0.0))
            progress["stepped"] = True
            print("[carla] Pedestrian stepped up onto the curb / past the obstacle.")
            return True
        walker.apply_control(carla.WalkerControl(
            carla.Vector3D((target.x - here.x) / distance, (target.y - here.y) / distance, 0.0), speed))
        return False

    def _walker_stuck(self, walker) -> bool:
        """True once a scripted walker has not moved for WALKER_STUCK_SECONDS."""
        now, here = time.monotonic(), walker.get_location()
        last = self.walker_progress.get(walker.id)
        if last is None or here.distance(last[0]) > 0.3:
            self.walker_progress[walker.id] = (here, now)
            return False
        if now - last[1] < settings.WALKER_STUCK_SECONDS:
            return False
        self.walker_progress[walker.id] = (here, now)   # count again from here
        return True

    # --- passenger drop-off at the route end ----------------------------------

    def _start_dropoff(self) -> bool:
        """Let the passenger out on the curb side.  False if there is no drop-off."""
        if not settings.DROP_OFF_PASSENGER_AT_ROUTE_END or self.passenger_dropped:
            return False
        self.passenger_dropped = True
        transform = self.ego.get_transform()
        forward, right = transform.get_forward_vector(), transform.get_right_vector()
        blueprint = self._passenger_blueprint(self.passenger_look)
        walker, door = None, None
        for gap in (0.5, 1.0, 1.5):     # beside the rear door; further out if something is in the way
            door = self._beside_rear_door(gap, SPAWN_HEIGHT["walker"])
            walker = self.world.try_spawn_actor(
                blueprint, carla.Transform(door, carla.Rotation(yaw=transform.rotation.yaw + 90.0)))
            if walker is not None:
                break
        if walker is None:
            print("[carla] Warning: no room beside the car for the passenger to get out; drop-off skipped.")
            return False
        self.spawned.append(walker)
        self._set_passenger_door(True)
        self.dropoff = {"walker": walker, "path": self._passenger_path(door, forward, right),
                        "started": time.monotonic(), "door_open": True}
        print("[carla] Passenger getting out ({}).".format(walker.type_id))
        return True

    def _passenger_blueprint(self, look: str = ""):
        """The pedestrian blueprint ``look`` (so a passenger looks the same getting in and out), else a random one."""
        library = self.world.get_blueprint_library()
        blueprint = _find_blueprint(library, look) if look else None
        if blueprint is None:
            blueprint = random.choice(library.filter("walker.pedestrian.*"))
        if blueprint.has_attribute("is_invincible"):
            blueprint.set_attribute("is_invincible", "false")
        return blueprint

    def _beside_rear_door(self, gap: float, height: float = 0.0):
        """Point ``gap`` metres out from the car's right side, level with the rear door."""
        transform = self.ego.get_transform()
        forward, right = transform.get_forward_vector(), transform.get_right_vector()
        side = self.ego.bounding_box.extent.y + gap
        return transform.location + carla.Location(right.x * side - forward.x * 0.4,
                                                   right.y * side - forward.y * 0.4, height)

    def _passenger_ids(self) -> set:
        """The passengers getting out or in: never obstacles, never collisions."""
        return {trip["walker"].id for trip in (self.dropoff, self.pickup) if trip is not None}

    def _passenger_path(self, door, forward, right) -> List[Any]:
        """Points the passenger walks through: to the sidewalk, then along it in the driving direction."""
        away = settings.PASSENGER_WALK_AWAY_METERS
        sidewalk = self.map.get_waypoint(door, project_to_road=True, lane_type=carla.LaneType.Sidewalk)
        if sidewalk is None or sidewalk.transform.location.distance(door) > settings.PASSENGER_MAX_SIDEWALK_DISTANCE_METERS:
            curb = door + carla.Location(right.x * 2.5, right.y * 2.5, 0.0)
            return [curb, curb + carla.Location(forward.x * away, forward.y * away, 0.0)]
        along = sidewalk.transform.get_forward_vector()
        same_direction = along.x * forward.x + along.y * forward.y >= 0.0
        path, current = [sidewalk.transform.location], sidewalk
        for _ in range(int(away / 3.0)):
            options = current.next(3.0) if same_direction else current.previous(3.0)
            if not options:
                break
            current = options[0]
            path.append(current.transform.location)
        return path

    def _update_dropoff(self) -> None:
        """Walk the passenger away; remove them when gone, which completes the route."""
        dropoff = self.dropoff
        if dropoff is None:
            return
        walker, path = dropoff["walker"], dropoff["path"]
        elapsed = time.monotonic() - dropoff["started"]
        if dropoff["door_open"] and elapsed >= settings.PASSENGER_DOOR_OPEN_SECONDS:
            self._set_passenger_door(False)
            dropoff["door_open"] = False
        if path and self._walk_step(walker, path[0], settings.PASSENGER_WALK_SPEED_MPS,
                                    dropoff.setdefault("progress", {})):
            path.pop(0)
            # One step-up is a curb; needing another one straight after means the
            # passenger cannot walk here at all: end the walk.
            stepped = dropoff["progress"].get("stepped", False)
            if stepped and dropoff.get("stepped_last"):
                del path[:]
            dropoff["stepped_last"] = stepped
            dropoff["progress"] = {}
        if path and elapsed < settings.PASSENGER_DROPOFF_TIMEOUT_SECONDS:
            return
        if dropoff["door_open"]:
            self._set_passenger_door(False)
        self.dropoff = None
        self.walker_progress.pop(walker.id, None)
        self.destroy_actor(walker)
        print("[carla] Passenger dropped off{}.".format(
            " (time limit reached before the end of the walk)" if path else ""))
        if self.mode == DrivingMode.DROPPING_OFF:
            self.mode = DrivingMode.ROUTE_COMPLETE

    def _set_passenger_door(self, open_door: bool) -> None:
        try:
            if open_door:
                self.ego.open_door(carla.VehicleDoor.RR)
            else:
                self.ego.close_door(carla.VehicleDoor.RR)
        except (AttributeError, RuntimeError):
            pass   # CARLA before 0.9.13, or a car model without opening doors

    # --- picking up the next passenger -----------------------------------------

    def _waiting_spot(self, route_m: float) -> Tuple[Any, Any]:
        """(where a passenger waits for a car stopping at ``route_m``: on the sidewalk beside
        the curb lane there -- or 1.5 m past that lane's edge --, the curb lane's transform)."""
        curb_lane, _ = _rightmost_lane(self.route.waypoints[self.route.index_at(route_m)])
        road = curb_lane.transform
        sidewalk = self.map.get_waypoint(road.location, project_to_road=True, lane_type=carla.LaneType.Sidewalk)
        if sidewalk is not None and \
                sidewalk.transform.location.distance(road.location) <= settings.PASSENGER_MAX_SIDEWALK_DISTANCE_METERS:
            return sidewalk.transform.location, road
        right, side = road.get_right_vector(), curb_lane.lane_width / 2.0 + 1.5
        return road.location + carla.Location(right.x * side, right.y * side, 0.0), road

    def _spawn_waiting_passenger(self, look: str = "") -> None:
        """A pedestrian waiting on the sidewalk beside the curb lane where the trip ends
        (looking like ``look``, a blueprint id, if given)."""
        self.pickup = None
        spot, road = self._waiting_spot(self.destination_m)
        forward = road.get_forward_vector()
        blueprint = self._passenger_blueprint(look)
        for back in (0.0, 1.5, 3.0):    # slightly earlier along the road if the spot is taken
            location = spot + carla.Location(-forward.x * back, -forward.y * back, SPAWN_HEIGHT["walker"])
            walker = self.world.try_spawn_actor(
                blueprint, carla.Transform(location, carla.Rotation(yaw=road.rotation.yaw - 90.0)))   # facing the road
            if walker is not None:
                self.spawned.append(walker)
                self.pickup = {"walker": walker, "boarding": False}
                return
        print("[carla] Warning: no room for the waiting passenger; the car will stop there anyway.")

    def _start_boarding(self) -> None:
        """Stopped at the pickup point: the waiting passenger walks to the rear door and gets in."""
        pickup = self.pickup
        if pickup is None:               # nobody could be placed: an unseen passenger gets in
            self.passenger_look = ""
            self._start_destination_leg()
            return
        if not pickup["boarding"]:
            target = self._beside_rear_door(0.4)
            walk = pickup["walker"].get_location().distance(target)     # longer if the car pulled forward
            pickup.update(boarding=True, target=target, started=time.monotonic(), progress={},
                          timeout=max(settings.PASSENGER_BOARDING_TIMEOUT_SECONDS,
                                      walk / settings.PASSENGER_WALK_SPEED_MPS + 8.0))
            self.walker_progress.pop(pickup["walker"].id, None)
        self._set_passenger_door(True)
        print("[carla] Passenger getting in.")

    def _update_pickup(self) -> None:
        """Walk the boarding passenger to the door; once there (or blocked), they are in the car."""
        pickup = self.pickup
        if pickup is None:
            return
        if not pickup["boarding"]:
            self._passenger_meets_car(pickup)
            return
        walker = pickup["walker"]
        arrived = self._walk_step(walker, pickup["target"], settings.PASSENGER_WALK_SPEED_MPS,
                                  pickup.setdefault("progress", {}))
        if not arrived and time.monotonic() - pickup["started"] < pickup.get("timeout", settings.PASSENGER_BOARDING_TIMEOUT_SECONDS):
            return
        self.pickup = None
        self.passenger_look = walker.type_id   # the same person gets out at the destination
        self.walker_progress.pop(walker.id, None)
        self.destroy_actor(walker)
        self._set_passenger_door(False)
        print("[carla] Passenger on board ({}).".format(walker.type_id))
        if self.mode == DrivingMode.PICKING_UP:   # otherwise the operator has taken over; Resume AV continues
            self._start_destination_leg()

    def _passenger_meets_car(self, pickup: Dict[str, Any]) -> None:
        """The car is heading for a curb spot away from the waiting passenger (theirs was
        taken, or it could not stop there in time): like a person who sees their ride stop
        further on, they walk along the sidewalk to beside that spot -- so they are there
        to get in when it stops, not a block behind it."""
        park = self._parking
        walker = pickup["walker"]
        if self.route_finishing and self.route_end_action == "pickup" and park is not None and \
                park.get("spot") is not None:
            spot_m = round(park["spot"]["route_m"], 1)
            if pickup.get("meet_m") != spot_m:
                target, _ = self._waiting_spot(spot_m)
                pickup.update(meet_m=spot_m, progress={},
                              meet=target if walker.get_location().distance(target) >
                              settings.PASSENGER_MEETS_CAR_METERS else None)
                away = walker.get_location().distance(target)
                if pickup["meet"] is not None and abs(away - pickup.get("said_m", -99.0)) >= 10.0:
                    pickup["said_m"] = away                # (once, not for every metre the stop moves on)
                    print("[carla] The car stops {:.0f} m from the waiting passenger; they walk over to it.".format(
                        away))
        target = pickup.get("meet")
        if target is not None and self._walk_step(walker, target, settings.PASSENGER_HURRY_SPEED_MPS,
                                                   pickup.setdefault("progress", {})):
            pickup["meet"] = None

    def _start_destination_leg(self) -> None:
        self.route_end_action = "dropoff"
        self.passenger_dropped = False
        self.state.trip_leg = "destination"
        self._follow_new_route(self.next_trip_length_m)
        print("[carla] Driving the passenger to their destination ({:.0f} m).".format(
            self.destination_m - self.route.cumulative[0]))

    def _on_obstacle(self, event) -> None:
        """Runs on CARLA's thread: something solid ``event.distance`` m ahead of a front corner."""
        other = getattr(event, "other_actor", None)
        try:
            if other is not None and other.id in (self.ego.id,) or \
                    other is not None and other.type_id.startswith(("walker.", "sensor.", "controller.")):
                return                       # pedestrians: handled by the path check (they move away)
        except (AttributeError, RuntimeError):
            pass
        try:
            kind = other.type_id if other is not None else ""
        except (AttributeError, RuntimeError):
            kind = ""
        if not kind.startswith(("vehicle.", "static.prop")):
            return       # the road surface on a slope, buildings, poles...: not an obstacle in our way
        self._front_hit = (time.monotonic(), float(event.distance), kind.startswith("vehicle."))

    def _solid_ahead(self, vehicles: bool = True) -> Optional[float]:
        """Metres to something solid right ahead (front obstacle sensors, last 0.3 s), or None.
        ``vehicles=False``: only things that are not vehicles (traffic is BasicAgent's job:
        braking hard for every car ahead would brake-check the traffic behind)."""
        when, distance, vehicle = self._front_hit
        if time.monotonic() - when >= 0.3 or (vehicle and not vehicles):
            return None
        return distance

    def _describe_collision(self, other_id: int, other_type: str) -> str:
        """E.g. "vehicle.audi.a2 behind-left, it 9 mph / AV 0 mph (AV: autonomous, waiting for: traffic, lane +1)"."""
        text = other_type
        try:
            other = self.world.get_actor(other_id)
            transform = self.ego.get_transform()
            if other is not None:
                offset = other.get_location() - transform.location
                forward, right = transform.get_forward_vector(), transform.get_right_vector()
                along = offset.x * forward.x + offset.y * forward.y
                side = offset.x * right.x + offset.y * right.y
                where = ("ahead" if along > 1.5 else "behind" if along < -1.5 else "beside")
                if abs(side) > 1.0:
                    where += "-right" if side > 0 else "-left"
                velocity = other.get_velocity()
                text += " {}, it {:.0f} mph / AV {:.0f} mph".format(
                    where, math.hypot(velocity.x, velocity.y) / MPH_TO_MPS, self.state.speed_mph)
        except (RuntimeError, AttributeError):
            pass
        return "{} (AV: {}, waiting for: {}, lane {:+d})".format(
            text, self.mode, self.state.waiting_for or "-", self.lane_offset)

    def _on_collision(self, event) -> None:
        """Runs on CARLA's thread.  A passenger brushing the car while getting out or in is not a collision."""
        other = event.other_actor
        if other.id in self._passenger_ids():
            return
        now = time.monotonic()
        if now - self._last_contact.get(other.id, -99.0) < 2.0:
            self._last_contact[other.id] = now       # the same contact (CARLA reports every frame)
            return
        self._last_contact[other.id] = now
        self._collisions.append((other.id, other.type_id))

    def _spawn_traffic(self, vehicles: int, walkers: int) -> None:
        """Background traffic driven by CARLA's Traffic Manager and walker AI."""
        self._wanted_cars, self._wanted_walkers = max(0, vehicles), max(0, walkers)
        if vehicles <= 0 and walkers <= 0:
            return
        traffic_manager = self.client.get_trafficmanager()
        self._traffic_manager = traffic_manager
        traffic_manager.set_synchronous_mode(self._lockstep)
        for setting, value in (("set_global_distance_to_leading_vehicle", settings.NPC_FOLLOW_DISTANCE_METERS),
                               ("global_percentage_speed_difference", settings.NPC_SPEED_BELOW_LIMIT_PERCENT),
                               ("set_respawn_dormant_vehicles", False)):      # never remove cars far away
            try:
                getattr(traffic_manager, setting)(value)
            except (AttributeError, RuntimeError):
                pass
        cars = sum(self._spawn_npc_car(away_from_ego=15.0) for _ in range(vehicles))
        people = sum(self._spawn_npc_walker() for _ in range(walkers))
        self._advance_world()                  # (the pedestrians start walking once the client knows them)
        print("[carla] Background traffic: {} of {} cars, {} of {} pedestrians.".format(cars, vehicles, people, walkers))

    def _npc_spawn_points(self, away_from_ego: float) -> List[Any]:
        """Free spawn points at least ``away_from_ego`` from the AV and 25 m from the scene's obstacles."""
        ego = self.ego.get_location()
        avoid = [a.get_location() for a in self.spawned if a.id in self.scene_actor_ids]
        taken = [car.get_location() for car in self._npc_cars]
        points = [p for p in self.map.get_spawn_points()
                  if p.location.distance(ego) > away_from_ego
                  and all(p.location.distance(spot) > 25.0 for spot in avoid)
                  and all(p.location.distance(spot) > 8.0 for spot in taken)]
        random.shuffle(points)
        return points

    def _npc_car_blueprints(self) -> List[Any]:
        """Ordinary cars and vans: no trucks or buses (they block Town10's tight turns) and no
        police cars, ambulances or fire trucks (they would look like part of a scenario)."""
        library = self.world.get_blueprint_library()
        chosen = []
        for blueprint in library.filter("vehicle.*"):
            def attribute(name):
                return _blueprint_attribute(blueprint, name)
            if attribute("number_of_wheels") not in ("", "4"):
                continue
            if attribute("base_type") and attribute("base_type").lower() not in ("car", "van"):
                continue
            if attribute("special_type").lower() == "emergency" or any(
                    word in blueprint.id for word in ("police", "ambulance", "firetruck", "carlacola", "fusorosa",
                                                      "cybertruck", "european_hgv")):
                continue
            chosen.append(blueprint)
        return chosen or [b for b in library.filter("vehicle.*")]

    def _spawn_npc_car(self, away_from_ego: float, hidden: bool = False) -> bool:
        """One more background car at a free spawn point (``hidden``: only out of the cameras'
        sight, for cars added while the operator is watching)."""
        blueprints = self._npc_car_blueprints()
        looked = 0
        for point in self._npc_spawn_points(away_from_ego)[:30]:     # keep trying until one is free
            if hidden:
                looked += 1
                if looked > 12:
                    return False
                if not self._out_of_sight(point.location) or not self._spawn_clear(point.location):
                    continue
            blueprint = random.choice(blueprints)
            if blueprint.has_attribute("role_name"):
                # CARLA's Traffic Manager DELETES any of its cars that stands still for 90 s
                # (e.g. queued behind the AV while the operator decides): "hero" cars are exempt.
                blueprint.set_attribute("role_name", "hero")
            colors = list(getattr(blueprint.get_attribute("color"), "recommended_values", [])) \
                if blueprint.has_attribute("color") else []
            if colors:
                blueprint.set_attribute("color", random.choice(colors))
            car = self.world.try_spawn_actor(blueprint, point)
            if car is None:
                continue
            car.set_autopilot(True, self._traffic_manager.get_port())
            # The rules of the road, explicitly: obey every light and sign, never ignore other
            # vehicles (the AV included) or pedestrians, and no lane changes of their own --
            # the Traffic Manager decides those without regard to the AV and cut into it.
            # (AUTOSIM itself moves a stuck car over, only into a lane checked to be free.)
            for setting, value in (("ignore_lights_percentage", 0.0), ("ignore_signs_percentage", 0.0),
                                   ("ignore_vehicles_percentage", 0.0), ("ignore_walkers_percentage", 0.0),
                                   ("auto_lane_change", settings.NPC_LANE_CHANGES),
                                   ("random_left_lanechange_percentage", 0.0),
                                   ("random_right_lanechange_percentage", 0.0),
                                   ("keep_right_rule_percentage", 0.0),
                                   ("distance_to_leading_vehicle", settings.NPC_FOLLOW_DISTANCE_METERS),
                                   ("update_vehicle_lights", True)):
                try:
                    getattr(self._traffic_manager, setting)(car, value)
                except (AttributeError, RuntimeError, TypeError):
                    pass
            self.spawned.append(car)
            self._npc_cars.append(car)
            self._attach_npc_sensor(car)
            return True
        return False

    def _spawn_clear(self, location, skip=None) -> bool:
        """No vehicle within NPC_SPAWN_CLEAR_METERS of ``location`` (other than ``skip``):
        a car placed there standing still is not run into by traffic coming up its lane."""
        try:
            vehicles = list(self.world.get_actors().filter("vehicle.*"))
        except RuntimeError:
            return False
        for other in vehicles:
            if skip is not None and other.id == skip.id:
                continue
            try:
                if other.get_location().distance(location) < settings.NPC_SPAWN_CLEAR_METERS:
                    return False
            except RuntimeError:
                continue
        return True

    def _attach_npc_sensor(self, car) -> None:
        """A collision sensor on a background car: its collisions are reported (console,
        self-test), and a car that hit something and stands is helped on sooner."""
        if not settings.NPC_COLLISION_SENSORS:
            return
        try:
            blueprint = self.world.get_blueprint_library().find("sensor.other.collision")
            sensor = self.world.spawn_actor(blueprint, carla.Transform(), attach_to=car)
        except (AttributeError, IndexError, RuntimeError, TypeError):
            return
        car_id, bumps = car.id, self._npc_bumps
        try:
            sensor.listen(lambda event: bumps.append((car_id, event.other_actor, time.monotonic())))
        except (AttributeError, RuntimeError):
            pass
        self.spawned.append(sensor)
        self._npc_sensors[car_id] = sensor

    def _drop_npc_sensor(self, car_id: int) -> None:
        sensor = self._npc_sensors.pop(car_id, None)
        if sensor is None:
            return
        if sensor in self.spawned:
            self.spawned.remove(sensor)
        try:
            sensor.stop()
            sensor.destroy()
        except RuntimeError:
            pass

    def _report_npc_bumps(self, now: float) -> None:
        """Report background cars' collisions (once per pair of cars, not every frame they touch)."""
        while self._npc_bumps:
            car_id, other, when = self._npc_bumps.popleft()
            try:
                other_id, kind = other.id, other.type_id
            except (AttributeError, RuntimeError):
                continue
            if not kind.startswith(("vehicle.", "walker.")):
                continue                                  # (a curb, a pole: not a collision with traffic)
            self._npc_bumped[car_id] = when
            if kind.startswith("vehicle."):
                self._npc_bumped[other_id] = when
            if self.ego is not None and other_id == self.ego.id:
                continue                                  # (the AV's own sensor reports its collisions)
            pair = (min(car_id, other_id), max(car_id, other_id))
            last = self._npc_pairs_reported.get(pair)
            self._npc_pairs_reported[pair] = when
            if last is not None and when - last < 10.0:
                continue                                  # (still touching: the same collision)
            self.npc_collisions += 1
            car = next((c for c in self._npc_cars if c.id == car_id), None)
            try:
                spot = car.get_location()
                metres = spot.distance(self.ego.get_location())
                seen = not self._out_of_sight(spot)
            except (AttributeError, RuntimeError):
                continue
            print("[carla] Background traffic: a car collided with {} at ({:.0f}, {:.0f}), {:.0f} m from the AV{}.".format(
                "a pedestrian" if kind.startswith("walker.") else "another background car" if other_id in
                {c.id for c in self._npc_cars} else _describe(other), spot.x, spot.y, metres,
                " -- in the cameras' view" if seen else ""))

    def _untangle_npc(self, car) -> None:
        """A background car standing for no reason with its own way clear: after a bump the
        Traffic Manager can stay locked on the cars touching it (beside or behind it).  Let
        it go of those -- never of the AV or of anything in its way -- for a few seconds,
        so it drives off; then it watches them again."""
        if car.id in self._npc_untangle or self._npc_vehicle_ahead(car, reach=10.0) is not None \
                or self._npc_walker_ahead(car, reach=10.0):
            return
        try:
            here = car.get_location()
            vehicles = list(self.world.get_actors().filter("vehicle.*"))
        except RuntimeError:
            return
        others = []
        for other in vehicles:
            if other.id == car.id or (self.ego is not None and other.id == self.ego.id):
                continue
            try:
                if other.get_location().distance(here) > 8.0:
                    continue
                self._traffic_manager.collision_detection(car, other, False)
            except (AttributeError, RuntimeError, TypeError):
                continue
            others.append(other)
        if others:
            self._npc_untangle[car.id] = (time.monotonic() + 8.0, others, here)
            print("[carla] A background car standing beside / behind {} other car(s) with its way clear: "
                  "let go of them to drive off.".format(len(others)))

    def _end_untangle(self, car_id: int) -> None:
        entry = self._npc_untangle.pop(car_id, None)
        if entry is None:
            return
        car = next((c for c in self._npc_cars if c.id == car_id), None)
        if car is None:
            return
        for other in entry[1]:
            try:
                self._traffic_manager.collision_detection(car, other, True)
            except (AttributeError, RuntimeError, TypeError):
                pass

    def _npc_walker_ahead(self, car, reach: float) -> bool:
        """Is a pedestrian on a background car's way within ``reach`` metres of its front?"""
        path = self._npc_path(car, reach + 5.0)
        if len(path) < 2:
            return False
        route = _Route(path)
        try:
            here, half = car.get_location(), car.bounding_box.extent
            walkers = list(self.world.get_actors().filter("walker.*"))
        except RuntimeError:
            return False
        front = route.project(here.x, here.y)[0] + half.x
        for walker in walkers:
            try:
                location = walker.get_location()
            except RuntimeError:
                continue
            if location.distance(here) > reach + 10.0:
                continue
            along, lateral, _ = route.project(location.x, location.y)
            if -1.0 < along - front < reach and abs(lateral) < half.y + 1.0:
                return True
        return False

    def _walk_somewhere(self, controller) -> None:
        """Send a background pedestrian to a random place (CARLA may find none: try again later)."""
        try:
            target = self.world.get_random_location_from_navigation()
            if target is not None:
                controller.go_to_location(target)
        except (RuntimeError, TypeError, ValueError):
            pass

    def _spawn_npc_walker(self) -> bool:
        library = self.world.get_blueprint_library()
        for _ in range(5):
            location = self.world.get_random_location_from_navigation()
            if location is None:
                continue
            walker = self.world.try_spawn_actor(random.choice(library.filter("walker.pedestrian.*")),
                                                carla.Transform(location + carla.Location(z=1.0)))
            if walker is None:
                continue
            controller = self.world.spawn_actor(library.find("controller.ai.walker"), carla.Transform(), walker)
            self.spawned += [walker, controller]
            self._walkers_to_start.append((walker, controller))      # walks after the next world step
            self._npc_walkers.append((walker, controller))
            return True
        return False

    def _manage_traffic(self) -> None:
        """Once a second: keep the background traffic moving and complete -- the way
        drivers would, and without cars vanishing or appearing in the operator's view.

        * A car standing still is left alone while it waits for something a driver waits
          for: a red light, its place in a queue (behind a car that waits itself), the AV's
          turn, cross traffic passing at an intersection, a scene obstacle it is getting
          around.  Queued cars are never moved and never made to change lanes.
        * Standing still NPC_STUCK_SECONDS for no such reason (the Traffic Manager's own
          deadlocks, cars waiting for each other), or behind the stopped AV or a parked
          vehicle, it is helped on: the Traffic Manager plans it afresh, then a lane change
          if a lane is free.  Still stuck, it is moved to a free spot -- only if both are
          out of the cameras' sight (NPC_RELOCATE_MIN_DISTANCE_METERS with a building in
          between, or NPC_OUT_OF_SIGHT_METERS away).
        * A pedestrian standing idle gets a new destination.
        * A car or pedestrian that CARLA removed (fell through the map, ...) is reported
          and replaced out of sight, so the traffic stays as set."""
        now = time.monotonic()
        if self._traffic_manager is None or now < self._next_traffic_check:
            return
        self._next_traffic_check = now + 1.0
        self._report_npc_bumps(now)
        for car_id, (until, _, start) in list(self._npc_untangle.items()):
            car = next((c for c in self._npc_cars if c.id == car_id), None)
            try:
                moved_off = car is None or not car.is_alive or car.get_location().distance(start) > 10.0
            except RuntimeError:
                moved_off = True
            if moved_off or now >= until:
                self._end_untangle(car_id)
        alive = []
        for car in self._npc_cars:
            if not car.is_alive:
                print("[carla] A background car was removed by CARLA (fell through the map, or the Traffic "
                      "Manager deleted it at the end of a lane); replacing it out of sight.")
                if car in self.spawned:
                    self.spawned.remove(car)
                self._npc_bypass.pop(car.id, None)
                self._npc_stuck.pop(car.id, None)
                self._drop_npc_sensor(car.id)
                continue
            alive.append(car)
            try:
                here = car.get_location()
            except RuntimeError:
                continue
            watch = self._npc_watch.setdefault(car.id, {"spot": here, "since": now, "tries": 0})
            if here.distance(watch["spot"]) > 1.0 or car.id in self._npc_held or car.id in self._npc_bypass:
                watch.update(spot=here, since=now, tries=0)    # moving, or waiting for the AV / going around
                if self._npc_stuck.pop(car.id, None) is not None:
                    print("[carla] The background car that stood still drives on again.")
        self._npc_cars = alive
        reasons: Dict[int, str] = {}
        for car in alive:
            watch = self._npc_watch[car.id]
            # A car that hit something (or was hit) and stands: helped on sooner.
            bumped = now - self._npc_bumped.get(car.id, -1e9) < 60.0
            if now - watch["since"] < (min(8.0, settings.NPC_STUCK_SECONDS) if bumped else settings.NPC_STUCK_SECONDS):
                continue
            reason = self._npc_wait_reason(car, reasons)
            if reason in ("red light", "queue", "the AV's turn", "cross traffic", "pedestrian"):
                watch.update(since=now, tries=0)             # just waiting, like any driver
                continue
            watch["since"] = now
            watch["tries"] += 1
            self._help_stuck_npc(car, reason, watch["tries"])
        if len(self._npc_cars) < self._wanted_cars and now >= self._next_npc_spawn:
            self._next_npc_spawn = now + 5.0
            for _ in range(self._wanted_cars - len(self._npc_cars)):
                if not self._spawn_npc_car(away_from_ego=settings.NPC_RELOCATE_MIN_DISTANCE_METERS, hidden=True):
                    break                                    # no free spot out of sight now: try again later

        walkers = []
        starting = {walker.id for walker, _ in self._walkers_to_start}
        for walker, controller in self._npc_walkers:
            knocked_down = walker.is_alive and walker.id not in starting and not controller.is_alive
            if not walker.is_alive or knocked_down:
                # Knocked down by a car, CARLA ends its walking AI and leaves it lying on
                # the road (where every car would stop for it for good): taken away.
                print("[carla] A background pedestrian was {}; replacing it.".format(
                    "knocked down by a vehicle" if knocked_down else "removed by CARLA"))
                for actor in (walker, controller):
                    if actor in self.spawned:
                        self.spawned.remove(actor)
                try:
                    controller.stop()
                    controller.destroy()
                except RuntimeError:
                    pass
                if knocked_down:
                    try:
                        walker.destroy()
                    except RuntimeError:
                        pass
                continue
            walkers.append((walker, controller))
            watch = self._npc_watch.setdefault(walker.id, {"spot": walker.get_location(), "since": now})
            if walker.get_location().distance(watch["spot"]) > 0.5:
                watch.update(spot=walker.get_location(), since=now)
            elif now - watch["since"] > settings.NPC_PEDESTRIAN_IDLE_SECONDS:
                self._walk_somewhere(controller)                                                   # off again
                watch["since"] = now
        self._npc_walkers = walkers
        for _ in range(self._wanted_walkers - len(self._npc_walkers)):
            self._spawn_npc_walker()

    def _npc_wait_reason(self, car, known: Optional[Dict[int, str]] = None, chain: frozenset = frozenset()) -> str:
        """Why a background car is standing still: "red light", "the AV's turn",
        "pedestrian" (one on its way), "cross traffic" (passing in the intersection it waits at), "queue" (behind a car
        that is moving or waiting itself), "AV" (behind the AV), "obstacle" (a scene
        obstacle or a parked vehicle), "stuck car" (right behind a background car that
        stands for good, see _help_stuck_npc), "deadlock" (cars waiting for each other in
        a circle) or "" (no reason to be seen)."""
        known = {} if known is None else known
        if car.id in known:
            return known[car.id]
        reason = ""
        if car.id in self._npc_held:
            reason = "the AV's turn"
        elif car.id in self._npc_blocked or car.id in self._npc_bypass:
            reason = "obstacle"
        else:
            try:
                if car.is_at_traffic_light() and car.get_traffic_light_state() != carla.TrafficLightState.Green:
                    reason = "red light"
            except (AttributeError, RuntimeError):
                pass
        if not reason and self._npc_walker_ahead(car, reach=12.0):
            reason = "pedestrian"
        if not reason:
            ahead = self._npc_vehicle_ahead(car)
            npc_ids = {other.id for other in self._npc_cars}
            if ahead is None:
                reason = "cross traffic" if self._cross_traffic_passing(car) else ""
            elif ahead.id == self.ego.id:
                reason = "AV"
            elif ahead.id not in npc_ids:
                reason = "obstacle"
            elif ahead.id in chain or ahead.id == car.id:
                reason = "deadlock"
            elif ahead.id in self._npc_stuck:
                reason = "stuck car"
            else:
                try:
                    velocity = ahead.get_velocity()
                    moving = math.hypot(velocity.x, velocity.y) > 0.5
                except RuntimeError:
                    moving = False
                head = "" if moving else self._npc_wait_reason(ahead, known, chain | {car.id})
                reason = "deadlock" if head == "deadlock" else "queue"
        known[car.id] = reason
        return reason

    def _npc_vehicle_ahead(self, car, reach: float = 12.0) -> Optional[Any]:
        """The nearest vehicle, scene obstacle or parked car on a background car's way
        within ``reach`` metres of its front, or None."""
        path = self._npc_path(car, reach + 10.0)
        if len(path) < 2:
            return None
        route = _Route(path)
        try:
            here, half = car.get_location(), car.bounding_box.extent
        except RuntimeError:
            return None
        front = route.project(here.x, here.y)[0] + half.x
        props = [a for a in self.spawned if a.id in self.scene_actor_ids and not a.type_id.startswith("walker.")]
        best = None
        for other in list(self.world.get_actors().filter("vehicle.*")) + props + list(self._parked_cars):
            if other.id == car.id:
                continue
            try:
                location = other.get_location()
            except RuntimeError:
                continue
            if location.distance(here) > reach + 15.0:
                continue
            along, lateral, index = route.project(location.x, location.y)
            try:
                turn = other.get_transform().rotation.yaw - path[index].transform.rotation.yaw
            except RuntimeError:
                continue
            gap = along - front - _across(other, turn + 90.0)
            if along >= route.end_distance - 0.01 or not -1.0 < gap < reach or \
                    abs(lateral) > half.y + _across(other, turn) + 0.3:
                continue
            if best is None or gap < best[0]:
                best = (gap, other)
        return None if best is None else best[1]

    def _cross_traffic_passing(self, car) -> bool:
        """Is the car at (or in) an intersection that other traffic is moving through right now?"""
        try:
            waypoint = self.map.get_waypoint(car.get_location())
            junction = waypoint.get_junction() if waypoint.is_junction else None
            for metres in (3.0, 6.0, 10.0):
                if junction is not None:
                    break
                junction = next((w.get_junction() for w in waypoint.next(metres) if w.is_junction), None)
        except (AttributeError, RuntimeError):
            return False
        if junction is None:
            return False
        box = junction.bounding_box
        for other in self.world.get_actors().filter("vehicle.*"):
            if other.id == car.id:
                continue
            try:
                location, velocity = other.get_location(), other.get_velocity()
            except RuntimeError:
                continue
            if math.hypot(velocity.x, velocity.y) > 1.0 and abs(location.x - box.location.x) < box.extent.x + 2.0 \
                    and abs(location.y - box.location.y) < box.extent.y + 2.0:
                return True
        return False

    def _help_stuck_npc(self, car, reason: str, tries: int) -> None:
        """A background car stuck for ``tries`` x NPC_STUCK_SECONDS (see _manage_traffic)."""
        try:
            here = car.get_location()
            in_junction = self.map.get_waypoint(here).is_junction
        except (AttributeError, RuntimeError):
            return
        why = {"": "no visible reason", "deadlock": "cars waiting for each other", "AV": "behind the stopped AV",
               "obstacle": "behind an obstacle", "stuck car": "behind a car that stands for good"}.get(reason, reason)
        if reason in ("", "deadlock") and settings.NPC_GO_AROUND_STUCK_CARS and car.id not in self._npc_stuck:
            # Like a broken-down car: the cars behind it change lanes or drive around it
            # (_keep_traffic_off_obstacles) -- no queue behind it for good.
            self._npc_stuck[car.id] = car
            print("[carla] A background car stands still ({}{}); the cars behind it go around it.".format(
                why, ", after a collision" if time.monotonic() - self._npc_bumped.get(car.id, -1e9) < 60.0 else ""))
        if tries == 1 and reason in ("", "deadlock"):
            if not in_junction:
                self._npc_replan(car)                      # the Traffic Manager's own state may be stuck
            self._untangle_npc(car)                        # locked on the cars it touches: let it drive off
            return
        if tries <= 2:
            if reason != "obstacle" or car.id not in self._npc_blocked:   # (scene obstacles: handled there)
                if not self._npc_change_lane_safely(car, to_right=False):
                    self._npc_change_lane_safely(car, to_right=True)
            return
        if not self._out_of_sight(here):
            if tries == 3:
                print("[carla] A background car has stood still for {:.0f} s ({}) in sight of the AV; "
                      "leaving it there (it is never removed in view).".format(
                          tries * settings.NPC_STUCK_SECONDS, why))
            return
        for point in self._npc_spawn_points(settings.NPC_RELOCATE_MIN_DISTANCE_METERS)[:20]:
            if self._out_of_sight(point.location) and self._spawn_clear(point.location, skip=car):
                self._end_npc_bypass(car.id)               # (no lane offset left over)
                self._end_untangle(car.id)
                self._npc_stuck.pop(car.id, None)
                car.set_transform(point)
                try:
                    car.set_target_velocity(carla.Vector3D(0.0, 0.0, 0.0))
                except (AttributeError, RuntimeError):
                    pass
                self._npc_replan(car)
                self._npc_watch[car.id] = {"spot": point.location, "since": time.monotonic(), "tries": 0}
                print("[carla] A background car stuck for {:.0f} s ({}) out of the cameras' sight was moved to "
                      "a free spot, also out of sight.".format(tries * settings.NPC_STUCK_SECONDS, why))
                return

    def _npc_replan(self, car) -> None:
        """Hand a background car to the Traffic Manager afresh: it forgets its place in
        an intersection's queue and its collision locks, and plans its way anew (its
        settings stay)."""
        try:
            port = self._traffic_manager.get_port()
            car.set_autopilot(False, port)
            car.set_autopilot(True, port)
        except (AttributeError, RuntimeError):
            pass

    def _out_of_sight(self, location) -> bool:
        """Could none of the AV's cameras show something at ``location``?  True when it is
        NPC_OUT_OF_SIGHT_METERS away, or NPC_RELOCATE_MIN_DISTANCE_METERS away with a
        building (or the ground: a hill) in the line of sight."""
        try:
            eye = self.ego.get_location()
        except (AttributeError, RuntimeError):
            return False
        distance = location.distance(eye)
        if distance >= settings.NPC_OUT_OF_SIGHT_METERS:
            return True
        if distance < settings.NPC_RELOCATE_MIN_DISTANCE_METERS:
            return False
        start = carla.Location(eye.x, eye.y, eye.z + 1.6)
        end = carla.Location(location.x, location.y, location.z + 1.2)
        try:
            hits = self.world.cast_ray(start, end)
        except (AttributeError, RuntimeError, TypeError):
            return True                       # (no ray casts in this CARLA: distance alone, as before)
        labels = getattr(carla, "CityObjectLabel", None)
        solid = {getattr(labels, name) for name in ("Buildings", "Walls", "Bridge", "Terrain", "Ground", "Roads",
                                                     "Sidewalks", "GuardRail", "RailTrack", "Static")
                 if labels is not None and hasattr(labels, name)}
        for hit in hits or []:
            try:
                spot, label = hit.location, hit.label
            except AttributeError:
                continue
            if label in solid and spot.distance(start) > 3.0 and spot.distance(end) > 4.0:
                return True
        return False

    def _attach_sensors(self, cameras: Sequence[CameraRequest]) -> None:
        library = self.world.get_blueprint_library()
        collision = self.world.spawn_actor(library.find("sensor.other.collision"), carla.Transform(), attach_to=self.ego)
        collision.listen(self._on_collision)
        self.spawned.append(collision)
        # Anything solid right ahead -- also what is not an actor (the map's parked cars,
        # posts, ...), which CARLA's BasicAgent cannot see.  One at each front corner.
        try:
            front = self.ego.bounding_box.extent.x
            for side in (-0.55, 0.55):
                blueprint = library.find("sensor.other.obstacle")
                for key, value in (("distance", "10"), ("hit_radius", "0.45"), ("only_dynamics", "False"),
                                   ("sensor_tick", "0.05")):
                    if blueprint.has_attribute(key):
                        blueprint.set_attribute(key, value)
                sensor = self.world.spawn_actor(blueprint, carla.Transform(carla.Location(x=front + 0.1, y=side, z=1.0)),
                                                attach_to=self.ego)
                sensor.listen(self._on_obstacle)
                self.spawned.append(sensor)
        except (IndexError, RuntimeError):
            print("[carla] No front obstacle sensor available; relying on the map data.")
        for request in cameras:
            mount = settings.CAMERA_MOUNTS.get(request.name)
            if mount is None:
                continue
            blueprint = library.find("sensor.camera.rgb")
            blueprint.set_attribute("image_size_x", str(request.width))
            blueprint.set_attribute("image_size_y", str(request.height))
            blueprint.set_attribute("fov", str(mount["fov"]))
            blueprint.set_attribute("sensor_tick", str(CAMERA_SENSOR_TICK_SECONDS))
            transform = carla.Transform(carla.Location(mount["x"], mount["y"], mount["z"]),
                                        carla.Rotation(pitch=mount["pitch"], yaw=mount["yaw"]))
            camera = self.world.spawn_actor(blueprint, transform, attach_to=self.ego)
            camera.listen(self._camera_callback(request.name))
            self.cameras[request.name] = camera
            self.spawned.append(camera)

    def _camera_callback(self, name: str):
        """Runs on CARLA's thread: convert BGRA bytes to an RGB array and store it."""
        def callback(image) -> None:
            array = numpy.frombuffer(image.raw_data, dtype=numpy.uint8).reshape((image.height, image.width, 4))
            rgb = array[:, :, 2::-1].copy()
            with self._frame_lock:
                self._frames[name] = (time.monotonic(), rgb)
        return callback

    # --- state and obstacle checks --------------------------------------------

    def _update_state(self) -> None:
        state = self.state
        transform = self.ego.get_transform()
        location = transform.location
        velocity = self.ego.get_velocity()
        state.speed_mps = math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)
        state.x, state.y, state.z = location.x, location.y, location.z
        state.yaw_degrees = transform.rotation.yaw
        if self._tick_count % 10 == 1:
            geo = self.map.transform_to_geolocation(location)
            state.latitude, state.longitude = geo.latitude, geo.longitude
        if self.route is not None:
            route_m, _, index = self.route.project(location.x, location.y, near_index=self.route_index)
            self.route_index = index
            # Progress never goes backwards (e.g. when reversing manually).
            state.route_traveled_m = max(state.route_traveled_m, route_m)
            state.route_length_m = self.destination_m
        while self._collisions:
            state.collision_count += 1
            other_id, other_type = self._collisions.pop(0)
            state.last_collision_with = self._describe_collision(other_id, other_type)
            print("[carla] COLLISION: {}".format(state.last_collision_with))
            if self.mode not in (DrivingMode.MANUAL, DrivingMode.EMERGENCY_STOP, DrivingMode.DROPPING_OFF,
                                 DrivingMode.PICKING_UP):
                self.soft_stop("")
        state.mode = self.mode
        state.stop_reason = self.stop_reason if self.mode in (DrivingMode.STOPPING, DrivingMode.HOLDING) else ""

    def _actors_in_path(self, reach: float, walkers: bool = True) -> List[Any]:
        """Scene props/vehicles (and any pedestrians) in the ego's lane within ``reach`` metres."""
        if self.route is None:
            return []
        ego_location = self.ego.get_location()
        ego_m, ego_lateral, _ = self.route.project(ego_location.x, ego_location.y, near_index=self.route_index)
        found = []
        candidates = [a for a in self.spawned if a.id in self.scene_actor_ids and a.id not in self.ignored_obstacles]
        candidates += [car for car in self._parked_near(ego_location, reach + 10.0) if car.id not in self.ignored_obstacles]
        if walkers:
            passengers = self._passenger_ids()
            candidates += [a for a in self.world.get_actors().filter("walker.pedestrian.*")
                           if a not in candidates and a.id not in passengers]
        for actor in candidates:
            if actor.type_id.startswith("walker.") and not walkers:
                continue
            location = actor.get_location()
            if location.distance(ego_location) > reach + 10:
                continue
            actor_m, actor_lateral, _ = self.route.project(location.x, location.y, near_index=self.route_index, window=40)
            ahead = actor_m - ego_m
            if 2.0 < ahead < reach and abs(actor_lateral - ego_lateral) < settings.OBSTACLE_LANE_HALF_WIDTH_METERS:
                found.append(actor)
        return found

    def _scan_path(self) -> Optional[Any]:
        """The first prop / vehicle blocking the lane ahead, or None.  (Pedestrians: see
        _pedestrian_conflict, every step.)"""
        reach = settings.OBSTACLE_DETECTION_DISTANCE_METERS + self.state.speed_mps * 1.2
        return next(iter(self._actors_in_path(reach, walkers=False)), None)


# =============================================================================
# Small helpers
# =============================================================================

def _short_map_name(name: str) -> str:
    """'/Game/Carla/Maps/Town10HD_Opt' -> 'Town10HD_Opt'."""
    return name.replace("\\", "/").rstrip("/").split("/")[-1]


def _find_blueprint(library, name: str):
    try:
        return library.find(name)
    except (IndexError, RuntimeError):
        matches = library.filter(name)
        return matches[0] if len(matches) else None


def _lanes_over(waypoint, lanes: int, driving_only: bool = False):
    """The waypoint ``lanes`` lanes to the right (negative = left) of ``waypoint``,
    as seen in ``waypoint``'s direction of travel, or None if there is no such lane.

    CARLA's get_left_lane()/get_right_lane() are relative to each waypoint's
    OWN direction, and get_left_lane() of lane +-1 crosses the centre line into
    the oncoming lane.  Once across, "our" left is that lane's right, so the
    step direction is flipped whenever the lane-id sign changes.
    """
    our_side = waypoint.lane_id > 0
    current = waypoint
    for _ in range(abs(lanes)):
        go_right = (lanes > 0) == ((current.lane_id > 0) == our_side)
        neighbour = current.get_right_lane() if go_right else current.get_left_lane()
        if neighbour is None or (driving_only and neighbour.lane_type != carla.LaneType.Driving):
            return None
        current = neighbour
    return current


def _time_inside(lateral: float, across: float, low: float, high: float) -> Optional[Tuple[float, float]]:
    """Something ``lateral`` metres right of a path, moving ``across`` m/s to the right:
    (from, until) -- seconds from now -- it is between ``low`` and ``high`` metres right of
    it, or None if it never is.  Standing (or walking along it): always or never."""
    if abs(across) < 0.3:
        return (0.0, float("inf")) if low <= lateral <= high else None
    if across > 0.0:
        return None if lateral > high else (max(0.0, (low - lateral) / across), (high - lateral) / across)
    return None if lateral < low else (max(0.0, (lateral - high) / -across), (lateral - low) / -across)


def _speed_of(actor) -> float:
    """An actor's speed (m/s); 0 if it cannot be read."""
    try:
        velocity = actor.get_velocity()
        return math.hypot(velocity.x, velocity.y)
    except (AttributeError, RuntimeError):
        return 0.0


def _rightmost_lane(waypoint):
    """(rightmost driving lane in ``waypoint``'s direction of travel, how many lanes to the right it is)."""
    rightmost, lanes = waypoint, 0
    while True:
        right = rightmost.get_right_lane()
        if right is None or right.lane_type != carla.LaneType.Driving or \
                (right.lane_id > 0) != (waypoint.lane_id > 0):
            return rightmost, lanes
        rightmost, lanes = right, lanes + 1


def _lanes_to_left(waypoint) -> int:
    """How many driving lanes going ``waypoint``'s way are to the left of its lane."""
    count, current = 0, waypoint
    for _ in range(8):
        left = current.get_left_lane()
        if left is None or left.lane_type != carla.LaneType.Driving or (left.lane_id > 0) != (waypoint.lane_id > 0):
            break
        count, current = count + 1, left
    return count


def _junction_exit(option) -> Tuple[List[Any], Any]:
    """Follow one way through an intersection from its first waypoint ``option``:
    (its waypoints inside the intersection, the first waypoint after it)."""
    points, current = [option], option
    for _ in range(80):
        if not current.is_junction:
            break
        following = current.next(ROUTE_STEP_METERS)
        if not following:
            break
        current = following[0]
        points.append(current)
    return [p for p in points if p.is_junction] or points[:1], current


def _choose_way(waypoint, options: List[Any], turn: str = "", exit_yaw: Optional[float] = None):
    """Which of ``options`` (``waypoint.next()`` where the way splits, e.g. into an
    intersection) a driver in ``waypoint``'s lane takes: (first waypoint, waypoints inside
    the intersection, first waypoint after it, heading change in degrees, + = right), or
    None if no way goes toward ``exit_yaw``.

    The direction: toward ``exit_yaw`` if given (the route's), else ``turn`` ("left" /
    "right"), else straight on if the lane can (otherwise the smaller turn, right before
    left).  Of the ways that go there, the one that keeps the car's place among the lanes:
    the right lane turns into the right lane, the left lane into the left lane.  (CARLA's
    maps often let one lane turn into either; the wide turn into the far lane bends least
    at first, so "least heading change" used to take the car into the wrong lane.)"""
    ways = []
    for option in options:
        inside, out = _junction_exit(option)
        ways.append((option, inside, out, _yaw_change(waypoint, out)))
    if not ways:
        return None
    if exit_yaw is not None:
        aim = (exit_yaw - waypoint.transform.rotation.yaw + 180.0) % 360.0 - 180.0
        ways = [way for way in ways if abs((way[2].transform.rotation.yaw - exit_yaw + 180.0) % 360.0 - 180.0) < 35.0]
        if not ways:
            return None
    elif turn == "right":
        aim = max(way[3] for way in ways)
    elif turn == "left":
        aim = min(way[3] for way in ways)
    else:
        aim = min((way[3] for way in ways), key=lambda change: abs(change) + (5.0 if change < 0 else 0.0))
    ways = [way for way in ways if abs(way[3] - aim) < 35.0] or ways
    if len(ways) == 1:
        return ways[0]
    if aim < -30.0:                         # a left turn: keep the place counted from the left
        place = _lanes_to_left(waypoint)
        return min(ways, key=lambda way: (abs(_lanes_to_left(way[2]) - place), abs(way[3] - aim)))
    place = _rightmost_lane(waypoint)[1]    # straight on / a right turn: counted from the right
    return min(ways, key=lambda way: (abs(_rightmost_lane(way[2])[1] - place), abs(way[3] - aim)))


def _path_length(waypoints: List[Any]) -> float:
    return sum(a.transform.location.distance(b.transform.location) for a, b in zip(waypoints, waypoints[1:]))


def _road_key(waypoint) -> Any:
    """(road, direction) of a waypoint outside intersections, None inside one."""
    if waypoint.is_junction:
        return None
    return (getattr(waypoint, "road_id", None), waypoint.lane_id > 0)


def _enter_road(waypoint, visited: frozenset, current: Any) -> Optional[Tuple[frozenset, Any]]:
    """A road-following route moves on to ``waypoint``: the roads driven before the one it
    is on (``visited``) and that one (``current``) after it, or None if ``waypoint`` is on
    a road already driven (either way along it)."""
    key = _road_key(waypoint)
    if key is None or key == current:
        return visited, current
    roads = visited | ({current[0]} if current is not None else frozenset())
    if key[0] in roads:
        return None
    return roads, key


def _ways_in_order(waypoint, options: List[Any], turn: str = "") -> List[Tuple[Any, str]]:
    """Where ``waypoint``'s lane splits (e.g. into an intersection): the ways a
    road-following route tries, in order, as (first waypoint, turn still to make after
    it).  First the one _choose_way takes (straight on, or the turn asked for), then one
    per other way out (the smaller turn first, right before left), each into the lane
    that matches.  A turn asked for and not made yet allows only its own way."""
    first = _choose_way(waypoint, options, turn)
    if first is None:
        return [(options[0], turn)]
    after = "" if turn and abs(first[3]) > 20 else turn
    if turn:
        return [(first[0], after)]

    def way_out(out) -> Tuple[Any, bool]:
        return getattr(out, "road_id", None), out.lane_id > 0          # (the road it comes out on)

    taken = {way_out(first[2])}
    others: Dict[Any, List[Any]] = {}
    for option in options:
        key = way_out(_junction_exit(option)[1])
        if key not in taken:
            others.setdefault(key, []).append(option)
    ranked = []
    for group in others.values():
        way = _choose_way(waypoint, group)
        if way is not None:
            ranked.append((abs(way[3]) + (5.0 if way[3] < 0 else 0.0), way[0]))
    return [(first[0], "")] + [(option, "") for _, option in sorted(ranked, key=lambda item: item[0])]


def _next_on_road(waypoint, options: List[Any], turn: str = ""):
    """The waypoint a road-following route takes from ``waypoint`` (see _choose_way)."""
    if len(options) == 1:
        return options[0]
    return _choose_way(waypoint, options, turn)[0]


def _walk_towards(walker, location, speed: float) -> bool:
    """Steer a walker straight at ``location``.  True (and standing still) once it is there."""
    here = walker.get_location()
    dx, dy = location.x - here.x, location.y - here.y
    distance = math.hypot(dx, dy)
    if distance < 0.3:
        walker.apply_control(carla.WalkerControl(carla.Vector3D(0, 0, 0), 0.0))
        return True
    walker.apply_control(carla.WalkerControl(carla.Vector3D(dx / distance, dy / distance, 0.0), speed))
    return False


def _yaw_change(a, b) -> float:
    """Signed heading change from waypoint a to b in degrees (positive = right turn)."""
    return (b.transform.rotation.yaw - a.transform.rotation.yaw + 180.0) % 360.0 - 180.0


def _junction_id(waypoint) -> Optional[int]:
    try:
        return waypoint.get_junction().id
    except (AttributeError, RuntimeError):
        return None


def _densify(points: List[Tuple[float, float, float]], step: float = 1.0) -> List[Tuple[float, float, float]]:
    """Fill in points (x, y, distance) so that they are at most ``step`` metres apart."""
    out = points[:1]
    for (x1, y1, s1), (x2, y2, s2) in zip(points, points[1:]):
        gap = math.hypot(x2 - x1, y2 - y1)
        pieces = int(gap / step)
        for k in range(1, pieces + 1):
            t = k / (pieces + 1.0)
            out.append((x1 + (x2 - x1) * t, y1 + (y2 - y1) * t, s1 + (s2 - s1) * t))
        out.append((x2, y2, s2))
    return out


def _first_conflict(ours, theirs, width: float):
    """Where two paths (lists of (x, y, distance)) come closer than ``width``:
    (our first and last distance there, theirs, merging into the same lane?) or None."""
    if not ours or not theirs:
        return None
    xs, ys = [p[0] for p in ours], [p[1] for p in ours]
    low_x, high_x, low_y, high_y = min(xs) - width, max(xs) + width, min(ys) - width, max(ys) + width
    near = [p for p in theirs if low_x <= p[0] <= high_x and low_y <= p[1] <= high_y]
    if not near:
        return None
    limit = width * width
    our_in = our_out = their_in = their_out = None
    for ox, oy, os_ in ours:
        for tx, ty, ts in near:
            if (ox - tx) ** 2 + (oy - ty) ** 2 < limit:
                if our_in is None:
                    our_in = os_
                our_out = os_
                their_in = ts if their_in is None else min(their_in, ts)
                their_out = ts if their_out is None else max(their_out, ts)
    if our_in is None:
        return None
    # Merging: at the end both paths run the same way, side by side.
    a, b = ours[-1], ours[max(0, len(ours) - 4)]
    c = min(theirs, key=lambda p: (p[0] - a[0]) ** 2 + (p[1] - a[1]) ** 2)
    k = theirs.index(c)
    d = theirs[max(0, k - 3)]
    ux, uy, vx, vy = a[0] - b[0], a[1] - b[1], c[0] - d[0], c[1] - d[1]
    norm = math.hypot(ux, uy) * math.hypot(vx, vy)
    merging = norm > 0 and (ux * vx + uy * vy) / norm > 0.8 and (c[0] - a[0]) ** 2 + (c[1] - a[1]) ** 2 < limit
    return our_in, our_out, their_in, their_out, merging


def _first_junction_turn(waypoints: List[Any]) -> Optional[float]:
    """Heading change (degrees, + = right) through the first intersection of a route, or None."""
    for index, waypoint in enumerate(waypoints):
        if waypoint.is_junction:
            before = waypoints[max(0, index - 1)]
            after = next((w for w in waypoints[index:] if not w.is_junction), None)
            return None if after is None else _yaw_change(before, after)
    return None


def _blueprint_attribute(blueprint, name: str) -> str:
    """A blueprint attribute as text, whatever its CARLA type ("" if missing).  CARLA
    refuses ``as_str()`` on number attributes such as number_of_wheels."""
    if not blueprint.has_attribute(name):
        return ""
    attribute = blueprint.get_attribute(name)
    for read in ("as_str", "as_int", "as_float", "as_bool"):
        try:
            return str(getattr(attribute, read)())
        except (RuntimeError, AttributeError, TypeError, ValueError):
            continue
    return ""


def _obstacle_extent(actor) -> Tuple[float, float]:
    """Half length and half width (metres) of a scene obstacle, from its outline; a prop
    whose outline CARLA does not report gets a size by its kind."""
    try:
        extent = actor.bounding_box.extent
        length, width = float(extent.x), float(extent.y)
    except (AttributeError, RuntimeError, TypeError, ValueError):
        length = width = 0.0
    if length >= 0.05 and width >= 0.05:
        return length, width
    kind = getattr(actor, "type_id", "")
    if "cone" in kind:
        return 0.3, 0.3
    if "barrier" in kind:
        return 0.3, 1.0
    if kind.startswith("vehicle."):
        return 2.4, 1.0
    return 0.8, 0.8


def _across(actor, turn_degrees: float) -> float:
    """Half the width an obstacle takes up across a lane, turned ``turn_degrees`` from it."""
    length, width = _obstacle_extent(actor)
    turn = math.radians(turn_degrees)
    return abs(math.sin(turn)) * length + abs(math.cos(turn)) * width


def _following_speed(gap: float, lead_speed: float, speed: float, min_gap: Optional[float] = None) -> float:
    """Speed (m/s) at which to follow a car ``gap`` metres ahead going ``lead_speed``:
    keep FOLLOW_MIN_GAP_METERS + FOLLOW_TIME_GAP_SECONDS of distance, close or open the
    gap smoothly, and never more than lets us stop behind it at a comfortable
    FOLLOW_COMFORT_DECEL_MPS2 (no last-moment braking)."""
    lead_speed = max(0.0, lead_speed)
    min_gap = settings.FOLLOW_MIN_GAP_METERS if min_gap is None else min_gap
    room = gap - min_gap
    if room <= 0.0:
        return 0.0
    stop_behind = math.sqrt(lead_speed * lead_speed + 2.0 * settings.FOLLOW_COMFORT_DECEL_MPS2 * room)
    if lead_speed < 0.5:
        return stop_behind                   # standing: roll up and stop FOLLOW_MIN_GAP_METERS behind it
    keep_gap = lead_speed + (gap - min_gap - settings.FOLLOW_TIME_GAP_SECONDS * speed) / 2.0
    return max(0.0, min(stop_behind, keep_gap))


def _time_to_cover(distance: float, speed: float, accel: float, top: float) -> float:
    """Seconds to drive ``distance`` metres from ``speed``, speeding up at ``accel`` to ``top``."""
    if distance <= 0.0:
        return 0.0
    speed, top = max(0.0, speed), max(top, speed, 0.1)
    if speed >= top:
        return distance / top
    ramp_t = (top - speed) / accel
    ramp_d = (speed + top) / 2.0 * ramp_t
    if distance <= ramp_d:
        return (-speed + math.sqrt(speed * speed + 2.0 * accel * distance)) / accel
    return ramp_t + (distance - ramp_d) / top


def _describe(actor) -> str:
    name = actor.type_id.split(".")[-1]
    return {"constructioncone": "cone", "streetbarrier": "barrier", "dirtdebris01": "debris"}.get(name, name)
