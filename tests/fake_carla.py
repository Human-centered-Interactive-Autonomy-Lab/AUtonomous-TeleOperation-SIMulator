"""A small stand-in for CARLA, to drive the AV logic without the simulator.

A straight east-west road: eastbound lanes -1 (left, y=1.75) and -2 (right, y=5.25),
a parking lane -3 (y=8.0, 2.5 m wide) at the eastbound curb, westbound lanes 1 and 2.
No intersections.  The AV and background cars are simple kinematic cars:

* the AV follows BasicAgent's plan (and its curb offset) with a pure-pursuit steer,
  tracks the target speed (2.5 m/s^2 up, 2 m/s^2 down like BasicAgent; harder with its brake) and, like BasicAgent with
  ``use_bbs_detection``, brakes for any vehicle whose outline is on its path;
* background cars drive their lane at a cruise speed (or the Traffic Manager's desired
  speed) with its lane offset, stop behind whatever is in front of them (by its real
  size; not for the actors they were told to ignore) and can change lanes when told.

Used by tests/test_realistic_driving.py.
"""

import math
import sys
import types

carla = types.ModuleType("carla")


class Location:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)

    def __add__(self, o):
        return Location(self.x + o.x, self.y + o.y, self.z + o.z)

    def __sub__(self, o):
        return Location(self.x - o.x, self.y - o.y, self.z - o.z)

    def distance(self, o):
        return math.hypot(self.x - o.x, self.y - o.y)


class Rotation:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch, self.yaw, self.roll = pitch, yaw, roll


class Transform:
    def __init__(self, location=None, rotation=None):
        self.location, self.rotation = location or Location(), rotation or Rotation()

    def get_forward_vector(self):
        h = math.radians(self.rotation.yaw)
        return Location(math.cos(h), math.sin(h))

    def get_right_vector(self):
        h = math.radians(self.rotation.yaw)
        return Location(-math.sin(h), math.cos(h))

    def transform(self, location):
        return location


class VehicleControl:
    def __init__(self, throttle=0.0, steer=0.0, brake=0.0, hand_brake=False, reverse=False, **_):
        self.throttle, self.steer, self.brake, self.hand_brake, self.reverse = throttle, steer, brake, hand_brake, reverse


carla.Location, carla.Vector3D, carla.Rotation, carla.Transform = Location, Location, Rotation, Transform
carla.VehicleControl = VehicleControl
carla.WalkerControl = VehicleControl
carla.LaneType = types.SimpleNamespace(Driving="driving", Sidewalk="sidewalk", Shoulder="shoulder",
                                       Parking="parking", Any="any")
carla.VehicleDoor = types.SimpleNamespace(RR="rr")
carla.TrafficLightState = types.SimpleNamespace(Green="green", Red="red", Yellow="yellow")
carla.VehicleLightState = lambda value=0: value
carla.VehicleLightState.LeftBlinker, carla.VehicleLightState.RightBlinker = 1, 2
carla.CityObjectLabel = types.SimpleNamespace(Car="car", Buildings="buildings", Vegetation="vegetation")
carla.command = types.SimpleNamespace(DestroyActor=lambda actor: actor)

LANES = {-1: (1.75, 0.0, "driving", 3.5), -2: (5.25, 0.0, "driving", 3.5), -3: (8.0, 0.0, "parking", 2.5),
         1: (-1.75, 180.0, "driving", 3.5), 2: (-5.25, 180.0, "driving", 3.5)}


class Waypoint:
    def __init__(self, lane, x):
        y, yaw, kind, width = LANES[lane]
        self.lane_id, self.lane_type, self.lane_width = lane, kind, width
        self.transform = Transform(Location(x, y), Rotation(yaw=yaw))
        self.is_junction, self.road_id, self.s = False, 1, x

    def next(self, d):
        step = d if self.lane_id < 0 else -d
        return [Waypoint(self.lane_id, self.transform.location.x + step)]

    def previous(self, d):
        return self.next(-d)

    def _neighbour(self, right):
        order = [2, 1, -1, -2, -3]            # left to right as seen driving east
        i = order.index(self.lane_id)
        if self.lane_id > 0:                  # westbound: its right is our left
            right = not right
        j = i + (1 if right else -1)
        return Waypoint(order[j], self.transform.location.x) if 0 <= j < len(order) else None

    def get_right_lane(self):
        return self._neighbour(True)

    def get_left_lane(self):
        return self._neighbour(False)


class Map:
    name = "Town10HD_Opt"

    def get_waypoint(self, location, project_to_road=True, lane_type="driving"):
        lanes = [k for k, v in LANES.items() if lane_type == "any" or v[2] == "driving"]
        lane = min(lanes, key=lambda k: abs(LANES[k][0] - location.y))
        return Waypoint(lane, location.x)

    def transform_to_geolocation(self, location):
        return types.SimpleNamespace(latitude=0.0, longitude=0.0)

    def get_spawn_points(self):
        return []


class Blueprint:
    def __init__(self, bp_id, base_type="car", special=""):
        self.id = bp_id
        self.attributes = {"number_of_wheels": "4", "base_type": base_type, "special_type": special,
                           "role_name": "", "color": "0,0,0"}

    def has_attribute(self, name):
        return name in self.attributes

    def set_attribute(self, name, value):
        self.attributes[name] = value

    def get_attribute(self, name):
        value = self.attributes[name]
        number = name in ("number_of_wheels",)        # like CARLA: an int attribute

        def as_str():
            if number:
                raise RuntimeError("{}: bad attribute cast: cannot convert to String".format(name))
            return value
        return types.SimpleNamespace(as_str=as_str, as_int=lambda: int(value),
                                     recommended_values=[value] if name == "color" else [])


class Library:
    def __init__(self):
        self.items = [Blueprint(i) for i in ("vehicle.audi.a2", "vehicle.toyota.prius", "vehicle.tesla.model3",
                                             "vehicle.mercedes.sprinter")]
        self.items += [Blueprint("vehicle.dodge.charger_police_2020", "car", "emergency"),
                       Blueprint("vehicle.carlamotors.firetruck", "truck", "emergency"),
                       Blueprint("vehicle.mitsubishi.fusorosa", "bus")]

    def find(self, name):
        for item in self.items:
            if item.id == name:
                return item
        raise IndexError(name)

    def filter(self, pattern):
        prefix = pattern.rstrip("*").rstrip(".")
        return [item for item in self.items if item.id.startswith(prefix)]


class Vehicle:
    next_id = 100
    extent = Location(2.3, 1.0, 0.75)

    def __init__(self, world, lane, x, speed=0.0, type_id="vehicle.audi.a2", role="", yaw=None):
        Vehicle.next_id += 1
        self.id, self.type_id, self.world, self.role = Vehicle.next_id, type_id, world, role
        y, lane_yaw, _, _ = LANES[lane]
        self.lane, self.loc = lane, Location(x, y)
        self.yaw = lane_yaw if yaw is None else yaw
        self.v, self.cruise, self.desired = speed, speed, None
        self.bounding_box = types.SimpleNamespace(extent=Location(2.3, 1.0, 0.75))
        self.is_alive, self.static = True, False
        self.target_lane = lane
        self.offset, self.ignore = 0.0, set()      # Traffic Manager: lane offset (+ right), actors not braked for
        self.autopilot_calls = []

    # actor interface
    def get_location(self):
        return self.loc

    def get_transform(self):
        return Transform(self.loc, Rotation(yaw=self.yaw))

    def get_velocity(self):
        h = math.radians(self.yaw)
        return Location(self.v * math.cos(h), self.v * math.sin(h))

    def get_speed_limit(self):
        return 50.0

    def is_at_traffic_light(self):
        return False

    def get_light_state(self):
        return 0

    def apply_control(self, control):
        pass

    def set_autopilot(self, on, port=None):
        self.autopilot_calls.append(on)

    def set_transform(self, transform):
        self.loc = Location(transform.location.x, transform.location.y, transform.location.z)
        self.yaw = transform.rotation.yaw

    def destroy(self):
        self.is_alive = False

    # background-car driving
    def step(self, dt):
        if self.static:
            return
        target = self.cruise if self.desired is None else min(self.cruise, self.desired / 3.6)
        ahead = self.world.gap_ahead(self, self.lane)
        if ahead is not None:
            target = min(target, max(0.0, (ahead - 3.0) / 1.5))
        if self.target_lane != self.lane:
            room = self.world.gap_ahead(self, self.target_lane, behind=8.0)
            if room is None or room > 10.0:
                self.lane = self.target_lane
                self.loc = Location(self.loc.x, LANES[self.lane][0])
        self.v = max(target, self.v - 6.0 * dt) if self.v > target else min(target, self.v + 2.5 * dt)
        h = math.radians(self.yaw)
        # Steering to its lane offset: sideways at most ~0.6 x its speed (no crabbing at a standstill).
        want = LANES[self.lane][0] + self.offset * (1.0 if self.lane < 0 else -1.0)
        side = max(-0.6 * self.v * dt, min(0.6 * self.v * dt, want - self.loc.y))
        self.loc = Location(self.loc.x + self.v * math.cos(h) * dt, self.loc.y + side)


class Ego(Vehicle):
    WHEELBASE, MAX_STEER = 2.9, 70.0          # like CARLA's cars: wheels turn up to 70 deg at steer 1
    AGENT_DECEL = 2.0                         # BasicAgent slowing to a lower target speed (m/s^2)

    def __init__(self, world, lane, x, speed):
        super().__init__(world, lane, x, speed, "vehicle.tesla.model3", "hero")

    def get_physics_control(self):
        """Like CARLA: wheel positions in centimetres (front left, front right, rear left, rear right)."""
        half = 100.0 * self.WHEELBASE / 2.0
        wheels = [types.SimpleNamespace(max_steer_angle=self.MAX_STEER if k < 2 else 0.0,
                                        position=Location(half if k < 2 else -half, (-80.0, 80.0)[k % 2]))
                  for k in range(4)]
        return types.SimpleNamespace(wheels=wheels)

    def step_av(self, sim, control, dt):
        """Drive like BasicAgent: pure pursuit on its plan (+ offset), target speed, braking --
        or, while the AV steers itself (parking), like a car: a bicycle model of the controls."""
        if getattr(sim, "direct_control", False):
            return self.step_controls(control, dt)
        self.v = max(0.0, self.v)
        plan = sim.agent.plan
        look = 4.0 + 0.5 * self.v
        target = None
        h = math.radians(self.yaw)
        for w in plan:
            loc = w.transform.location
            if (loc.x - self.loc.x) * math.cos(h) + (loc.y - self.loc.y) * math.sin(h) >= look:
                r = w.transform.get_right_vector()
                target = Location(loc.x + r.x * sim.agent.offset, loc.y + r.y * sim.agent.offset)
                break
        if target is not None:
            want = math.degrees(math.atan2(target.y - self.loc.y, target.x - self.loc.x))
            error = (want - self.yaw + 180.0) % 360.0 - 180.0
            self.yaw += max(-25.0 * dt, min(25.0 * dt, error))
        speed_target = sim.agent.speed / 3.6
        if control.brake > 0 or sim.agent.blocked(self):
            self.v = max(0.0, self.v - 6.0 * max(control.brake, 0.5) * dt)
        elif self.v < speed_target:
            self.v = min(speed_target, self.v + 2.5 * dt)
        else:
            # BasicAgent's speed controller brakes with at most 0.3 when slowing to a lower
            # target speed: a gentle ~2 m/s^2 (the AV's own brake commands are firmer).
            self.v = max(speed_target, self.v - self.AGENT_DECEL * dt)
        h = math.radians(self.yaw)
        self.loc = Location(self.loc.x + self.v * math.cos(h) * dt, self.loc.y + self.v * math.sin(h) * dt)

    def step_controls(self, control, dt):
        """Throttle / brake / steer / reverse as a kinematic bicycle (``v`` < 0 when reversing)."""
        brake = 1.0 if getattr(control, "hand_brake", False) else control.brake
        if brake > 0.0:
            slower = 7.0 * brake * dt
            self.v = 0.0 if abs(self.v) <= slower else self.v - math.copysign(slower, self.v)
        else:
            direction = -1.0 if control.reverse else 1.0
            self.v += direction * 3.0 * control.throttle * dt
            resist = 0.3 * dt
            self.v = 0.0 if abs(self.v) <= resist else self.v - math.copysign(resist, self.v)
        wheel = math.radians(max(-1.0, min(1.0, control.steer)) * self.MAX_STEER)
        h = math.radians(self.yaw)
        rear_x = self.loc.x - math.cos(h) * self.WHEELBASE / 2.0
        rear_y = self.loc.y - math.sin(h) * self.WHEELBASE / 2.0
        h += self.v * math.tan(wheel) / self.WHEELBASE * dt
        rear_x += self.v * math.cos(h) * dt
        rear_y += self.v * math.sin(h) * dt
        self.yaw = math.degrees(h)
        self.loc = Location(rear_x + math.cos(h) * self.WHEELBASE / 2.0, rear_y + math.sin(h) * self.WHEELBASE / 2.0)


class Agent:
    """BasicAgent's interface; ``blocked`` = its emergency stop (outline on the path)."""

    def __init__(self, world):
        self.world, self.plan, self.offset, self.speed = world, [], 0.0, 30.0

    def done(self):
        return False

    def run_step(self):
        return VehicleControl(throttle=0.5)

    def set_offset(self, offset):
        self.offset = offset

    def set_target_speed(self, speed):
        self.speed = speed

    def set_global_plan(self, plan, **_):
        self.plan = [w for w, _ in plan]

    def ignore_traffic_lights(self, active=True):
        pass

    def blocked(self, ego):
        h = math.radians(ego.yaw)
        reach = 5.0 + 0.8 * ego.v
        for other in self.world.vehicles():
            if other is ego:
                continue
            dx, dy = other.loc.x - ego.loc.x, other.loc.y - ego.loc.y
            along = dx * math.cos(h) + dy * math.sin(h)
            side = -dx * math.sin(h) + dy * math.cos(h) - self.offset
            if 0.0 < along < reach + 2.3 and abs(side) < 2.0:
                return True
        return False


class TrafficManager:
    def __init__(self):
        self.calls = []

    def set_desired_speed(self, car, kmh):
        car.desired = kmh

    def vehicle_lane_offset(self, car, offset):
        car.offset = offset

    def collision_detection(self, car, other, detect):
        (car.ignore.discard if detect else car.ignore.add)(other.id)

    def vehicle_percentage_speed_difference(self, car, percent):
        car.desired = None

    def force_lane_change(self, car, to_right):
        """Like CARLA 0.9.15: True = the lane on its right; moves over WITHOUT checking."""
        order = [2, 1, -1, -2]                    # left to right as seen driving east
        i = order.index(car.lane)
        step = 1 if to_right else -1
        if car.lane > 0:                          # westbound: its right is our left
            step = -step
        j = i + step
        if 0 <= j < len(order) and (order[j] < 0) == (car.lane < 0):
            car.lane = car.target_lane = order[j]
            car.loc = Location(car.loc.x, LANES[car.lane][0])

    def get_port(self):
        return 8000

    def set_synchronous_mode(self, on):
        self.synchronous = on

    def __getattr__(self, name):          # auto_lane_change, update_vehicle_lights, ...
        return lambda *a, **k: self.calls.append(name)


class EnvObject:
    def __init__(self, ident, x, y, along_y=False):
        self.id = ident
        # along_y: the car's model has its length on its own y axis (box turned -90 degrees);
        # either way the car stands parallel to the road.
        extent = Location(1.0, 2.3, 0.75) if along_y else Location(2.3, 1.0, 0.75)
        self.bounding_box = types.SimpleNamespace(location=Location(x, y, 0.75), extent=extent,
                                                  rotation=Rotation(yaw=-90.0 if along_y else 0.0))
        self.transform = Transform(Location(x, y))


class World:
    def __init__(self):
        self.actors, self.env, self.hidden = [], [], set()
        self.library = Library()
        self.props = []
        self.settings = types.SimpleNamespace(synchronous_mode=False, fixed_delta_seconds=None)
        self.applied, self.ticks, self.waits, self.tick_error = [], 0, 0, ""

    def vehicles(self):
        return [a for a in self.actors if a.is_alive and a.type_id.startswith("vehicle.")]

    def get_actors(self):
        def pick(pattern):
            if "vehicle" in pattern:
                return self.vehicles()
            if "walker" in pattern:
                return [a for a in self.actors if a.is_alive and a.type_id.startswith("walker.")]
            return []

        class ActorList(list):                  # like carla.ActorList: iterable and filterable
            def filter(self, pattern):
                return pick(pattern)
        return ActorList([a for a in self.actors if a.is_alive])

    def wait_for_tick(self, seconds=None):
        self.waits += 1

    # Lock-step (synchronous mode): the settings, and a step that only counts.
    def get_settings(self):
        return types.SimpleNamespace(**vars(self.settings))

    def apply_settings(self, world_settings):
        self.settings = types.SimpleNamespace(**vars(world_settings))
        self.applied.append((world_settings.synchronous_mode, world_settings.fixed_delta_seconds))
        return self.ticks

    def tick(self, seconds=None):
        if not self.settings.synchronous_mode:
            raise RuntimeError("tick() in asynchronous mode")
        if self.tick_error:
            raise RuntimeError(self.tick_error)
        self.ticks += 1
        return self.ticks

    def get_random_location_from_navigation(self):
        return Location(0.0, 20.0)

    def get_actor(self, actor_id):
        return next((a for a in self.actors if a.id == actor_id and a.is_alive), None)

    def get_blueprint_library(self):
        return self.library

    def get_environment_objects(self, label):
        return list(self.env) if label == "car" else []

    def enable_environment_objects(self, ids, enabled):
        if enabled:
            self.hidden -= set(ids)
        else:
            self.hidden |= set(ids)

    def try_spawn_actor(self, blueprint, transform):
        location = transform.location
        lane = min(LANES, key=lambda k: abs(LANES[k][0] - location.y))
        car = Vehicle(self, lane, location.x, 0.0, blueprint.id, blueprint.attributes.get("role_name", ""),
                      yaw=transform.rotation.yaw)
        car.loc = Location(location.x, location.y, location.z)
        for other in self.vehicles():
            if abs(other.loc.x - car.loc.x) < 4.4 and abs(other.loc.y - car.loc.y) < 1.9:
                return None
        car.static = True
        self.actors.append(car)
        return car

    def gap_ahead(self, car, lane, behind=0.0):
        """Free metres ahead of ``car`` in ``lane`` (bumper to bumper, by the outlines'
        real sizes), or None if clear for 60 m.  In its own lane: where it really is."""
        y = car.loc.y if lane == car.lane else LANES[lane][0]
        direction = 1.0 if lane < 0 else -1.0
        mine = car.bounding_box.extent
        best = None
        for other in self.vehicles() + self.props:
            theirs = other.bounding_box.extent
            if other is car or other.id in car.ignore or abs(other.get_location().y - y) > mine.y + theirs.y + 0.2:
                continue
            ahead = (other.get_location().x - car.loc.x) * direction
            if -behind < ahead < 60.0:
                gap = ahead - mine.x - theirs.x
                best = gap if best is None else min(best, gap)
        return best

    def cast_ray(self, start, end):
        """Like CARLA's: what the line from ``start`` to ``end`` passes through; here only
        the ``buildings`` (x-ranges standing on the whole road) of a test."""
        return [types.SimpleNamespace(location=Location(x, start.y + (end.y - start.y) * (x - start.x) /
                                                        ((end.x - start.x) or 1e-9), 1.0),
                                      label=carla.CityObjectLabel.Buildings)
                for x in getattr(self, "buildings", []) if min(start.x, end.x) < x < max(start.x, end.x)]


def install():
    sys.modules["carla"] = carla
    return carla


def outline_gap(a, b):
    """Smallest distance between two car outlines (3 circles each along the car).
    Works for actors and for the AV's stand-ins of the map's parked cars."""
    def circles(car):
        transform = car.get_transform()
        h = math.radians(transform.rotation.yaw)
        loc = transform.location
        return [(loc.x + math.cos(h) * d, loc.y + math.sin(h) * d) for d in (-1.4, 0.0, 1.4)]
    return min(math.hypot(ax - bx, ay - by) - 2.0 for ax, ay in circles(a) for bx, by in circles(b))
