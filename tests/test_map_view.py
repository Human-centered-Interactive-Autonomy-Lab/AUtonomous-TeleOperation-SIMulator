"""The map panel stays where the operator put it: it does not re-centre on the car as it
drives; dragging it with the mouse moves it, and Center brings the car back into view."""

import os
import random

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import pygame  # noqa: E402
import pytest  # noqa: E402

from autosim import session as session_module  # noqa: E402
from autosim.audio import Audio  # noqa: E402
from autosim.datalog import DataLogger  # noqa: E402
from autosim.distributions import deterministic  # noqa: E402
from autosim.interface import OperatorInterface  # noqa: E402
from autosim.link import CommandLink, VideoLink  # noqa: E402
from autosim.scenario import load_scenarios  # noqa: E402
from autosim.session import ScenarioSession  # noqa: E402
from autosim.simulation import DrivingMode, OfflineSimulation  # noqa: E402
from conftest import EXAMPLE_BATTERY  # noqa: E402


class Car(OfflineSimulation):
    def __init__(self):
        super().__init__()
        self.state.mode = DrivingMode.AUTONOMOUS
        self.state.x, self.state.y = 100.0, 50.0

    @property
    def is_offline(self):
        return False

    def tick(self, dt):
        return self.state

    def road_polylines(self):
        return [[(0.0, 50.0), (400.0, 50.0)]]

    def route_polyline(self):
        return [(self.state.x, self.state.y), (300.0, 50.0)]


@pytest.fixture
def screen():
    pygame.init()
    surface = pygame.display.set_mode((1280, 800))
    yield surface
    pygame.quit()


def setup(screen):
    car = Car()
    events = []

    class Logger(DataLogger):
        def event(self, name, *args, **kwargs):
            events.append(name)
    session = ScenarioSession(load_scenarios(EXAMPLE_BATTERY)[0], 1, car, Logger("", "T", enabled=False),
                              CommandLink(deterministic(0.0)), VideoLink(), Audio(False), random.Random(1))
    session.start()
    interface = OperatorInterface(screen)
    interface.new_scenario(session)
    session.update(1 / 30.0)
    interface.draw(session, VideoLink())
    return interface, session, car, events


def map_area(interface):
    """The map's drawing area: the panel without its title bar (a point in it, away from the buttons)."""
    panel = interface.panels["map"]
    return pygame.Rect(panel.x, panel.y + panel.height // 3, panel.width, panel.height // 3)


def map_buttons(interface):
    """(+ button, Center button) hotspots: the two square ones top right are + and -."""
    panel = interface.panels["map"]
    buttons = [h for h in interface._hotspots if panel.contains(h.rect) and h.layer == 0]
    plus = min((h for h in buttons if h.rect.width == h.rect.height), key=lambda h: h.rect.x)
    center = max((h for h in buttons if h.rect.right <= plus.rect.x and h.rect.y == plus.rect.y),
                 key=lambda h: h.rect.x)
    return plus, center


def mouse(kind, pos, **extra):
    pygame.event.post(pygame.event.Event(kind, pos=pos, **extra))


def test_the_map_does_not_follow_the_car(screen):
    interface, session, car, _ = setup(screen)
    start = interface.map_center
    assert start == (100.0, 50.0)                 # first shown centred on the car
    for _ in range(30):
        car.state.x += 2.0                         # the car drives 60 m
        session.update(1 / 30.0)
        interface.draw(session, VideoLink())
    assert interface.map_center == start


def test_dragging_moves_the_map_with_the_mouse(screen):
    interface, session, car, events = setup(screen)
    start = interface.map_center
    area = map_area(interface)
    x, y = area.center
    mouse(pygame.MOUSEBUTTONDOWN, (x, y), button=1)
    interface.handle_events(session)
    mouse(pygame.MOUSEMOTION, (x - 40, y), rel=(-40, 0), buttons=(1, 0, 0))
    mouse(pygame.MOUSEMOTION, (x - 80, y + 30), rel=(-40, 30), buttons=(1, 0, 0))
    interface.handle_events(session)
    mouse(pygame.MOUSEBUTTONUP, (x - 80, y + 30), button=1)
    interface.handle_events(session)
    scale = interface._map_scale
    # The map moved with the mouse: 80 px left and 30 px down = the view moved right and up.
    assert interface.map_center[0] == pytest.approx(start[0] + 80 / scale)
    assert interface.map_center[1] == pytest.approx(start[1] - 30 / scale)
    assert "map_pan" in events
    moved = interface.map_center
    mouse(pygame.MOUSEMOTION, (x, y), rel=(80, -30), buttons=(0, 0, 0))     # mouse up: no more dragging
    interface.handle_events(session)
    assert interface.map_center == moved


def test_center_brings_the_car_back(screen, monkeypatch):
    now = [1000.0]
    monkeypatch.setattr(session_module.time, "monotonic", lambda: now[0])
    interface, session, car, events = setup(screen)
    car.state.x += 2000.0                          # far off the shown part of the map
    session.update(1 / 30.0)
    interface.draw(session, VideoLink())
    assert interface.map_center == (100.0, 50.0)
    _, center = map_buttons(interface)
    mouse(pygame.MOUSEBUTTONDOWN, center.rect.center, button=1)
    interface.handle_events(session)
    # Where the operator sees the car (the read-outs are delayed like the video).
    assert interface.map_center == (session.shown_state.x, session.shown_state.y)
    assert "map_center" in events
    for _ in range(90):                            # the delayed view catches up; Center again
        now[0] += 1 / 30.0
        session.update(1 / 30.0)
    interface.draw(session, VideoLink())
    _, center = map_buttons(interface)
    mouse(pygame.MOUSEBUTTONDOWN, center.rect.center, button=1)
    interface.handle_events(session)
    assert interface.map_center == (car.state.x, car.state.y)


def test_the_buttons_on_the_map_still_work(screen):
    interface, session, car, _ = setup(screen)
    across = interface.map_meters_across
    plus, _ = map_buttons(interface)
    mouse(pygame.MOUSEBUTTONDOWN, plus.rect.center, button=1)
    interface.handle_events(session)
    assert interface.map_meters_across < across    # zoomed in, not dragged
    assert interface._map_drag is None
