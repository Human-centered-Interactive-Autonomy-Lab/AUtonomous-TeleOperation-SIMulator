"""Reroute on the map: the Reroute button opens no pop-up and puts no box on the map;
clicking roads on the map places points (a drag still moves the map), a click on a point
takes it away, the route through them is drawn, and Return / Go right below Reroute leave
the tool (the route stays) or use the route."""

import os
import random

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import pygame  # noqa: E402
import pytest  # noqa: E402
from pygame import Rect  # noqa: E402

from autosim import settings  # noqa: E402
from autosim.audio import Audio  # noqa: E402
from autosim.datalog import DataLogger  # noqa: E402
from autosim.distributions import deterministic  # noqa: E402
from autosim.interface import OperatorInterface  # noqa: E402
from autosim.link import CommandLink, VideoLink  # noqa: E402
from autosim.scenario import load_scenarios  # noqa: E402
from autosim.session import ScenarioSession  # noqa: E402
from autosim.simulation import RoutePlan  # noqa: E402
from conftest import EXAMPLE_BATTERY  # noqa: E402
from test_map_view import Car, mouse  # noqa: E402


class RoutingCar(Car):
    """The road is y = 50; the route through the points goes along it to x = 300."""

    def __init__(self):
        super().__init__()
        self.rerouted = []

    def plan_route_via(self, points, snap_m=8.0):
        for number, (x, y) in enumerate(points, 1):
            if abs(y - 50.0) > snap_m:
                return RoutePlan(False, message="Point {} is not on a road: click on a road.".format(number))
        on_road = [(x, 50.0) for x, _ in points]
        return RoutePlan(True, [(self.state.x, 50.0)] + on_road + [(300.0, 50.0)], on_road, 420.0,
                         "Through {} point(s): 0.3 mi to the destination.".format(len(points)))

    def reroute_via(self, points, snap_m=8.0):
        self.rerouted.append(list(points))
        return True


@pytest.fixture
def screen():
    pygame.init()
    surface = pygame.display.set_mode((1280, 800))
    yield surface
    pygame.quit()


def setup(screen):
    car = RoutingCar()
    session = ScenarioSession(load_scenarios(EXAMPLE_BATTERY)[0], 1, car, DataLogger("", "T", enabled=False),
                              CommandLink(deterministic(0.0)), VideoLink(), Audio(False), random.Random(1))
    session.start()
    interface = OperatorInterface(screen)
    interface.new_scenario(session)
    session.update(1 / 30.0)
    interface.draw(session, VideoLink())
    return interface, session, car


def click(interface, session, position):
    mouse(pygame.MOUSEBUTTONDOWN, position, button=1)
    mouse(pygame.MOUSEBUTTONUP, position, button=1)
    interface.handle_events(session)
    interface.draw(session, VideoLink())


def screen_at(interface, point):
    """Where a map point is drawn."""
    content, scale = interface._map_content, interface._map_scale
    return (int(round(content.centerx + (point[0] - interface.map_center[0]) * scale)),
            int(round(content.centery + (point[1] - interface.map_center[1]) * scale)))


def map_at(interface, position):
    content, scale = interface._map_content, interface._map_scale
    return (interface.map_center[0] + (position[0] - content.centerx) / scale,
            interface.map_center[1] + (position[1] - content.centery) / scale)


def reroute_button(interface):
    content = interface._map_content
    return next(h.rect for h in interface._hotspots if h.layer == 0 and h.rect.collidepoint(content.x + 12, content.y + 12))


def edit_buttons(interface):
    """{label: rect} of Return and Go (while rerouting; drawn right below Reroute)."""
    return dict(interface._route_edit_buttons)


def test_reroute_opens_no_popup_and_a_click_places_a_point(screen):
    interface, session, car = setup(screen)
    content = interface._map_content
    gps_and_scale = screen.subsurface(Rect(content.x, content.bottom - 40, content.width, 40)).copy()
    click(interface, session, (content.x + 12, content.y + 12))     # Reroute: the first tool on the map
    assert session.route_edit is not None
    assert interface.open_dialog is None and interface._dialog_rects == [], "no pop-up"
    # No box along the bottom of the map: it looks as before (GPS, scale) ...
    after = screen.subsurface(Rect(content.x, content.bottom - 40, content.width, 40))
    assert pygame.image.tostring(after, "RGB") == pygame.image.tostring(gps_and_scale, "RGB")
    # ... and Return and Go are right below Reroute.
    reroute, buttons = reroute_button(interface), edit_buttons(interface)
    assert set(buttons) == {"Return", "Go"}
    assert buttons["Return"].x == reroute.x and buttons["Return"].top == reroute.bottom + 4, "right below"
    assert buttons["Go"].x > buttons["Return"].right and buttons["Go"].top == buttons["Return"].top
    # (the map tools that do not fit beside Reroute move along: nothing overlaps)
    tools = [h.rect for h in interface._hotspots if h.layer == 0 and content.contains(h.rect)]
    assert not any(a.colliderect(b) for i, a in enumerate(tools) for b in tools[i + 1:])
    target = screen_at(interface, (180.0, 52.0))
    click(interface, session, target)
    point = session.route_edit.points[0]
    assert point == pytest.approx(map_at(interface, target))
    assert session.route_edit.plan.ok
    # The route through it is drawn (in the preview color), and the point on the road.
    preview = settings.COLORS["map_preview"]
    middle = screen_at(interface, (240.0, 50.0))
    assert tuple(screen.get_at(middle))[:3] == preview
    # A click near the bottom of the map places a point too (nothing there now).
    click(interface, session, (content.x + 60, content.bottom - 12))
    assert len(session.route_edit.points) == 2


def test_a_click_on_a_point_takes_it_away_at_once(screen):
    interface, session, car = setup(screen)
    session.start_route_edit()
    interface.draw(session, VideoLink())
    click(interface, session, screen_at(interface, (130.0, 50.0)))
    click(interface, session, screen_at(interface, (170.0, 50.0)))
    click(interface, session, screen_at(interface, (210.0, 50.0)))
    assert len(session.route_edit.points) == 3
    click(interface, session, screen_at(interface, (170.0, 50.0)))      # on point 2
    points = session.route_edit.points
    assert [round(x) for x, _ in points] == [130, 210], "point 2 is gone; no new point"
    assert session.route_edit.plan.ok and len(session.route_edit.plan.points) == 2
    assert session.counts["reroute_remove"] == 1
    x, y = screen_at(interface, (130.0, 50.0))
    click(interface, session, (x + 5, y - 4))                            # (anywhere on the dot)
    assert [round(x) for x, _ in session.route_edit.points] == [210]
    click(interface, session, screen_at(interface, (210.0, 50.0)))
    assert session.route_edit.points == [] and session.route_edit.plan is None


def test_go_uses_the_route_and_return_leaves(screen):
    interface, session, car = setup(screen)
    session.start_route_edit()
    interface.draw(session, VideoLink())
    click(interface, session, screen_at(interface, (150.0, 50.0)))
    click(interface, session, edit_buttons(interface)["Go"].center)
    session.update(1 / 30.0)
    interface.draw(session, VideoLink())
    assert session.route_edit is None and len(car.rerouted) == 1
    assert car.rerouted[0][0] == pytest.approx((150.0, 50.0), abs=1.0)
    assert edit_buttons(interface) == {}, "Return and Go go away with the tool"
    session.start_route_edit()
    interface.draw(session, VideoLink())
    click(interface, session, screen_at(interface, (150.0, 50.0)))
    click(interface, session, edit_buttons(interface)["Return"].center)
    session.update(1 / 30.0)
    assert session.route_edit is None and len(car.rerouted) == 1, "Return: the route stays"
    assert session.counts["reroute_cancel"] == 1


def test_go_waits_for_a_route_and_says_why(screen):
    interface, session, car = setup(screen)
    session.start_route_edit()
    interface.draw(session, VideoLink())
    click(interface, session, edit_buttons(interface)["Go"].center)        # no point yet
    assert session.route_edit is not None and car.rerouted == []
    click(interface, session, screen_at(interface, (150.0, 20.0)))          # off the road
    assert not session.route_edit.plan.ok
    assert any("not on a road" in message.text for message in session.feedback_messages)
    click(interface, session, edit_buttons(interface)["Go"].center)
    assert session.route_edit is not None and car.rerouted == []
    click(interface, session, screen_at(interface, (150.0, 20.0)))          # the red point: away
    assert session.route_edit.points == []


def test_dragging_still_moves_the_map_and_esc_leaves(screen):
    interface, session, car = setup(screen)
    session.start_route_edit()
    interface.draw(session, VideoLink())
    click(interface, session, screen_at(interface, (150.0, 50.0)))
    start = interface.map_center
    x, y = screen_at(interface, (150.0, 50.0))                              # a drag that starts on a point
    mouse(pygame.MOUSEBUTTONDOWN, (x, y), button=1)
    interface.handle_events(session)
    mouse(pygame.MOUSEMOTION, (x - 60, y), rel=(-60, 0), buttons=(1, 0, 0))
    interface.handle_events(session)
    mouse(pygame.MOUSEBUTTONUP, (x - 60, y), button=1)
    interface.handle_events(session)
    assert interface.map_center != start and len(session.route_edit.points) == 1, \
        "a drag moves the map: it places or takes away no point"
    pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_ESCAPE, mod=0))
    interface.handle_events(session)
    assert session.route_edit is None
