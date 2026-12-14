"""Pop-up windows (Detailed status, Who to contact? / 911, Fleet services, the call window,
Choose a route, notifications) can be dragged anywhere in the window with the mouse; the
mouse wheel zooms the map about the point under it."""

import pygame
import pytest

from autosim import settings
from autosim.link import VideoLink
from test_map_view import map_area, mouse, setup


@pytest.fixture
def screen():
    pygame.init()
    surface = pygame.display.set_mode((1280, 800))
    yield surface
    pygame.quit()


def drag(interface, session, start, end):
    mouse(pygame.MOUSEBUTTONDOWN, start, button=1)
    interface.handle_events(session)
    middle = ((start[0] + end[0]) // 2, (start[1] + end[1]) // 2)
    mouse(pygame.MOUSEMOTION, middle, rel=(middle[0] - start[0], middle[1] - start[1]), buttons=(1, 0, 0))
    mouse(pygame.MOUSEMOTION, end, rel=(end[0] - middle[0], end[1] - middle[1]), buttons=(1, 0, 0))
    interface.handle_events(session)
    mouse(pygame.MOUSEBUTTONUP, end, button=1)
    interface.handle_events(session)
    interface.draw(session, VideoLink())


def open_popup(interface, session, name):
    if name == "notifications":
        session.notify("Low battery", "Charge soon.", "warning")
        interface.show_notification_list = True
    else:
        interface.open_dialog = name
    interface.draw(session, VideoLink())
    assert len(interface._dialog_rects) == 1
    return interface._dialog_rects[0].copy()


def grab_point(box):
    """On the pop-up's title, away from its close button: not a button."""
    return (box.x + 6, box.y + 6)


@pytest.mark.parametrize("name", ["detailed_status", "contacts", "fleet", "notifications"])
def test_a_popup_can_be_dragged_anywhere(screen, name):
    interface, session, _, _ = setup(screen)
    box = open_popup(interface, session, name)
    start = grab_point(box)
    dx = 400 if box.centerx < screen.get_width() // 2 else -500         # across the window
    drag(interface, session, start, (start[0] + dx, start[1] + 250))
    moved = interface._dialog_rects[0]
    assert moved.topleft == (box.x + dx, box.y + 250)
    assert moved.size == box.size
    assert interface._dialog_drag is None and not interface._map_drag
    # It stays there while open (it is redrawn every frame) ...
    session.update(1 / 30.0)
    interface.draw(session, VideoLink())
    assert interface._dialog_rects[0].topleft == moved.topleft


def test_its_buttons_still_work_where_it_was_moved(screen):
    interface, session, _, events = setup(screen)
    box = open_popup(interface, session, "contacts")
    drag(interface, session, grab_point(box), (grab_point(box)[0] - 400, grab_point(box)[1] + 100))
    buttons = [h for h in interface._hotspots if h.layer == 2 and interface._dialog_rects[0].contains(h.rect)]
    assert buttons and all(not box.contains(h.rect) for h in buttons), "the buttons moved with it"
    close = max(buttons, key=lambda h: h.rect.bottom)          # the last option: Close
    mouse(pygame.MOUSEBUTTONDOWN, close.rect.center, button=1)
    interface.handle_events(session)
    assert interface.open_dialog is None


def test_a_popup_stays_inside_the_window(screen):
    interface, session, _, _ = setup(screen)
    box = open_popup(interface, session, "fleet")
    drag(interface, session, grab_point(box), (5000, -5000))
    assert screen.get_rect().contains(interface._dialog_rects[0])
    assert interface._dialog_rects[0].topright == screen.get_rect().topright
    # Dragged back a little: it moves at once (it did not "remember" being past the edge).
    start = grab_point(interface._dialog_rects[0])
    drag(interface, session, start, (start[0] - 100, start[1] + 40))
    assert interface._dialog_rects[0].topright == (screen.get_rect().right - 100, 40)


def test_the_next_one_opens_where_it_was_moved(screen):
    """Closed and opened again -- or one pop-up opened from another (911 -> the call
    window) -- it opens where the operator put the last one."""
    interface, session, _, _ = setup(screen)
    box = open_popup(interface, session, "contacts")
    drag(interface, session, grab_point(box), (grab_point(box)[0] - 300, grab_point(box)[1] + 60))
    moved = interface._dialog_rects[0].topleft
    interface.open_dialog = None
    interface.draw(session, VideoLink())
    assert interface._dialog_rects == []
    interface.open_dialog = "call"
    interface.draw(session, VideoLink())
    assert interface._dialog_rects[0].topright == (moved[0] + box.width, moved[1])
    interface.new_scenario(session)                       # a new scenario: back where they start
    interface.open_dialog = "contacts"
    interface.draw(session, VideoLink())
    assert interface._dialog_rects[0].topleft == box.topleft


def scroll(interface, session, position, notches):
    mouse(pygame.MOUSEMOTION, position, rel=(0, 0), buttons=(0, 0, 0))
    pygame.event.post(pygame.event.Event(pygame.MOUSEWHEEL, x=0, y=notches, flipped=False))
    interface.handle_events(session)
    interface.draw(session, VideoLink())


def map_point(interface, position):
    """The map point (metres) shown at a screen position."""
    content, scale = interface._map_content, interface._map_scale
    return (interface.map_center[0] + (position[0] - content.centerx) / scale,
            interface.map_center[1] + (position[1] - content.centery) / scale)


def test_the_wheel_zooms_the_map_about_the_mouse(screen):
    interface, session, _, events = setup(screen)
    across = interface.map_meters_across
    area = map_area(interface)
    position = (area.x + area.width // 4, area.centery + 10)      # off the middle
    under = map_point(interface, position)
    scroll(interface, session, position, 1)                          # rolled forward: in
    assert interface.map_meters_across == pytest.approx(across / 1.2)
    assert map_point(interface, position) == pytest.approx(under)    # the point stayed under the mouse
    assert events.count("map_zoom") == 1
    scroll(interface, session, position, -3)                         # back: out
    assert interface.map_meters_across == pytest.approx(across * 1.2 ** 2)
    assert map_point(interface, position) == pytest.approx(under)
    for _ in range(40):                                              # no further than the limits
        scroll(interface, session, position, 5)
    assert interface.map_meters_across == settings.MAP_MIN_METERS_ACROSS


def test_the_wheel_does_not_zoom_elsewhere_or_under_a_popup(screen):
    interface, session, _, _ = setup(screen)
    across = interface.map_meters_across
    scroll(interface, session, interface.panels["speed"].center, 1)     # not over the map
    assert interface.map_meters_across == across
    box = open_popup(interface, session, "detailed_status")
    area = map_area(interface)
    drag(interface, session, grab_point(box), (area.x + 10, area.y + 10))   # over the map now
    over = interface._dialog_rects[0]
    assert over.colliderect(area)
    scroll(interface, session, (over.x + 20, over.y + 20), 2)
    assert interface.map_meters_across == across
