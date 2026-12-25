"""
Tests for the panel's "look and choose" (ethernet_connection/panel_server.py), the card drafting's trigger, and its
"new draft", which goes the same way.

The panel server refuses to start when a command of robot_link.panel.COMMANDS has no handler, so a command added
there for the drafting has to come with its handler here: these build a real PanelServer from the repo's config to
catch that, and check the handler forwards the look to the Jetson only in the drafting sub-mode with the Jetson
connected (robot_link/drafting.py). The robot head and the Ethernet server are plain stand-ins: no hardware.

Nothing robot-specific is needed: psutil and thread_health become stubs only where they cannot be imported (a stub
in place of a real module would break the tests collected after this one). Run it with
    python -m pytest tests/test_panel_draft_look.py
or run this file directly (IDE Run button); it works from any working directory.
"""

import sys
import types
import importlib
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parents[1]
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))
_fakes = []
for _name in ('psutil', 'thread_health'):
    try:
        importlib.import_module(_name)
    except ImportError:
        sys.modules[_name] = types.ModuleType(_name)
        _fakes.append(_name)

import global_constants as gc  # noqa: E402
from robot_link import drafting, panel  # noqa: E402
from ethernet_connection import panel_server  # noqa: E402

for _name in _fakes:  # left in place, they would reach the tests collected after this one
    del sys.modules[_name]


class FakeHead:
    """Every RobotHead method the panel server maps a command to, doing nothing."""

    def __init__(self, sub_mode):
        self.robot_sub_mode = sub_mode

    def __getattr__(self, name):
        return lambda *args, **kwargs: None


class FakeEthernetServer:
    def __init__(self, connected):
        self.active_connections = [types.SimpleNamespace(connection=object() if connected else None)]
        self.sent = []

    def send_command(self, name, args=None):
        self.sent.append((name, args))


def make_server(sub_mode, connected=True):
    # the repo's own config instead of the robot's absolute path, only while the server reads it
    robot_config_folder = gc.CONFIG_FOLDER_PATH
    gc.CONFIG_FOLDER_PATH = str(APP_FOLDER / 'configs') + '/'
    try:
        ethernet_server = FakeEthernetServer(connected=connected)
        server = panel_server.PanelServer(robot_head=FakeHead(sub_mode), robot_body=None,
                                          ethernet_server=ethernet_server)
    finally:
        gc.CONFIG_FOLDER_PATH = robot_config_folder
    return server, ethernet_server


def refusal(server, command=panel.CMD_DRAFT_LOOK) -> str:
    try:
        server._handlers[command]()
    except RuntimeError as error:
        return str(error)
    return ''


def test_every_panel_command_has_a_handler():
    # the constructor asserts it: a missing handler would stop the main app at start-up
    server, _ = make_server(sub_mode=gc.SUB_MODE_WHEELS)
    assert set(panel.COMMANDS) - {panel.CMD_STOP} == set(server._handlers)


def test_a_look_in_the_drafting_sub_mode_goes_to_the_jetson():
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_DRAFTING)
    assert refusal(server) == ''
    assert ethernet_server.sent == [(drafting.CMD_DRAFT_LOOK, None)]


def test_a_look_outside_the_drafting_sub_mode_is_refused():
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_WHEELS)
    assert refusal(server) == 'not in the drafting sub-mode'
    assert ethernet_server.sent == []


def test_a_look_without_the_jetson_is_refused():
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_DRAFTING, connected=False)
    assert refusal(server) == 'the Jetson is not connected'
    assert ethernet_server.sent == []


def test_a_new_draft_goes_to_the_jetson_and_is_refused_as_a_look_is():
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_DRAFTING)
    assert refusal(server, panel.CMD_DRAFT_NEW) == ''
    assert ethernet_server.sent == [(drafting.CMD_DRAFT_NEW, None)]
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_WHEELS)
    assert refusal(server, panel.CMD_DRAFT_NEW) == 'not in the drafting sub-mode'
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_DRAFTING, connected=False)
    assert refusal(server, panel.CMD_DRAFT_NEW) == 'the Jetson is not connected'
    assert ethernet_server.sent == []


def test_an_undo_goes_to_the_jetson_and_is_refused_as_a_look_is():
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_DRAFTING)
    assert refusal(server, panel.CMD_DRAFT_UNDO) == ''
    assert ethernet_server.sent == [(drafting.CMD_DRAFT_UNDO, None)]
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_WHEELS)
    assert refusal(server, panel.CMD_DRAFT_UNDO) == 'not in the drafting sub-mode'
    server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_DRAFTING, connected=False)
    assert refusal(server, panel.CMD_DRAFT_UNDO) == 'the Jetson is not connected'
    assert ethernet_server.sent == []


def test_the_players_go_to_the_jetson_as_one_change_and_are_refused_as_a_look_is():
    for command, change in ((panel.CMD_DRAFT_MORE_PLAYERS, 1), (panel.CMD_DRAFT_FEWER_PLAYERS, -1)):
        server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_DRAFTING)
        assert refusal(server, command) == ''
        assert ethernet_server.sent == [(drafting.CMD_DRAFT_PLAYERS, {'change': change})]
        server, ethernet_server = make_server(sub_mode=gc.SUB_MODE_WHEELS)
        assert refusal(server, command) == 'not in the drafting sub-mode'
        assert ethernet_server.sent == []


if __name__ == '__main__':
    tests = [value for name, value in sorted(globals().items()) if name.startswith('test_')]
    failures = 0
    for test in tests:
        try:
            test()
            print(f'PASS {test.__name__}')
        except Exception as error:  # noqa: BLE001 - keep going, report every test
            failures += 1
            print(f'FAIL {test.__name__}: {error!r}')
    print(f'\n{len(tests) - failures}/{len(tests)} passed')
    sys.exit(1 if failures else 0)
