#!/usr/bin/env python3
# coding=utf-8
"""
The command channel to the Jetson (ethernet_connection/ethernet_server.py, port 65432): how one client's connection
ends. Whatever ends it (a clean close, a reset, a malformed message, the server closing it) must close the socket
and end both of its threads, without an unhandled exception.

Wrong, a client that resets its connection (one that connects, sends a command and closes without reading the
drafting state queued for it on connect) killed the receiver thread with an unhandled ConnectionResetError and left
the socket open, the sender thread running and the panel showing the Jetson's command link as up.

Real sockets on 127.0.0.1, no robot needed. Run with pytest, or directly (IDE Run button); it works from any working
directory.
"""
import sys
import json
import time
import types
import select
import socket
import struct
import threading
from pathlib import Path

APP_FOLDER = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(APP_FOLDER))

# only the modules that need the robot's libraries (cv2, yaml) or configs are replaced, and only during the import
printed_exceptions = []
_stubs = {name: types.ModuleType(name) for name in ('args', 'utils', 'thread_health')}
_stubs['utils'].print_exception = lambda exception, message=None: printed_exceptions.append((message, exception))
_saved = {name: sys.modules.get(name) for name in _stubs}
sys.modules.update(_stubs)
try:
    from ethernet_connection import ethernet_server
finally:
    for _name, _module in _saved.items():
        if _module is None:
            sys.modules.pop(_name, None)
        else:
            sys.modules[_name] = _module

from robot_link import protocol  # noqa: E402

TIMEOUT = 3.0


class FakeCaller(object):
    def __init__(self):
        self.calls = []

    def call_function(self, function_name, kwargs):
        self.calls.append((function_name, kwargs))


class Client(object):
    """A connected (client socket, ConnectionHandler) pair, the handler started, unhandled thread errors recorded."""
    _number = 0

    def __init__(self, queued_on_connect=None):
        Client._number += 1
        self.number = 1000 + Client._number
        self.thread_errors = []
        self._saved_hook = threading.excepthook
        threading.excepthook = lambda hook_args: self.thread_errors.append(
            f'{hook_args.thread.name}: {hook_args.exc_type.__name__}: {hook_args.exc_value}')
        del printed_exceptions[:]

        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(('127.0.0.1', 0))
        listener.listen(1)
        self.socket = socket.create_connection(listener.getsockname(), timeout=TIMEOUT)
        server_side, address = listener.accept()
        listener.close()

        self.caller = FakeCaller()
        self.commands_noted = 0
        self.handler = ethernet_server.ConnectionHandler(
            function_caller=self.caller, connection=server_side, address=address, number=self.number,
            on_command=self._note_command)
        if queued_on_connect is not None:
            # what EthernetServer.on_connect does (draft_mode.py): a state queued before the handler starts
            self.handler.enqueue_command(*queued_on_connect)
        self.handler.start()

    def _note_command(self):
        self.commands_noted += 1

    def threads(self):
        suffix = f'_{self.number}'
        return [thread for thread in threading.enumerate()
                if thread.name.startswith('ethernet_server_') and thread.name.endswith(suffix)]

    def wait_until_closed(self):
        """True when the handler has closed its connection and both of its threads have ended."""
        deadline = time.monotonic() + TIMEOUT
        for thread in self.threads():
            thread.join(max(0.0, deadline - time.monotonic()))
        return self.handler.connection is None and not self.threads()

    def wait_for_incoming(self):
        """Wait until something the handler sent is waiting in the client's socket, without reading it."""
        readable, _, _ = select.select([self.socket], [], [], TIMEOUT)
        assert readable, 'the queued command never reached the client'

    def wait_for_calls(self, count):
        deadline = time.monotonic() + TIMEOUT
        while len(self.caller.calls) < count and time.monotonic() < deadline:
            time.sleep(0.01)

    def finish(self):
        threading.excepthook = self._saved_hook
        self.handler.close()
        try:
            self.socket.close()
        except OSError:
            pass


def _reset(sock):
    """Close with a reset (RST), not a clean close (FIN): SO_LINGER on, with a zero timeout."""
    linger = struct.pack('HH' if sys.platform == 'win32' else 'ii', 1, 0)  # struct linger differs on Windows
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, linger)
    sock.close()


def test_a_clean_close_ends_both_threads():
    client = Client()
    try:
        assert len(client.threads()) == 2
        client.socket.close()
        assert client.wait_until_closed()
        assert client.thread_errors == [] and printed_exceptions == []
    finally:
        client.finish()


def test_a_command_then_a_close_with_unread_data_is_a_disconnect():
    # the case seen on the robot: the drafting state reaches a one-shot client, which never reads it, so its
    # close() becomes a reset (Linux and Windows both do this when unread data is waiting)
    client = Client(queued_on_connect=('set_draft_mode', {'active': True}))
    try:
        client.wait_for_incoming()
        protocol.send_command(client.socket, 'move_arm', {'angles': [90] * 6})
        client.wait_for_calls(1)
        client.socket.close()
        assert client.wait_until_closed()
        assert client.caller.calls == [('move_arm', {'angles': [90] * 6})]
        assert client.commands_noted == 1
        assert client.thread_errors == [] and printed_exceptions == []
    finally:
        client.finish()


def test_a_reset_while_waiting_for_a_command_is_a_disconnect():
    client = Client()
    try:
        _reset(client.socket)
        assert client.wait_until_closed()
        assert client.thread_errors == [] and printed_exceptions == []
    finally:
        client.finish()


def test_a_malformed_message_closes_the_connection():
    client = Client()
    try:
        protocol.send_message(client.socket, b'{"name": "move_arm", not json')
        assert client.wait_until_closed()
        assert client.caller.calls == []
        assert client.thread_errors == []
        assert len(printed_exceptions) == 1 and isinstance(printed_exceptions[0][1], ValueError)
    finally:
        client.finish()


def test_a_json_message_that_is_not_an_object_closes_the_connection():
    client = Client()
    try:
        protocol.send_message(client.socket, json.dumps(['move_arm']).encode('utf-8'))
        assert client.wait_until_closed()
        assert client.caller.calls == [] and client.thread_errors == []
    finally:
        client.finish()


def test_a_failing_command_keeps_the_connection():
    # an exception in the called function is the function's problem, not the channel's
    class FailingCaller(FakeCaller):
        def call_function(self, function_name, kwargs):
            super(FailingCaller, self).call_function(function_name, kwargs)
            raise RuntimeError('arm not answering')

    client = Client()
    try:
        client.handler.function_caller = FailingCaller()
        protocol.send_command(client.socket, 'move_arm', {})
        protocol.send_command(client.socket, 'move_arm', {})
        deadline = time.monotonic() + TIMEOUT
        while len(client.handler.function_caller.calls) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert len(client.handler.function_caller.calls) == 2
        assert client.handler.connection is not None and len(client.threads()) == 2
        assert client.thread_errors == []
    finally:
        client.finish()


def test_closing_from_the_server_side_wakes_the_receiver():
    # EthernetServer.stop(), or the sender after a failed send: the receiver, blocked in recv(), must end too
    client = Client()
    try:
        time.sleep(0.1)  # let the receiver block in recv()
        client.handler.close()
        assert client.wait_until_closed()
        assert client.thread_errors == [] and printed_exceptions == []
    finally:
        client.finish()


def test_a_send_after_the_client_reset_closes_the_connection():
    client = Client()
    try:
        _reset(client.socket)
        client.handler.enqueue_command('set_draft_mode', {'active': False})
        assert client.wait_until_closed()
        assert client.thread_errors == [] and printed_exceptions == []
    finally:
        client.finish()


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
