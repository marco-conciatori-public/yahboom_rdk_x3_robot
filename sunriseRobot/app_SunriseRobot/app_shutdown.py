#!/usr/bin/env python3
# coding=utf-8
"""
Clean stop of the main app on SIGTERM (systemctl stop / restart, reboot) and SIGINT (Ctrl+C in the legacy terminal
launch).

Python's default for SIGTERM is to die at once: no finally blocks, no atexit functions, no __del__, so the hardware
kept whatever it was last told (the OLED went on showing the last mode and battery level after the app had gone).
Instead, the handler installed here runs the cleanups registered with register(), newest first (like atexit), and
then exits.

Each cleanup runs on its own: one that fails is reported and the others still run. The process then exits with
os._exit(0): the worker threads are not daemonic, so a normal exit would wait for them forever (and systemd would
SIGKILL the app after TimeoutStopSec). atexit functions therefore do not run on this path: whatever must run at
the end goes here.
"""
import os
import signal
import threading
import traceback
import subprocess

_cleanups = []
_lock = threading.Lock()
_stopping = threading.Event()
# how the handler leaves the process; the tests replace it
_exit = os._exit


def register(name: str, callback) -> None:
    """Run callback() when the app is stopped by a signal. Callable from any thread."""
    with _lock:
        _cleanups.append((name, callback))


def is_stopping() -> bool:
    return _stopping.is_set()


def system_is_going_down() -> bool:
    """True while the whole system shuts down or reboots (not for a stop / restart of the app alone)."""
    try:
        # prints "stopping" (and exits non-zero) once poweroff / reboot has begun
        completed = subprocess.run(['systemctl', 'is-system-running'], stdout=subprocess.PIPE,
                                   stderr=subprocess.DEVNULL, timeout=3, universal_newlines=True)
    except (OSError, subprocess.SubprocessError):
        return False
    return completed.stdout.strip() == 'stopping'


def run_cleanups() -> None:
    with _lock:
        cleanups = list(reversed(_cleanups))
    for name, callback in cleanups:
        try:
            callback()
            print(f'\t{name}: done', flush=True)
        except Exception:
            print(f'\t{name}: cleanup failed:\n{traceback.format_exc()}', flush=True)


def _handle_signal(signum, frame) -> None:
    # a second signal while the cleanups run (e.g. Ctrl+C pressed twice) must not start them again
    if _stopping.is_set():
        return
    _stopping.set()
    print(f'{signal.Signals(signum).name} received: stopping the robot app...', flush=True)
    run_cleanups()
    print('Robot app stopped.', flush=True)
    _exit(0)


def install(signals=(signal.SIGTERM, signal.SIGINT)) -> None:
    """Install the handler. Must be called from the main thread (a Python rule for signal handlers)."""
    for signum in signals:
        signal.signal(signum, _handle_signal)
