#!/usr/bin/env python3
# coding=utf-8
"""
A failed I2C write of the internal lights is repeated, and never stops the caller.

Run with pytest, or directly. Light is built without its constructor, which opens the I2C bus.
"""
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

# the robot's libraries are replaced only while light.py is imported
_stubs = {name: types.ModuleType(name) for name in ('smbus', 'utils')}
_stubs['utils'].print_exception = lambda exception, message=None: None
_saved = {name: sys.modules.get(name) for name in _stubs}
sys.modules.update(_stubs)
try:
    from physical_accessories import light as light_module
finally:
    for _name, _module in _saved.items():
        if _module is None:
            sys.modules.pop(_name, None)
        else:
            sys.modules[_name] = _module
light_module.time = types.SimpleNamespace(sleep=lambda seconds: None)


class FakeBus(object):
    def __init__(self, failures):
        self.failures = failures
        self.attempts = 0

    def write_byte_data(self, address, register, value):
        self.attempts += 1
        if self.attempts <= self.failures:
            raise OSError(5, 'Input/output error')


def make_light(failures):
    light = light_module.Light.__new__(light_module.Light)
    light.bus = FakeBus(failures)
    light.verbose = 0
    light.current_state = 2
    return light


def test_a_failed_write_is_repeated():
    light = make_light(failures=2)
    light.stop()
    assert light.bus.attempts == 3
    assert light.current_state == 0


def test_a_broken_bus_does_not_raise():
    light = make_light(failures=1000)
    light.stop()
    light.next_light_effect()
    assert light.bus.attempts == 6
    assert light.current_state == 2  # the lights have not changed


if __name__ == '__main__':
    for _test in (test_a_failed_write_is_repeated, test_a_broken_bus_does_not_raise):
        _test()
        print(f'PASS {_test.__name__}')
