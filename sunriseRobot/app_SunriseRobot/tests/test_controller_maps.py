"""
Keeps the controller maps (docs/maps/*.html) in step with the code.

The maps hold free text for people, so they are not generated from the code. Instead every label that
describes a controller input names the input and what it does, in the code's own terms, e.g.
    "inputs": {"button_east": ["head.toggle_headlight"]}
and this test checks those against the real layouts of controllers/bindings.py, run on the fake robot of
test_controller_bindings.py. It fails when a binding changes and the map does not, or the other way round,
and says which label to fix. It also checks that every text exists in every language, that the images exist
and that the GPIO pins drawn on the wiring map match global_constants.py.

What an action looks like ("signature"): the robot calls an input makes, probed with a press and release
(buttons) or a push both ways (axes), e.g. "head.set_movement speed_y". A button whose long press does
something else gets a second entry "long: <calls>". Feedback calls (LED, beep) are left out.

Run it with
    python -m pytest tests/test_controller_maps.py
or run this file directly (IDE Run button), which also prints every signature (handy when editing a map).
"""

import json
import re
import sys
from pathlib import Path

TESTS_FOLDER = Path(__file__).resolve().parent
APP_FOLDER = TESTS_FOLDER.parent
for folder in (APP_FOLDER, TESTS_FOLDER):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import global_constants as gc  # noqa: E402
import test_controller_bindings as tcb  # noqa: E402  (installs its stubs, then imports the controller code)

MAPS_FOLDER = APP_FOLDER / 'docs' / 'maps'
LANGUAGES = ('en', 'it')

# mode names used in the maps -> modes of test_controller_bindings.Rig
MODES = {'wheels': 'W', 'arm_fk': 'FK', 'arm_ik': 'IK', 'vision': 'AV'}
ALL_MODES = tuple(MODES)

AXES = ('stick_left_x', 'stick_left_y', 'stick_right_x', 'stick_right_y', 'dpad_x', 'dpad_y')
GAMEPAD_INPUTS = tuple(sorted(name for name in tcb.bindings.inputs.ALL_INPUTS if 'robot' not in name))
ROBOT_BUTTON_INPUTS = ('button_robot_blue', 'button_robot_red')
FEEDBACK_CALLS = ('led.', 'body.set_beep')


# ----------------------------------------------------------------------------------------------------------
# what the code does
# ----------------------------------------------------------------------------------------------------------

def _describe(calls) -> list:
    """Turns logged calls into short readable strings, without feedback calls and repeats."""
    described = []
    for name, args, kwargs in calls:
        if name.startswith(FEEDBACK_CALLS):
            continue
        parts = [name]
        parts += [arg for arg in args if isinstance(arg, str)]
        for key, value in kwargs:
            if key == 'value':
                continue
            if isinstance(value, float):
                parts.append(key)
            elif isinstance(value, (int, str)) and not isinstance(value, bool):
                parts.append(f'{key}={value}')
            elif isinstance(value, (list, tuple)) and all(isinstance(item, str) for item in value):
                parts.append(f'{key}={",".join(value)}')
        text = ' '.join(parts)
        if text not in described:
            described.append(text)
    return described


def signature(source: str, mode: str, input_name: str) -> list:
    """What `input_name` does on controller `source` in map mode `mode`; [] when it does nothing."""
    def fresh():
        rig = tcb.Rig(MODES[mode])
        return rig, rig.controller(source)

    if input_name in AXES:
        rig, controller = fresh()
        for value in (0.8, 0.0, -0.8, 0.0):
            tcb.send(controller, input_name, value)
        return _describe(rig.take_log())

    rig, controller = fresh()
    tcb.send(controller, input_name, True)
    tcb.send(controller, input_name, False)
    short = _describe(rig.take_log())

    rig, controller = fresh()
    tcb.send(controller, input_name, True)
    rig.clock.advance(tcb.HOLD_TIME)
    tcb.send(controller, input_name, False)
    long = _describe(rig.take_log())
    if long and long != short:
        return short + ['long: ' + ' + '.join(long)]
    return short


def code_table(source: str, inputs) -> dict:
    """{(mode, input): signature} for every input that does something."""
    table = {}
    for mode in ALL_MODES:
        for input_name in inputs:
            found = signature(source, mode, input_name)
            if found:
                table[(mode, input_name)] = found
    return table


# ----------------------------------------------------------------------------------------------------------
# what the maps say
# ----------------------------------------------------------------------------------------------------------

def load_map(file_name: str) -> dict:
    html = (MAPS_FOLDER / file_name).read_text(encoding='utf-8')
    match = re.search(r'<script type="application/json" id="map">(.*?)</script>', html, re.DOTALL)
    assert match, f'{file_name}: no <script type="application/json" id="map"> block'
    return json.loads(match.group(1))


def map_files():
    # the map pages (slides); robot_wiring.html is another format, checked by test_wiring_diagram.py
    return sorted(path.name for path in MAPS_FOLDER.glob('*.html') if 'id="map"' in path.read_text(encoding='utf-8'))


def map_table(data: dict, controller: str, file_name: str):
    """{(mode, input): (signature, where)} from the slides that cover `controller`; fails on contradictions."""
    table = {}
    problems = []
    for slide in data['slides']:
        covers = slide.get('covers')
        if not covers or covers['controller'] != controller:
            continue
        for label in slide.get('labels', []):
            for input_name, said in label.get('inputs', {}).items():
                for mode in covers['modes']:
                    where = f'{file_name}, slide "{slide["id"]}", label "{label["text"]["en"][:40]}"'
                    key = (mode, input_name)
                    if key in table and table[key][0] != said:
                        problems.append(f'{mode} {input_name}: {where} says {said}, {table[key][1]} says '
                                        f'{table[key][0]}')
                    table[key] = (said, where)
    assert not problems, '\n' + '\n'.join(problems)
    return table


def compare(code: dict, documented: dict, controller: str) -> list:
    problems = []
    for key in sorted(set(code) | set(documented)):
        mode, input_name = key
        if key not in documented:
            problems.append(f'{controller} {mode} {input_name}: the code does {code[key]}, no map label says so')
        elif key not in code:
            problems.append(f'{controller} {mode} {input_name}: {documented[key][1]} says {documented[key][0]}, '
                            f'the code does nothing')
        elif code[key] != documented[key][0]:
            problems.append(f'{controller} {mode} {input_name}: {documented[key][1]} says {documented[key][0]}, '
                            f'the code does {code[key]}')
    return problems


# ----------------------------------------------------------------------------------------------------------
# tests
# ----------------------------------------------------------------------------------------------------------

def test_ps2_map_matches_the_bindings():
    problems = compare(code_table('ps2', GAMEPAD_INPUTS),
                       map_table(load_map('ps2_controller_map.html'), 'ps2', 'ps2_controller_map.html'), 'ps2')
    assert not problems, '\n' + '\n'.join(problems)


def test_robot_buttons_map_matches_the_bindings():
    problems = compare(code_table('robot_buttons', ROBOT_BUTTON_INPUTS),
                       map_table(load_map('robot_buttons_map.html'), 'robot_buttons', 'robot_buttons_map.html'),
                       'robot_buttons')
    assert not problems, '\n' + '\n'.join(problems)


def _quest_driver_inputs() -> set:
    driver = tcb.meta_quest_3_controller
    return set(driver.BUTTONS.values()) | set(driver.TRIGGERS_AS_BUTTONS.values()) | set(driver.STICKS.values())


def test_vr_map_draws_every_quest_input():
    data = load_map('vr_controller_map.html')
    drawn = {input_name for slide in data['slides'] for label in slide.get('labels', [])
             for input_name in label.get('maps_to', [])}
    driver = _quest_driver_inputs()
    assert drawn == driver, f'drawn but not produced by the Quest driver: {sorted(drawn - driver)}; ' \
                            f'produced but not drawn: {sorted(driver - drawn)}'


def test_vr_map_lists_every_difference_from_the_ps2_controller():
    driver = _quest_driver_inputs()
    ps2 = code_table('ps2', sorted(driver))
    quest = code_table('quest', sorted(driver))
    differences = {key for key in set(ps2) | set(quest) if ps2.get(key) != quest.get(key)}
    listed = set()
    for slide in load_map('vr_controller_map.html')['slides']:
        for item in slide.get('items', []):
            for group in item.get('differs', []):
                listed |= {(mode, input_name) for mode in group['modes'] for input_name in group['inputs']}
    assert listed == differences, f'listed but not different: {sorted(listed - differences)}; ' \
                                  f'different but not listed: {sorted(differences - listed)}'


def test_gpio_pins_match_the_constants():
    problems = []
    for file_name in map_files():
        for slide in load_map(file_name)['slides']:
            for label in slide.get('labels', []):
                for constant, pin in label.get('gpio', {}).items():
                    if getattr(gc, constant, None) != pin:
                        problems.append(f'{file_name}, {constant}: the map says pin {pin}, global_constants.py '
                                        f'says {getattr(gc, constant, "nothing")}')
    assert not problems, '\n' + '\n'.join(problems)


def _texts(node, path=''):
    """Every {"en": ..., "it": ...} text object in a map, with where it is."""
    if isinstance(node, dict):
        if 'en' in node and all(isinstance(value, str) for value in node.values()):
            yield path, node
            return
        for key, value in node.items():
            yield from _texts(value, f'{path}.{key}')
    elif isinstance(node, list):
        for index, value in enumerate(node):
            yield from _texts(value, f'{path}[{index}]')


def test_every_text_has_every_language_and_every_image_exists():
    problems = []
    for file_name in map_files():
        data = load_map(file_name)
        for path, text in _texts(data):
            missing = [language for language in LANGUAGES if not text.get(language, '').strip()]
            if missing:
                problems.append(f'{file_name}{path}: no text for {missing}')
        for slide in data['slides']:
            for image in slide.get('images', []):
                if not (MAPS_FOLDER / image['src']).is_file():
                    problems.append(f'{file_name}, slide "{slide["id"]}": missing image {image["src"]}')
    assert map_files(), 'no maps found'
    assert not problems, '\n' + '\n'.join(problems)


if __name__ == '__main__':
    for source, inputs in (('ps2', GAMEPAD_INPUTS), ('quest', sorted(_quest_driver_inputs())),
                           ('robot_buttons', ROBOT_BUTTON_INPUTS)):
        print(f'== {source}')
        for (mode, input_name), found in sorted(code_table(source, inputs).items()):
            print(f'  {mode:7} {input_name:20} {json.dumps(found)}')
    tests = [value for name, value in dict(globals()).items() if name.startswith('test_')]
    failed = 0
    for test in tests:
        try:
            test()
            print(f'PASS {test.__name__}')
        except AssertionError as error:
            failed += 1
            print(f'FAIL {test.__name__}: {error}')
    sys.exit(1 if failed else 0)
