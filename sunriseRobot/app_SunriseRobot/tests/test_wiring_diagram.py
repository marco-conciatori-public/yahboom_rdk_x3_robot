#!/usr/bin/env python3
"""
Checks the robot wiring diagram (docs/maps/robot_wiring.html) for consistency and against the code:
- the data holds together: unique ids, parents and link ends that exist, links only between leaf boxes, every
  box placed, known layers, no "outside" box for a node that is not outside that view;
- GPIO links name the constants of global_constants.py and their pins match them;
- the Ethernet link lists exactly the TCP ports of robot_link.endpoints.
The layout itself (text that fits, overlaps) is checked by docs/maps/render_slides.py, which needs Chrome.
Runs on its own (python tests/test_wiring_diagram.py) or with pytest.
"""
import json
import re
import sys
from pathlib import Path

TESTS_FOLDER = Path(__file__).resolve().parent
APP_FOLDER = TESTS_FOLDER.parent
if str(APP_FOLDER) not in sys.path:
    sys.path.insert(0, str(APP_FOLDER))

import global_constants as gc  # noqa: E402
from robot_link import endpoints  # noqa: E402

PAGE = APP_FOLDER / 'docs' / 'maps' / 'robot_wiring.html'


def load():
    html = PAGE.read_text(encoding='utf-8')
    return json.loads(re.search(r'<script type="application/json" id="wiring">(.*?)</script>', html, re.DOTALL).group(1))


def test_structure():
    data = load()
    problems = []
    ids = [node['id'] for node in data['nodes']]
    nodes = {node['id']: node for node in data['nodes']}
    layers = {layer['id'] for layer in data['layers']}
    if len(ids) != len(set(ids)):
        problems.append(f'duplicate node ids: {sorted({i for i in ids if ids.count(i) > 1})}')
    roots = [node['id'] for node in data['nodes'] if not node.get('parent')]
    if len(roots) != 1:
        problems.append(f'there must be one root node, found {roots}')
    parents = {node.get('parent') for node in data['nodes']}
    for node in data['nodes']:
        parent = node.get('parent')
        if parent and parent not in nodes:
            problems.append(f'{node["id"]}: parent {parent} does not exist')
        if parent and len(node.get('box', [])) != 4:
            problems.append(f'{node["id"]}: needs a box [x, y, width, height]')
        seen = set()
        walker = node
        while walker.get('parent') in nodes:  # a cycle would never reach the root
            if walker['id'] in seen:
                problems.append(f'{node["id"]}: parent cycle')
                break
            seen.add(walker['id'])
            walker = nodes[walker['parent']]
    for link in data['links']:
        name = f'{link["from"]} -> {link["to"]}'
        for end in (link['from'], link['to']):
            if end not in nodes:
                problems.append(f'{name}: {end} does not exist')
            elif end in parents:
                problems.append(f'{name}: {end} has parts inside, link one of them instead')
        if link['layer'] not in layers:
            problems.append(f'{name}: unknown layer {link["layer"]}')

    def path(node_id):
        out = []
        while node_id:
            out.insert(0, node_id)
            node_id = nodes[node_id].get('parent')
        return out

    # an "outside" box must be for a node that is really outside that view
    for node in data['nodes']:
        for outside in node.get('outside', {}):
            if outside not in nodes:
                problems.append(f'{node["id"]}: outside box for unknown node {outside}')
            elif node['id'] in path(outside):
                problems.append(f'{node["id"]}: {outside} is inside this view, not outside')
    assert not problems, '\n'.join(problems)


def test_gpio_pins_match_global_constants():
    problems = []
    gpio_links = [link for link in load()['links'] if link['layer'] == 'gpio']
    for link in gpio_links:
        if not link.get('constants'):
            problems.append(f'{link["from"]} -> {link["to"]}: a GPIO link names its constants in global_constants.py')
        for constant in link.get('constants', []):
            pin = getattr(gc, constant, None)
            if pin is None:
                problems.append(f'{constant} is not in global_constants.py')
            elif pin not in link.get('pins', []):
                problems.append(f'{link["from"]} -> {link["to"]}: {constant} is pin {pin}, the diagram says {link.get("pins")}')
            elif str(pin) not in re.findall(r'\d+', link['label']):
                problems.append(f'{link["from"]} -> {link["to"]}: label "{link["label"]}" does not show pin {pin}')
    named = {constant for link in gpio_links for constant in link.get('constants', [])}
    for constant in ('BLUE_CABLE_01', 'RED_CABLE_02', 'GREEN_CABLE_01', 'RED_CABLE_01', 'HEADLIGHT_PIN'):
        if constant not in named:
            problems.append(f'{constant} (global_constants.py) is not on any GPIO link of the diagram')
    assert not problems, '\n'.join(problems)


def test_ethernet_ports_match_robot_link():
    # the ports of the wired link: one with a host of its own elsewhere (JETSON_APP_PORT, on the Jetson itself,
    # JETSON_APP_HOST) never goes through the cable
    ports = sorted(value for name, value in vars(endpoints).items() if name.endswith('_PORT') and
                   getattr(endpoints, name[:-len('PORT')] + 'HOST', endpoints.ROBOT_HOST) == endpoints.ROBOT_HOST)
    links = [link for link in load()['links'] if 'ports' in link]
    assert len(links) == 1, 'one link (the Ethernet cable) lists the TCP ports'
    assert sorted(links[0]['ports']) == ports, f'diagram {sorted(links[0]["ports"])}, robot_link {ports}'
    for port in ports:
        assert str(port) in links[0]['info'], f'port {port} is missing from the Ethernet link text'


if __name__ == '__main__':
    failed = 0
    for test in (test_structure, test_gpio_pins_match_global_constants, test_ethernet_ports_match_robot_link):
        try:
            test()
            print(f'PASS {test.__name__}')
        except AssertionError as error:
            failed += 1
            print(f'FAIL {test.__name__}\n{error}')
    sys.exit(1 if failed else 0)
