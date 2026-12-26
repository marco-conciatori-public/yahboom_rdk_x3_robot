/*
 * Interactive wiring diagram of the robot: draws the JSON in <script id="wiring"> (format: README.md).
 * One view per node that has parts inside: the parts as pictures, and a cable for every link, along the path the
 * data gives it. A part with `connectors` (the two computers) has its cables end on the connector they are plugged
 * into. A part with parts inside is a group (small pictures of what is in it): click it to go there. What a view's
 * parts are wired to outside it is a small grey label: click it to go there too.
 * A click on a part or a cable shows its details and fades the rest; the buttons switch kinds of wiring on and off.
 * ?render (used by render_slides.py) draws only the picture (data.canvas, e.g. 1440 x 810) and reports layout
 * problems in body[data-problems] (see `checkLayout`).
 * ?embed (the website's setup page, in an iframe) leaves out the title, the links to the other pages and the intro,
 * opens a part's page in a new tab, changes views without history steps (so the site's Back button still leaves the
 * site's page), and posts its height to the parent ({frameHeight}) so the frame can fit it without a scroll bar.
 */
(() => {
  'use strict';

  const SVG = 'http://www.w3.org/2000/svg';
  const XHTML = 'http://www.w3.org/1999/xhtml';
  const CAPTION = 22; // height of a picture's caption (one line), more with `sub`
  const CAPTION_SUB = 38;
  const CORNER = 12; // radius of a cable's bends
  // the 40-pin header (kind "header"): its box is 256 wide, a row every PIN_ROW units, odd pins on the left
  const PIN_ROW = 34;
  const PIN_TOP = 22; // from the box's top to the middle of the first row
  const PIN_LABEL = 76; // width of a pin's function label

  const data = JSON.parse(document.getElementById('wiring').textContent);
  const [W, H] = data.canvas;
  const nodes = new Map(data.nodes.map((node) => [node.id, node]));
  const layers = new Map(data.layers.map((layer) => [layer.id, layer]));
  const root = data.nodes.find((node) => !node.parent);
  const params = new URLSearchParams(location.search);
  const renderMode = params.has('render');
  const embedMode = !renderMode && params.has('embed');

  // a link's end is a node, or one of its connectors: "rdk_board:usb3"
  const nodeOf = (end) => end.split(':')[0];
  const connectorOf = (end) => (nodes.get(nodeOf(end)).connectors || {})[end.split(':')[1]];
  const endName = (end) => {
    const connector = connectorOf(end);
    return nodes.get(nodeOf(end)).label + (connector ? ` (${connector.label})` : '');
  };
  const linkKey = (link) => `${link.from}>${link.to}/${link.layer}`;

  // ---------- tree helpers ----------
  const childrenOf = (id) => data.nodes.filter((node) => node.parent === id);
  const isContainer = (id) => data.nodes.some((node) => node.parent === id);
  const pathOf = (id) => {
    const out = [];
    for (let node = nodes.get(id); node; node = nodes.get(node.parent)) out.unshift(node.id);
    return out; // root ... id
  };
  // the child of `view` that contains `id` (or is it); null when `id` is not inside `view`
  const childUnder = (view, id) => {
    let node = nodes.get(id);
    while (node && node.parent !== view) node = nodes.get(node.parent);
    return node ? node.id : null;
  };
  const commonAncestor = (a, b) => {
    const pa = pathOf(a);
    const pb = pathOf(b);
    let i = 0;
    while (i < pa.length && i < pb.length && pa[i] === pb[i]) i += 1;
    return pa[i - 1];
  };
  const place = (id) => pathOf(id).slice(1, -1).map((p) => nodes.get(p).label).join(' › ');

  // ---------- state, kept in the URL hash so links and the back button work ----------
  function readState() {
    const hash = new URLSearchParams(location.hash.slice(1));
    const view = hash.get('view') || params.get('view') || root.id;
    const off = new Set((hash.get('off') || params.get('off') || '').split(',').filter(Boolean));
    return {
      view: nodes.has(view) && isContainer(view) ? view : root.id,
      off,
      selected: hash.get('sel') || null, // a node id, or a cable's linkKey
    };
  }

  function hashOf(next) {
    const hash = new URLSearchParams();
    if (next.view !== root.id) hash.set('view', next.view);
    if (next.off.size) hash.set('off', [...next.off].join(','));
    if (next.selected) hash.set('sel', next.selected);
    return hash.toString();
  }

  function writeState(next) {
    const text = hashOf(next);
    if (embedMode) {
      // in a frame, a hash step would also be a step of the site's history
      state = next;
      history.replaceState(null, '', `#${text}`);
      draw();
    } else if (text !== location.hash.slice(1)) location.hash = text;
    else draw();
  }

  // selecting only restyles the view in place (no redraw), and updates the URL without a history step
  function select(id) {
    state = {...state, selected: id};
    history.replaceState(null, '', `#${hashOf(state)}`);
    applySelection();
  }

  let state = readState();
  let drawn = null; // the view on screen: {model, boxes: id -> element, cables: [{cable, elements}]}

  // ---------- what one view shows ----------
  // items: the view's parts, and the outside ones as labels (key "out:<id>"); cables: the links with an end in it
  function viewModel(view) {
    const container = nodes.get(view);
    const items = new Map();
    for (const node of childrenOf(view)) items.set(node.id, {id: node.id, node, box: node.box});
    const cables = [];
    const problems = [];

    const itemFor = (end, otherEnd) => {
      const inside = childUnder(view, nodeOf(end));
      if (inside) return inside;
      if (!childUnder(view, nodeOf(otherEnd))) return null;
      const id = childUnder(commonAncestor(view, nodeOf(end)), nodeOf(end));
      const key = 'out:' + id;
      if (!items.has(key)) {
        const at = (container.outside || {})[id];
        if (!at) problems.push(`no "outside" place for ${id}`);
        const [x, y, w] = at || [W - 200, 60, 180];
        items.set(key, {id: key, node: nodes.get(id), box: [x, y, w, 30], outside: true});
      }
      return key;
    };

    for (const link of data.links) {
      const a = itemFor(link.from, link.to);
      const b = itemFor(link.to, link.from);
      if (!a || !b || a === b) continue;
      cables.push({link, key: linkKey(link), a, b, lines: cableLines(link, view, items.get(a), items.get(b), problems)});
    }
    return {container, items, cables, problems};
  }

  // ---------- geometry ----------
  const captionHeight = (node) => (node.sub ? CAPTION_SUB : CAPTION);
  // where a part's picture is drawn: its box without the caption
  function pictureBox(node) {
    const [x, y, w, h] = node.box;
    return [x, y, w, h - captionHeight(node)];
  }

  function connectorPoint(end, item) {
    const connector = connectorOf(end);
    if (!connector || item.outside || nodeOf(end) !== item.id) return null;
    const [x, y, w, h] = pictureBox(item.node);
    return [x + connector.at[0] * w, y + connector.at[1] * h];
  }

  const pinRow = (header, pin) => header.box[1] + PIN_TOP + Math.floor((pin - 1) / 2) * PIN_ROW;
  const pinLabelX = (header, pin) => (pin % 2 ? header.box[0] : header.box[0] + header.box[2] - PIN_LABEL);

  // from the last point of a wire to its pin; a pin of the far column is reached between two rows
  function toPin(header, pin, last) {
    const y = pinRow(header, pin);
    const middle = header.box[0] + header.box[2] / 2;
    const side = pin % 2 ? header.box[0] : header.box[0] + header.box[2];
    if ((last[0] < middle) === Boolean(pin % 2)) return last[1] === y ? [[side, y]] : [[last[0], y], [side, y]];
    const x = pinLabelX(header, pin) + PIN_LABEL / 2;
    return [[last[0], y + PIN_ROW / 2], [x, y + PIN_ROW / 2], [x, y + 11]];
  }

  // the lines of a link in a view: [{points, color}], one, or one per wire on the 40-pin header
  function cableLines(link, view, itemA, itemB, problems) {
    const color = layers.get(link.layer).color;
    if (link.wires && itemA.node.kind === 'header') {
      return link.wires.map((wire) => {
        const last = wire.path[wire.path.length - 1];
        return {points: [...wire.path, ...toPin(itemA.node, wire.pin, last)], color: wire.color};
      });
    }
    const points = [...((link.path || {})[view] || [])];
    const start = connectorPoint(link.from, itemA);
    const end = connectorPoint(link.to, itemB);
    if (start) points.unshift(start);
    if (end) points.push(end);
    if (points.length < 2) {
      problems.push(`no path for ${linkKey(link)}`);
      const centre = (b) => [b[0] + b[2] / 2, b[1] + b[3] / 2];
      return [{points: [centre(itemA.box), centre(itemB.box)], color}];
    }
    return [{points, color}];
  }

  // an SVG path with rounded bends
  function roundedPath(points) {
    const toward = (from, to) => {
      const len = Math.hypot(to[0] - from[0], to[1] - from[1]) || 1;
      const r = Math.min(CORNER, len / 2);
      return [from[0] + ((to[0] - from[0]) * r) / len, from[1] + ((to[1] - from[1]) * r) / len];
    };
    const text = (p) => p.map((v) => v.toFixed(1)).join(' ');
    let d = `M${text(points[0])}`;
    for (let i = 1; i < points.length - 1; i += 1) {
      d += `L${text(toward(points[i], points[i - 1]))}Q${text(points[i])} ${text(toward(points[i], points[i + 1]))}`;
    }
    return `${d}L${text(points[points.length - 1])}`;
  }

  // ---------- drawing helpers ----------
  function el(ns, name, attributes, parent) {
    const element = document.createElementNS(ns, name);
    for (const [key, value] of Object.entries(attributes || {})) {
      if (value !== undefined && value !== null) element.setAttribute(key, value);
    }
    if (parent) parent.appendChild(element);
    return element;
  }

  const layerOn = (id) => !state.off.has(id);

  // click or Enter
  function onActivate(element, action) {
    if (renderMode) return;
    element.addEventListener('click', (event) => {
      event.stopPropagation();
      action();
    });
    element.addEventListener('keydown', (event) => {
      if (event.key === 'Enter') action();
    });
  }

  // ---------- page skeleton ----------
  const main = document.getElementById('wiring-app');
  let header;
  let crumbs;
  let layerBar;
  let figure;
  let panel;
  let questions;

  function buildPage() {
    if (renderMode) {
      document.body.classList.add('render');
      figure = el(XHTML, 'div', {class: 'figure'}, main);
      figure.style.width = `${W}px`;
      figure.style.height = `${H}px`;
      return;
    }
    header = el(XHTML, 'header', {}, main);
    if (embedMode) {
      document.body.classList.add('embed');
    } else {
      el(XHTML, 'h1', {}, header).textContent = data.title;
      const pages = el(XHTML, 'nav', {class: 'pages'}, header);
      for (const [file, name] of data.pages || []) {
        const link = el(XHTML, 'a', {href: file}, pages);
        link.textContent = name;
        if (location.pathname.endsWith(file)) link.classList.add('current');
      }
      el(XHTML, 'p', {class: 'intro'}, header).textContent = data.intro;
    }
    el(XHTML, 'p', {class: 'small-screen'}, header).textContent = 'This diagram needs a big screen: open it on a computer, '
      + 'or widen the window.';
    crumbs = el(XHTML, 'nav', {class: 'crumbs', 'aria-label': 'Where you are'}, header);
    layerBar = el(XHTML, 'div', {class: 'layer-bar', role: 'group', 'aria-label': 'Kinds of wiring'}, header);
    const layout = el(XHTML, 'div', {class: 'layout'}, main);
    figure = el(XHTML, 'div', {class: 'figure'}, layout);
    panel = el(XHTML, 'aside', {class: 'panel', 'aria-live': 'polite'}, layout);
    questions = el(XHTML, 'section', {class: 'questions'}, main);

    window.addEventListener('hashchange', () => {
      state = readState();
      draw();
    });
    document.addEventListener('keydown', (event) => {
      if (event.key === 'Escape' && state.view !== root.id) goTo(nodes.get(state.view).parent);
    });
  }

  function goTo(view, selected) {
    writeState({view, off: state.off, selected: selected || null});
  }

  // show a node where it is drawn: in its parent's view, selected (a group: the view inside it)
  function reveal(id) {
    if (isContainer(id)) goTo(id);
    else if (nodes.get(id).parent === state.view) select(id);
    else goTo(nodes.get(id).parent, id);
  }

  function drawCrumbs() {
    crumbs.textContent = '';
    pathOf(state.view).forEach((id, i, all) => {
      if (i) el(XHTML, 'span', {class: 'sep'}, crumbs).textContent = '›';
      if (i === all.length - 1) {
        el(XHTML, 'strong', {}, crumbs).textContent = nodes.get(id).label;
      } else {
        const link = el(XHTML, 'a', {href: '#'}, crumbs);
        link.textContent = nodes.get(id).label;
        link.addEventListener('click', (event) => {
          event.preventDefault();
          goTo(id);
        });
      }
    });
    if (state.view !== root.id) {
      const up = el(XHTML, 'button', {type: 'button', class: 'up'}, crumbs);
      up.textContent = '↑ Up (Esc)';
      up.addEventListener('click', () => goTo(nodes.get(state.view).parent));
    }
  }

  // one button per kind of wiring the view has
  function drawLayerBar(model) {
    layerBar.textContent = '';
    const present = data.layers.filter((layer) => model.cables.some((cable) => cable.link.layer === layer.id));
    if (present.length < 2) return;
    for (const layer of present) {
      const button = el(XHTML, 'button', {type: 'button', class: 'layer', 'aria-pressed': String(layerOn(layer.id))}, layerBar);
      button.style.setProperty('--layer', layer.color);
      el(XHTML, 'span', {class: 'swatch'}, button);
      button.append(layer.label);
      button.addEventListener('click', () => {
        const off = new Set(state.off);
        if (off.has(layer.id)) off.delete(layer.id);
        else off.add(layer.id);
        writeState({view: state.view, off, selected: state.selected});
      });
    }
    for (const [text, off] of [['All', new Set()], ['Power only', new Set(data.layers.map((l) => l.id).filter((id) => id !== 'power'))],
      ['Data only', new Set(['power', 'drive'])]]) {
      const button = el(XHTML, 'button', {type: 'button', class: 'preset'}, layerBar);
      button.textContent = text;
      button.addEventListener('click', () => writeState({view: state.view, off, selected: state.selected}));
    }
  }

  // ---------- the picture ----------
  function drawFigure(model) {
    const {container} = model;
    const sameView = drawn && drawn.model.container === container;
    figure.textContent = '';
    const problems = [...model.problems];
    const svg = el(SVG, 'svg', {viewBox: `0 0 ${W} ${H}`, role: 'img', class: sameView ? '' : 'view'}, figure);
    el(SVG, 'title', {}, svg).textContent = container.label;
    el(SVG, 'rect', {width: W, height: H, fill: 'white', class: 'background'}, svg);
    el(SVG, 'text', {x: 20, y: 34, class: 'view-title'}, svg).textContent = container.title || container.label;
    if (container.note) el(SVG, 'text', {x: 20, y: 56, class: 'view-note'}, svg).textContent = container.note;
    drawDecor(svg, container);

    const boxLayer = el(SVG, 'g', {class: 'boxes'}, svg);
    const cableLayer = el(SVG, 'g', {class: 'cables'}, svg);
    const labelLayer = el(SVG, 'g', {class: 'cable-labels'}, svg);
    drawn = {model, boxes: new Map(), cables: []};
    const rects = {items: [], captions: [], labels: []}; // what is where, for checkLayout

    const cables = model.cables.filter((cable) => layerOn(cable.link.layer));
    const wired = new Set(cables.flatMap((cable) => [cable.a, cable.b]));
    for (const item of model.items.values()) {
      if (item.outside && !wired.has(item.id)) continue;
      drawItem(boxLayer, item, problems, rects);
    }
    for (const cable of cables) drawCable(cableLayer, labelLayer, cable, rects);
    if (container.legend !== false) drawLegend(svg, cables, problems);

    checkLayout(model, cables, rects, problems);
    document.body.dataset.problems = [...new Set(problems)].join('; ');
    if (!renderMode) {
      svg.addEventListener('click', () => {
        if (state.selected) select(null);
      });
    }
    applySelection();
  }

  // pictures that are not parts: the whole robot, where the header is on its board
  function drawDecor(svg, container) {
    const g = el(SVG, 'g', {class: 'decor'}, svg);
    if (container.frame) {
      const [x, y, w, h] = container.frame.box;
      el(SVG, 'rect', {x, y, width: w, height: h, rx: 16, class: 'robot-frame'}, g);
      el(SVG, 'text', {x: x + 18, y: y + 32, class: 'frame-title'}, g).textContent = container.frame.label;
    }
    for (const {src, box, caption, mark} of container.decor || []) {
      const [x, y, w, h] = box;
      el(SVG, 'image', {href: src, x, y, width: w, height: h, preserveAspectRatio: 'xMidYMid meet'}, g);
      if (mark) el(SVG, 'rect', {x: mark[0], y: mark[1], width: mark[2], height: mark[3], rx: 4, class: 'mark'}, g);
      if (caption) el(SVG, 'text', {x: x + w / 2, y: y + h + 18, class: 'decor-caption'}, g).textContent = caption;
    }
  }

  function drawItem(parent, item, problems, rects) {
    const {node} = item;
    const container = isContainer(node.id);
    const kind = item.outside ? 'outside' : container ? 'group' : node.kind || 'part';
    const g = el(SVG, 'g', {class: `box ${kind}`, tabindex: renderMode ? null : 0}, parent);
    drawn.boxes.set(item.id, g);
    rects.items.push({id: item.id, box: item.box});
    if (item.outside) drawOutside(g, item, problems);
    else if (container) drawGroup(g, node, problems);
    else if (node.kind === 'header') drawHeader(g, node);
    else drawPart(g, node, problems, rects);

    onActivate(g, () => {
      if (item.outside || container) reveal(node.id);
      else select(state.selected === item.id ? null : item.id);
    });
    // a part shows its details when clicked; one that a click goes into (or to) shows them on pointing
    if (!renderMode && (item.outside || container)) {
      g.addEventListener('mouseenter', () => {
        if (!state.selected) showNode(item);
      });
      g.addEventListener('mouseleave', () => {
        if (!state.selected) showView(drawn.model);
      });
    }
  }

  function drawPart(g, node, problems, rects) {
    const [x, y, w, h] = node.box;
    const [, , pw, ph] = pictureBox(node);
    el(SVG, 'rect', {x: x - 6, y: y - 6, width: w + 12, height: h + 12, rx: 12, class: 'frame'}, g);
    const flip = node.flip ? `translate(${2 * x + pw} 0) scale(-1 1)` : null; // the picture mirrored left to right
    el(SVG, 'image', {href: node.image, x, y, width: pw, height: ph, preserveAspectRatio: 'xMidYMid meet', transform: flip}, g);
    const cx = node.captionX || x + w / 2; // moved where cables leave the picture downwards
    const label = el(SVG, 'text', {x: cx, y: y + ph + 16, class: 'caption'}, g);
    label.textContent = node.label;
    let width = label.getComputedTextLength();
    if (node.sub) {
      const sub = el(SVG, 'text', {x: cx, y: y + ph + 32, class: 'caption-sub'}, g);
      sub.textContent = node.sub;
      width = Math.max(width, sub.getComputedTextLength());
    }
    rects.captions.push({id: node.id, box: [cx - width / 2, y + ph + 3, width, h - ph - 5]});
  }

  // a part with parts inside: small pictures of them in a frame
  function drawGroup(g, node, problems) {
    const [x, y, w, h] = node.box;
    el(SVG, 'rect', {x, y, width: w, height: h, rx: 12, class: 'frame'}, g);
    const title = el(SVG, 'text', {x: x + 14, y: y + 23, class: 'group-title'}, g);
    title.textContent = node.label;
    const badge = el(SVG, 'g', {class: 'open-badge'}, g);
    const rect = el(SVG, 'rect', {y: y + 7, height: 22, rx: 11}, badge);
    const text = el(SVG, 'text', {y: y + 22.5}, badge);
    text.textContent = node.open || 'open ›';
    const width = text.getComputedTextLength() + 20;
    rect.setAttribute('x', x + w - width - 8);
    rect.setAttribute('width', width);
    text.setAttribute('x', x + w - width / 2 - 8);
    if (title.getComputedTextLength() + width + 34 > w) problems.push(`title of ${node.id} does not fit`);
    for (const {src, box, label} of node.thumbs) {
      const [tx, ty, tw, th] = [x + box[0], y + box[1], box[2], box[3]];
      el(SVG, 'image', {href: src, x: tx, y: ty, width: tw, height: th, preserveAspectRatio: 'xMidYMid meet'}, g);
      if (label) el(SVG, 'text', {x: tx + tw / 2, y: ty + th + 15, class: 'thumb-label'}, g).textContent = label;
      if (box[0] < 0 || box[1] < 30 || box[0] + tw > w || box[1] + th + (label ? 18 : 0) > h) problems.push(`thumb ${src} leaves ${node.id}`);
    }
  }

  function drawOutside(g, item, problems) {
    const [x, y, w, h] = item.box;
    el(SVG, 'rect', {x, y, width: w, height: h, rx: h / 2, class: 'frame'}, g);
    const text = el(SVG, 'text', {x: x + w / 2, y: y + h / 2 + 4.5}, g);
    text.textContent = item.node.outsideLabel || item.node.label;
    if (text.getComputedTextLength() > w - 16) problems.push(`text of ${item.id} does not fit`);
  }

  const PIN_COLORS = [[/^GND$/, '#343a40'], [/^5 V$/, '#c92a2a'], [/^3\.3 V$/, '#d9730d'], [/^I2C/, '#2b8a3e'],
    [/^GPIO$/, '#9c36b5'], [/^PWM$/, '#5f3dc4'], [/./, '#868e96']];

  // the 40-pin header, every pin with its function; pins without a wire are faded
  function drawHeader(g, node) {
    const [x, y, w, h] = node.box;
    const wired = new Set(data.links.flatMap((link) => (link.wires || []).map((wire) => wire.pin)));
    el(SVG, 'rect', {x: x + 82, y, width: w - 164, height: h, rx: 8, class: 'strip'}, g);
    node.functions.forEach((name, i) => {
      const pin = i + 1;
      const cy = pinRow(node, pin);
      const cx = x + w / 2 + (pin % 2 ? -23 : 23);
      const lx = pinLabelX(node, pin);
      const row = el(SVG, 'g', {class: wired.has(pin) ? 'pin wired' : 'pin'}, g);
      el(SVG, 'rect', {x: cx - 14, y: cy - 13, width: 28, height: 26, rx: 4, class: 'pad'}, row);
      el(SVG, 'text', {x: cx, y: cy + 5, class: 'pin-number'}, row).textContent = pin;
      el(SVG, 'rect', {x: lx, y: cy - 11, width: PIN_LABEL, height: 22, rx: 4, fill: PIN_COLORS.find(([re]) => re.test(name))[1]}, row);
      el(SVG, 'text', {x: lx + PIN_LABEL / 2, y: cy + 4.5, class: 'pin-function'}, row).textContent = name;
    });
  }

  // each line on a white halo, so crossings read as one cable over the other, with a dot at both ends
  function drawCable(cableLayer, labelLayer, cable, rects) {
    const {link, lines} = cable;
    const g = el(SVG, 'g', {class: 'cable', tabindex: renderMode ? null : 0}, cableLayer);
    el(SVG, 'title', {}, g).textContent = `${endName(link.from)} ↔ ${endName(link.to)}: ${link.label}`;
    const elements = [g];
    for (const {points, color} of lines) {
      const d = roundedPath(points);
      el(SVG, 'path', {d, class: 'hit'}, g);
      el(SVG, 'path', {d, class: 'halo'}, g);
      el(SVG, 'path', {d, class: 'line', stroke: color, 'stroke-dasharray': link.unverified ? '7 6' : null}, g);
      for (const [cx, cy] of [points[0], points[points.length - 1]]) el(SVG, 'circle', {cx, cy, r: 4.5, fill: color}, g);
    }
    const act = () => select(state.selected === cable.key ? null : cable.key);
    onActivate(g, act);

    // the label: in the middle of the longest stretch, or where the link says; wires on the header need none
    const at = (link.labelAt || {})[state.view];
    if (!link.wires && at !== null) {
      const {points, color} = lines[0];
      let best = -1;
      let middle = at;
      for (let i = 1; !at && i < points.length; i += 1) {
        const [p, q] = [points[i - 1], points[i]];
        const len = Math.hypot(q[0] - p[0], q[1] - p[1]);
        if (len > best) {
          best = len;
          middle = [(p[0] + q[0]) / 2, (p[1] + q[1]) / 2];
        }
      }
      const pill = el(SVG, 'g', {class: 'cable-label'}, labelLayer);
      const rect = el(SVG, 'rect', {y: middle[1] - 10, height: 20, rx: 10, stroke: color}, pill);
      const text = el(SVG, 'text', {x: middle[0], y: middle[1] + 4.3}, pill);
      text.textContent = link.label + (link.unverified ? ' ?' : '');
      const width = text.getComputedTextLength() + 16;
      rect.setAttribute('x', middle[0] - width / 2);
      rect.setAttribute('width', width);
      rects.labels.push({id: cable.key, text: link.label, box: [middle[0] - width / 2, middle[1] - 10, width, 20]});
      onActivate(pill, act);
      elements.push(pill);
    }
    drawn.cables.push({cable, elements});
  }

  function drawLegend(svg, cables, problems) {
    const g = el(SVG, 'g', {class: 'legend'}, svg);
    let x = 20;
    const y = H - 12;
    for (const layer of data.layers) {
      if (!cables.some((cable) => cable.link.layer === layer.id)) continue;
      el(SVG, 'line', {x1: x, y1: y - 4, x2: x + 22, y2: y - 4, stroke: layer.color, 'stroke-width': 3}, g);
      const text = el(SVG, 'text', {x: x + 28, y}, g);
      text.textContent = layer.label;
      x += 28 + text.getComputedTextLength() + 18;
    }
    if (x > W) problems.push('the legend is wider than the drawing');
  }

  // ---------- layout checks: what makes a view unreadable or wrong is reported, render_slides.py fails on it ----------
  function checkLayout(model, cables, rects, problems) {
    const overlap = (p, q, m = 0) => p[0] < q[0] + q[2] - m && q[0] < p[0] + p[2] - m && p[1] < q[1] + q[3] - m && q[1] < p[1] + p[3] - m;
    const near = ([px, py], [x, y, w, h], m) => px >= x - m && px <= x + w + m && py >= y - m && py <= y + h + m;
    // a stretch of cable as a thin rectangle (the paths are horizontal and vertical stretches)
    const stretches = ({points}) => points.slice(1).map((q, i) => {
      const p = points[i];
      return [Math.min(p[0], q[0]) - 1.5, Math.min(p[1], q[1]) - 1.5, Math.abs(p[0] - q[0]) + 3, Math.abs(p[1] - q[1]) + 3];
    });
    const bottom = model.container.legend === false ? H : H - 26;

    rects.items.forEach(({id, box}, i) => {
      const [x, y, w, h] = box;
      if (x < 0 || y < 40 || x + w > W || y + h > bottom) problems.push(`${id} outside the drawing area`);
      for (const other of rects.items.slice(i + 1)) if (overlap(box, other.box)) problems.push(`${id} overlaps ${other.id}`);
    });
    const parts = cables.map((cable) => ({cable, stretches: cable.lines.map(stretches)}));
    for (const {cable, stretches: lines} of parts) {
      cable.lines.forEach(({points}, n) => {
        for (const [key, point] of [[cable.a, points[0]], [cable.b, points[points.length - 1]]]) {
          const at = cable.link.wires && key === cable.a ? points[points.length - 1] : cable.link.wires ? points[0] : point;
          if (!near(at, model.items.get(key).box, 8)) problems.push(`cable ${cable.key} does not reach ${key}`);
        }
        for (let i = 1; i < points.length; i += 1) {
          if (points[i][0] !== points[i - 1][0] && points[i][1] !== points[i - 1][1]
            && Math.min(Math.abs(points[i][0] - points[i - 1][0]), Math.abs(points[i][1] - points[i - 1][1])) > 1) {
            problems.push(`cable ${cable.key} has a slanted stretch`);
          }
        }
        for (const s of lines[n]) {
          for (const item of rects.items) {
            if (item.id !== cable.a && item.id !== cable.b && overlap(s, item.box, 2)) problems.push(`cable ${cable.key} crosses ${item.id}`);
          }
          for (const caption of rects.captions) if (overlap(s, caption.box, 2)) problems.push(`cable ${cable.key} crosses the name of ${caption.id}`);
        }
      });
    }
    // two cables on top of each other, side by side closer than their halos
    const all = parts.flatMap(({cable, stretches: lines}) => lines.flat().map((s) => ({key: cable.key, s})));
    all.forEach((p, i) => {
      for (const q of all.slice(i + 1)) {
        const flat = (r) => r[2] > r[3];
        if (p.key === q.key || flat(p.s) !== flat(q.s)) continue;
        const grown = [p.s[0] - 3, p.s[1] - 3, p.s[2] + 6, p.s[3] + 6];
        const shared = flat(p.s) ? Math.min(p.s[0] + p.s[2], q.s[0] + q.s[2]) - Math.max(p.s[0], q.s[0])
          : Math.min(p.s[1] + p.s[3], q.s[1] + q.s[3]) - Math.max(p.s[1], q.s[1]);
        if (shared > 12 && overlap(grown, q.s)) problems.push(`cables ${p.key} and ${q.key} run on top of each other`);
      }
    });
    rects.labels.forEach((label, i) => {
      const [x, , w] = label.box;
      if (x < 0 || x + w > W) problems.push(`label "${label.text}" off the drawing`);
      for (const other of rects.labels.slice(i + 1)) if (overlap(label.box, other.box)) problems.push(`labels "${label.text}" and "${other.text}" overlap`);
      for (const item of rects.items) if (overlap(label.box, item.box, 2)) problems.push(`label "${label.text}" covers ${item.id}`);
      for (const {key, s} of all) if (key !== label.id && overlap(label.box, s, 1)) problems.push(`label "${label.text}" covers cable ${key}`);
    });
  }

  // the selected part or cable stays, what it is not connected to fades
  function applySelection() {
    if (!drawn) return;
    const {model, boxes, cables} = drawn;
    const chosen = cables.find(({cable}) => cable.key === state.selected);
    const part = !chosen && boxes.has(state.selected) ? state.selected : null;
    const kept = (cable) => (chosen ? cable === chosen.cable : !part || cable.a === part || cable.b === part);
    const lit = new Set(cables.filter(({cable}) => kept(cable)).flatMap(({cable}) => [cable.a, cable.b]));
    for (const {cable, elements} of cables) {
      for (const element of elements) {
        element.classList.toggle('dim', !kept(cable));
        element.classList.toggle('selected', Boolean(chosen) && cable === chosen.cable);
      }
    }
    for (const [id, g] of boxes) {
      g.classList.toggle('selected', id === part);
      g.classList.toggle('dim', Boolean(chosen || part) && id !== part && !lit.has(id));
    }
    if (chosen) showCable(chosen.cable);
    else if (part) showNode(model.items.get(part));
    else showView(model);
  }

  // ---------- details panel ----------
  function linkRow(list, link, from) {
    const li = el(XHTML, 'li', {}, list);
    el(XHTML, 'span', {class: 'swatch'}, li).style.background = layers.get(link.layer).color;
    if (from) {
      const other = link.from === from ? link.to : link.from;
      const own = connectorOf(from);
      if (own) li.append(`${own.label} → `);
      const a = el(XHTML, 'a', {href: '#'}, li);
      a.textContent = endName(other);
      a.addEventListener('click', (event) => {
        event.preventDefault();
        reveal(nodeOf(other));
      });
      li.append(`: ${link.label}`);
    } else {
      li.append(`${endName(link.from)} ↔ ${endName(link.to)}: ${link.label}`);
    }
    if (link.info) el(XHTML, 'div', {class: 'info'}, li).textContent = link.info;
    if (link.unverified) el(XHTML, 'div', {class: 'question'}, li).textContent = 'Not confirmed: ' + link.unverified;
    if (link.question) el(XHTML, 'div', {class: 'question'}, li).textContent = 'To check: ' + link.question;
  }

  function nodeText(node) {
    el(XHTML, 'h2', {}, panel).textContent = node.label;
    const where = place(node.id);
    if (where) el(XHTML, 'p', {class: 'where'}, panel).textContent = where;
    if (node.detail) el(XHTML, 'p', {}, panel).textContent = node.detail;
    if (node.info) el(XHTML, 'p', {}, panel).textContent = node.info;
    if (node.question) el(XHTML, 'p', {class: 'question'}, panel).textContent = 'To check: ' + node.question;
    if (node.page) {
      const p = el(XHTML, 'p', {}, panel);
      const a = el(XHTML, 'a', embedMode ? {href: node.page[0], target: '_blank', rel: 'noopener'} : {href: node.page[0]}, p);
      a.textContent = node.page[1];
    }
  }

  function showNode(item) {
    if (renderMode || !panel) return;
    panel.textContent = '';
    const node = item.node;
    nodeText(node);
    const connectors = Object.values(node.connectors || {}).filter((connector) => connector.detail);
    if (connectors.length) {
      el(XHTML, 'h3', {}, panel).textContent = 'Connectors';
      const list = el(XHTML, 'ul', {class: 'links'}, panel);
      for (const connector of connectors) {
        const li = el(XHTML, 'li', {}, list);
        el(XHTML, 'b', {}, li).textContent = connector.label;
        li.append(`: ${connector.detail}`);
      }
    }
    const inside = new Set(data.nodes.filter((n) => pathOf(n.id).includes(node.id)).map((n) => n.id));
    const links = data.links.filter((link) => inside.has(nodeOf(link.from)) !== inside.has(nodeOf(link.to)));
    if (links.length) {
      el(XHTML, 'h3', {}, panel).textContent = isContainer(node.id) ? 'Connections leaving it' : 'Connections';
      const list = el(XHTML, 'ul', {class: 'links'}, panel);
      for (const link of links) linkRow(list, link, inside.has(nodeOf(link.from)) ? link.from : link.to);
    }
    if (item.outside) el(XHTML, 'p', {class: 'hint'}, panel).textContent = 'Outside this view: click it to go there.';
    else if (isContainer(node.id)) el(XHTML, 'p', {class: 'hint'}, panel).textContent = 'Click it to see inside.';
  }

  function showCable(cable) {
    if (renderMode || !panel) return;
    panel.textContent = '';
    const {link} = cable;
    el(XHTML, 'h2', {}, panel).textContent = `${layers.get(link.layer).label}: ${link.label}`;
    linkRow(el(XHTML, 'ul', {class: 'links'}, panel), link, null);
  }

  function showView(model) {
    if (renderMode || !panel) return;
    panel.textContent = '';
    nodeText(model.container);
    el(XHTML, 'p', {class: 'hint'}, panel).textContent = 'Click a part or a cable for its details, a part marked "open" '
      + 'to go inside. Grey labels are outside this view: click one to go there.';
  }

  function drawQuestions() {
    questions.textContent = '';
    const open = [
      ...data.nodes.filter((node) => node.question).map((node) => ({id: node.id, name: node.label, text: node.question})),
      ...data.links.filter((link) => link.unverified || link.question)
        .map((link) => ({id: nodeOf(link.to), name: `${endName(link.from)} → ${endName(link.to)}`, text: link.unverified || link.question})),
    ];
    if (!open.length) return;
    el(XHTML, 'h2', {}, questions).textContent = `Not confirmed yet (${open.length})`;
    const list = el(XHTML, 'ul', {}, questions);
    for (const entry of open) {
      const li = el(XHTML, 'li', {}, list);
      const a = el(XHTML, 'a', {href: '#'}, li);
      a.textContent = entry.name;
      a.addEventListener('click', (event) => {
        event.preventDefault();
        reveal(entry.id);
        window.scrollTo({top: 0, behavior: 'smooth'});
      });
      li.append(': ' + entry.text);
    }
  }

  function draw() {
    const model = viewModel(state.view);
    if (!renderMode) {
      drawCrumbs();
      drawLayerBar(model);
      document.title = `${model.container.label} - ${data.title}`;
    }
    drawFigure(model);
  }

  buildPage();
  if (embedMode && window.parent !== window && 'ResizeObserver' in window) {
    // only a height goes out, so any parent may read it
    new ResizeObserver(() => {
      window.parent.postMessage({frameHeight: Math.ceil(main.getBoundingClientRect().height)}, '*');
    }).observe(main);
  }
  const fontsLoaded = document.fonts
    ? Promise.all(['400 16px "Maps Sans"', '700 16px "Maps Sans"'].map((font) => document.fonts.load(font)))
    : Promise.resolve();
  fontsLoaded.catch(() => null).then(() => {
    draw();
    if (!renderMode) drawQuestions();
  });
})();
