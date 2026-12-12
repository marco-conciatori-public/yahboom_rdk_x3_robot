/*
 * Interactive wiring diagram of the robot: draws the JSON in <script id="wiring"> (format: README.md).
 * One view per node that has children: its children as boxes, every link between them, and the links that leave
 * the view drawn to grey "outside" boxes (the node on the other side, at the level where the two paths meet).
 * Click a box with children to go inside, a box or a line for its details; layers switch link kinds on and off.
 * A node with an `image` is drawn as that picture with a caption under it; a view can have a `backdrop` picture
 * (a board) with its parts as small labels pointing at its connectors (`pointer`).
 * ?render (used by render_slides.py) draws only the picture (data.canvas, e.g. 1440 x 810) and reports layout
 * problems in body[data-problems].
 * ?embed (the website's setup page, in an iframe) leaves out the title, the links to the other pages and the intro,
 * opens a part's page in a new tab, changes views without history steps (so the site's Back button still leaves the
 * site's page), and posts its height to the parent ({frameHeight}) so the frame can fit it without a scroll bar.
 */
(() => {
  'use strict';

  const SVG = 'http://www.w3.org/2000/svg';
  const XHTML = 'http://www.w3.org/1999/xhtml';
  const GAP = 16; // between parallel lines of different layers
  const CAPTION = 22; // height of a picture's caption (one line), more with `sub`
  const CAPTION_SUB = 38;

  const data = JSON.parse(document.getElementById('wiring').textContent);
  const [W, H] = data.canvas || [960, 540];
  const nodes = new Map(data.nodes.map((node) => [node.id, node]));
  const layers = new Map(data.layers.map((layer) => [layer.id, layer]));
  const root = data.nodes.find((node) => !node.parent);
  const params = new URLSearchParams(location.search);
  const renderMode = params.has('render');
  const embedMode = !renderMode && params.has('embed');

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
      selected: hash.get('sel') || null,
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

  // selecting a part only restyles the view in place (no redraw), and updates the URL without a history step
  function select(id) {
    state = {...state, selected: id};
    history.replaceState(null, '', `#${hashOf(state)}`);
    applySelection();
  }

  let state = readState();
  let drawn = null; // the view on screen: {model, visibleEdges, boxes: id -> element, edges: [{edge, g}]}

  // ---------- what one view shows ----------
  function viewModel(view) {
    const container = nodes.get(view);
    const items = new Map();
    for (const node of childrenOf(view)) items.set(node.id, {id: node.id, node, box: node.box, ghost: false});
    const edges = new Map();
    const problems = [];

    const addEdge = (a, b, link) => {
      const key = [a, b].sort().join('|') + '|' + link.layer;
      if (!edges.has(key)) edges.set(key, {a, b, layer: link.layer, links: [], fromSide: new Map()});
      edges.get(key).links.push(link);
      edges.get(key).fromSide.set(link, a); // a is always the side of link.from
    };

    for (const link of data.links) {
      const a = childUnder(view, link.from);
      const b = childUnder(view, link.to);
      if (a && b) {
        if (a !== b) addEdge(a, b, link);
        continue;
      }
      if (!a && !b) continue;
      const outside = a ? link.to : link.from;
      const ghostId = childUnder(commonAncestor(view, outside), outside);
      if (!ghostId) continue;
      const key = 'ghost:' + ghostId;
      if (!items.has(key)) {
        const box = (container.outside || {})[ghostId];
        if (!box) problems.push(`no "outside" box for ${ghostId}`);
        items.set(key, {id: key, node: nodes.get(ghostId), box, ghost: true, ends: new Set()});
      }
      items.get(key).ends.add(outside);
      if (a) addEdge(a, key, link);
      else addEdge(key, b, link);
    }

    // outside boxes without a position are stacked on the right, so the problem is visible but not fatal
    let stack = 60;
    for (const item of items.values()) {
      if (!item.box) {
        item.box = [W - 190, stack, 180, 44];
        stack += 48;
      }
    }
    return {container, items, edges: [...edges.values()], problems};
  }

  // ---------- geometry ----------
  const centre = (b) => [b[0] + b[2] / 2, b[1] + b[3] / 2];
  const captionSub = (item) => (item.ghost ? ghostText(item) : item.node.sub);
  const captionHeight = (item) => (captionSub(item) ? CAPTION_SUB : CAPTION);
  // the rectangle lines attach to: a picture without its caption, otherwise the whole box
  const anchorOf = (item) => {
    const [x, y, w, h] = item.box;
    return item.node.image ? [x, y, w, h - captionHeight(item)] : item.box;
  };

  // where the segment from `inside` (a point in box b) towards `toward` crosses the border of b
  function exitPoint(b, inside, toward) {
    const [x, y] = inside;
    const dx = toward[0] - x;
    const dy = toward[1] - y;
    let t = 1;
    if (dx > 0) t = Math.min(t, (b[0] + b[2] - x) / dx);
    if (dx < 0) t = Math.min(t, (b[0] - x) / dx);
    if (dy > 0) t = Math.min(t, (b[1] + b[3] - y) / dy);
    if (dy < 0) t = Math.min(t, (b[1] - y) / dy);
    return [x + dx * Math.max(t, 0), y + dy * Math.max(t, 0)];
  }

  function edgePoints(edge, model, offset) {
    const boxA = anchorOf(model.items.get(edge.a));
    const boxB = anchorOf(model.items.get(edge.b));
    // a route is written from the link's `from` side; flip it when this edge runs the other way
    let route = [];
    for (const link of edge.links) {
      const r = (link.route || {})[state.view];
      if (r) {
        route = edge.fromSide.get(link) === edge.a ? r : [...r].reverse();
        break;
      }
    }
    const ca = centre(boxA);
    const cb = centre(boxB);
    const first = route[0] || cb;
    const last = route[route.length - 1] || ca;
    // shift parallel lines sideways, perpendicular to the first / last segment taken in the a -> b direction at
    // both ends (taken from each end, the two shifts point opposite ways and the lines cross in the middle)
    const shift = (p, from, to, b) => {
      const len = Math.hypot(to[0] - from[0], to[1] - from[1]) || 1;
      const limit = Math.min(b[2], b[3]) / 2 - 4;
      const o = Math.max(-limit, Math.min(limit, offset));
      return [p[0] - ((to[1] - from[1]) / len) * o, p[1] + ((to[0] - from[0]) / len) * o];
    };
    const startInside = shift(ca, ca, first, boxA);
    const endInside = shift(cb, last, cb, boxB);
    const mid = route.map((p, i) => {
      const prev = i === 0 ? ca : route[i - 1];
      const next = i === route.length - 1 ? cb : route[i + 1];
      const len = Math.hypot(next[0] - prev[0], next[1] - prev[1]) || 1;
      return [p[0] - ((next[1] - prev[1]) / len) * offset, p[1] + ((next[0] - prev[0]) / len) * offset];
    });
    const start = leave(model.items.get(edge.a), boxA, startInside, mid[0] || endInside);
    const end = leave(model.items.get(edge.b), boxB, endInside, mid[mid.length - 1] || startInside);
    return [start, ...mid, end];
  }

  // a line leaving a picture downwards starts under its caption, so it does not cross the name
  function leave(item, anchor, inside, toward) {
    const point = exitPoint(anchor, inside, toward);
    if (item.node.image && Math.abs(point[1] - (anchor[1] + anchor[3])) < 0.5) return exitPoint(item.box, inside, toward);
    return point;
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
  const edgeLabel = (edge) => {
    const labels = [...new Set(edge.links.map((link) => link.label))];
    const text = labels.length === 1 ? labels[0] : `${layers.get(edge.layer).label} ×${edge.links.length}`;
    return text + (edge.links.some((link) => link.unverified) ? ' ?' : '');
  };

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
    layerBar = el(XHTML, 'div', {class: 'layer-bar', role: 'group', 'aria-label': 'Layers'}, header);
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

  // show a node where it is a box: in its parent's view, selected
  function reveal(id) {
    if (nodes.get(id).parent === state.view) select(id);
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

  function drawLayerBar() {
    layerBar.textContent = '';
    for (const layer of data.layers) {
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
    figure.textContent = '';
    const problems = [...model.problems];
    const svg = el(SVG, 'svg', {viewBox: `0 0 ${W} ${H}`, role: 'img', class: drawn && drawn.model.container === model.container ? '' : 'view'}, figure);
    el(SVG, 'title', {}, svg).textContent = model.container.label;
    const defs = el(SVG, 'defs', {}, svg);
    const pattern = el(SVG, 'pattern', {id: 'ghost-hatch', width: 8, height: 8, patternUnits: 'userSpaceOnUse', patternTransform: 'rotate(45)'}, defs);
    el(SVG, 'rect', {width: 8, height: 8, fill: '#f1f3f5'}, pattern);
    el(SVG, 'line', {x1: 0, y1: 0, x2: 0, y2: 8, stroke: '#e3e6ea', 'stroke-width': 3}, pattern);
    el(SVG, 'rect', {width: W, height: H, fill: 'white', class: 'background'}, svg);

    const title = el(SVG, 'text', {x: 20, y: 32, class: 'view-title'}, svg);
    title.textContent = model.container.title || model.container.label;
    const backdrop = model.container.backdrop;
    if (backdrop) {
      const [bx, by, bw, bh] = backdrop.box;
      el(SVG, 'image', {href: backdrop.src, x: bx, y: by, width: bw, height: bh, preserveAspectRatio: 'xMidYMid meet', class: 'backdrop'}, svg);
    }

    // which items and edges are shown
    const visibleEdges = model.edges.filter((edge) => layerOn(edge.layer));
    const shown = new Set([...model.items.values()].filter((item) => !item.ghost).map((item) => item.id));
    for (const edge of visibleEdges) {
      shown.add(edge.a);
      shown.add(edge.b);
    }
    drawn = {model, visibleEdges, boxes: new Map(), edges: []};

    // parallel lines: edges between the same two boxes get side offsets
    const pairs = new Map();
    for (const edge of visibleEdges) {
      const key = [edge.a, edge.b].sort().join('|');
      if (!pairs.has(key)) pairs.set(key, []);
      pairs.get(key).push(edge);
    }
    const order = data.layers.map((layer) => layer.id);
    for (const group of pairs.values()) {
      group.sort((x, y) => order.indexOf(x.layer) - order.indexOf(y.layer));
      group.forEach((edge, i) => {
        // keep the sign stable whichever way round the pair was stored
        const sign = edge.a < edge.b ? 1 : -1;
        edge.offset = sign * (i - (group.length - 1) / 2) * GAP;
        edge.labelT = (i + 1) / (group.length + 1); // spread the labels of parallel lines along them
      });
    }

    // parts of a backdrop picture point at their place on it, like the manuals' interface pages
    const pointerLayer = el(SVG, 'g', {class: 'pointers'}, svg);
    for (const item of model.items.values()) {
      if (item.ghost || !item.node.pointer) continue;
      const target = item.node.pointer;
      const from = exitPoint(anchorOf(item), centre(anchorOf(item)), target);
      el(SVG, 'line', {x1: from[0], y1: from[1], x2: target[0], y2: target[1]}, pointerLayer);
      el(SVG, 'circle', {cx: target[0], cy: target[1], r: 3.5}, pointerLayer);
    }
    const lineLayer = el(SVG, 'g', {class: 'lines'}, svg);
    const boxLayer = el(SVG, 'g', {class: 'boxes'}, svg);
    const labelLayer = el(SVG, 'g', {class: 'edge-labels'}, svg);
    const labelBoxes = [];

    for (const edge of visibleEdges) {
      const layer = layers.get(edge.layer);
      const points = edgePoints(edge, model, edge.offset);
      const dashed = edge.links.some((link) => link.unverified);
      const g = el(SVG, 'g', {class: 'edge', tabindex: renderMode ? null : 0}, lineLayer);
      drawn.edges.push({edge, g});
      const d = points.map((p) => p.map((v) => v.toFixed(1)).join(',')).join(' ');
      el(SVG, 'polyline', {points: d, class: 'hit'}, g);
      el(SVG, 'polyline', {points: d, fill: 'none', stroke: layer.color, 'stroke-width': 2.4,
        'stroke-dasharray': dashed ? '7 5' : null, 'stroke-linejoin': 'round', class: 'line'}, g);
      if (!renderMode) {
        const open = () => showEdge(edge, model);
        g.addEventListener('click', (event) => {
          event.stopPropagation();
          open();
        });
        g.addEventListener('keydown', (event) => {
          if (event.key === 'Enter') open();
        });
      }

      // label on the longest segment, or where the link says
      let at = null;
      for (const link of edge.links) {
        if ((link.labelAt || {})[state.view]) at = link.labelAt[state.view];
      }
      if (!at) {
        let best = 0;
        for (let i = 1; i < points.length; i += 1) {
          const [p, q] = [points[i - 1], points[i]];
          const len = Math.hypot(q[0] - p[0], q[1] - p[1]);
          if (len > best) {
            best = len;
            // measured from the same end for every line of a pair, so the spread labels do not meet
            const t = edge.a < edge.b ? edge.labelT : 1 - edge.labelT;
            at = [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t];
          }
        }
      }
      const text = el(SVG, 'text', {x: at[0], y: at[1] + 4, class: 'edge-label', fill: layer.text || layer.color}, labelLayer);
      drawn.edges.push({edge, g: text});
      text.textContent = edgeLabel(edge);
      labelBoxes.push({text, edge});
    }

    for (const item of model.items.values()) {
      if (!shown.has(item.id)) continue;
      drawBox(boxLayer, item, problems);
    }

    drawLegend(svg, visibleEdges, problems);

    // layout checks (after layout, so sizes are real)
    const rects = [...model.items.values()].filter((item) => shown.has(item.id)).map((item) => ({id: item.id, b: item.box}));
    const overlap = (p, q) => p[0] < q[0] + q[2] && q[0] < p[0] + p[2] && p[1] < q[1] + q[3] && q[1] < p[1] + p[3];
    rects.forEach((r, i) => {
      const [x, y, w, h] = r.b;
      if (x < 0 || y < 44 || x + w > W || y + h > H - 30) problems.push(`${r.id} outside the drawing area`);
      for (const other of rects.slice(i + 1)) if (overlap(r.b, other.b)) problems.push(`${r.id} overlaps ${other.id}`);
    });
    labelBoxes.forEach(({text, edge}, i) => {
      const bb = text.getBBox();
      const b = [bb.x, bb.y, bb.width, bb.height];
      for (const r of rects) {
        if (overlap(b, r.b)) problems.push(`label "${text.textContent}" covers ${r.id}`);
      }
      for (const other of labelBoxes.slice(i + 1)) {
        const ob = other.text.getBBox();
        if (overlap(b, [ob.x, ob.y, ob.width, ob.height])) problems.push(`labels "${text.textContent}" and "${other.text.textContent}" overlap`);
      }
      if (b[0] < 0 || b[0] + b[2] > W) problems.push(`label "${text.textContent}" off the drawing`);
      void edge;
    });
    document.body.dataset.problems = problems.join('; ');

    if (!renderMode) {
      svg.addEventListener('click', () => {
        if (state.selected) select(null);
      });
    }
    applySelection();
  }

  // the selected part is highlighted, what it is not connected to fades
  function applySelection() {
    if (!drawn) return;
    const {model, visibleEdges} = drawn;
    const key = state.selected && model.items.has(state.selected) ? state.selected : null;
    const touches = (edge) => !key || edge.a === key || edge.b === key;
    for (const {edge, g} of drawn.edges) g.classList.toggle('dim', !touches(edge));
    for (const [id, g] of drawn.boxes) {
      const connected = !key || key === id || visibleEdges.some((edge) => touches(edge) && (edge.a === id || edge.b === id));
      g.classList.toggle('selected', key === id);
      g.classList.toggle('dim', !connected);
    }
    showView(model);
  }

  function drawBox(parent, item, problems) {
    const node = item.node;
    const container = !item.ghost && isContainer(node.id);
    const classes = ['box', `kind-${node.kind || 'device'}`];
    if (item.ghost) classes.push('ghost');
    if (container) classes.push('container');
    if (node.unverified) classes.push('unverified');
    if (node.image) classes.push('picture');
    const g = el(SVG, 'g', {class: classes.join(' '), tabindex: renderMode ? null : 0}, parent);
    drawn.boxes.set(item.id, g);
    if (node.image) {
      drawPicture(g, item, container, problems);
    } else {
      drawTextBox(g, item, container, problems);
    }
    if (renderMode) return;
    const activate = () => {
      if (item.ghost) reveal(node.id);
      else if (container) goTo(node.id);
      else select(state.selected === item.id ? null : item.id);
    };
    g.addEventListener('click', (event) => {
      event.stopPropagation();
      activate();
    });
    g.addEventListener('keydown', (event) => {
      if (event.key === 'Enter') activate();
    });
    // a part you can only select shows its details when clicked; one you go into (or to) also on pointing
    if (item.ghost || container) {
      g.addEventListener('mouseenter', () => {
        if (!state.selected) showNode(item);
      });
      g.addEventListener('mouseleave', () => {
        if (!state.selected) showView(drawn.model);
      });
    }
  }

  function ghostText(item) {
    const ends = [...item.ends].filter((id) => id !== item.node.id);
    if (ends.length === 0) return '';
    return ends.length <= 2 ? '→ ' + ends.map((id) => nodes.get(id).label).join(', ') : `→ ${ends.length} parts inside`;
  }

  function drawPicture(g, item, container, problems) {
    const node = item.node;
    const [x, y, w, h] = item.box;
    const capH = captionHeight(item);
    el(SVG, 'rect', {x: x - 6, y: y - 6, width: w + 12, height: h + 12, rx: 12, class: 'frame'}, g);
    el(SVG, 'image', {href: node.image, x, y, width: w, height: h - capH, preserveAspectRatio: 'xMidYMid meet', class: 'art'}, g);
    const fo = el(SVG, 'foreignObject', {x: x - 20, y: y + h - capH, width: w + 40, height: capH}, g);
    const div = el(XHTML, 'div', {class: 'caption'}, fo);
    el(XHTML, 'b', {}, div).textContent = node.label + (node.unverified ? ' ?' : '');
    const sub = captionSub(item);
    if (sub) el(XHTML, 'span', {}, div).textContent = sub;
    if (container) {
      const badge = el(SVG, 'g', {class: 'open-badge'}, g);
      el(SVG, 'rect', {x: x + w - 52, y: y - 2, width: 56, height: 22, rx: 11}, badge);
      el(SVG, 'text', {x: x + w - 24, y: y + 13}, badge).textContent = 'open ›';
    }
    if (div.scrollHeight > capH + 1 || div.scrollWidth > w + 41) problems.push(`caption of ${item.id} does not fit`);
  }

  function drawTextBox(g, item, container, problems) {
    const node = item.node;
    const [x, y, w, h] = item.box;
    if (container) el(SVG, 'rect', {x: x + 5, y: y + 5, width: w, height: h, rx: 7, class: 'stack'}, g);
    el(SVG, 'rect', {x, y, width: w, height: h, rx: 7, class: 'frame'}, g);
    const fo = el(SVG, 'foreignObject', {x, y, width: w, height: h}, g);
    const div = el(XHTML, 'div', {class: 'box-text'}, fo);
    el(XHTML, 'b', {}, div).textContent = node.label + (node.unverified ? ' ?' : '');
    if (item.ghost) {
      const text = ghostText(item);
      if (text) el(XHTML, 'span', {}, div).textContent = text;
    } else if (node.detail) {
      el(XHTML, 'span', {}, div).textContent = node.detail;
    }
    if (container) el(XHTML, 'em', {class: 'open'}, div).textContent = 'open ›';
    if (div.scrollHeight > h + 1 || div.scrollWidth > w + 1) problems.push(`text of ${item.id} does not fit`);
  }

  function drawLegend(svg, visibleEdges, problems) {
    const present = data.layers.filter((layer) => visibleEdges.some((edge) => edge.layer === layer.id));
    const g = el(SVG, 'g', {class: 'legend'}, svg);
    let x = 20;
    const y = H - 14;
    for (const layer of present) {
      el(SVG, 'line', {x1: x, y1: y - 4, x2: x + 22, y2: y - 4, stroke: layer.color, 'stroke-width': 3}, g);
      const text = el(SVG, 'text', {x: x + 28, y}, g);
      text.textContent = layer.label;
      x += 28 + text.getComputedTextLength() + 18;
    }
    if (x > W) problems.push('the legend is wider than the drawing');
    // the key for dashed lines sits top right, where there is always room
    if (visibleEdges.some((edge) => edge.links.some((link) => link.unverified))) {
      const text = el(SVG, 'text', {x: W - 20, y: 30, 'text-anchor': 'end'}, g);
      text.textContent = 'dashed, ?: not confirmed';
      const left = W - 20 - text.getComputedTextLength() - 8;
      el(SVG, 'line', {x1: left - 22, y1: 26, x2: left, y2: 26, stroke: '#555', 'stroke-width': 2.4, 'stroke-dasharray': '7 5'}, g);
    }
  }

  // ---------- details panel ----------
  function linkRow(list, link, from) {
    const other = link.from === from ? link.to : link.from;
    const layer = layers.get(link.layer);
    const li = el(XHTML, 'li', {}, list);
    const swatch = el(XHTML, 'span', {class: 'swatch'}, li);
    swatch.style.background = layer.color;
    if (from) {
      const a = el(XHTML, 'a', {href: '#'}, li);
      a.textContent = nodes.get(other).label;
      a.addEventListener('click', (event) => {
        event.preventDefault();
        reveal(other);
      });
      li.append(`: ${link.label}`);
    } else {
      li.append(`${nodes.get(link.from).label} ↔ ${nodes.get(link.to).label}: ${link.label}`);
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
    if (node.unverified) el(XHTML, 'p', {class: 'question'}, panel).textContent = 'Not confirmed: ' + node.unverified;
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
    const inside = new Set(data.nodes.filter((n) => pathOf(n.id).includes(node.id)).map((n) => n.id));
    const links = data.links.filter((link) => inside.has(link.from) !== inside.has(link.to));
    if (links.length) {
      el(XHTML, 'h3', {}, panel).textContent = isContainer(node.id) ? 'Connections leaving it' : 'Connections';
      const list = el(XHTML, 'ul', {class: 'links'}, panel);
      for (const link of links) linkRow(list, link, inside.has(link.from) ? link.from : link.to);
    }
    if (item.ghost) el(XHTML, 'p', {class: 'hint'}, panel).textContent = 'Outside this view: click it to go there.';
    else if (isContainer(node.id)) el(XHTML, 'p', {class: 'hint'}, panel).textContent = 'Click it to see inside.';
  }

  function showEdge(edge, model) {
    panel.textContent = '';
    const layer = layers.get(edge.layer);
    el(XHTML, 'h2', {}, panel).textContent = `${layer.label}: ${model.items.get(edge.a).node.label} ↔ ${model.items.get(edge.b).node.label}`;
    const list = el(XHTML, 'ul', {class: 'links'}, panel);
    for (const link of edge.links) linkRow(list, link, null);
  }

  function showView(model) {
    if (renderMode || !panel) return;
    if (state.selected && model.items.has(state.selected)) {
      showNode(model.items.get(state.selected));
      return;
    }
    panel.textContent = '';
    nodeText(model.container);
    el(XHTML, 'p', {class: 'hint'}, panel).textContent = 'Click a part or a line for its details, a part marked "open" '
      + 'to go inside. Grey parts are outside this view: click one to go there.';
  }

  function drawQuestions() {
    questions.textContent = '';
    const open = [
      ...data.nodes.filter((node) => node.unverified || node.question).map((node) => ({node, text: node.unverified || node.question})),
      ...data.links.filter((link) => link.unverified || link.question)
        .map((link) => ({node: nodes.get(link.to), text: link.unverified || link.question, link})),
    ];
    if (!open.length) return;
    el(XHTML, 'h2', {}, questions).textContent = `Not confirmed yet (${open.length})`;
    const list = el(XHTML, 'ul', {}, questions);
    for (const entry of open) {
      const li = el(XHTML, 'li', {}, list);
      const a = el(XHTML, 'a', {href: '#'}, li);
      a.textContent = entry.link ? `${nodes.get(entry.link.from).label} → ${nodes.get(entry.link.to).label}` : entry.node.label;
      a.addEventListener('click', (event) => {
        event.preventDefault();
        reveal(entry.node.id);
        window.scrollTo({top: 0, behavior: 'smooth'});
      });
      li.append(': ' + entry.text);
    }
  }

  function draw() {
    const model = viewModel(state.view);
    if (!renderMode) {
      drawCrumbs();
      drawLayerBar();
      document.title = `${model.container.label} - ${data.title}`;
    }
    drawFigure(model);
    showView(model);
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
