/*
 * Renders a map page: the JSON in <script type="application/json" id="map"> becomes one 960 x 540 SVG "slide"
 * per entry of "slides", in the language picked in the header (EN / IT). Format: see README.md.
 */
(function () {
  'use strict';

  const SVG = 'http://www.w3.org/2000/svg';
  const XHTML = 'http://www.w3.org/1999/xhtml';
  const WIDTH = 960;
  const HEIGHT = 540;
  const LANGUAGES = ['en', 'it'];
  const COLORS = {
    red: '#FF0000', blue: '#00B0F0', green: '#47D45A', yellow: '#FFC000', black: '#000000', gray: '#595959',
    navy: '#2E5C9A', pink: '#CC66CC', lightgreen: '#A9DE8F', darkgreen: '#00B050', white: '#FFFFFF',
    oledyellow: '#EBE600', wireblue: '#0070C0', wiregreen: '#04B819', orange: '#E46C0A',
  };
  // the other pages, for the links in the header
  const PAGES = [
    ['ps2_controller_map.html', {en: 'PS2 controller', it: 'Controller PS2'}],
    ['vr_controller_map.html', {en: 'VR controllers', it: 'Controller VR'}],
    ['robot_buttons_map.html', {en: 'Robot buttons', it: 'Pulsanti del robot'}],
    ['gpio_pin_connections.html', {en: 'GPIO wiring', it: 'Collegamenti GPIO'}],
    ['robot_wiring.html', {en: 'Robot wiring', it: 'Cablaggio del robot (EN)'}],
  ];
  const UI = {
    language: {en: 'Language', it: 'Lingua'},
    overflow: {en: 'text does not fit its box', it: 'il testo non entra nel riquadro'},
    offSlide: {en: 'box goes past the edge of the slide', it: 'il riquadro esce dalla slide'},
  };

  const data = JSON.parse(document.getElementById('map').textContent);
  let language = pickLanguage();

  function pickLanguage() {
    const fromUrl = new URLSearchParams(location.search).get('lang');
    if (LANGUAGES.includes(fromUrl)) return fromUrl;
    try {
      const stored = localStorage.getItem('robot-maps-language');
      if (LANGUAGES.includes(stored)) return stored;
    } catch (error) { /* file:// pages may have no storage */ }
    return 'en';
  }

  function t(text) {
    if (typeof text === 'string') return text;
    return text[language] || text.en;
  }

  function color(name) {
    return COLORS[name] || name || COLORS.black;
  }

  function el(namespace, tag, attributes, parent) {
    const node = document.createElementNS(namespace, tag);
    for (const [key, value] of Object.entries(attributes || {})) node.setAttribute(key, value);
    if (parent) parent.appendChild(node);
    return node;
  }

  function escapeHtml(text) {
    return text.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
  }

  // **bold**, one paragraph per line, lines starting with "- " become a bullet list
  function markup(text) {
    let html = '';
    let inList = false;
    for (const raw of text.split('\n')) {
      const line = escapeHtml(raw).replace(/\*\*(.+?)\*\*/g, '<b>$1</b>');
      if (line.startsWith('- ')) {
        if (!inList) html += '<ul>';
        inList = true;
        html += `<li>${line.slice(2)}</li>`;
      } else {
        if (inList) html += '</ul>';
        inList = false;
        html += `<p>${line}</p>`;
      }
    }
    if (inList) html += '</ul>';
    return html;
  }

  // one arrowhead marker per colour; markerUnits="strokeWidth" scales it with the line
  function marker(defs, name) {
    const id = `arrow-${name.replace(/[^a-z0-9]/gi, '')}`;
    if (!defs.querySelector(`#${id}`)) {
      const node = el(SVG, 'marker', {
        id, viewBox: '0 0 10 10', refX: '7', refY: '5', markerWidth: '3.2', markerHeight: '3.2',
        markerUnits: 'strokeWidth', orient: 'auto-start-reverse',
      }, defs);
      el(SVG, 'path', {d: 'M0,0 L10,5 L0,10 z', fill: color(name)}, node);
    }
    return `url(#${id})`;
  }

  // a line or polyline; arrows: "end" (default), "both", "start" or "none"
  function drawLine(svg, defs, points, options) {
    const width = options.width || 1.5;
    const attributes = {
      points: points.map((point) => point.join(',')).join(' '),
      fill: 'none', stroke: color(options.color), 'stroke-width': width, 'stroke-linejoin': 'round',
    };
    if (options.dotted) {
      attributes['stroke-dasharray'] = `0 ${2 * width}`;
      attributes['stroke-linecap'] = 'round';
    }
    const arrows = options.arrows || 'end';
    if (arrows === 'end' || arrows === 'both') attributes['marker-end'] = marker(defs, options.color);
    if (arrows === 'start' || arrows === 'both') attributes['marker-start'] = marker(defs, options.color);
    return el(SVG, 'polyline', attributes, svg);
  }

  // where the segment from the centre of box to target leaves the box
  function edgePoint(box, target) {
    const [x, y, w, h] = box;
    const cx = x + w / 2;
    const cy = y + h / 2;
    const dx = target[0] - cx;
    const dy = target[1] - cy;
    if (dx === 0 && dy === 0) return [cx, cy];
    const scale = Math.min(dx ? (w / 2) / Math.abs(dx) : Infinity, dy ? (h / 2) / Math.abs(dy) : Infinity);
    return [cx + dx * scale, cy + dy * scale];
  }

  function htmlBox(svg, x, y, w, h, className, html, style) {
    const object = el(SVG, 'foreignObject', {x, y, width: w, height: h || HEIGHT}, svg);
    const div = el(XHTML, 'div', {class: className}, object);
    div.innerHTML = html;
    if (style) Object.assign(div.style, style);
    return {object, div};
  }

  // the box goes in boxLayer, its lines in lineLayer (under every box, so no line crosses a text)
  function drawLabel(boxLayer, lineLayer, defs, label, problems) {
    const options = {color: label.color, width: label.lineWidth};
    for (const path of label.paths || []) {
      drawLine(lineLayer, defs, path, Object.assign({}, options, {arrows: label.arrows}));
    }
    if (!label.box) return;  // lines only (e.g. a wire)
    let [x, y, w, h] = label.box;
    const {object, div} = htmlBox(boxLayer, x, y, w, null, 'label', markup(t(label.text)), {
      borderColor: color(label.color),
      fontSize: `${label.size || 16}px`,
      textAlign: label.align || 'left',
      background: label.fill ? color(label.fill) : 'white',
    });
    if (label.border === false) div.style.borderWidth = '0';
    if (label.fill === 'none') div.style.background = 'transparent';
    if (label.vertical) {
      // text running bottom to top, in a box of the given size
      div.classList.add('vertical');
    } else {
      // the height is what the text needs (at least h); anchor "bottom": box[1] is the bottom edge
      h = Math.max(h || 0, div.offsetHeight);
      if (label.anchor === 'bottom') y -= h;
    }
    object.setAttribute('y', y);
    object.setAttribute('height', h);
    div.style.height = `${h}px`;
    const box = [x, y, w, h];
    if (div.scrollWidth > div.clientWidth + 1 || div.scrollHeight > div.clientHeight + 1) {
      problems.push(`${t(label.text).slice(0, 40)}...: ${t(UI.overflow)}`);
      div.classList.add('overflow');
    }
    if (x < 0 || y < 0 || x + w > WIDTH || y + h > HEIGHT) {
      problems.push(`${t(label.text).slice(0, 40)}...: ${t(UI.offSlide)}`);
      div.classList.add('overflow');
    }
    for (const target of label.to || []) {
      drawLine(lineLayer, defs, [label.from || edgePoint(box, target), target], options);
    }
  }

  function drawShape(svg, defs, shape) {
    if (shape.rect) {
      const [x, y, w, h] = shape.rect;
      el(SVG, 'rect', {
        x, y, width: w, height: h, fill: shape.fill ? color(shape.fill) : 'none',
        stroke: shape.color ? color(shape.color) : 'none', 'stroke-width': shape.width || 3,
      }, svg);
    } else {
      drawLine(svg, defs, shape.line, Object.assign({arrows: 'none'}, shape));
    }
  }

  function drawItems(svg, items) {
    const html = items.map((item) => `<div class="item">${markup(t(item.text))}</div>`).join('');
    htmlBox(svg, 40, 62, WIDTH - 80, HEIGHT - 72, 'items', html);
  }

  function drawSlide(container, slide, number, problems) {
    const section = el(XHTML, 'section', {class: 'slide', id: slide.id}, container);
    const svg = el(SVG, 'svg', {viewBox: `0 0 ${WIDTH} ${HEIGHT}`, role: 'img'}, section);
    el(SVG, 'title', {}, svg).textContent = t(slide.title);
    const defs = el(SVG, 'defs', {}, svg);
    el(SVG, 'rect', {width: WIDTH, height: HEIGHT, fill: 'white'}, svg);
    for (const image of slide.images || []) {
      el(SVG, 'image', {
        href: image.src, x: image.x, y: image.y, width: image.w, height: image.h, preserveAspectRatio: 'none',
      }, svg);
    }
    // title: [x, width, align], by default left-aligned at 120, clear of the boxes in the corners;
    // "titleBox": null leaves it out of the slide (it still names the slide in the header)
    if (slide.titleBox !== null) {
      const [titleX, titleWidth, titleAlign] = slide.titleBox || [120, 600, 'left'];
      const {div} = htmlBox(svg, titleX, 4, titleWidth, 44, 'slide-title', escapeHtml(t(slide.title)),
        {textAlign: titleAlign});
      if (div.scrollWidth > div.clientWidth + 1) {
        problems.push(`${t(slide.title)}: ${t(UI.overflow)}`);
        div.classList.add('overflow');
      }
    }
    // layers, bottom to top: images, shapes, lines, boxes, then shapes marked "over"
    for (const shape of (slide.shapes || []).filter((s) => !s.over)) drawShape(svg, defs, shape);
    if (slide.items) drawItems(svg, slide.items);
    const lineLayer = el(SVG, 'g', {class: 'lines'}, svg);
    const boxLayer = el(SVG, 'g', {class: 'boxes'}, svg);
    for (const label of slide.labels || []) drawLabel(boxLayer, lineLayer, defs, label, problems);
    for (const shape of (slide.shapes || []).filter((s) => s.over)) drawShape(svg, defs, shape);
    el(XHTML, 'div', {class: 'slide-number'}, section).textContent = `${number}`;
  }

  function drawHeader(container) {
    const header = el(XHTML, 'header', {}, container);
    el(XHTML, 'h1', {}, header).textContent = t(data.title);
    const pages = el(XHTML, 'nav', {class: 'pages'}, header);
    const here = location.pathname.split('/').pop();
    for (const [file, name] of PAGES) {
      const link = el(XHTML, 'a', {href: file + (language === 'en' ? '' : `?lang=${language}`)}, pages);
      link.textContent = t(name);
      if (file === here) link.classList.add('current');
    }
    const languages = el(XHTML, 'div', {class: 'languages', 'aria-label': t(UI.language)}, header);
    for (const code of LANGUAGES) {
      const button = el(XHTML, 'button', {type: 'button'}, languages);
      button.textContent = code.toUpperCase();
      if (code === language) button.classList.add('current');
      button.addEventListener('click', () => setLanguage(code));
    }
    const slides = el(XHTML, 'nav', {class: 'slides'}, header);
    data.slides.forEach((slide, index) => {
      el(XHTML, 'a', {href: `#${slide.id}`}, slides).textContent = `${index + 1}. ${t(slide.title)}`;
    });
  }

  function setLanguage(code) {
    language = code;
    try { localStorage.setItem('robot-maps-language', code); } catch (error) { /* no storage */ }
    const url = new URL(location.href);
    if (code === 'en') url.searchParams.delete('lang'); else url.searchParams.set('lang', code);
    history.replaceState(null, '', url);
    render();
  }

  function render() {
    document.documentElement.lang = language;
    document.title = t(data.title);
    const main = document.getElementById('maps') || el(XHTML, 'main', {id: 'maps'}, document.body);
    main.replaceChildren();
    // ?slide=<id>: that slide alone, edge to edge (for screenshots: a 960 x 540 window)
    const only = new URLSearchParams(location.search).get('slide');
    document.body.classList.toggle('single', Boolean(only));
    if (!only) drawHeader(main);
    const problems = [];
    data.slides.forEach((slide, index) => {
      if (!only || slide.id === only) drawSlide(main, slide, index + 1, problems);
    });
    // read by the screenshot check: boxes whose text overflows
    document.body.dataset.problems = problems.join(' | ');
    for (const problem of problems) console.warn(problem);
  }

  // measure text only once the bundled font is loaded (it loads only when asked for), or the boxes get the
  // fallback font's size; render anyway if it cannot load
  const fontsLoaded = document.fonts
    ? Promise.all(['400 16px "Maps Sans"', '700 16px "Maps Sans"'].map((font) => document.fonts.load(font)))
    : Promise.resolve();
  fontsLoaded.catch(() => null).then(render);
}());
