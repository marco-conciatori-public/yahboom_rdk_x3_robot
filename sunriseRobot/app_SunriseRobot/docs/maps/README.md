# Maps (controller maps, wiring)

Picture-and-label documents, in place of the old PowerPoint decks. Open a page in a browser; EN / IT is switched in
the header (or `?lang=it`), print it for one slide per page.

| Page | What |
|------|------|
| `ps2_controller_map.html` | PS2 pad: general controls, wheels, arm FK, arm IK, vision |
| `vr_controller_map.html` | Quest controllers -> PS2 inputs, and where they differ |
| `robot_buttons_map.html` | The two buttons on the robot's body |
| `gpio_pin_connections.html` | What is wired to the RDK X3 40-pin header |
| `robot_wiring.html` | The whole robot's wiring, down to every wire of the 40-pin header; interactive, English only (see "Wiring diagram" below) |

## How a page is made

Each page is a JSON block (`<script type="application/json" id="map">`) that `maps.js` draws as 960 x 540 slides
(SVG; coordinates are slide units, like PowerPoint points). Every text is `{"en": ..., "it": ...}` in the same
place, so a change is made once for both languages. `images/` holds the pictures, cropped as they appear.

- `slides[]`: `id`, `title`, optional `titleBox` (`[x, width, align]`, or `null` for no title on the slide),
  `images[]` (`src, x, y, w, h`), `shapes[]`, `labels[]`, or `items[]` (a list of text boxes).
- label: `box` `[x, y, w]` (height follows the text; `[x, y, w, h]` sets a minimum; `"anchor": "bottom"` makes y the
  bottom edge), `color`, `text`, `size` (16), `to` (arrow targets: a straight arrow from the box edge to each),
  `paths` (polylines, arrow at the end unless `"arrows": "none"`), `lineWidth`, `align`, `border: false`,
  `fill`, `vertical`. A label with no `box` is only its `paths` (a wire).
- shape: `line` (points) or `rect` (`[x, y, w, h]`), with `color`, `width`, `dotted`, `arrows`
  (`none` / `end` / `both`), `fill`, `over` (drawn above the labels).
- text: `**bold**`, one paragraph per line, lines starting with `- ` are bullets.

Colours by name: see `COLORS` in `maps.js` (or any CSS colour).

## Kept in step with the code

`tests/test_controller_maps.py` fails when a map and the code disagree, and names the label to fix:

- `covers` on a slide (`controller`, `modes`) + `inputs` on its labels (input -> what it does, in the terms the
  test prints when run directly, e.g. `"button_east": ["head.toggle_headlight"]`): checked against the layouts
  of `controllers/bindings.py`, both ways (a binding with no label fails too).
- VR page: `maps_to` on the wires (every Quest input drawn), `differs` on the differences (every difference from
  the PS2 pad listed).
- `gpio` on a label (`{"CONSTANT": pin}`): checked against `global_constants.py`.
- every text has both languages, every image exists.

## Checking the look

`python render_slides.py` (or Run in the IDE) writes every slide in both languages to `rendered/` (git-ignored)
with headless Chrome, and reports boxes whose text does not fit or that go past the slide edge (exit status 1).
One slide alone in the browser: `page.html?slide=<id>`. The text uses the bundled font in `fonts/` (IBM Plex
Sans, SIL OFL), so it wraps the same on every machine.

## Wiring diagram

`robot_wiring.html` is not slides: `wiring.js` (styles in `wiring.css`) draws one **view** per node that has parts
inside. There are four, each with one question to answer: `robot` (what talks to what), `rdk_side` and `jetson_side`
(each computer with everything plugged into it, the cables on their real connectors) and `pins` (the 40-pin header,
wire by wire). A view shows the node's children as pictures and every link as a cable; what a link reaches outside the
view is a small grey label, the node on the other side at the level where the two paths meet. **Before adding a view,
check that it says something its parent does not**: the first version had one per board that only repeated the parent's
cables. State is in the URL hash (`#view=rdk_side&off=power,usb&sel=lidar`).
`?embed` is the page for an iframe (the website's setup page): no title, page links or intro, a transparent
background, no scroll bar (the frame follows the page's height), views changed without history steps, a part's `page` opened in a new tab, and its height posted to
the parent as `{frameHeight}` whenever it changes, so the frame can fit it.

The JSON in `<script id="wiring">` (positions in canvas units):

- `canvas`: `[width, height]` of every view's drawing (1440 x 810: the page is made for a big screen, and under
  900 px of width it only says so).
- `layers`: `{id, label, color}`, the kinds of wiring, each switched on and off by a button.
- `nodes`, every one: `{id, parent, label, box: [x, y, w, h], detail, info, page: [file, link text], question}`, `box`
  in the parent's view (below y 40, above the legend), `detail`, `info` and `page` in the side panel.
  - a part: `image`, with `label` (and `sub`, one more line) under it, inside `box`: 22 units of its height, 38 with
    `sub`; give the rest the picture's proportions. `flip` mirrors the picture, `captionX` moves the name (its centre)
    away from cables that leave downwards. `connectors`: `{id: {label, at: [x, y], detail}}`, `at` in fractions of the
    picture; a link end `rdk_board:usb3` puts the cable there and names the connector in the panel.
  - a group (a node with parts inside): `thumbs` `[{src, box, label}]`, small pictures in its box (`box` from the
    group's corner), `open` (the button's text). For its own view: `title`, `note` (a line under it), `outside`:
    `{node id: [x, y, width]}` for every label its links need, `decor` (pictures that are not parts: `src, box, caption,
    mark`), `frame` (`box, label`, drawn behind), `legend: false`.
  - `kind: "header"`: the 40-pin header, `functions` being the names of pins 1-40.
  - `outsideLabel`: its text when it is a grey label in another view.
- `links`: `{from, to, layer, label, info, path, labelAt, wires, constants, ports, unverified, question}`, between leaf
  nodes or their connectors. `path: {view: [[x, y], ...]}` is needed in **every view that shows the link**, from the
  `from` side to the `to` side, in horizontal and vertical stretches (the bends are rounded); the end on a connector is
  added by itself, its last point only has to be level with it. `labelAt: {view: [x, y]}` moves the label, `null` hides
  it. A link of the header has `wires` instead: `[{pin, color, path}]`, each `path` from the part up to where the wire
  turns towards its pin (a pin of the far column is reached between two rows).
- `unverified` (link): a question; the cable is dashed with "?". `question` (node or link): something to check,
  not drawn differently. Both are listed under the diagram as "Not confirmed yet": when Marco answers one, write
  the fact into `detail` / `info` and delete the question.

`tests/test_wiring_diagram.py` checks the data (ids, parents, leaf-only links, connectors, layers, outside labels,
pictures that exist, one wire per pin), the GPIO links against `global_constants.py` (`constants` + the pins of `wires`,
the label must show the pin) and the Ethernet link's `ports` against `robot_link.endpoints`. `render_slides.py` renders
every view (`?render&view=<id>`) to `rendered/robot_wiring_<view>.png` and reports what `checkLayout` in `wiring.js`
finds: a cable that stops short of its part, crosses another part or a name, or runs on top of another cable; labels
that cover something; parts that overlap or leave the drawing.

Pictures (`images/wiring/`, transparent background, about twice the size they are drawn at):
- cut out of the Yahboom manuals (robot kit, arm kit), numbered markers painted out: `arm_board`, `camera`,
  `cooling_hat`, `ps2_pad`, `ps2_receiver`, `rdk_x3`, `rosmaster`, `usb_hub`;
- makers' and shops' product pictures: `arm`, `button_2_pin`, `coral`, `jetson_nano`, `led_3_pin`, `lidar`, `oled`,
  `quest`, `respeaker`, `usb_camera` (InnoMaker U20-16MP-AF), `lipo_2s` and `lipo_3s` (Zeee, the packs in use). `lidar` and `coral`
  are mirrored so their connectors face the hub board (the Coral logo turned back);
- the same kind of thing, not the very model: `speaker` (Visaton DL 8), `router` (TP-Link Archer C80), `led_bar`
  (DFRobot FIT0876), `laptop` (rawpixel, CC0), `wheels` (from the website's picture of mecanum wheels);
- `mantis`: Marco's photo of the robot, background removed; `touch_screen`: the panel app's Controls page, drawn by its
  own code (`panel/panel_app.py` of the voice repo) with sample values, and `phone`: a screenshot of the
  app, both in a plain frame; `mosfet.svg`: drawn by Claude from Marco's photo of the module.

## Used by the website

The showcase site (`marco-conciatori-public.github.io`) runs `render_slides.py` on this folder (branch `claude`)
at every build and shows the PNGs (`rendered/<page>_<slide id>_en.png`), linking to the HTML pages. So:
**renaming a page or a slide id breaks the site's images**: change its `controls.html` / `setup.html` too.
A slide with problems fails the site's build (the old site stays online).
Its setup page also shows `robot_wiring.html?embed` in an iframe (on big screens; the PNGs of `rdk_side` and
`jetson_side` on small ones), sized by the `{frameHeight}` messages: keep `?embed` working. The PNG of `pins` is its
drawing of the 40-pin header.
