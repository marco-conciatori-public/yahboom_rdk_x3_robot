# Maps (controller maps, wiring)

Picture-and-label documents, in place of the old PowerPoint decks. Open a page in a browser; EN / IT is switched in
the header (or `?lang=it`), print it for one slide per page.

| Page | What |
|------|------|
| `ps2_controller_map.html` | PS2 pad: general controls, wheels, arm FK, arm IK, vision |
| `vr_controller_map.html` | Quest controllers -> PS2 inputs, and where they differ |
| `robot_buttons_map.html` | The two buttons on the robot's body |
| `gpio_pin_connections.html` | What is wired to the RDK X3 40-pin header |
| `robot_wiring.html` | The whole robot's wiring, interactive and English only (see "Wiring diagram" below) |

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
inside. A view shows the node's children as boxes and every link between them; a link that leaves the view is
drawn to a grey **outside** box, the node on the other side at the level where the two paths meet (inside the
RDK X3 board, the Jetson's Ethernet shows as "Jetson side"). Links between parts of the same child are hidden
until you open that child. State is in the URL hash (`#view=rdk_side&off=power,usb&sel=lidar`).
`?embed` is the page for an iframe (the website's setup page): no title, page links or intro, a transparent
background, no scroll bar (the frame follows the page's height), views changed without history steps, a part's `page` opened in a new tab, and its height posted to
the parent as `{frameHeight}` whenever it changes, so the frame can fit it.

The JSON in `<script id="wiring">`:

- `canvas`: `[width, height]` of every view's drawing (1440 x 810: the page is made for a big screen, and under
  900 px of width it only says so).
- `layers`: `{id, label, color}`, the kinds of wiring, each switched on and off by a button.
- `nodes`: `{id, parent, label, box: [x, y, w, h], image, sub, detail, info, kind, title, outside, backdrop,
  pointer, page, question, unverified}`. `box` is in the parent's view (canvas units, title above y 44, legend
  below 30 units from the bottom). With `image` the node is that picture with its `label` (and `sub`, one more
  line) as a caption 22 units high (38 with `sub`, or as an outside box) at the bottom of `box`: give `box` the
  picture's proportions plus the caption, and lines attach to the picture. Without `image` it is a text box,
  `detail` inside; `detail` and `info` always show in the side panel. `kind`: `board` (thick border), `battery` (yellow), `external` (blue), default
  device, `port` (a small label on a backdrop, see below). A node with children also takes `title` (its view's heading) and `outside`: `{node id: box}` for every
  outside box its view needs (a missing one is stacked on the right and reported), and can take `backdrop`:
  `{src, box}`, a picture drawn behind its view (a board), its parts being `port` boxes whose `pointer: [x, y]`
  draws a line with a dot to their place on the picture, like the interface pages of the manuals.
  `page`: `[file, link text]`.
- `links`: `{from, to, layer, label, info, unverified, question, route, labelAt, pins, constants, ports}`, always
  between leaf nodes. `route: {view: [[x, y], ...]}` bends the line in that view, written from the `from` side;
  `labelAt: {view: [x, y]}` moves its label. Lines between the same two boxes are drawn side by side, and
  several links of one layer between them become one line ("GPIO ×4", the panel lists them).
- `unverified` (node or link): a question; the box or line is dashed with "?". `question`: something to check,
  not drawn differently. Both are listed under the diagram as "Not confirmed yet": when Marco answers one, write
  the fact into `detail` / `info` and delete the question.

`tests/test_wiring_diagram.py` checks the data (ids, parents, leaf-only links, layers, outside boxes), the GPIO
links against `global_constants.py` (`constants` + `pins`, the label must show the pin) and the Ethernet link's
`ports` against `robot_link.endpoints`. `render_slides.py` renders every view (`?render&view=<id>`) to
`rendered/robot_wiring_<view>.png` and reports text that does not fit, boxes that overlap or leave the drawing,
and labels that cover a box or another label.

Pictures (`images/wiring/`): the PNGs are cut out of the Yahboom manuals (robot kit: packing list, wiring
pages, cover; arm kit: packing list, Jetson wiring page), their numbered markers and pointer lines painted out;
the SVGs are drawn by Claude in the same simple style for the parts the manuals do not show (ReSpeaker, Coral,
speaker, MOSFET module, LED strip, touch screen, 3S battery, router, Quest, phone, PC). `button_2_pin.png` and
`led_3_pin.png` are the pictures of `images/` with a transparent background. The cut-out script is not kept:
crop a new part from the manual page and make its white background transparent.

## Used by the website

The showcase site (`marco-conciatori-public.github.io`) runs `render_slides.py` on this folder (branch `claude`)
at every build and shows the PNGs (`rendered/<page>_<slide id>_en.png`), linking to the HTML pages. So:
**renaming a page or a slide id breaks the site's images**: change its `controls.html` / `setup.html` too.
A slide with problems fails the site's build (the old site stays online).
Its setup page also shows `robot_wiring.html?embed` in an iframe (on big screens; the PNGs of `rdk_side` and
`jetson_side` on small ones), sized by the `{frameHeight}` messages: keep `?embed` working.
