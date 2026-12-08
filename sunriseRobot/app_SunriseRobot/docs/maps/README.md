# Maps (controller maps, wiring)

Picture-and-label documents, in place of the old PowerPoint decks. Open a page in a browser; EN / IT is switched in
the header (or `?lang=it`), print it for one slide per page.

| Page | What |
|------|------|
| `ps2_controller_map.html` | PS2 pad: general controls, wheels, arm FK, arm IK, vision |
| `vr_controller_map.html` | Quest controllers -> PS2 inputs, and where they differ |
| `robot_buttons_map.html` | The two buttons on the robot's body |
| `gpio_pin_connections.html` | What is wired to the RDK X3 40-pin header |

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

## Used by the website

The showcase site (`marco-conciatori-public.github.io`) runs `render_slides.py` on this folder (branch `claude`)
at every build and shows the PNGs (`rendered/<page>_<slide id>_en.png`), linking to the HTML pages. So:
**renaming a page or a slide id breaks the site's images**: change its `controls.html` / `setup.html` too.
A slide with problems fails the site's build (the old site stays online).
