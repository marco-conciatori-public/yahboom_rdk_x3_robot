#!/usr/bin/env python3
"""
Renders every slide of the maps to PNG with headless Chrome, one file per slide and language (and every view of
the wiring diagram, English only), to look at
them without a browser or to paste a slide somewhere else. Also reports text that does not fit its box, and
then exits with status 1 (the website's build, which publishes these PNGs, stops there instead).

Settings are below (no command line needed); the output goes to OUTPUT_FOLDER, which git ignores.
"""
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from urllib.parse import quote

MAPS_FOLDER = Path(__file__).resolve().parent
OUTPUT_FOLDER = MAPS_FOLDER / 'rendered'
LANGUAGES = ('en', 'it')
SCALE = 2  # pixels per slide unit: 2 gives 1920 x 1080
CHROME_CANDIDATES = (
    'chrome', 'google-chrome', 'chromium', 'chromium-browser',
    r'C:\Program Files (x86)\Google\Chrome\Application\chrome.exe',
    r'C:\Program Files\Google\Chrome\Application\chrome.exe',
)


def find_chrome() -> str:
    for candidate in CHROME_CANDIDATES:
        found = shutil.which(candidate) or (candidate if Path(candidate).is_file() else None)
        if found:
            return found
    raise FileNotFoundError('Chrome not found: add its path to CHROME_CANDIDATES')


def page_data(page: Path, script_id: str):
    """The JSON of <script id=script_id> in the page, or None when the page has none."""
    found = re.search(rf'<script type="application/json" id="{script_id}">(.*?)</script>',
                      page.read_text(encoding='utf-8'), re.DOTALL)
    return json.loads(found.group(1)) if found else None


def pictures(page: Path) -> list:
    """(url query, output name, (width, height)) of every picture of a page: map slides in each language, wiring
    views in English at the diagram's canvas size."""
    out = []
    data = page_data(page, 'map')
    if data:
        for language in LANGUAGES:
            for slide in data['slides']:
                out.append((f'lang={language}&slide={quote(slide["id"])}', f'{page.stem}_{slide["id"]}_{language}.png',
                            (960, 540)))
    data = page_data(page, 'wiring')
    if data:
        views = sorted({node['parent'] for node in data['nodes'] if node.get('parent')},
                       key=[node['id'] for node in data['nodes']].index)
        for view in views:
            out.append((f'render&view={quote(view)}', f'{page.stem}_{view}.png', tuple(data.get('canvas', (960, 540)))))
    return out


def chrome(*arguments) -> str:
    # CI runners (GitHub Actions sets CI) often cannot start Chrome's sandbox; there it is only our own files
    sandbox = ['--no-sandbox'] if os.environ.get('CI') else []
    result = subprocess.run([find_chrome(), '--headless=new', '--disable-gpu', '--hide-scrollbars',
                             '--virtual-time-budget=3000', *sandbox, *arguments], capture_output=True, text=True)
    return result.stdout


def main() -> int:
    OUTPUT_FOLDER.mkdir(exist_ok=True)
    failed = 0
    for page in sorted(MAPS_FOLDER.glob('*.html')):
        for query, name, (width, height) in pictures(page):
            url = f'{page.as_uri()}?{query}'
            target = OUTPUT_FOLDER / name
            target.unlink(missing_ok=True)  # so a failed screenshot is not hidden by an old one
            chrome(f'--force-device-scale-factor={SCALE}', f'--window-size={width},{height}', f'--screenshot={target}', url)
            problems = re.search(r'data-problems="([^"]*)"', chrome('--dump-dom', url))
            note = ''
            if problems and problems.group(1):
                note = f'  PROBLEMS: {problems.group(1)}'
                failed += 1
            if not target.is_file():
                note += '  PROBLEMS: no image written'
                failed += 1
            print(f'{target.name}{note}')
    print(f'{failed} slide(s) with problems' if failed else 'all slides fine')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
