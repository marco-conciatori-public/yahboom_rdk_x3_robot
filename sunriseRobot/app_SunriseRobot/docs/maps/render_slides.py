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
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import quote

MAPS_FOLDER = Path(__file__).resolve().parent
OUTPUT_FOLDER = MAPS_FOLDER / 'rendered'
LANGUAGES = ('en', 'it')
SCALE = 2  # pixels per slide unit: 2 gives 1920 x 1080
WORKERS = min(6, os.cpu_count() or 1)  # slides rendered at the same time, each by its own Chrome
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


def chrome(profile: str, *arguments) -> str:
    # CI runners (GitHub Actions sets CI) often cannot start Chrome's sandbox; there it is only our own files
    sandbox = ['--no-sandbox'] if os.environ.get('CI') else []
    result = subprocess.run([find_chrome(), '--headless=new', '--disable-gpu', '--hide-scrollbars',
                             f'--user-data-dir={profile}', '--no-first-run', '--virtual-time-budget=3000',
                             *sandbox, *arguments], capture_output=True, text=True, encoding='utf-8')
    return result.stdout


def render(job: tuple, profiles: str) -> tuple:
    """Renders one picture: (its file name, the problems found in it)."""
    page, query, name, (width, height) = job
    profile = os.path.join(profiles, str(threading.get_ident()))  # one per worker: Chromes cannot share a profile
    url = f'{page.as_uri()}?{query}'
    target = OUTPUT_FOLDER / name
    target.unlink(missing_ok=True)  # so a failed screenshot is not hidden by an old one
    dom = chrome(profile, f'--force-device-scale-factor={SCALE}', f'--window-size={width},{height}',
                 f'--screenshot={target}', '--dump-dom', url)
    found = re.search(r'data-problems="([^"]*)"', dom)
    problems = [found.group(1)] if found and found.group(1) else []
    if '</html>' not in dom:
        problems.append('Chrome returned no page to check')
    if not target.is_file():
        problems.append('no image written')
    return name, problems


def main() -> int:
    OUTPUT_FOLDER.mkdir(exist_ok=True)
    jobs = [(page, *picture) for page in sorted(MAPS_FOLDER.glob('*.html')) for picture in pictures(page)]
    failed = 0
    profiles = tempfile.mkdtemp(prefix='render_slides_')
    try:
        with ThreadPoolExecutor(WORKERS) as pool:
            for name, problems in pool.map(lambda job: render(job, profiles), jobs):
                print(name + ''.join(f'  PROBLEMS: {problem}' for problem in problems), flush=True)
                failed += len(problems)
    finally:
        shutil.rmtree(profiles, ignore_errors=True)
    print(f'{failed} slide(s) with problems' if failed else 'all slides fine')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
