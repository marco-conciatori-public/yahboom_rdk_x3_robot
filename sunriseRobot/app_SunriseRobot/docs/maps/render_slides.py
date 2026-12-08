#!/usr/bin/env python3
"""
Renders every slide of the maps to PNG with headless Chrome, one file per slide and language, to look at
them without a browser or to paste a slide somewhere else. Also reports text that does not fit its box.

Settings are below (no command line needed); the output goes to OUTPUT_FOLDER, which git ignores.
"""
import json
import re
import shutil
import subprocess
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


def slide_ids(page: Path) -> list:
    html = page.read_text(encoding='utf-8')
    data = json.loads(re.search(r'<script type="application/json" id="map">(.*?)</script>', html, re.DOTALL).group(1))
    return [slide['id'] for slide in data['slides']]


def chrome(*arguments) -> str:
    result = subprocess.run([find_chrome(), '--headless=new', '--disable-gpu', '--hide-scrollbars',
                             '--virtual-time-budget=3000', *arguments], capture_output=True, text=True)
    return result.stdout


def main() -> None:
    OUTPUT_FOLDER.mkdir(exist_ok=True)
    for page in sorted(MAPS_FOLDER.glob('*.html')):
        for language in LANGUAGES:
            for slide in slide_ids(page):
                url = f'{page.as_uri()}?lang={language}&slide={quote(slide)}'
                target = OUTPUT_FOLDER / f'{page.stem}_{slide}_{language}.png'
                chrome(f'--force-device-scale-factor={SCALE}', '--window-size=960,540', f'--screenshot={target}', url)
                problems = re.search(r'data-problems="([^"]*)"', chrome('--dump-dom', url))
                note = f'  PROBLEMS: {problems.group(1)}' if problems and problems.group(1) else ''
                print(f'{target.name}{note}')


if __name__ == '__main__':
    main()
