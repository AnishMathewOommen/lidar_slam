#!/usr/bin/env python3
"""Check the app's links into the recording guide (docs/demo/index.html GUIDE_SECTIONS).

Every section the app links to must exist as an explicit {#id} heading in both
docs/recording-guide.md and docs/recording-guide-ja.md, and both pages must carry the
same set of sections.

  python3 web/guide_check.py
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    html = (ROOT / 'docs' / 'demo' / 'index.html').read_text(encoding='utf-8')
    block = re.search(r'const GUIDE_SECTIONS = \{(.*?)\};', html, re.S).group(1)
    linked = set(re.findall(r":\s*'([a-z-]+)'", block))
    pages = {name: set(re.findall(r'\{#([a-z-]+)\}', (ROOT / 'docs' / name).read_text(encoding='utf-8')))
             for name in ('recording-guide.md', 'recording-guide-ja.md')}
    problems = [f'{name}: no section #{s}' for name, ids in pages.items() for s in sorted(linked - ids)]
    en, ja = pages.values()
    if en != ja:
        problems.append(f'the two pages differ in sections: {sorted(en ^ ja)}')
    if problems:
        print('\n'.join(problems), file=sys.stderr)
        return 1
    print(f'recording guide OK: {len(linked)} linked sections in both languages')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
