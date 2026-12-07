"""Copy the game's loadout icons into app/loadout-icons as WebP (interface pictures only).

Source: the datamine's interface atlas (atlases.vromfs.bin_u/gameuiskin/<name>.png,
100 x 100). Names: every `iconType` authored in the scanned aircraft and weapon files,
plus every name the game's own rule can build (loadout_icons.generic_names).
A name already copied at the same upstream blob is skipped; nothing is ever removed,
so loadouts of older game builds keep their pictures.

  python scripts/sync_loadout_icons.py [--scan DIR ...] [--names FILE ...]

Needs Pillow (a development tool; the server never imports this module).
"""
import argparse
import io
import json
import re
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import quote
from urllib.request import Request, urlopen

from loadout_icons import generic_names

CODE_ROOT = Path(__file__).resolve().parents[1]
OUT = CODE_ROOT / 'app/loadout-icons'
REPOSITORY = 'gszabi99/War-Thunder-Datamine'
ATLAS = 'atlases.vromfs.bin_u/gameuiskin'
ICON = re.compile(rb'"iconType"\s*:\s*"([A-Za-z0-9_]+)"')


def get(url):
    with urlopen(Request(url, headers={'User-Agent': 'WT-FM-data-sync'}), timeout=60) as response:
        return response.read()


def scan(folders):
    names = set()
    for folder in folders:
        for path in Path(folder).rglob('*.blkx'):
            names.update(match.decode() for match in ICON.findall(path.read_bytes()))
    return names


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--scan', action='append', default=[], help='folder of aircraft or weapon .blkx files')
    parser.add_argument('--names', action='append', default=[], help='JSON list of extra icon names')
    parser.add_argument('--ref', default='master')
    args = parser.parse_args()
    from PIL import Image

    folders = args.scan or [CODE_ROOT / 'references' / name for name in ('prop-vehicles', 'weapon-sources', 'missile-sources')]
    names = scan(folders) | generic_names()
    for path in args.names:
        names.update(json.loads(Path(path).read_bytes()))
    commit = json.loads(get(f'https://api.github.com/repos/{REPOSITORY}/commits/{args.ref}'))['sha']
    parent, leaf = ATLAS.rsplit('/', 1)
    folder = next(row for row in json.loads(get(f'https://api.github.com/repos/{REPOSITORY}/contents/{parent}?ref={commit}'))
                  if row['name'] == leaf)
    tree = json.loads(get(folder['git_url']))
    if tree.get('truncated'):
        raise SystemExit('Atlas listing truncated')
    atlas = {row['path'][:-4]: row['sha'] for row in tree['tree'] if row['path'].endswith('.png')}
    OUT.mkdir(parents=True, exist_ok=True)
    index_path = OUT / 'index.json'
    index = json.loads(index_path.read_bytes()) if index_path.exists() else {}
    wanted = sorted(name for name in names if name in atlas and
                    not (index.get(name) == atlas[name] and (OUT / (name + '.webp')).exists()))

    def copy(name):
        image = Image.open(io.BytesIO(get(f'https://raw.githubusercontent.com/{REPOSITORY}/{commit}/{ATLAS}/{quote(name)}.png')))
        image.convert('RGBA').save(OUT / (name + '.webp'), 'WEBP', quality=85, method=6)
        return name

    with ThreadPoolExecutor(max_workers=8) as pool:
        for name in pool.map(copy, wanted):
            index[name] = atlas[name]
    index_path.write_text(json.dumps(dict(sorted(index.items())), indent=0) + '\n', encoding='utf-8')
    missing = sorted(name for name in names if name not in atlas)
    size = sum(path.stat().st_size for path in OUT.glob('*.webp'))
    print(json.dumps(dict(commit=commit, named=len(names), copied=len(wanted), held=len(index),
                          bytes=size, not_in_atlas=len(missing))))
    if missing:
        print('not in atlas: ' + ', '.join(missing[:40]) + (' …' if len(missing) > 40 else ''))


if __name__ == '__main__':
    main()
