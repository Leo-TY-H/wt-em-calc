"""Copy named plain-text script sources out of an installed game archive.

Usage: gui_source.py ARCHIVE PATH [PATH...]
Writes outputs/seeker-cm-recovery/gui-source/<path> (git-ignored). Read-only on the game files.
"""
import sys
from pathlib import Path, PurePosixPath

from installed_index import read_index

OUT = Path(__file__).resolve().parents[3] / 'outputs' / 'seeker-cm-recovery' / 'gui-source'


def main():
    arc = Path(sys.argv[1])
    index, payload = read_index(arc, True)
    lookup = {r['path']: r for r in index['entries']}
    for name in sys.argv[2:]:
        p = PurePosixPath(name)
        if p.is_absolute() or '..' in p.parts or p.suffix not in ('.nut', '.das'):
            raise ValueError('plain source path required: %s' % name)
        row = lookup[name]
        if row['stored_bytes'] > 400000:
            raise ValueError('too large: %s' % name)
        raw = bytes(payload[row['offset']:row['offset'] + row['stored_bytes']])
        raw.decode('utf-8')
        target = OUT / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(raw)
        print(name, len(raw), index['version'])


if __name__ == '__main__':
    main()
