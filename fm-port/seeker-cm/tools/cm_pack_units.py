"""Packs the jets' start images (cm_unit_image.py) into one file for the page.

Usage: cm_pack_units.py IMAGE_DIR OUT.bin.gz
Layout after gunzip: 'CMP1', JSON length u32, JSON {common:[offset,size], units:{id:[offset,size]}}
(offsets from the end of the JSON), then the parts. A jet's image is 'CMI1' + common + its
own part, exactly the .cmi bytes up to the order of the runs.
"""
import gzip
import json
import struct
import sys
from pathlib import Path


def runs(data):
    at, out = 4, []
    while True:
        address, size = struct.unpack_from('<QI', data, at); at += 12
        if not size:
            return out, data[at - 12:]
        out.append((address, data[at:at + size])); at += size


def main():
    images = {p.stem: runs(p.read_bytes()) for p in sorted(Path(sys.argv[1]).glob('*.cmi'))}
    common = set.intersection(*[set(r) for r, _ in images.values()])
    body, index = b'', {'units': {}}
    pack = lambda rows: b''.join(struct.pack('<QI', a, len(d)) + d for a, d in rows)
    body = pack(sorted(common)); index['common'] = [0, len(body)]
    for unit, (rows, tail) in images.items():
        part = pack([r for r in rows if r not in common]) + tail
        index['units'][unit] = [len(body), len(part)]; body += part
    head = json.dumps(index, separators=(',', ':')).encode()
    data = gzip.compress(b'CMP1' + struct.pack('<I', len(head)) + head + body, 9, mtime=0)
    Path(sys.argv[2]).write_bytes(data)
    print('%d jets, %d bytes common, %d in all, %d packed' % (len(images), index['common'][1], len(body), len(data)))


if __name__ == '__main__':
    main()
