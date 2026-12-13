"""Census of every code reference to the shared random state 147b202b8.

Splits the references into address-taken (lea: the state can travel as a pointer) and direct
accesses, and lists the functions that hold them. Read-only research tool.
Usage: rng_census.py [--list]
"""
import collections
import json
import sys

from rex import Image, multi_xref

SEED = 0x147b202b8


def main():
    im = Image()
    found = multi_xref(im, [SEED])
    refs = sorted(found.get(SEED, ()))
    kinds = collections.Counter()
    by_fn = collections.defaultdict(list)
    lea = []
    for addr, fn, text in refs:
        mn = text.split()[0]
        dst = text.split(',')[0]
        if mn == 'lea':
            kind = 'address'
            lea.append((addr, fn, text))
        elif 'rip' in dst:
            kind = 'write'
        else:
            kind = 'read'
        kinds[kind] += 1
        by_fn[fn].append((addr, kind))
    print(json.dumps({'references': len(refs), 'functions': len(by_fn), 'kinds': kinds}))
    print('address-taken:')
    for addr, fn, text in lea:
        print('  %x (fn %x): %s' % (addr, fn, text))
    if '--list' in sys.argv:
        for fn in sorted(by_fn):
            w = sum(1 for _, k in by_fn[fn] if k == 'write')
            print('%x writes=%d refs=%d' % (fn, w, len(by_fn[fn])))


if __name__ == '__main__':
    main()
