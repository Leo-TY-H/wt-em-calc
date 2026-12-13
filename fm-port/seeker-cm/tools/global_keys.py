"""For global variables, list the stores to them and the data keys read just before each store.

Usage: global_keys.py ADDR [ADDR...]
Read-only research tool; the key shown is the last string referenced before the store (a hint).
"""
import sys

from rex import Image, multi_xref


def main():
    im = Image()
    targets = [int(a, 16) for a in sys.argv[1:]]
    found = multi_xref(im, targets)
    for t in targets:
        for addr, fn, text in sorted(found.get(t, ())):
            dst = text.split(',')[0]
            if 'rip' not in dst or not text.startswith(('mov', 'or', 'and')):
                continue
            c = im.chunk(addr)
            strings = []
            for ins, note in im.dis(c[0], c[1]):
                if ins.address >= addr:
                    break
                if '; "' in note:
                    strings.append(note.split('; "')[1].rstrip('"'))
            print('%x <- %x (fn %x) %s | %s' % (t, addr, fn, text.split()[0], ' / '.join(strings[-2:])))


if __name__ == '__main__':
    main()
