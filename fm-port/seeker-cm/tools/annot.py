"""Annotate a decompiler export: replace &UNK_/&DAT_/s_ address tokens by the string they point at.

Usage: annot.py FILE.c [--strings]   (--strings prints only the distinct strings and call targets)
"""
import re
import sys
from pathlib import Path

from rex import Image


def main():
    im = Image()
    text = Path(sys.argv[1]).read_text(errors='replace')
    found = {}

    def rep(m):
        a = int(m.group(2), 16)
        s = im.cstr(a)
        if s is not None and len(s) >= 1:
            found[a] = s
            return '"%s"' % s[:60]
        return m.group(0)

    out = re.sub(r'&?(UNK|DAT|s)_[A-Za-z0-9_]*?([0-9a-f]{9})\b', rep, text)
    out = out.replace('func_0x0001', 'f_1')
    if '--strings' in sys.argv:
        for a, s in sorted(found.items()):
            print('%x %r' % (a, s))
        calls = sorted(set(re.findall(r'f_(1[0-9a-f]{8})', out)))
        print('calls:', ' '.join(calls))
    else:
        sys.stdout.write(out)


if __name__ == '__main__':
    main()
