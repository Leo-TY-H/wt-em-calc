"""List, for a loader function, each data key and the memory store that follows its getter call.

Usage: loader_map.py ADDR
Prints `key -> store` lines in code order (a hint for reading, not a proof of the mapping).
"""
import sys

from rex import Image


def main():
    im = Image()
    s, e = im.function(int(sys.argv[1], 16))
    pending = []
    for ins, note in im.dis(s, e):
        if '; "' in note:
            pending.append(note.split('; "')[1].rstrip('"'))
        elif ins.mnemonic.startswith('mov') and pending:
            dst = ins.op_str.split(',')[0]
            if '[' in dst and 'rsp' not in dst and 'rbp' not in dst and '+ 0x' in dst:
                print('%-34s -> %x %s %s' % (' / '.join(pending[-2:]), ins.address, ins.mnemonic, ins.op_str))
                pending = []


if __name__ == '__main__':
    main()
