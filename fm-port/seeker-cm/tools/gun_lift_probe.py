"""Report what lowering a candidate routine would involve.

Usage: gun_lift_probe.py REFERENCE_REPO ACES_EXE ADDR[,ADDR...]
For each address: instruction count, instructions not modelled, and the calls it makes
(direct targets; indirect calls counted). Used to decide whether a service target of the
lowered gun routines can simply join the lowered set.
"""
import sys
from pathlib import Path

import capstone as cs

import gun_lift
from common import current_pe


def main():
    pe = current_pe(Path(sys.argv[1]), Path(sys.argv[2]))
    for text in sys.argv[3].split(','):
        address = int(text, 16)
        lower = gun_lift.GunLower(pe)
        lower.functions = {address: 'probe'}
        try:
            bounds = pe.function(address)
            if bounds is None or bounds[0] != address:
                print('%x: no unwind entry at this address (leaf or not a start)' % address)
                continue
            lower.function(address, 'probe')
        except Exception as exc:  # noqa: BLE001 - a report, not a build
            print('%x: %s' % (address, exc))
            continue
        code = pe.read(address, bounds[1] - address)
        indirect = sum(1 for i in lower.md.disasm(code, address) if i.mnemonic in ('call', 'jmp') and i.operands[0].type != cs.x86.X86_OP_IMM)
        print('%x: %d instructions, %d not modelled, %d indirect, calls %s%s' % (
            address, lower.counts[hex(address)], len(lower.unsupported), indirect, ' '.join(sorted(hex(t)[2:] for t in lower.services)) or '-',
            ('  NOT MODELLED: ' + '; '.join(lower.unsupported[:4])) if lower.unsupported else ''))


if __name__ == '__main__':
    main()
