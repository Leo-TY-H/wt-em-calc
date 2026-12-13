"""Decompile selected functions of the pinned executable with a persistent local Ghidra project.

Usage: decomp.py ADDR [ADDR...]      (hex function starts; bounds come from unwind data)
       decomp.py ADDR:END ...        (explicit range)

The project is imported once without analysis into outputs/seeker-cm-recovery/ghidra
(ignored by git; temporary tool state, removable at any time) and reused afterwards.
C output goes to outputs/seeker-cm-recovery/decompile/<address>.c. Decompiler output is
research evidence; the original instructions remain the authority.
"""
import os
import subprocess
import sys
from pathlib import Path

from rex import BINARY, BINARY_SHA256, Image

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'outputs' / 'seeker-cm-recovery'
GHIDRA = Path(r'D:\Downloads\WT-FM-Reconstruction-Windows-2026-09-24\WT-FM-MOUSE-AIM\tools\native-mouse-aim\ghidra_11.0.3_PUBLIC')
JDK = Path(r'C:\Program Files\Java\jdk-17')


def main():
    im = Image()
    ranges = []
    for a in sys.argv[1:]:
        if a.startswith('--'):
            continue
        if ':' in a:
            s, e = (int(x, 16) for x in a.split(':'))
        else:
            v = int(a, 16)
            f = im.function(v)
            if not f:
                print('no unwind function at', a)
                continue
            s, e = f
            if s != v:
                print('note: %x is inside function %x' % (v, s))
        if (OUT / 'decompile' / ('%08x.c' % s)).exists() and '--force' not in sys.argv:
            continue
        ranges.append('%x:%x' % (s, e))
    ranges = [r for r in ranges if not r.startswith('-')]
    if not ranges:
        print('nothing to do')
        return 0
    project = OUT / 'ghidra'
    for name in ('project', 'temp', 'cache'):
        (project / name).mkdir(parents=True, exist_ok=True)
    (OUT / 'decompile').mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env['JAVA_HOME'] = str(JDK)
    env['JDK_JAVA_OPTIONS'] = ' '.join(('-Djava.awt.headless=true', '-Djava.io.tmpdir=' + str(project / 'temp'), '-Dapplication.cachedir=' + str(project / 'cache')))
    imported = (project / 'project' / 'current.gpr').exists()
    cmd = [str(GHIDRA / 'support' / 'analyzeHeadless.bat'), str(project / 'project'), 'current']
    cmd += ['-process', 'aces.exe'] if imported else ['-import', str(BINARY)]
    cmd += ['-noanalysis', '-scriptPath', str(Path(__file__).parent), '-postScript', 'DecompFunctions.java', BINARY_SHA256, str(OUT / 'decompile'), *ranges]
    p = subprocess.run(cmd, env=env, capture_output=True, text=True, errors='replace')
    for line in p.stdout.splitlines():
        if 'WT_' in line or 'ERROR' in line or 'Exception' in line:
            print(line[-300:])
    print('exit', p.returncode)
    # annotated copies (strings resolved) next to the raw exports
    import re
    (OUT / 'annot').mkdir(exist_ok=True)
    for r in ranges:
        src = OUT / 'decompile' / (r.split(':')[0] + '.c')
        if not src.exists():
            continue
        text = src.read_text(errors='replace')

        def rep(m):
            s = im.cstr(int(m.group(2), 16))
            return '"%s"' % s[:60] if s else m.group(0)

        text = re.sub(r'&?(UNK|DAT|s)_[A-Za-z0-9_]*?([0-9a-f]{9})\b', rep, text).replace('func_0x0001', 'f_1')
        (OUT / 'annot' / src.name).write_text(text)
        print(src.name, len(text.splitlines()), 'lines')
    return p.returncode


if __name__ == '__main__':
    raise SystemExit(main())
