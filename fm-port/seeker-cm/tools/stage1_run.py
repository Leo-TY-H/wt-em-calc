"""Stage 1 batch: run every component comparison once and record the outcome.

Usage: stage1_run.py [--only NAME[,NAME...]] [--timeout SECONDS]
Each comparison regenerates its cases by executing the game's own instructions (Unicorn), then
builds the draft natively (WSL g++) and to WebAssembly (clang) and compares in native, Node and
Chromium. Results go to outputs/seeker-cm-recovery/stage1/results.json (git-ignored), one row per
comparison, written after every run. Large regenerable case files of finished comparisons are
removed when the output folder passes 60 MB.
"""
import json
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT = ROOT / 'outputs' / 'seeker-cm'
RES = ROOT / 'outputs' / 'seeker-cm-recovery' / 'stage1'
REF = Path(r'D:\Downloads\WT-FM-Reconstruction-Windows-2026-09-24\WT-FM-Reconstruction')
BIN = Path(__file__).resolve().parents[3] / 'references' / 'native' / 'aces-2.61.0.69.exe'  # pinned copy; the installed game is newer
PY = REF / '.venv' / 'Scripts' / 'python.exe'
FIRST = ['rocket_signature_validate.py', 'observation_validate.py', 'aircraft_validate.py']
OWN_ARGS = {'fm_export_validate.py', 'fm_refresh_validate.py'}
KEEP = {'observation-expected.bin', 'rocket-signature-fixtures.bin', 'flat-world-lowered.cpp'}
GAME = Path(r'D:\New folder\Games\War Thunder')
EXTRA = {'geometry_validate.py': [str(GAME)]}
# generators that must have run once before a comparison: (script, file it writes)
PRE = {'flat_world_validate.py': ('flat_world_lift.py', 'flat-world-lowering.json'),
       'radar_observation_sampled_validate.py': ('radar_observation_lift.py', 'radar-ground-lowering.json')}


def usage():
    return sum(p.stat().st_size for p in OUT.rglob('*') if p.is_file())


def trim(done_before):
    if usage() < 60000000:
        return []
    removed = []
    inputs = set(json.loads((OUT / 'stage1-inputs.json').read_text())['files'])
    for p in sorted(OUT.iterdir(), key=lambda q: -q.stat().st_size if q.is_file() else 0):
        if not p.is_file() or p.name in KEEP or p.name in inputs or p.suffix in ('.json', '.cpp', '.h'):
            continue
        if p.stat().st_mtime > done_before:
            continue
        removed.append([p.name, p.stat().st_size])
        p.unlink()
        if usage() < 40000000:
            break
    return removed


def main():
    args = sys.argv[1:]
    only = None
    timeout = 1500
    for i, a in enumerate(args):
        if a == '--only':
            only = set(n if n.endswith('.py') else n + '_validate.py' for n in args[i + 1].split(','))
        if a == '--timeout':
            timeout = int(args[i + 1])
    names = [p.name for p in sorted(HERE.glob('*_validate.py'))]
    order = [n for n in FIRST if n in names] + [n for n in names if n not in FIRST]
    RES.mkdir(parents=True, exist_ok=True)
    path = RES / 'results.json'
    results = json.loads(path.read_text()) if path.exists() else {}
    for n in order:
        if only is not None and n not in only:
            continue
        if n in OWN_ARGS:
            results[n] = {'state': 'skipped', 'reason': 'takes its own arguments and inputs (flight-model export build)'}
            path.write_text(json.dumps(results, indent=1))
            continue
        t0 = time.time()
        pre_note = None
        if n in PRE and not (OUT / PRE[n][1]).exists():
            g = subprocess.run([str(PY), '-B', PRE[n][0], str(REF), str(BIN)], cwd=str(HERE), capture_output=True, text=True, timeout=timeout)
            pre_note = {'script': PRE[n][0], 'code': g.returncode, 'tail': (g.stdout[-300:] + g.stderr[-700:])}
        try:
            r = subprocess.run([str(PY), '-B', n, str(REF), str(BIN)] + EXTRA.get(n, []), cwd=str(HERE), capture_output=True, text=True, timeout=timeout)
            code, so, se = r.returncode, r.stdout, r.stderr
        except subprocess.TimeoutExpired as e:
            code, so, se = 'timeout', (e.stdout or b'').decode('utf-8', 'replace') if isinstance(e.stdout, bytes) else (e.stdout or ''), ''
        row = {'state': 'pass' if code == 0 else 'fail', 'code': code, 'seconds': round(time.time() - t0, 1)}
        last = so.strip().splitlines()[-1] if so.strip() else ''
        try:
            d = json.loads(last)
            row['cases'] = d.get('cases')
            row['status'] = d.get('status')
            checks = d.get('checks') or {}
            row['checks'] = {k: v.get('code') for k, v in checks.items() if isinstance(v, dict)}
            bad = {k: {'stdout': (v.get('stdout') or '')[-600:], 'stderr': (v.get('stderr') or '')[-900:]} for k, v in checks.items() if isinstance(v, dict) and v.get('code') != 0}
            if bad:
                row['failed_checks'] = bad
            if d.get('status') not in (None, 'pass'):
                row['state'] = 'fail'
        except Exception:
            row['stdout_tail'] = so[-700:]
        if code != 0:
            row['stderr_tail'] = se[-1500:]
        if pre_note:
            row['generator'] = pre_note
        row['removed'] = trim(t0)
        results[n] = row
        path.write_text(json.dumps(results, indent=1))
        print('%-44s %-5s %6.1fs %s' % (n, row['state'], row['seconds'], row.get('cases') or ''), flush=True)
    counts = {}
    for v in results.values():
        counts[v['state']] = counts.get(v['state'], 0) + 1
    print(json.dumps(counts), 'output bytes', usage(), flush=True)


if __name__ == '__main__':
    main()
