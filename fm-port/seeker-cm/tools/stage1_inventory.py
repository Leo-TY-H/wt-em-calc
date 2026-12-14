"""Stage 1 inventory: every component comparison, its retained result and whether its sources changed.

Usage: stage1_inventory.py [PRIOR_OUTPUT_DIR]
Reads the validators in this folder and the retained reports of the stopped research (read-only).
Writes outputs/seeker-cm-recovery/stage1/inventory.json (git-ignored) and prints a summary.
"""
import hashlib
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
PRIOR = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(r'C:\Users\guowe\.codex\worktrees\seeker-cm\WT-FM-Reconstruction\outputs\seeker-cm')


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    rows = []
    for v in sorted(HERE.glob('*_validate.py')):
        text = v.read_text(encoding='utf-8', errors='replace')
        names = sorted(set(re.findall(r"['\"]([A-Za-z0-9_\-]+-validation\.json)['\"]", text)))
        row = {'validator': v.name, 'reports': names, 'state': 'never run', 'cases': None, 'changed': []}
        if not names:
            m = re.findall(r"['\"]([A-Za-z0-9_\-]+\.json)['\"]", text)
            row['reports'] = sorted(set(m))[:4]
            row['state'] = 'report name not found'
        for n in names:
            p = PRIOR / n
            if not p.exists():
                continue
            try:
                d = json.loads(p.read_text())
            except Exception as e:
                row['state'] = 'unreadable report'
                continue
            row['cases'] = d.get('cases')
            status = d.get('status')
            srcs = d.get('sources') or d.get('source_hashes') or {}
            changed = []
            for rel, h in srcs.items():
                q = ROOT / rel
                if not q.exists():
                    changed.append(rel + ' (missing)')
                elif isinstance(h, str) and sha(q) != h:
                    changed.append(rel)
            row['changed'] = changed
            row['prior_status'] = status
            row['sources_listed'] = len(srcs)
            if status == 'pass' and srcs and not changed:
                row['state'] = 'passed, sources unchanged'
            elif status == 'pass' and not srcs:
                row['state'] = 'passed, no source list'
            elif status == 'pass':
                row['state'] = 'passed, sources changed since'
            else:
                row['state'] = 'retained result: %s' % status
        rows.append(row)
    out = ROOT / 'outputs' / 'seeker-cm-recovery' / 'stage1'
    out.mkdir(parents=True, exist_ok=True)
    (out / 'inventory.json').write_text(json.dumps({'prior': str(PRIOR), 'rows': rows}, indent=1))
    counts = {}
    for r in rows:
        counts[r['state']] = counts.get(r['state'], 0) + 1
    print(json.dumps(counts, indent=1))
    for r in rows:
        print('%-44s %-32s %s %s' % (r['validator'], r['state'], r['cases'] or '', ','.join(Path(c).name for c in r['changed'])[:90]))


if __name__ == '__main__':
    main()
