"""Stage 1 setup: give this worktree its own output folder with the small inputs the comparisons read.

Usage: stage1_setup.py [PRIOR_OUTPUT_DIR] [EXTRA_RELATIVE_PATH...]
Copies an explicit allowlist of input files (never the whole tree) from the stopped research's
output folder, read-only there, into outputs/seeker-cm of this worktree, and records their hashes
in outputs/seeker-cm/stage1-inputs.json. Extra paths (files or folders under the prior folder) can
be named when a comparison reports a missing input.
"""
import hashlib
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'outputs' / 'seeker-cm'
args = sys.argv[1:]
PRIOR = Path(args[0]) if args and Path(args[0]).is_dir() else Path(r'C:\Users\guowe\.codex\worktrees\seeker-cm\WT-FM-Reconstruction\outputs\seeker-cm')
EXTRA = args[1:] if args and Path(args[0]).is_dir() else args

ALLOW = [
    'cm-catalogue.json.gz', 'cm-emitter-inputs.json.gz', 'ir-world-aircraft-inputs.json.gz',
    'cm-emitter-real-nodes-audit.json',
    'cm-motors.bin', 'cm-motors.json', 'cm-properties.bin', 'cm-properties.json',
    'fm-input-audit.json', 'installed-assets.json', 'installed-index.json.gz',
    'ir-flight-properties.bin', 'ir-flight-properties.json',
    'optical-properties.bin', 'optical-properties.json',
    'radar-common-globals.bin', 'radar-common-globals.json',
    'radar-flight-properties.bin', 'radar-flight-properties.json',
    'radar-properties.bin', 'radar-properties.json',
]
PLAN = {
    'owner': 'seeker-cm-recovery thread, stage 1 of the Fly it live port plan',
    'status': 'active',
    'purpose': 'Stage 1 batch: run every component comparison of the draft once against the game instructions (native, Node and Chromium builds).',
    # 150 MB is the figure the draft's comparisons check for before they run. The batch runner keeps the
    # folder under 60 MB by removing regenerable case files, so the real size stays inside the 100 MB default.
    'ceiling_bytes': 150000000,
    'summary_per_run': 1000000,
    'diagnostic_per_run': 25000000,
    'retained_evidence': 'One validation report per component with input and answer hashes; fixtures are regenerable from the seeded corpora and may be removed after a pass.',
    'cleanup_condition': 'Remove only this run\'s own fixtures and build outputs after their report is written.',
}


def sha(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    manifest_path = OUT / 'stage1-inputs.json'
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {'prior': str(PRIOR), 'files': {}}
    todo = []
    for rel in ALLOW + EXTRA:
        src = PRIOR / rel
        if src.is_dir():
            todo += [p.relative_to(PRIOR).as_posix() for p in sorted(src.rglob('*')) if p.is_file()]
        else:
            todo.append(rel)
    total = 0
    for rel in todo:
        src, dst = PRIOR / rel, OUT / rel
        if not src.is_file():
            print('missing in prior folder:', rel)
            continue
        if src.stat().st_size > 8000000:
            raise ValueError('input over 8 MB needs a decision: ' + rel)
        h = sha(src)
        if dst.exists() and sha(dst) == h:
            manifest['files'][rel] = {'bytes': src.stat().st_size, 'sha256': h}
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dst)
        manifest['files'][rel] = {'bytes': src.stat().st_size, 'sha256': h}
        total += src.stat().st_size
    plan = OUT / 'connected-mechanisms-plan.json'
    plan.write_text(json.dumps(PLAN, indent=1))
    # the comparisons also require the ledger's limit to equal the plan's figure
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from common import references
    _, Budget = references(Path(r'D:\Downloads\WT-FM-Reconstruction-Windows-2026-09-24\WT-FM-Reconstruction'))
    b = Budget(OUT, 'stage1-setup')
    b.finish()
    manifest_path.write_text(json.dumps(manifest, indent=1))
    print('inputs present:', len(manifest['files']), 'copied bytes this call:', total)


if __name__ == '__main__':
    main()
