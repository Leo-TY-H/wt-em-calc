"""Assembles the stage 2 delivery for the Fly it live page.

Usage: deliver_stage2.py CM_CORE.wasm CM_UNITS.bin.gz OUT_DIR
OUT_DIR gets app/live/cm/ (wasm, unit pack, the two host modules, manifest with SHA-256),
the patches and the guide. The binaries are built, not kept in git.
"""
import hashlib
import json
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]


def main():
    wasm, units, out = map(Path, sys.argv[1:4])
    cm = out / 'app/live/cm'
    cm.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(wasm, cm / 'cm-core.wasm'); shutil.copyfile(units, cm / 'cm-units.bin.gz')
    entry = lambda p: {'path': p.name, 'bytes': p.stat().st_size, 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}
    for name in ('cm_core.mjs', 'cm_live.mjs'):
        shutil.copyfile(HERE / 'core' / name, cm / name)
    sliders = json.loads((HERE / 'deliver/stage2/cm_sliders.json').read_text())
    (cm / 'cm_sliders.json').write_text(json.dumps(sliders, separators=(',', ':')), encoding='utf-8', newline='\n')
    lowered = json.loads((HERE / 'core/gun_lowered.json').read_text())
    manifest = {'format': 'cm-live-assets', 'version': 1, 'game': '2.61.0.69', 'data': sliders['resource_version'],
                'wasm': entry(cm / 'cm-core.wasm'), 'units': entry(cm / 'cm-units.bin.gz'), 'sliders': entry(cm / 'cm_sliders.json'),
                'routines': len(lowered['routines']), 'lowered_source_sha256': lowered['source_sha256']}
    (cm / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n', encoding='utf-8', newline='\n')
    for name in ('README.md', 'fm_sensor_export.patch', 'fm-worker.patch'):
        shutil.copyfile(HERE / 'deliver/stage2' / name, out / name)
    for p in sorted(out.rglob('*')):
        if p.is_file(): print(p.relative_to(out).as_posix(), p.stat().st_size)


if __name__ == '__main__':
    main()