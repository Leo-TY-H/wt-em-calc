"""Write specs/stage1-results.md from the stage 1 batch results and the prior-state inventory."""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RES = ROOT / 'outputs' / 'seeker-cm-recovery' / 'stage1'
NOTES = {
    'cm_factory_launch_validate.py': 'draft fixed: the world-to-local half of the launch velocity doubles with -2 (143c40407)',
    'radar_observation_source_validate.py': 'draft fixed: one product frame*weight feeds both angular sums (14413f4c7)',
    'radar_observation_aggregate_validate.py': 'draft fixed: lane sum order, deviation scaled before its coefficient, determinant order (144146021..14414630b)',
    'cm_attachment_validate.py': 'test fixed: the game identity frame at 1472a91f4 was mapped 16 bytes short',
    'cm_loadout_groups_validate.py': 'test fixed: text keys longer than 15 characters were cut; bulletSetAvailiable now varied on its own',
    'ir_manager_validate.py': 'test fixed: the supplied seeker result wrote all eight report rows, the game writes the counted ones',
    'cm_loadout_count_validate.py': 'test fixed: a faulting division stops the emulator without an error; now recognised at the three divisions',
    'ir_manager_prelaunch_validate.py': 'test fixed: the 18-entry jump table at 14734c5d0 was not mapped',
    'radar_manager_parent_validate.py': 'test fixed: a packing call in the case builder',
    'radar_observation_sampled_validate.py': 'test fixed: the second profiler token (14808da50) reads as registered',
    'radar_support_sensor_validate.py': 'test fixed: the pages the test writes to were not mapped',
    'fm_export_validate.py': 'needs the flight-model source tree; runs with the Fly it live thread',
    'fm_refresh_validate.py': 'needs the flight-model source tree; runs with the Fly it live thread',
}


def main():
    res = json.loads((RES / 'results.json').read_text())
    inv = {r['validator']: r for r in json.loads((RES / 'inventory.json').read_text())['rows']}
    counts = {}
    for v in res.values():
        counts[v['state']] = counts.get(v['state'], 0) + 1
    lines = ['# Stage 1 batch: the draft against the game',
             '',
             'Every component comparison in `tools/*_validate.py`, run on 2026-12-14 (branch',
             '`seeker-cm-recovery`). Each comparison executes the game\'s own instructions (`aces.exe`',
             '2.61.0.69, Unicorn) on a seeded set of cases, then builds the draft natively (WSL g++ 11.4)',
             'and to WebAssembly (clang) and compares byte for byte in the native build, Node and Chromium.',
             'Runner: `tools/stage1_run.py`; inputs: `tools/stage1_setup.py`.',
             '',
             'First run of the draft as imported: 61 pass, 11 fail, 2 skipped. After the fixes below, one',
             'clean run of everything: **%d pass, %d fail, %d skipped** of %d.' % (counts.get('pass', 0), counts.get('fail', 0), counts.get('skipped', 0), len(res)),
             '',
             'Three of the eleven failures were errors in the draft (all floating-point operation order or',
             'sign) and eight were faults in the comparisons themselves. One of those eight is general: the',
             'comparisons mapped only 16 bytes of each game constant the code refers to, so longer text keys',
             'and constant frames were cut. `tools/native_oracle.py` now maps the following bytes too.',
             '',
             '| Comparison | Cases | Result | Before this batch | Note |',
             '| --- | --- | --- | --- | --- |']
    order = sorted(res, key=lambda k: ({'fail': 0, 'skipped': 1, 'pass': 2}[res[k]['state']], 0 if k in NOTES else 1, k))
    for k in order:
        v = res[k]
        before = inv.get(k, {}).get('state', '')
        before = {'passed, sources unchanged': 'passed', 'passed, sources changed since': 'passed, edited since',
                  'never run': 'never run', 'report name not found': 'never run'}.get(before, before)
        lines.append('| `%s` | %s | %s | %s | %s |' % (k.replace('_validate.py', ''), v.get('cases') or '', v['state'], before, NOTES.get(k, '')))
    lines += ['',
              'Setup facts for a rerun: the comparisons check that the output plan names a 150 MB ceiling and',
              'that the ledger agrees (the runner keeps the folder under 60 MB); `geometry` takes the game folder',
              'as a third argument; `flat_world` and `radar_observation_sampled` need their generators',
              '(`flat_world_lift.py`, `radar_observation_lift.py`) run once; `cm_attachment` reads a file that',
              '`emitter_frame` writes; `sun` reads one that `observation` writes.',
              '']
    (ROOT / 'fm-port' / 'seeker-cm' / 'specs' / 'stage1-results.md').write_text('\n'.join(lines), encoding='utf-8', newline='\n')
    print(counts)


if __name__ == '__main__':
    main()
