"""Write specs/stage1-results.md from the stage 1 batch results and the prior-state inventory."""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RES = ROOT / 'outputs' / 'seeker-cm-recovery' / 'stage1'
NOTES = {
    'cm_attachment_validate.py': 'draft differs from the game in 171 of 712 cases',
    'cm_factory_launch_validate.py': 'draft differs in 384 of 768 cases (one field)',
    'cm_loadout_groups_validate.py': 'draft differs in 10 of 192 cases',
    'ir_manager_validate.py': 'draft differs in 307 of 384 cases',
    'radar_observation_aggregate_validate.py': 'last-digit differences in 36 of 288 cases',
    'radar_observation_source_validate.py': 'last-digit difference in one value, 77 of 256 cases',
    'cm_loadout_count_validate.py': 'harness: the game routine does not reach its end address',
    'ir_manager_prelaunch_validate.py': 'harness: game code leaves the mapped range (0x14734c5d0)',
    'radar_manager_parent_validate.py': 'harness: case builder packs the wrong number of values',
    'radar_observation_sampled_validate.py': 'harness: game code calls an unmapped profiling routine after 2 cases',
    'radar_support_sensor_validate.py': 'harness: write to unmapped memory',
    'fm_export_validate.py': 'needs the flight-model source tree; run with the Fly it live thread',
    'fm_refresh_validate.py': 'needs the flight-model source tree; run with the Fly it live thread',
}


def main():
    res = json.loads((RES / 'results.json').read_text())
    inv = {r['validator']: r for r in json.loads((RES / 'inventory.json').read_text())['rows']}
    counts = {}
    for v in res.values():
        counts[v['state']] = counts.get(v['state'], 0) + 1
    lines = ['# Stage 1 batch: the draft against the game',
             '',
             'One batch of every component comparison in `tools/*_validate.py`, run on 2026-12-14 on the',
             'draft as imported (branch `seeker-cm-recovery`). Each comparison executes the game\'s own',
             'instructions (`aces.exe` 2.61.0.69, Unicorn) on a seeded set of cases, then builds the draft',
             'natively (WSL g++ 11.4) and to WebAssembly (clang) and compares byte for byte in the native',
             'build, Node and Chromium. Runner: `tools/stage1_run.py`; inputs: `tools/stage1_setup.py`.',
             '',
             'Result: **%d pass, %d fail, %d skipped** of %d.' % (counts.get('pass', 0), counts.get('fail', 0), counts.get('skipped', 0), len(res)),
             '',
             '| Comparison | Cases | Result | Before this batch | Note |',
             '| --- | --- | --- | --- | --- |']
    order = sorted(res, key=lambda k: ({'fail': 0, 'skipped': 1, 'pass': 2}[res[k]['state']], k))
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
