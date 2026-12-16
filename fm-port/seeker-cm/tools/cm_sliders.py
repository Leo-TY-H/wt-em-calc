"""The flare/chaff sliders of each jet, as the game's hangar builds them.

Rule (installed gui.vromfs.bin 2.61.0.71, scripts/weaponry/bulletsinfo.nut, unitbulletsgroup.nut,
unitbulletsmanager.nut, weaponryactions.nut; specs/recovery-cm-slider.md): one slider per launcher
file; its range is the capacity of the FIRST gun using that file; it is a flare/chaff pair when the
jet has exactly one modification naming a set of that launcher. Launchers without such a
modification have a fixed load. Uses the common weapons of the jet (no optional pods).

Usage: cm_sliders.py [OUT.json]
"""
import gzip
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
CAT = ROOT / 'outputs/seeker-cm/cm-catalogue.json.gz'
GUNS = ROOT / 'outputs/seeker-cm-recovery/cm-assembly-common.jsonl'


def names(value, found):
    """Every bulletMod / additiveBulletMod string inside a modification record."""
    if isinstance(value, dict):
        for k, v in value.items():
            if k in ('bulletMod', 'additiveBulletMod') and isinstance(v, str) and v:
                found.add(v)
            else:
                names(v, found)
    elif isinstance(value, list):
        for v in value:
            names(v, found)
    return found


def main():
    cat = json.loads(gzip.open(CAT).read())
    launchers = {k.split('/')[-1]: v for k, v in cat['launchers'].items()}
    common = cat['global_modification_entries']
    rows = {r['id']: r for r in map(json.loads, GUNS.read_text().splitlines())}
    out, summary = {}, {}
    for a in cat['aircraft']:
        own = a['modification_entries']
        own = own if isinstance(own, dict) else {str(i): e for i, e in enumerate(own)}
        mods = {}
        for key, entry in own.items():
            name = (entry.get('name') if isinstance(entry, dict) else None) or key.split('/')[-1]
            effects = names(entry, set()) or names(common.get('modifications/' + name, {}), set())
            mods[name] = effects
        sliders = []
        guns = rows[a['id']]['cm']
        for blk in dict.fromkeys(g['blk'] for g in guns):
            spec = launchers[blk]
            group = [(j, g['bullets']) for j, g in enumerate(guns) if g['blk'] == blk]
            sets = []
            types = {}
            for o in spec['options']:
                path = [str(p) for p in o['path']]
                types.setdefault('' if path[0] == 'bullet' else path[0], []).append(o['bullet_fields'].get('bulletType'))
            for name, effects in mods.items():
                hit = [s for s in effects if s in types]
                if hit and not any(s['set'] == hit[0] for s in sets):
                    sets.append({'modification': name, 'set': hit[0], 'types': types[hit[0]]})
            total = group[0][1]
            kind = 'pair' if len(sets) == 1 and not spec['fields'].get('isBulletBelt', True) else 'fixed' if not sets else 'several'
            row = {'launcher': blk, 'kind': kind, 'max': total, 'default_first': total // 2 if kind == 'pair' else total,
                   'dispensers': [c for _, c in group], 'gun_index': [j for j, _ in group], 'first': types.get('', []), 'second': sets}
            sliders.append(row)
            summary[kind] = summary.get(kind, 0) + 1
        out[a['id']] = sliders
    text = json.dumps({'resource_version': cat['resource_version'], 'units': out}, indent=1, sort_keys=True)
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'fm-port/seeker-cm/deliver/stage2/cm_sliders.json'
    target.write_text(text + '\n', encoding='utf-8', newline='\n')
    print('jets', len(out), 'sliders', summary, 'bytes', len(text))
    print('no slider that moves:', sorted(k for k, v in out.items() if not any(s['kind'] == 'pair' for s in v)))
    print('several:', [(k, s['launcher'], [x['set'] for x in s['second']]) for k, v in out.items() for s in v if s['kind'] == 'several'])


if __name__ == '__main__':
    main()
