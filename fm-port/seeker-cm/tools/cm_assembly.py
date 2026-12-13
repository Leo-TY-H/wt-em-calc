"""Assemble the weapon list of an aircraft the way the game does, and list its countermeasure guns.

Game rule (aces.exe 2.61.0.69; see specs/recovery-cm-loadout-selection.md):
  selection = children of the chosen preset file, then the children of the vehicle's commonWeapons
  (140fe9c50 appends them); each selection child names a slot and a preset; the first child that
  names a slot wins (140feb3a0 bit set); the slot is the first WeaponSlots.WeaponSlot whose index
  matches and the preset the first WeaponPreset whose name matches (140fecbf0); every Weapon child
  of that preset becomes one record (order, slot, tier, weapon); `order` is the weapon's own value,
  else the preset's, else -1; records are sorted by order, ascending and stable (14102c770); the
  loader 1414aa8b0 then instantiates them in that sequence and 1414cffc0 keeps each trigger's guns
  together in load order.

Reads the installed-data evidence retained by the earlier recovery (read-only).
Usage: cm_assembly.py EVIDENCE_DIR [aircraft_id ...]   (no id = whole fleet summary as JSON lines)
"""
import gzip
import json
import sys
from pathlib import Path


def many(v):
    return v if isinstance(v, list) else [] if v is None else [v]


def load(root, assets, name):
    info = assets.get(name.replace('\\', '/').lower())
    if not info or not info.get('retained'):
        return None
    return json.loads(gzip.decompress((root / info['path']).read_bytes()))


def assemble(vehicle, preset_children=()):
    """Returns the ordered Weapon records for a selection (preset children + commonWeapons)."""
    selection = list(preset_children) + many((vehicle.get('commonWeapons') or {}).get('Weapon'))
    slots = many((vehicle.get('WeaponSlots') or {}).get('WeaponSlot'))
    seen = set()
    records = []
    for entry in selection:
        slot = entry.get('slot', -1)
        preset_name = entry.get('preset')
        if isinstance(slot, int) and slot >= 0:
            if slot in seen:
                continue
            seen.add(slot)
        if slot == -1 or not preset_name:
            continue
        slot_block = next((s for s in slots if s.get('index') == slot), None)
        if slot_block is None:
            continue
        preset = next((p for p in many(slot_block.get('WeaponPreset')) if p.get('name') == preset_name), None)
        if preset is None:
            continue
        tier = slot_block.get('tier', -1)
        default_order = preset.get('order', -1)
        for weapon in many(preset.get('Weapon')):
            records.append({'order': weapon.get('order', default_order), 'slot': slot, 'tier': tier, 'preset': preset_name, 'weapon': weapon})
    records.sort(key=lambda r: r['order'])  # Python's sort is stable, as the game's is
    return records


def cm_guns(records):
    out = []
    for r in records:
        w = r['weapon']
        trigger = w.get('trigger')
        trigger = trigger[0] if isinstance(trigger, list) else trigger
        if trigger == 'countermeasures':
            out.append({'slot': r['slot'], 'preset': r['preset'], 'order': r['order'], 'blk': (w.get('blk') or '').lower().split('/')[-1],
                        'emitter': w.get('emitter'), 'bullets': w.get('bullets'), 'bulletsCartridge': w.get('bulletsCartridge', None),
                        'external': w.get('external'), 'separate': w.get('separate'), 'dummy': w.get('dummy', False)})
    return out


def main():
    root = Path(sys.argv[1])
    assets = json.loads((root / 'installed-assets.json').read_text())['assets']
    ids = sys.argv[2:]
    if not ids:
        ids = sorted(k.split('/')[-1][:-4] for k in assets if k.startswith('gamedata/flightmodels/') and k.count('/') == 2)
    for unit in ids:
        vehicle = load(root, assets, 'gamedata/flightmodels/%s.blk' % unit)
        if vehicle is None or 'WeaponSlots' not in vehicle:
            continue
        records = assemble(vehicle)
        guns = cm_guns(records)
        orders = sorted({r['order'] for r in records})
        triggers = [(r['weapon'].get('trigger') if not isinstance(r['weapon'].get('trigger'), list) else r['weapon']['trigger'][0]) for r in records]
        print(json.dumps({'id': unit, 'common_weapons': len(records), 'orders': orders, 'triggers': triggers, 'cm': guns}))


if __name__ == '__main__':
    main()
