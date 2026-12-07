"""Loadout pictures: the icon the game's secondary-weapons window shows in each
pylon cell of a preset (interface only, no physics).

Port of the game's own interface scripts (gui.vromfs, scripts/weaponry):
weaponryPresets.getWeaponBlkParams / getWeaponsByTypes / addSlotWeaponsFromPreset,
weaponryInfo.addWeaponsFromBlk and weaponryPresetsParams.getPresetView / getTiers /
getPredefinedTiers / getTierIcon. An icon name is a file of the game's interface
atlas (`#ui/gameuiskin#<name>`); app/loadout-icons holds the copies.
"""
import math
from functools import lru_cache
from aircraft_ammunition import rows

MIN_TIERS_COUNT = 13
# aces.vromfs config/gui.blk weaponrySizes (kg, upper bounds)
SIZES = (('small', 99), ('middle', 250), ('large', 500), ('special', 1000), ('heavy', 10000))
GUN_TRIGGERS = ('machine gun', 'cannon', 'additional gun')
BULLET_TRIGGERS = (*GUN_TRIGGERS, 'rockets', 'agm', 'aam', 'guided bombs', 'bombs', 'torpedoes', 'smoke', 'flares',
                   'chaffs', 'countermeasures')
GROUP_ORDER = (('bombs', 'mines', 'torpedoes'), ('rockets',),
               ('machine gun', 'cannon', 'additional gun', 'turrets', 'smoke', 'flares'), ('agm', 'atgm'), ('aam',))
MODULE_KINDS = ('fuelTankGun', 'boosterGun', 'airDropGun', 'undercarriageGun')
NO_BULLET_TYPES = ('smoke', 'flares', 'chaffs', 'countermeasures')


def first(value):
    """A repeated BLK key arrives as a list; the scripts read the first one."""
    return value[0] if isinstance(value, list) and value else value


def div(a, b):
    """Squirrel division: whole numbers divide to a whole number."""
    if isinstance(a, int) and isinstance(b, int):
        return int(a / b) if b else 0
    return a / b if b else 0.


def weapon_size(mass):
    return next((name for name, limit in SIZES if mass <= limit), '')


def generic_names():
    """Every icon name getTierIcon can build without an authored iconType."""
    names = {'air_torpedo', 'atgm_type2_x2', 'multibarrel_gun', 'machine_gun', 'missile_air_to_earth',
             'missile_air_to_air', 'missile_air_to_air_group', 'ltc'}
    for kind in ('bombs', 'mines', 'rockets', 'nar', 'turrets', 'smoke'):
        for size, _ in SIZES:
            names.update((f'{kind}_{size}', f'{kind}_{size}_group'))
    return names


def tier_icon(weaponry, items):
    """weaponryPresetsParams.getTierIcon."""
    if weaponry.get('iconType') is not None:
        return weaponry['iconType']
    trigger = weaponry.get('tType') or weaponry.get('trigger')
    group = items > 1
    block = (weaponry.get('amountPerTier') or 0) > 1
    if trigger == 'torpedoes':
        return 'air_torpedo'
    if trigger == 'atgm':
        return 'atgm_type2_x2'
    if trigger in GUN_TRIGGERS:
        return 'multibarrel_gun' if block or group else 'machine_gun'
    if trigger == 'agm':
        return 'missile_air_to_earth'
    if trigger == 'aam':
        return 'missile_air_to_air_group' if block or group else 'missile_air_to_air'
    if trigger == 'flares':
        return 'ltc'
    if not trigger:
        return None
    size = weapon_size(weaponry['massKg'])
    kind = 'nar' if block and trigger == 'rockets' else trigger
    return f'{kind}_{size}_group' if block or group else f'{kind}_{size}'


class Icons:
    def __init__(self, read):
        self.read = read  # weapon file reader (aircraft_loadouts.Compiler.read)

    def params(self, blk):
        """getWeaponBlkParams: final weapon file, its path and the rounds of the container chain."""
        bullets, depth = 1, 0
        while True:
            document = self.read(blk)
            bullets = bullets * first(document.get('bullets', 1))
            if document.get('container') and 'blk' in document and depth < 8:
                blk, depth = document['blk'], depth + 1
                continue
            return document, blk, bullets

    def preset_weapons(self, vehicle, preset):
        """getWeaponsByTypes for an authored preset file (isCommon false)."""
        settings = vehicle.get('WeaponSlots') or {}
        count = int(first(settings.get('weaponsSlotCount', MIN_TIERS_COUNT)))
        slots = [s for s in rows(settings.get('WeaponSlot')) if 'tier' in s]
        if not slots:
            result = []
            for weapon in rows(preset.get('Weapon')):
                if weapon not in result:
                    result.append(dict(weapon))
            return result
        result = []
        for reference in rows(preset.get('Weapon')):
            slot = next((s for s in slots if s['index'] == reference.get('slot')), None)
            choice = slot and next((p for p in rows(slot.get('WeaponPreset')) if p.get('name') == reference.get('preset')), None)
            if choice:
                self.slot_weapons(result, slot, choice, count)
        return result

    @staticmethod
    def slot_weapons(result, slot, choice, count):
        """addSlotWeaponsFromPreset: the weapons of one pylon option, equal mounts merged."""
        same = ('slot', 'tier', 'presetId', 'blk', 'dm', 'flash', 'emitter')
        for weapon in rows(choice.get('Weapon')):
            value = dict(weapon, presetId=choice['name'], slot=slot['index'],
                         tier=slot.get('tier', count - 1 - slot['index']), iconType=choice.get('iconType'),
                         showInWeaponMenu=choice.get('showInWeaponMenu', False))
            match = next((w for w in result if all(w.get(k) == value.get(k) for k in same)), None)
            if match is None:
                result.append(value)
            else:
                match['bullets'] = match.get('bullets', 1) + value.get('bullets', 1)

    def by_trigger(self, weapons, config=None):
        """addWeaponsFromBlk, regrouped by trigger as getPresetView does: {trigger: {weapon: item}}."""
        types, order = {}, []
        for weapon in weapons:
            if weapon.get('dummy') or (weapon.get('triggerGroup') == 'commander' and weapon.get('bullets') is None):
                continue
            if not weapon.get('blk'):
                continue
            document, path, bullets = self.params(weapon['blk'])
            trigger = weapon.get('trigger')
            kind, tag = ('turrets' if weapon.get('turret') is not None else 'container_item'), 'bullet'
            if document.get('rocketGun'):
                kind = '' if not trigger else {'agm': 'agm', 'atgm': 'agm', 'aam': 'aam', 'flares': 'flares', 'chaffs': 'chaffs',
                                               'countermeasures': 'countermeasures'}.get(trigger, 'rockets')
                if weapon.get('triggerGroup') == 'smoke':
                    kind = 'smoke'
                tag = 'rocket'
            elif document.get('bombGun'):
                kind, tag = {'mines': 'mines', 'guided bombs': 'guided bombs'}.get(trigger, 'bombs'), 'bomb'
            elif document.get('torpedoGun'):
                kind, tag = 'torpedoes', 'torpedo'
            elif trigger in BULLET_TRIGGERS:
                kind = 'countermeasures' if trigger == 'countermeasures' else 'guns'
            elif not weapon.get('showInWeaponMenu', False) and any(document.get(k) for k in MODULE_KINDS):
                continue
            item = dict(trigger=trigger, num=0, ammo=0, massKg=0, iconType=None, amountPerTier=None, tiers={})
            for entry in (w for c in rows(config) for w in rows(c.get('Weapon'))):
                if str(entry.get('blk', '')).lower() == path.lower():
                    item['iconType'], item['amountPerTier'] = entry.get('iconType'), entry.get('amountPerTier')
                    for tier in rows(entry.get('tier')):
                        item['tiers'][tier['idx']] = dict(amountPerTier=tier.get('amountPerTier'), iconType=tier.get('iconType'))
                    break
            count = weapon.get('bullets', bullets)
            if 'slot' in weapon:
                item['tiers'][weapon['tier']] = dict(amountPerTier=count, iconType=weapon.get('iconType'))
            payload = first(document.get('payload'))
            if isinstance(payload, dict):
                item['massKg'] = payload.get('mass', item['massKg'])
            if kind == 'countermeasures':
                item['massKg'] = document.get('mass', item['massKg'])
            block = first(document.get(tag))
            if kind not in NO_BULLET_TYPES and isinstance(block, dict):
                gun = kind == 'guns'
                item['massKg'] = block.get('mass', item['massKg'])
                item['iconType'] = document.get('iconType') if gun else (
                    item['iconType'] if item['iconType'] is not None else block.get('iconType'))
                item['amountPerTier'] = document.get('amountPerTier') if gun else (
                    item['amountPerTier'] if item['amountPerTier'] is not None else block.get('amountPerTier'))
            name = path.rsplit('/', 1)[-1].removesuffix('.blk')
            group = types.setdefault(trigger, {})
            if trigger not in order:
                order.append(trigger)
            if name not in group:
                group[name] = item
            else:
                for index, tier in item['tiers'].items():
                    known = group[name]['tiers'].get(index)
                    if known is None:
                        group[name]['tiers'][index] = tier
                    elif 'slot' in weapon and known['iconType'] == tier['iconType']:
                        known['amountPerTier'] += tier['amountPerTier']
            group[name]['num'] += 1
            group[name]['ammo'] += count
        return {trigger: types[trigger] for trigger in order}

    def strip(self, vehicle, weapons, config=None):
        """getPresetView + getTiers: the icon of each pylon cell, left to right (None: empty)."""
        count = int(first((vehicle.get('WeaponSlots') or {}).get('weaponsSlotCount', MIN_TIERS_COUNT)))
        types = self.by_trigger(weapons, config)
        total = sum(div(w['ammo'], w['amountPerTier'] if w['amountPerTier'] is not None else 1)
                    for group in types.values() for w in group.values())
        tier = lambda weaponry, items=0: dict(tierId=weaponry.get('tierId', -1),
                                              img=tier_icon(weaponry, items if items > 0 else weaponry['num']))
        result, filled = [], set()
        for trigger, group in types.items():  # getPredefinedTiers
            for weaponry in group.values():
                per = weaponry['amountPerTier'] if weaponry['amountPerTier'] is not None else 1
                for index, authored in weaponry['tiers'].items():
                    cell = min(index, count - 1)
                    if cell in filled:
                        continue
                    filled.add(cell)
                    icon = authored.get('iconType') if authored.get('iconType') is not None else weaponry['iconType']
                    amount = authored.get('amountPerTier') if authored.get('amountPerTier') is not None else per
                    result.append(tier(dict(weaponry, tierId=cell, tType=trigger, iconType=icon), div(weaponry['num'], amount)))
        if result:
            result.extend(dict(tierId=cell) for cell in range(count) if cell not in filled)
        else:
            spare = []
            middle = math.ceil(count / 2) - 1

            def indexed(tiers, placed):
                if placed == 0:
                    delta = math.ceil(len(tiers) / 2) - 1
                    for i, value in enumerate(tiers):
                        value['tierId'] = middle - (delta - i)
                else:
                    if len(tiers) % 2:
                        spare.append(tiers.pop())
                    half, delta = len(tiers) // 2, math.ceil(placed / 2)
                    for i in range(half):
                        tiers[i]['tierId'] = middle + delta + i
                        tiers[i + half]['tierId'] = middle - delta - i
                return tiers

            def distribution(weaponry, central):
                even = weaponry['num'] % 2 == 0
                if total > count:
                    if not central and even:
                        value = tier(weaponry, div(weaponry['num'], 2))
                        return [value, dict(value)]
                    return [tier(weaponry)]
                cells, i = [], 0
                while i < weaponry['num']:
                    if central and even and i == div(weaponry['num'], 2):
                        cells.append(dict(tierId=-1))
                    cells.append(tier(weaponry, 1))
                    i += 1
                return cells

            for order in GROUP_ORDER:
                for trigger in order:
                    if trigger not in types:
                        continue
                    group = []
                    for kind in order:
                        for weaponry in types.get(kind, {}).values():
                            weaponry = dict(weaponry, tType=kind)
                            per = weaponry['amountPerTier']
                            if per is None:
                                group.append(weaponry)
                                continue
                            whole, rest = div(weaponry['num'], per), weaponry['num'] % per
                            if whole > 0:
                                group.append(dict(weaponry, num=whole))
                            if rest > 0:
                                group.append(dict(weaponry, num=rest))
                    group.sort(key=lambda w: (-w['massKg'], -w['ammo']))
                    for weaponry in group:
                        result.extend(indexed(distribution(weaponry, not result), len(result)))
            while len(result) > count:
                spare.append(result.pop(0))
                spare.append(result.pop())
            result.extend(indexed([dict(tierId=-1) for _ in range(len(result), count)], len(result)))
            for value in result:
                if not value.get('img') and spare:
                    value.update((k, v) for k, v in spare.pop().items() if k != 'tierId')
        result.sort(key=lambda value: value['tierId'])
        return [value.get('img') for value in result]

    def option_icon(self, vehicle, slot, choice):
        """Icon of one pylon option, as the editor's cell shows it."""
        count = int(first((vehicle.get('WeaponSlots') or {}).get('weaponsSlotCount', MIN_TIERS_COUNT)))
        weapons = []
        self.slot_weapons(weapons, slot, choice, count)
        cell = min(slot.get('tier', count - 1 - slot['index']), count - 1)
        cells = self.strip(vehicle, weapons)
        return cells[cell] if cell < len(cells) else None


@lru_cache(maxsize=1)
def reader():
    from aircraft_loadouts import Compiler
    from input_paths import ROOT
    return Compiler(ROOT / 'references', {})


@lru_cache(maxsize=64)
def describe(name):
    """{'presets': {preset id: [icon or None per pylon cell]}, 'options': {(slot, option id): icon}} of one vehicle.

    Empty when the build's raw weapon files are not at hand: the interface then shows text only."""
    import json
    from input_paths import ROOT
    compiler = reader()
    try:
        vehicle = json.loads((ROOT / 'references/prop-vehicles' / (name + '.blkx')).read_bytes())
    except (OSError, ValueError):
        return dict(presets={}, options={})
    icons = Icons(compiler.read)
    presets, options = {}, {}
    for preset in rows((vehicle.get('weapon_presets') or {}).get('preset')):
        try:
            document = compiler.read_preset(preset['blk'])
            presets[preset['name']] = icons.strip(vehicle, icons.preset_weapons(vehicle, document), preset.get('weaponConfig'))
        except (OSError, ValueError, KeyError, TypeError):
            continue
    for slot in rows((vehicle.get('WeaponSlots') or {}).get('WeaponSlot')):
        if 'tier' not in slot:
            continue
        for choice in rows(slot.get('WeaponPreset')):
            if choice.get('iconType') is not None:
                continue  # authored icon: already in the compiled profile
            try:
                options[(slot['index'], choice['name'])] = icons.option_icon(vehicle, slot, choice)
            except (OSError, ValueError, KeyError, TypeError):
                continue
    return dict(presets=presets, options=options)
