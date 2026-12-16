"""Start state of one jet's countermeasure guns, made by the game's own loaders.

Usage: cm_unit_image.py OUT_DIR [UNIT,UNIT...]          write UNIT.cmi for each jet (default all)
       cm_unit_image.py --show UNIT                     print what was built for one jet

The game's routines run in Unicorn on an empty address space (layout below, shared with
core/cm_layout.h): launcher parameters 1413f6890 (constructor) and 1413f6d40 (loader, with
its configuration reads answered from the launcher file), ammunition entry 1413edb50, shot
interval 1413f6c10, gun 1413ddf20, registration 1414cffc0, count 1413deb50. The mount
loader's own stores (14145ed70) are applied by hand, each with its address next to it.

Inputs, all from installed 2.61.0.71 data: outputs/seeker-cm/cm-catalogue.json.gz (launcher
files), cm-assembly-common.jsonl (mounts in assembled order), cm-loaded-emitter-frames.json.gz
(mount frames), decoy-packets (property, geometry and mass records of the 24 decoys).

A .cmi file is the non-zero part of the memory: 'CMI1', then runs {address u64, size u32,
bytes}, then a JSON tail with the gun list (u32 length at the very end). Group counts are 0:
the core fills them from the slider.
"""
import gzip
import json
import struct
import sys
from pathlib import Path

import unicorn.x86_const as x

import gun_explore as g
import gun_lift

ROOT = Path(__file__).resolve().parents[3]
CODEX = Path(r'C:\Users\guowe\.codex\worktrees\seeker-cm\WT-FM-Reconstruction\outputs\seeker-cm')
KEPT = ROOT / 'outputs/seeker-cm-recovery/decoy-packets'
LAYOUT = {  # keep equal to core/cm_layout.h
    'gun': (0x300000000, 0x10000), 'params': (0x300010000, 0x10000), 'owner': (0x300020000, 0x8000),
    'fm': (0x300030000, 0x10000), 'args': (0x300040000, 0x1000), 'world': (0x300042000, 0x2000),
    'settings': (0x300044000, 0x1000), 'config': (0x300046000, 0x4000), 'weapons': (0x30004a000, 0x2000),
    'lists': (0x30004c000, 0x3000), 'entry': (0x300050000, 0x4000), 'decoy': (0x300054000, 0x8000),
    'registry': (0x30005c000, 0x2000), 'scene': (0x300060000, 0x20000), 'thread': (0x300080000, 0x1000),
    'stack': (0x300090000, 0x40000), 'heap': (0x300100000, 0x100000),
}
SCENE_ROWS, SCENE_ACTIVE, SCENE_INDEX, SCENE_PUBLISH, SCENE_CAP = 0x100, 0x2100, 0x2500, 0x4000, 1024
SCENE_CAPTURES, SCENE_CHUNK, SCENE_ARRAYS, SCENE_TIME, SCENE_STEP = 0x40, 0x70, 0x80, 0xa0, 0xa4
STEP = 0.02083333395421505
TRIGGER, KIND_ROCKET = 14, 1
# configuration getters of the data block: name in rdx (or r8), default behind r8 (or r9)
GET_REAL, GET_INT, GET_BOOL, GET_STR = 0x1430a7010, 0x1430a5b00, 0x1430a75e0, 0x1430a5290
GET_VECTOR = {0x1430a7ba0: 2, 0x1430a8020: 3, 0x1430a8480: 4}


class Builder(g.Explore):
    def __init__(self):
        g.OBJECTS.clear()
        g.OBJECTS.update(LAYOUT)
        super().__init__({a for a in gun_lift.LEAF})
        self.traced = [self.im.chunk(a)[:2] for a in gun_lift.FUNCTIONS if a not in gun_lift.LEAF]
        self.traced.append(g.BASE_CTOR)
        self.keys = {}
        self.asked = {}
        self.free = []
        self.tracing = True

    def peek(self, address, size):
        if self.im.base <= address < self.image_end:
            for page in {address & ~0xfff, (address + size - 1) & ~0xfff}:
                self.unmapped(self.m, 0, page, 1, 0, None)
        return bytes(self.m.mem_read(address, size))

    def text(self, address):
        raw = bytes(self.m.mem_read(address, 64)) if g.OBJECTS['gun'][0] <= address < 0x300200000 else self.im.read(address, 64)
        return raw.split(b'\0')[0].decode()

    def answer(self, target, ins, address):
        m = self.m
        if target in (GET_REAL, GET_INT, GET_BOOL, GET_STR):
            name, default = self.text(self.reg('rdx')), self.reg('r8')
            size = {GET_REAL: 4, GET_INT: 4, GET_BOOL: 1, GET_STR: 8}[target]
            raw = int.from_bytes(self.peek(default, size), 'little')
            if name in self.keys:
                v = self.keys[name]
                if target == GET_STR:
                    raw = 0  # effect and sound names: no state of the gun depends on them here
                else:
                    raw = g.f32(float(v)) if target == GET_REAL else int(v) & 0xffffffff
                self.asked[name] = v
            if target == GET_REAL:
                m.reg_write(x.UC_X86_REG_XMM0, raw)
            else:
                m.reg_write(x.UC_X86_REG_RAX, raw)
        elif target in GET_VECTOR:
            name, n = self.text(self.reg('r8')), GET_VECTOR[target]
            data = self.peek(self.reg('r9'), 4 * n)
            if name in self.keys:
                data = struct.pack('<%df' % n, *self.keys[name])
                self.asked[name] = self.keys[name]
            m.mem_write(self.reg('rdx'), data)
            m.reg_write(x.UC_X86_REG_RAX, self.reg('rdx'))
        elif target == 0x1400ed210:  # name id in a block's name table: not there
            m.reg_write(x.UC_X86_REG_RAX, 0xffffffff)
        elif target == 0x1430a9b20:  # parameter index: not there
            m.reg_write(x.UC_X86_REG_RAX, 0xffffffff)
        elif target in (g.ALLOCATE, 0x146c07c2c):
            size = (self.reg('rdx' if target == g.ALLOCATE else 'rcx') + 15) & ~15
            if size == 0x810 and self.free:
                pointer = self.free.pop()
            else:
                pointer = LAYOUT['heap'][0] + self.heap_used
                self.heap_used += size
            m.mem_write(pointer, bytes(size))
            m.reg_write(x.UC_X86_REG_RAX, pointer)
        elif target == 0x1403b93b0:  # reload-speed factor of an undamaged weapon (its own default)
            m.reg_write(x.UC_X86_REG_XMM0, g.f32(1.0))
            m.reg_write(x.UC_X86_REG_RAX, 0)
        elif target == 0x1403b5cf0:  # loaded-round component of the entity: none
            m.reg_write(x.UC_X86_REG_RAX, 0xffffffff)
        elif target == 0x1405ee490:  # registration: the scene takes the object out of the wrapper
            scene, wrapper = LAYOUT['scene'][0], self.reg('rdx')
            active = bytes(m.mem_read(scene + SCENE_ACTIVE, SCENE_CAP))
            slot = active.index(0)
            m.mem_write(scene + SCENE_ROWS + 8 * slot, bytes(m.mem_read(wrapper, 8)))
            m.mem_write(scene + SCENE_ACTIVE + slot, b'\1')
            m.mem_write(wrapper + 0x10, b'\1')
            m.reg_write(x.UC_X86_REG_RAX, 0)
        elif target in (0x1405eeaf0, 0x1405ee9f0):  # removal
            scene = LAYOUT['scene'][0]
            rows = struct.unpack('<%dQ' % SCENE_CAP, m.mem_read(scene + SCENE_ROWS, 8 * SCENE_CAP))
            live = bytes(m.mem_read(scene + SCENE_ACTIVE, SCENE_CAP))
            slot = next(i for i in range(SCENE_CAP) if live[i] and rows[i] == self.reg('rcx'))
            m.mem_write(scene + SCENE_ACTIVE + slot, b'\0')
            self.free.append(rows[slot])
            m.reg_write(x.UC_X86_REG_RAX, 0)
            m.reg_write(x.UC_X86_REG_XMM0, 0)
        else:
            return False
        m.reg_write(x.UC_X86_REG_RIP, address + ins.size)
        return True

    def code(self, m, address, size, user):
        if self.tracing and self.in_traced(address):
            ins = self.cache.get(address)
            if ins is None:
                ins = next(self.md.disasm(bytes(m.mem_read(address, size)), address))
                self.cache[address] = ins
            if ins.mnemonic == 'call' and self.answer(self.target(ins), ins, address):
                self.calls.append((address, self.target(ins), 'answered'))
                return
        super().code(m, address, size, user)

    def run(self, entry, stack=(), end=None, **registers):
        """Call a game routine; `end` gives the bounds of one that has no unwind entry."""
        extra = []
        if end:
            extra = [(entry, end)]
        elif not self.in_traced(entry):
            extra = [self.im.chunk(entry)[:2]]
        self.traced += extra
        error, rip = self.start(entry, registers, stack)
        for e_ in extra:
            self.traced.remove(e_)
        if error:
            raise RuntimeError('%x: %s at %x %s' % (entry, error, rip, [tuple(map(hex, w[:2])) for w in self.wild[:2]]))
        return self.m.reg_read(x.UC_X86_REG_RAX)


def leaf_end(b, start):
    """End of a routine without an unwind entry: the first RET at or after every jump target."""
    far, at = start, start
    while True:
        ins = next(b.im.md.disasm(b.im.read(at, 16), at))
        if ins.mnemonic.startswith('j') and ins.op_str.startswith('0x'):
            far = max(far, int(ins.op_str, 16))
        at += ins.size
        if ins.mnemonic == 'ret' and at > far:
            return at


def load_sources():
    cat = json.loads(gzip.open(CODEX / 'cm-catalogue.json.gz').read())
    frames = json.loads(gzip.open(CODEX / 'cm-loaded-emitter-frames.json.gz').read())
    mounts = {r['id']: r for r in map(json.loads, (ROOT / 'outputs/seeker-cm-recovery/cm-assembly-common.jsonl').read_text().splitlines())}
    props = json.loads((KEPT / 'cm-rocket-properties.json').read_text())['profiles']
    inputs = json.loads((KEPT / 'ir-cm-inputs.json').read_text())['profiles']
    # The catalogue keeps a selection of keys; the loaders must see every key of the file.
    for asset, launcher in cat['launchers'].items():
        whole = json.loads(gzip.open(CODEX / 'installed' / (asset[:-4] + '.json.gz')).read())
        launcher['fields'] = {k: v for k, v in whole.items() if not isinstance(v, (dict, list)) or k in ('cmOffset', 'recoilSpeedMul')}
        for option in launcher['options']:
            node = whole
            for step in option['path']:
                node = node[int(step)] if isinstance(node, list) else node[step]
            option['bullet_fields'] = node
    return dict(launchers={k.split('/')[-1]: v for k, v in cat['launchers'].items()},
                model={a['id']: a['model'] for a in cat['aircraft']}, frames=frames['models'], mounts=mounts,
                props={(p['asset'].split('/')[-1], tuple(map(str, p['path']))): p for p in props}, prop_bytes=(KEPT / 'cm-rocket-properties.bin').read_bytes(),
                inputs={(p['asset'].split('/')[-1], tuple(map(str, p['path']))): p for p in inputs}, input_bytes=(KEPT / 'ir-cm-inputs.bin').read_bytes())


def build(b, src, unit):
    """Fill the address space for one jet; returns the description the core needs."""
    at = {k: v[0] for k, v in LAYOUT.items()}
    for name, (base, size) in LAYOUT.items():
        b.m.mem_write(base, bytes(size))
    b.heap_used = 0
    w = b.write
    # ---- the aircraft: the player's own, intact, kind 0, unit id 1, entity 0x401
    w('owner', 0, '<Q', at['registry'] + 0x400)              # vtable: +408 launches a shell
    b.m.mem_write(at['registry'] + 0x400 + 0x408, struct.pack('<Q', 0x141000670))
    w('owner', 8, '<H', 1); w('owner', 0x58, '<B', 7)
    w('owner', 0x88, '<I', (1 << 10) | 1); w('owner', 0x90, '<II', 0x40100, 0x8001)
    w('owner', 0xd08, '<Q', at['fm']); w('owner', 0x10c0, '<Q', at['weapons'])
    w('owner', 0x10a8, '<Q', at['registry'] + 0x300)
    b.m.mem_write(at['registry'] + 0x300, b'')
    w('owner', 0x18a0, '<2f', 1.0, 1.0)                      # scatter factors, 14049019e: 1.0 without modifications
    w('fm', 0x4ea8, '<f', STEP)
    # ---- process objects
    for address, name in ((0x147bbe898, 'world'), (0x147bbde80, 'settings'), (0x147bc0780, 'config')):
        b.image_write(address, struct.pack('<Q', at[name]))
    w('world', 0x1d4, '<f', 1.0)
    w('world', 0x3d8, '<Q', at['registry'] + 0x1000)         # level object: water datum and extent 0
    w('world', 0x400, '<Q', at['registry'] + 0x1800)         # player controller
    w('settings', 0x35, '<B', 1)                             # realistic gunnery
    w('settings', 0x74, '<6f', 1, 1, 1, 1, 1, 1)             # bulletDeltaMultiplier ..TankVert, all 1 in realistic
    w('config', 0x245c, '<B', 1)                             # syncGunRocketLaunch
    w('config', 0x2814, '<f', 1.0); w('config', 0x2d20, '<f', -1.0); w('config', 0x1d84, '<I', 48)
    w('thread', 0x58, '<Q', at['thread'] + 0x100)
    w('thread', 0x100, '<16Q', *[at['thread'] + 0x200] * 16)
    # ---- what the projectile factory 141439a30 needs: class table, allocator, entity of the jet
    table, entities = at['registry'], at['registry'] + 0x200
    b.m.mem_write(table, struct.pack('<IIQ', 0x2c8f7a75, 0, 5))
    b.image_write(0x14803758c, struct.pack('<I', 0))
    b.image_write(0x148037590, struct.pack('<QQ', table, table + 8))
    b.m.mem_write(table + 0x20, struct.pack('<Q', table + 0x30))
    b.m.mem_write(table + 0x30, b''.join(struct.pack('<Q', g.STOP + 0x100 + 8 * k) for k in range(12)))
    b.image_write(0x148036110, struct.pack('<Q', table + 0x20))
    b.m.mem_write(entities, struct.pack('<HHIHHI', 0xffff, 0, 0, 0, 0, 1 << 8))
    b.image_write(0x148037638, struct.pack('<Q', entities))
    b.image_write(0x148037640, struct.pack('<I', 2)); b.image_write(0x148037658, struct.pack('<I', 2))
    b.image_write(0x148037c04, struct.pack('<IQQ', 0, entities + 0x90, entities + 0x80))  # deferred messages; the core empties it each tick
    # ---- decoy property records: one id into the parallel registries
    row = src['mounts'][unit]
    launchers = list(dict.fromkeys(c['blk'] for c in row['cm']))
    types = []                                               # (launcher, path to its rocket block)
    for blk in launchers:
        for o in src['launchers'][blk]['options']:
            types.append((blk, tuple(map(str, o['path']))))
    chunk = at['decoy'] + 0x7000
    for n, (blk, path) in enumerate(types, 1):
        place = at['decoy'] + 0xc00 * (n - 1)
        assert place + 0xc00 <= chunk
        key = (blk, path + ('rocket',))
        p, q = src['props'][key], src['inputs'][key]
        part = {r['kind']: src['input_bytes'][r['offset']:r['offset'] + r['bytes']] for r in q['variants'][0]['regions'] if r['kind'] != 'vector'}
        b.m.mem_write(place, src['prop_bytes'][p['offset']:p['offset'] + 2688])
        b.m.mem_write(place + 0xa80, part['geometry128'])
        b.m.mem_write(place + 0xb00, part['mass_resource72'])
        for k, offset in enumerate((0, 0xa80, 0xb00, None)):
            b.m.mem_write(chunk + 0x100 * k + 8 * n, struct.pack('<Q', place + offset if offset is not None else at['registry'] + 0x1c00))
    for k, registry in enumerate((0x147bac950, 0x147ba33c0, 0x147ba34f0, 0x147ba3620)):
        b.image_write(registry, struct.pack('<Q', chunk + 0x100 * k))
        b.image_write(registry + 0x60, struct.pack('<I', len(types) + 1))
    # ---- ammunition entries: constructor, then the loader 1413edd90
    sets = {}                                                # (launcher, set name) -> [entry address], weights
    end = leaf_end(b, 0x1413edb50)
    for n, (blk, path) in enumerate(types, 1):
        entry = at['entry'] + 0x400 * (n - 1)
        b.run(0x1413edb50, end=end, rcx=entry)
        fields = next(o for o in src['launchers'][blk]['options'] if tuple(map(str, o['path'])) == path)
        bullet, rocket = fields['bullet_fields'], fields['rocket_fields']
        e_ = lambda off, fmt, v: b.m.mem_write(entry + off, struct.pack(fmt, v))
        e_(0, '<i', n); e_(4, '<i', -1)
        e_(0x20, '<f', bullet.get('speed', rocket['startSpeed']))          # 1413ee655
        e_(0x24, '<f', bullet.get('speedDispersion', 0.0))                 # 1413ee6ab; default gameparams, effects only
        e_(0x78, '<f', bullet.get('recoilMultiplier', 1.0))                # 1413ee677
        e_(0x38, '<i', -1)                                                 # 1413ee728 shot effect
        e_(0x70, '<f', bullet.get('maxDeltaAngle', -1.0))                  # 1413ee974
        e_(0x74, '<f', bullet.get('maxDeltaAngleVertical', -1.0))          # 1413ee996
        assert 'shotFreq' not in bullet
        kind = bullet.get('bulletType')
        name = '' if path[0] == 'bullet' else path[0]
        sets.setdefault((blk, name), []).append((entry, kind))
    # ---- guns, in the assembled order; the flat array holds the jet's other guns as blanks
    triggers = row['triggers']
    flat = [i for i, t in enumerate(triggers) if t == 'countermeasures']
    assert len(flat) == len(row['cm']) <= 16
    other = at['lists'] + 0x2f00                             # a gun no event or update matches
    b.m.mem_write(other, bytes(0x100)); b.m.mem_write(other + 0x10, struct.pack('<4i', -1, -1, -1, -1))
    controller, lists = at['weapons'] + 0x2d0, at['lists']
    for field, where, capacity in ((0x00, 0xe00, 64), (0x38, 0, 64), (0x50, 0x200, 64), (0x80 + 0x18 * KIND_ROCKET, 0x400, 64), (0x80 + 0x18 * 10, 0x600, 64), (0x2c0 + 0x18 * TRIGGER, 0x800, 64)):
        b.m.mem_write(controller + field, struct.pack('<QQII', lists + where, 0, 0, capacity))
    b.m.mem_write(controller + 0x68, struct.pack('<QQ', lists + 0xa00, lists + 0xa00 + 0x18 * 24))
    frames = src['frames'][src['model'][unit]]['emitters']
    guns = []
    handler = at['registry'] + 0x380
    b.m.mem_write(handler, struct.pack('<QI', 0x146d9ebc8, 1))             # the Rocket builder of gun+530
    block = at['registry'] + 0x1f00                                        # an empty data block
    ids = at['registry'] + 0x3c0
    b.m.mem_write(ids, struct.pack('<3i', -1, -1, -1))
    for index, (mount, place) in enumerate(zip(row['cm'], flat)):
        gun, params = at['gun'] + 0x1000 * index, at['params'] + 0x1000 * index
        launcher = src['launchers'][mount['blk']]['fields']
        p_ = lambda off, fmt, *v: b.m.mem_write(params + off, struct.pack(fmt, *v))
        r_ = lambda off, fmt: struct.unpack(fmt, b.m.mem_read(params + off, struct.calcsize(fmt)))[0]
        b.run(0x1413f6890, end=leaf_end(b, 0x1413f6890), rcx=params)
        b.run(0x1413ddf20, rcx=gun, rdx=params, r8=at['owner'])            # 1414626fa
        h_ = lambda off, fmt, *v: b.m.mem_write(gun + off, struct.pack(fmt, *v))
        p_(0x24, '<2B', 0, 0); p_(0x28, '<f', 0.0)                         # longSalvo, turretLongSalvo, salvoRndK
        h_(0x4d8, '<B', 0xff); h_(0x5b9, '<B', 1)                          # 141464277, 1414642a0
        p_(0x470, '<f', 1.0)                                               # spread, 1414642f3
        p_(0x4c8, '<3B', mount['external'], mount['separate'], 0); p_(0x4cc, '<i', 2)
        b.keys = launcher
        b.run(0x1413f6d40, rcx=params, rdx=block)                          # 1414643a4
        b.keys = {}
        h_(0x4d4, '<f', r_(0x8c, '<f'))                                    # shotFreq, 14146488f
        if mount['bullets'] > 0: p_(0x9c, '<i', mount['bullets'])          # 141464979
        p_(0x530, '<B', 0)
        names = sorted({k[1] for k in sets if k[0] == mount['blk']})       # '' (the launcher's own set) first
        assert len(names) <= 2
        p_(0xa8, '<I', len(names))
        for k, name in enumerate(names):
            record = 0xb0 + 0xa0 * k
            pattern = sets[mount['blk'], name]
            p_(record, '<I', len(pattern))
            p_(record + 8, '<%dQ' % len(pattern), *[a for a, _ in pattern])
            p_(record + 0x94, '<4B', 1, 0, 0, 0)
        b.run(0x1413f6c10, rcx=params)                                     # 1414683c2
        h_(0x4dc, '<I', b.m.reg_read(x.UC_X86_REG_XMM0) & 0xffffffff)      # 1414683cc
        frame = frames.get(mount['emitter'])
        bits = frame['frame_bits'] if frame else [0x3f800000, 0, 0, 0, 0x3f800000, 0, 0, 0, 0x3f800000, 0, 0, 0]
        h_(0x98, '<12I', *bits); h_(0xc8, '<12I', *bits)                   # 14146a158, 141464518
        h_(0x530, '<Q', handler)                                           # 141437680
        # registration: the flat array first gets the guns mounted before this one
        count = struct.unpack('<I', b.m.mem_read(controller + 0x48, 4))[0]
        while count < place:
            b.m.mem_write(lists + 8 * count, struct.pack('<Q', other)); count += 1
        b.m.mem_write(controller + 0x48, struct.pack('<I', count))
        b.run(0x1414cffc0, [ids, 3, gun], rcx=controller, rdx=TRIGGER, r8=10, r9=index)
        h_(0x52a, '<B', 0); h_(0x642, '<B', 0)                             # 14146a10b, 14146a112
        b.run(0x1413deb50, rcx=gun, rdx=r_(0x9c, '<i'))                    # 14146a174
        h_(0x3e0, '<i', -1)                                                # 14146a17e
        guns.append(dict(flat=struct.unpack('<i', b.m.mem_read(gun + 0x1c, 4))[0], emitter=mount['emitter'], found=frame is not None,
                         launcher=mount['blk'], capacity=r_(0x9c, '<i'), separate=int(mount['separate']), belt=r_(0x1a, '<B'),
                         groups=[[kind for _, kind in sets[mount['blk'], name]] for name in names],
                         interval=struct.unpack('<f', b.m.mem_read(gun + 0x4dc, 4))[0]))
        assert guns[-1]['flat'] == place, (guns[-1], place)
    count = struct.unpack('<I', b.m.mem_read(controller + 0x48, 4))[0]
    while count < len(triggers):
        b.m.mem_write(lists + 8 * count, struct.pack('<Q', other)); count += 1
    b.m.mem_write(controller + 0x48, struct.pack('<I', count))
    # ---- the scene of decoys and the projectile pass's own arguments
    s = at['scene']
    level = at['registry'] + 0x1000
    b.m.mem_write(s + SCENE_CAPTURES, struct.pack('<5Q', s + 0x38, s + SCENE_TIME, s + SCENE_STEP, s + 0xa8, 0))
    b.m.mem_write(s + 0x30, struct.pack('<QQ', s + SCENE_CAPTURES, level))
    b.m.mem_write(s + SCENE_CHUNK, struct.pack('<HHIQ', 0, 0, 0, s + SCENE_ARRAYS))
    b.m.mem_write(s + SCENE_ARRAYS, struct.pack('<3Q', s + SCENE_ROWS, s + SCENE_ACTIVE, s + SCENE_INDEX))
    b.m.mem_write(s + SCENE_STEP, struct.pack('<f', STEP))
    b.image_write(0x147b99888, struct.pack('<QQI', 0, s + SCENE_PUBLISH, SCENE_CAP))
    b.m.mem_write(LAYOUT['stack'][0], bytes(LAYOUT['stack'][1]))
    b.m.mem_write(LAYOUT['heap'][0], bytes(b.heap_used))
    b.heap_used = 0
    return dict(unit=unit, guns=guns, flat_count=len(triggers), types=[[t[0], '/'.join(t[1])] for t in types],
                kinds={'/'.join((t[0],) + ('/'.join(t[1]),)): next(o for o in src['launchers'][t[0]]['options'] if tuple(map(str, o['path'])) == t[1])['bullet_fields'].get('bulletType') for t in types})


# writable image pages the routines read or write; the rest of .data is never touched
# every .data page the lowered routines name (core/gun_lowered.json), plus the rest of the
# scatter table that starts at 147b24800
def named_pages():
    named = json.loads((Path(__file__).resolve().parents[1] / 'core/gun_lowered.json').read_text())['dynamic_globals']
    return sorted({int(k, 16) & ~0xfff for k in named} | {0x147b25000, 0x147b26000})


TABLES = (0x146d9e000,)  # read-only: the Rocket builder's vtable 146d9ebc8, reached only through gun+530


def image_pages(b):
    for page in named_pages() + list(TABLES):
        b.unmapped(b.m, 0, page, 1, 0, None)
    return sorted(p for p in b.initial if b.im.section(p) == '.data' or p in TABLES)


def runs(data, base, gap=32):
    """Non-zero runs of a block, joined over short gaps."""
    out, at, n = [], 0, len(data)
    while at < n:
        while at < n and not data[at]: at += 1
        if at >= n: break
        end = last = at
        while end < n and end - last <= gap:
            if data[end]: last = end
            end += 1
        out.append((base + at, data[at:last + 1]))
        at = last + 1
    return out


def write(b, out, info):
    body = b''
    for name, (base, size) in LAYOUT.items():
        if name in ('stack', 'heap'): continue
        for address, data in runs(bytes(b.m.mem_read(base, size)), base):
            body += struct.pack('<QI', address, len(data)) + data
    pages = image_pages(b)
    for page in pages:
        for address, data in runs(bytes(b.m.mem_read(page, 0x1000)), page) or [(page, bytes(8))]:  # a zero page is still a page
            body += struct.pack('<QI', address, len(data)) + data
    tail = json.dumps(dict(info, pages=pages), separators=(',', ':')).encode()
    out.write_bytes(b'CMI1' + body + struct.pack('<QI', 0, 0) + tail + struct.pack('<I', len(tail)))


def main():
    src = load_sources()
    b = Builder()
    if sys.argv[1] == '--show':
        info = build(b, src, sys.argv[2])
        print(json.dumps(info, indent=1))
        params = LAYOUT['params'][0]
        print('keys read:', b.asked)
        print('params', {hex(o): struct.unpack(f, b.m.mem_read(params + o, 4))[0] for o, f in
                         ((0x84, '<f'), (0x88, '<f'), (0x8c, '<f'), (0x90, '<f'), (0x9c, '<i'), (0xa0, '<i'), (0x470, '<f'), (0x48c, '<f'), (0x4c0, '<f'), (0x4f8, '<f'), (0x528, '<f'))})
        print('pages', [hex(p) for p in image_pages(b)])
        return 0
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    units = sys.argv[2].split(',') if len(sys.argv) > 2 else sorted(u for u, r in src['mounts'].items() if r['cm'])
    total = 0
    for unit in units:
        info = build(b, src, unit)
        write(b, out / (unit + '.cmi'), info)
        total += (out / (unit + '.cmi')).stat().st_size
    print('%d jets, %d bytes' % (len(units), total))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
