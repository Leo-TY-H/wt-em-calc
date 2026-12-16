"""Mechanically lower the countermeasure gun's shot path to labelled C++.

Stage 2, slice 2 (specs/stage2-core-design.md section 10). The routines listed in FUNCTIONS
are translated instruction by instruction with the existing lowering class
(radar_observation_lift.Lower), extended here for general integer code:

  - every call that is not to another lowered routine becomes `service(m, target, site)`,
    direct or through a register or a vtable slot; the core decides what a target is;
  - a jump out of the routine is a tail call; a jump through a register is resolved against
    the routine's own jump table when one is found, else it is a tail call;
  - an instruction the model does not cover is not an error at generation time: it becomes
    a dependency stop at run time (`m.failed`), and is listed in the report.

Usage: gun_lift.py REFERENCE_REPO ACES_EXE [OUT.cpp]
Writes fm-port/seeker-cm/core/gun_lowered.cpp by default and prints a report.
"""
import hashlib
import json
import re
import struct
import sys
from pathlib import Path

import capstone as cs

from common import ROOT, current_pe
from radar_observation_lift import Lower, REGISTERS

FUNCTIONS = {
    0x1413e34d0: 'gun_update', 0x1413e6310: 'gun_update_body', 0x1413e7ba0: 'gun_shot',
    0x14144ad90: 'gun_status_refresh', 0x14144b210: 'gun_pylon_ready', 0x1413de930: 'gun_can_fire',
    0x140fccd30: 'owner_send_launch', 0x14102d3c0: 'owner_launch_packet', 0x1413dee60: 'gun_create',
    0x141448850: 'gun_create_gate', 0x1414377e0: 'launch_dispatch', 0x141000670: 'owner_accept_launch',
    0x141448a10: 'gun_build_projectile', 0x1413e1f50: 'gun_refresh_disabled',
    # the launch chain behind the dispatcher
    0x14143bec0: 'rocket_record', 0x1414361b0: 'launch_record', 0x141436160: 'launch_attachment',
    0x141448ff0: 'gun_attachment', 0x14144a020: 'gun_attachment_frame', 0x14143bee0: 'rocket_event',
    0x1414374d0: 'launch_event', 0x14143bf00: 'rocket_factory', 0x141439a30: 'rocket_create',
    0x141437c10: 'projectile_setup', 0x141439410: 'launch_notify', 0x1413deea0: 'gun_count_down',
    0x1414cffc0: 'controller_register_gun',
    # the decoy object: constructor, reset, property binding
    0x14141d8e0: 'shell_construct', 0x14141de80: 'shell_reset', 0x1414174a0: 'rocket_bind_properties',
    0x1414197e0: 'rocket_method_a', 0x141419950: 'rocket_method_b',
    # the launch event at the owner, down to the notification
    0x141000790: 'owner_shell_launched', 0x141448b30: 'gun_shell_launched',
    # its setup: guidance gate, launch velocity and variation, first frame record
    0x14142ea50: 'rocket_physics_init', 0x141416040: 'rocket_setup', 0x141424cf0: 'shell_first_frame',
    0x143459340: 'frame_interpolate', 0x14142f3c0: 'shell_start', 0x143c40380: 'launch_velocity',
    0x143c40890: 'launch_quaternion',
    # the request queue, the round counter of +a8, and two small getters
    0x1413e13d0: 'gun_queue', 0x14144ed10: 'gun_rounds', 0x1413df9e0: 'entry_properties', 0x1413ef8f0: 'gun_external',
    0x1413ef750: 'gun_mass', 0x1413ef900: 'gun_drag',
    # the projectile pass over all decoys, and one decoy's frame with its lifetime test
    0x140308040: 'move_rockets', 0x141413990: 'rocket_frame', 0x14141ee10: 'shell_frame', 0x14084b000: 'vector_is_bad',
    0x1413d4410: 'rocket_path_length', 0x1400ec570: 'leaf_false',
    # the decoy's movement: virtual +110, the fixed-step scheduler, one step, forces, body
    0x141412fb0: 'rocket_advance', 0x1414242e0: 'shell_catch_up', 0x141424600: 'shell_visual_frame',
    0x141424910: 'visual_position', 0x1414133b0: 'rocket_step', 0x141412180: 'rocket_forces',
    0x1414251a0: 'shell_body', 0x143456880: 'body_dynamics', 0x14143df10: 'rocket_star',
    0x1414282c0: 'shell_assist',
    0x143c3f880: 'aero_coefficients', 0x143c3fae0: 'aero_forces', 0x143c3fe00: 'motor_thrust', 0x140640130: 'curve_at',
    0x14023b4a0: 'handle_refresh', 0x140c3f460: 'fx_140c3f460', 0x140c3f570: 'fx_140c3f570',
    # dispersion, and admission with its active list
    0x1413e1110: 'gun_dispersion', 0x1437d95c0: 'dispersion_direction', 0x1413e18f0: 'gun_admit',
    0x1414d0e80: 'active_list_add', 0x1414d0f10: 'active_list_remove',
    # small gun methods the routines above call
    0x1413df650: 'gun_method_a8', 0x14144d6d0: 'gun_damaged', 0x14144ee60: 'gun_model_available',
    0x1404ecc60: 'frame_blend', 0x14144ac70: 'gun_emitter_bits', 0x140fdebd0: 'owner_float',
    0x1413de530: 'gun_available', 0x1413df120: 'gun_shot_delay', 0x1413de780: 'gun_method_c8',
    0x14039c890: 'frame_from_doubles', 0x1413efa20: 'gun_angular_rate', 0x1413f0e20: 'gun_capacity',
    0x1414158d0: 'rocket_properties', 0x1413ef960: 'gun_entry',
}
# routines without an unwind entry: explicit end addresses
LEAF = {0x14039c890: 0x14039ca14, 0x1413efa20: 0x1413efa30, 0x1413f0e20: 0x1413f0e37,
        0x1414158d0: 0x1414158d8, 0x1413ef960: 0x1413efa12, 0x1413d4410: 0x1413d4419, 0x1400ec570: 0x1400ec573,
        0x1413df9e0: 0x1413dfa3f, 0x1413ef8f0: 0x1413ef8ff, 0x1413ef750: 0x1413ef8e2, 0x1413ef900: 0x1413ef925}
# an access at a constant distance from the stack pointer: the frame is checked once on entry
STACK = re.compile(r'm\.(readv?|writev?)\(\(m\.g\[4\]([+-]0x[0-9a-f]+ull)?\),')


def local_form(text):
    """The base translation's vector text in terms of gun_lift::Vec."""
    text = re.sub(r'Vector\{\{([^{}]*)\}\}', r'Vec::of(\1)', text)
    text = re.sub(r'=\{\{([^{}]*)\}\};', r'=Vec::of(\1);', text)
    text = re.sub(r'\bVector\b', 'Vec', text)
    text = re.sub(r'([\w.\[\]]+)\.v\[(\d)\]=([^;]+);', r'\1.u(\2,\3);', text)
    return re.sub(r'\.v\[(\d)\]', r'.u(\1)', text)


SIGN = {'js': 'm.sign', 'jns': '!m.sign'}


class GunLower(Lower):
    def __init__(self, pe):
        super().__init__(pe, FUNCTIONS, {}, 'core/gun_machine.h', 'gun_lift')
        self.unsupported = []
        self.services = set()
        self.tables = {}
        self.bounds = {}

    def address(self, ins, op):
        mem = op.mem
        if mem.base == cs.x86.X86_REG_RIP and ins.mnemonic == 'lea':
            address = ins.address + ins.size + mem.disp
            section = next((s for s in self.pe.sections if s['va'] <= address < s['va'] + max(s['size'], s['virtual_size'])), None)
            if section and section['name'] == '.rdata':
                # an address taken of immutable data: keep the bytes that follow it available
                size = min(64, section['va'] + section['size'] - address)
                if size > 0:
                    self.constants[(address, size)] = self.pe.read(address, size)
            elif section and section['name'] == '.data':
                self.globals[hex(address)] = max(8, self.globals.get(hex(address), 0))
        return super().address(ins, op)

    def literal(self, ins, op):
        """Bytes of an operand in the executable's immutable data, or None."""
        if op.type != cs.x86.X86_OP_MEM or op.mem.base != cs.x86.X86_REG_RIP or op.mem.index or op.mem.segment:
            return None
        address = ins.address + ins.size + op.mem.disp
        section = next((s for s in self.pe.sections if s['va'] <= address < s['va'] + s['size']), None)
        return self.pe.read(address, op.size) if section and section['name'] == '.rdata' else None

    def scalar(self, ins, op):
        data = self.literal(ins, op)
        return super().scalar(ins, op) if data is None else self.integer(int.from_bytes(data, 'little'))

    def vector(self, ins, op):
        data = self.literal(ins, op)
        if data is None:
            return super().vector(ins, op)
        words = struct.unpack('<4I', data.ljust(16, b'\0')[:16])
        return 'Vector{{%s}}' % ','.join('0x%xu' % w for w in words)

    def stop(self, ins, why):
        self.unsupported.append('%x %s %s (%s)' % (ins.address, ins.mnemonic, ins.op_str, why))
        return 'm.failed=true;return false; // not modelled: %s' % why.replace('\n', ' ')

    def emit(self, ins):
        k = ins.mnemonic
        o = ins.operands
        site = self.integer(ins.address)
        try:
            get = lambda i: self.scalar(ins, o[i])
            vec = lambda i: self.vector(ins, o[i])
            put = lambda v: self.store(ins, o[0], v)
            if k in ('nop', 'cld'):
                return ''
            if k == 'mov' and ins.op_str.endswith('gs:[0x58]'):
                return put('m.read(thread_block+0x58,8)')  # the thread block's TLS array pointer
            if any(op.type == cs.x86.X86_OP_MEM and op.mem.segment for op in o):
                return self.stop(ins, 'segment')
            if k.startswith('lock '):
                # one thread runs the core, so a locked operation is the plain one
                k = k[5:]
            elif k == 'rep stosd':
                return 'if(!store_dwords(m))return false;'
            elif ins.prefix[0]:
                return self.stop(ins, 'prefix')
            if k == 'xadd':
                return '{U64 old=' + get(0) + ',value=m.addsub(old,' + get(1) + f',{o[0].size},false);' + self.store(ins, o[1], 'old') + self.store(ins, o[0], 'value') + '}'
            if k == 'cmpxchg':
                return ('{U64 old=' + get(0) + f',expected=m.reg(0,{o[0].size},0);m.compare(expected,old,{o[0].size});'
                        + 'if(m.zero){' + self.store(ins, o[0], get(1)) + '}else{' + f'm.reg(0,{o[0].size},0,old);' + '}}')
            if k == 'xchg':
                return '{U64 a=' + get(0) + ',b=' + get(1) + ';' + self.store(ins, o[0], 'b') + self.store(ins, o[1], 'a') + '}'
            if k == 'bt':
                return 'm.carry=((' + get(0) + '>>(' + get(1) + f'&{o[0].size * 8 - 1}ull))&1)!=0;'
            if k in ('add', 'sub', 'inc', 'dec', 'and', 'or', 'xor') and ins.mnemonic.startswith('lock '):
                class Plain:  # reuse the base translation under the plain mnemonic
                    pass
                plain = Plain(); plain.mnemonic = k; plain.operands = o; plain.address = ins.address; plain.size = ins.size
                plain.op_str = ins.op_str; plain.reg_name = ins.reg_name; plain.prefix = [0, 0, 0, 0]
                return super().emit(plain)
            if k in SIGN:
                return f'if({SIGN[k]})goto L{o[0].imm:x};'
            if k in ('sets', 'setns'):
                return put('(' + SIGN['j' + k[3:]] + ')')
            if k in ('cmovs', 'cmovns'):
                return '{U64 value=' + get(1) + f';if({SIGN["j" + k[4:]]})' + put('value') + ('else ' + put(get(0)) if o[0].size == 4 else '') + '}'
            if k == 'call':
                if o[0].type == cs.x86.X86_OP_IMM:
                    target = o[0].imm
                    self.calls.add(hex(target))
                    if target in self.functions:
                        return f'm.push({self.integer(ins.address + ins.size)});if(!direct(m,{self.functions[target]}))return false;'
                    self.services.add(target)
                    return f'if(!service(m,{self.integer(target)},{site}))return false;'
                # through a register or a vtable slot: a lowered routine runs with the game's own
                # return address on the stack, anything else is a service
                return ('{U64 target=' + get(0) + f';if(is_lowered(target)){{bool known=false;m.push({self.integer(ins.address + ins.size)});'
                        + 'if(!lowered(m,target,known))return false;}'
                        + f'else if(!service(m,target,{site}))return false;' + '}')
            if k == 'jmp':
                if o[0].type == cs.x86.X86_OP_IMM:
                    lo, hi = self.current
                    if lo <= o[0].imm < hi:
                        return 'goto L' + format(o[0].imm, 'x') + ';'
                    return f'return tail(m,{self.integer(o[0].imm)},{site});'
                table = self.tables.get(ins.address)
                text = '{U64 target=' + get(0) + ';'
                if table:
                    text += 'switch(target){' + ''.join(f'case {self.integer(t)}:goto L{t:x};' for t in sorted(set(table))) + 'default:break;}'
                return text + f'return tail(m,target,{site});' + '}'
            if k in ('movdqu', 'movupd', 'movapd'):
                if o[0].type == cs.x86.X86_OP_MEM:
                    return f'm.writev({self.address(ins, o[0])},{vec(1)},16);'
                return vec(0) + '=' + vec(1) + ';'
            if k == 'comiss':
                return f'm.compare({vec(0)}.f(0),{vec(1)}.f(0));'
            if k == 'movsx':
                return put(f'extend_signed({get(1)},{o[1].size})')
            if k == 'neg':
                return '{U64 value=m.addsub(0,' + get(0) + f',{o[0].size},true);' + put('value') + '}'
            if k == 'cdq':
                return 'm.reg(2,4,0,(m.reg(0,4,0)&0x80000000ull)?0xffffffffull:0ull);'
            if k == 'cdqe':
                return 'm.reg(0,8,0,extend_signed(m.reg(0,4,0),4));'
            if k in ('div', 'idiv') and o[0].size == 4:
                return '{U64 divisor=' + get(0) + f';if(!divide(m,divisor,{str(k == "idiv").lower()}))return false;' + '}'
            if k == 'cvttsd2si':
                return put(f'truncate_double({vec(1)}.d(),{o[0].size})')
            if k == 'sbb':
                return '{U64 value=subtract_borrow(m,' + get(0) + ',' + get(1) + f',{o[0].size});' + put('value') + '}'
            if k == 'adc':
                return '{U64 value=add_carry(m,' + get(0) + ',' + get(1) + f',{o[0].size});' + put('value') + '}'
            if k == 'xchg' and o[0].type == cs.x86.X86_OP_REG and o[1].type == cs.x86.X86_OP_REG:
                return '{U64 a=' + get(0) + ',b=' + get(1) + ';' + self.store(ins, o[0], 'b') + self.store(ins, o[1], 'a') + '}'
            if k == 'ucomisd':
                return f'compare_double(m,{vec(0)}.d(),{vec(1)}.d());'
            if k in ('xorpd', 'andpd', 'orpd'):
                return f'{vec(0)}=bits({vec(0)},{vec(1)},{dict(andpd=0, orpd=1, xorpd=2)[k]});'
            if k == 'rol':
                return '{U64 value=rotate_left(m,' + get(0) + ',' + get(1) + f',{o[0].size});' + put('value') + '}'
            if k == 'bt' and o[1].type == cs.x86.X86_OP_IMM:
                return 'm.carry=((' + get(0) + '>>' + str(o[1].imm & 63) + ')&1)!=0;'
            if k == 'popcnt':
                return '{U64 value=' + get(1) + f'&Machine::mask({o[1].size});m.carry=m.sign=m.overflow=false;m.zero=value==0;' + put('U64(__builtin_popcountll(value))') + '}'
            if k == 'roundsd':
                return f'{vec(0)}.d(0,round_double({vec(1)}.d(),{o[2].imm & 3}u));'
            if k == 'cmpneqss':
                return f'{vec(0)}.v[0]={vec(0)}.f(0)=={vec(1)}.f(0)?0u:0xffffffffu;'
            if k == 'sqrtsd':
                return f'{vec(0)}.d(0,__builtin_sqrt({vec(1)}.d()));'
            if k == 'movhlps':
                return f'{vec(0)}.q(0,{vec(1)}.q(1));'
            if k == 'mul' and o[0].size == 8:
                return '{unsigned __int128 value=(unsigned __int128)m.g[0]*(' + get(0) + ');m.g[0]=(U64)value;m.g[2]=(U64)(value>>64);m.carry=m.overflow=m.g[2]!=0;}'
            if k == 'int3':
                return 'm.failed=true;return false;'
            return super().emit(ins)
        except ValueError as exc:
            return self.stop(ins, str(exc))

    def jump_table(self, instructions, j, lo, hi, starts):
        """Targets of `jmp reg` when the routine indexes a table of 32-bit offsets just before it."""
        for back in range(1, 7):
            if j - back < 0:
                break
            i = instructions[j - back]
            if i.mnemonic == 'lea' and len(i.operands) == 2 and i.operands[1].type == cs.x86.X86_OP_MEM and i.operands[1].mem.base == cs.x86.X86_REG_RIP:
                table = i.address + i.size + i.operands[1].mem.disp
                targets = []
                for n in range(64):
                    try:
                        data = self.pe.read(table + 4 * n, 4)
                    except ValueError:
                        break
                    if not data or len(data) < 4:
                        break
                    target = (table + struct.unpack('<i', data)[0]) & 0xffffffffffffffff
                    if not (lo <= target < hi) or target not in starts:
                        break
                    targets.append(target)
                if targets:
                    self.constants[(table, 4 * len(targets))] = self.pe.read(table, 4 * len(targets))
                return targets
        return []

    def function(self, start, name):
        bounds = (start, LEAF[start]) if start in LEAF else self.pe.function(start)
        if bounds is None or bounds[0] != start:
            raise ValueError('Function start mismatch %x' % start)
        lo, hi = bounds[0], bounds[1]
        self.current = (lo, hi)
        code = self.pe.read(start, hi - start)
        self.hashes[hex(start)] = hashlib.sha256(code).hexdigest()
        instructions = list(self.md.disasm(code, start))
        if instructions[-1].address + instructions[-1].size != hi:
            self.unsupported.append('%x routine not decoded to its end' % start)
        self.counts[hex(start)] = len(instructions)
        starts = {i.address for i in instructions}
        targets = {start}
        for j, i in enumerate(instructions):
            if i.mnemonic.startswith('j'):
                op = i.operands[0]
                if op.type == cs.x86.X86_OP_IMM:
                    if op.imm in starts:
                        targets.add(op.imm)
                else:
                    table = self.jump_table(instructions, j, lo, hi, starts)
                    self.tables[i.address] = table
                    targets.update(table)
            if i.mnemonic in ('call', 'jmp', 'ret') or i.mnemonic.startswith('j'):
                if j + 1 < len(instructions):
                    targets.add(instructions[j + 1].address)
        lines = ['bool ' + name + '(Machine& outer){Fast m(outer);']
        for j, i in enumerate(instructions):
            if i.address in targets:
                end = j + 1
                while end < len(instructions) and instructions[end].address not in targets:
                    end += 1
                lines.append(f'L{i.address:x}: if(!m.step({end - j}))return stopped({self.integer(i.address)});')
            body = local_form(STACK.sub(lambda s: 'm.s%s(%s,' % (s.group(1), (s.group(2) or '+0x0ull')), self.emit(i)))
            if i.mnemonic.startswith('j') and i.operands[0].type == cs.x86.X86_OP_IMM and i.mnemonic != 'jmp' and i.operands[0].imm not in starts:
                body = self.stop(i, 'conditional jump out of the routine')
            lines.append(f'// {i.address:x}: {i.mnemonic} {i.op_str}\n' + body)
        lines.append('m.failed=true;return false;}')
        return '\n'.join(lines)

    def source(self):
        text = super().source()
        table = ['bool lowered(Machine& m,U64 target,bool& known){known=true;switch(target){']
        for address, name in self.functions.items():
            table.append(f'case {self.integer(address)}:return {name}(m);')
        table.append('default:known=false;return false;}}')
        table.append('bool is_lowered(U64 target){switch(target){' + ''.join(f'case {self.integer(a_)}:' for a_ in self.functions) + 'return true;default:return false;}}')
        return text.replace('\n}}\n', '\n' + '\n'.join(table) + '\n}}\n')


def main():
    ref, binary = Path(sys.argv[1]), Path(sys.argv[2])
    out = Path(sys.argv[3]) if len(sys.argv) > 3 else ROOT / 'fm-port/seeker-cm/core/gun_lowered.cpp'
    lower = GunLower(current_pe(ref, binary))
    code = lower.source().replace('#include "../../fm-port/seeker-cm/core/gun_machine.h"', '#include "gun_machine.h"')
    out.write_text(code, encoding='utf-8', newline='\n')
    report = {
        'routines': {hex(a): n for a, n in FUNCTIONS.items()}, 'instruction_counts': lower.counts,
        'original_code_sha256': lower.hashes, 'service_targets': sorted(hex(t) for t in lower.services),
        'dynamic_globals': lower.globals, 'constant_spans': len(lower.constant_spans),
        'jump_tables': {hex(k): [hex(t) for t in v] for k, v in lower.tables.items()},
        'not_modelled': lower.unsupported, 'source_bytes': len(code), 'source_sha256': hashlib.sha256(code.encode()).hexdigest(),
    }
    out.with_suffix('.json').write_text(json.dumps(report, indent=1), encoding='utf-8', newline='\n')
    print(json.dumps({k: (v if k not in ('original_code_sha256', 'dynamic_globals', 'service_targets', 'not_modelled') else len(v)) for k, v in report.items()}))
    kinds = {}
    for line in lower.unsupported:
        key = line.split(' ')[1] if ' ' in line else line
        kinds[key] = kinds.get(key, 0) + 1
    print('not modelled by mnemonic:', dict(sorted(kinds.items(), key=lambda kv: -kv[1])))


if __name__ == '__main__':
    main()
