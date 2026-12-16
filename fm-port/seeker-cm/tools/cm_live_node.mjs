// The real flight model (fm.wasm of Fly it live, read only) and the countermeasure core together
// in Node, as the Worker runs them. node cm_live_node.mjs FM_DIR CM_WASM CM_PACK.gz KEYS [TICKS]
// The current fm.wasm has no fm_sensor_read yet, so this test finds the model's block in the
// module's memory by its position and attitude and reads the same bytes from there.
import { CmLive } from '../core/cm_live.mjs';import { readFileSync } from 'node:fs';
import { gunzipSync } from 'node:zlib';
const root = process.argv[2] + '/';
const man = JSON.parse(readFileSync(root + 'manifest.json'));
let trap = 0;
const { instance } = await WebAssembly.instantiate(readFileSync(root + man.wasm.path), { env: { fm_trap: (c) => { trap = c; } } });
const ex = instance.exports, mem = ex.memory;
const raw = gunzipSync(Buffer.concat(man.snapshot.parts.map((p) => readFileSync(root + p.path))));
const sp = ex.fm_alloc(raw.length) >>> 0; new Uint8Array(mem.buffer, sp, raw.length).set(raw);
const h = ex.fm_start(sp, raw.length);
const kp = ex.fm_alloc(32) >>> 0, tp = ex.fm_alloc(80) >>> 0;
const pose = () => { ex.fm_target(h, tp); return Array.from(new Float64Array(mem.buffer, tp, 10)); };
const rp = ex.fm_alloc(88) >>> 0; const step = (dx, dy) => { const r = new DataView(mem.buffer, rp, 88); for (let i = 0; i < 88; i += 4) r.setUint32(i, 0, true); r.setUint32(0, 0x4e494d46, true); r.setUint32(4, 1, true); r.setInt32(8, dx, true); r.setInt32(12, dy, true); r.setUint32(20, 0x3caaaaab, true); r.setUint32(56, 0x20, true); r.setFloat32(60, 16 / 9, true); const rc = ex.fm_step_record(h, rp, 88) >>> 0; if (rc || trap) throw new Error('rc ' + rc + ' trap ' + trap); };
const find = (s) => { const b = Buffer.from(new Float64Array(s.slice(0, 3)).buffer), m = Buffer.from(mem.buffer); const out = []; let at = 0; while ((at = m.indexOf(b, at)) >= 0) { out.push(at); at += 8; } return out; };
for (let i = 0; i < 5; i++) step(0, 0);
const s0 = pose();
const base = find(s0).filter((a) => { const q = new Float32Array(mem.buffer.slice(a + 24, a + 40)), v = new Float64Array(mem.buffer.slice(a + 0x58, a + 0x70)); return Math.abs(q[3] - s0[9]) < 1e-7 && v[0] === s0[3]; });
if (base.length !== 1) throw new Error('flight model block not unique: ' + base.length);
const shim = {
  memory: mem, fm_alloc: ex.fm_alloc,
  fm_sensor_roots: (h_, p) => { new BigUint64Array(mem.buffer, p, 2).set([0n, 0x1000000n]); return 0; },
  fm_sensor_read: (h_, a, p, n) => { new Uint8Array(mem.buffer, p, n).set(new Uint8Array(mem.buffer, base[0] + Number(a - 0x1000000n) - 0x1558, n)); return 0; },
};
const [, , , cmWasm, cmPack, keys, ticks = '600'] = process.argv;
const cm = await CmLive.create({ ex: shim, h, wasm: readFileSync(cmWasm), pack: new Uint8Array(gunzipSync(readFileSync(cmPack))), unit: 'saab_jas39c' });
console.log('loaded', JSON.stringify(cm.core.counts()), cm.info.guns.map((g) => g.load.join('/')).join(' '));
const bits = { R: 1, T: 2, B: 3 }, n = Number(ticks);
let fmMs = 0, cmMs = 0, worst = 0, most = 0;
for (let k = 1; k <= n; k++) {
  const t0 = performance.now(); step(k < 120 ? 6 : 0, k < 240 ? -10 : 0);
  const t1 = performance.now(); const r = cm.tick(k, bits[keys[k - 1]] ?? 0);
  const t2 = performance.now(); fmMs += t1 - t0; cmMs += t2 - t1; if (k > 100) worst = Math.max(worst, t2 - t1); most = Math.max(most, r.decoys.length);
  if (k === 20 || k === 60 || k === n) {
    const p = pose(), d = r.decoys[0];
    console.log(`tick ${k}: jet at ${p.slice(0, 3).map((v) => v.toFixed(1)).join(' ')}, ${r.decoys.length} decoys, left ${JSON.stringify(r.counts)}, digest ${cm.digest()}` +
      (d ? `, first ${d.chaff ? 'chaff' : 'flare'} ${Math.hypot(...d.position.map((v, i) => v - p[i])).toFixed(1)} m away` : ''));
  }
}
const m = cm.mass(), view = new DataView(m.rows.buffer);
console.log(`flight model ${(fmMs / n).toFixed(2)} ms a tick, countermeasures ${(cmMs / n).toFixed(2)} ms, worst after warm-up ${worst.toFixed(2)} ms, most decoys ${most}`);
console.log('mass rows kg', Array.from({ length: m.rows.length / 36 }, (_, i) => view.getFloat32(36 * i, true).toFixed(3)).join(' '), 'drag', m.drag.toFixed(6));