// The countermeasure core inside the flight-model Worker: one call after each fm_step_record.
//   const cm = await CmLive.create({ ex, h, wasm, pack, unit, sliders, random });  // after the start hooks, before tick 1
//   const r = cm.tick(tick, keyBits);      // r = { counts, decoys }
// ex must have fm_sensor_roots and fm_sensor_read (deliver/stage2/fm_sensor_export.patch).
import { CmCore, CM_STEP, unitImage } from './cm_core.mjs';

// Fields of the flight model ([unit+0x3030]) the core reads, in the order of its pose block.
const POSE = [[0x1558, 40], [0x15b0, 24], [0x15e0, 24]];   // position f64x3 + attitude f32x4, velocity, body rates

export class CmLive {
  // wasm: bytes of cm-core.wasm; pack: cm-units.bin, gunzipped. Returns null for a jet without dispensers.
  static async create({ ex, h, wasm, pack, unit, sliders = {}, random = 1234567, unitId = 1 }) {
    const image = unitImage(pack, unit);
    if (!image) return null;
    const live = new CmLive();
    live.ex = ex; live.h = h;
    live.core = await CmCore.create(wasm, image);
    live.core.warm();
    live.info = live.core.start({ sliders, random, unitId });
    live.ptr = ex.fm_alloc(88) >>> 0;
    const rc = ex.fm_sensor_roots(h, live.ptr) >>> 0;
    if (rc) throw new Error('fm_sensor_roots: 0x' + rc.toString(16));
    live.fm = new BigUint64Array(ex.memory.buffer, live.ptr, 2)[1];
    return live;
  }

  tick(tick, keyBits) {
    let at = this.ptr;
    for (const [field, size] of POSE) {
      const rc = this.ex.fm_sensor_read(this.h, this.fm + BigInt(field), at, size) >>> 0;
      if (rc) throw new Error('fm_sensor_read: 0x' + rc.toString(16));
      at += size;
    }
    this.core.step(keyBits, new Uint8Array(this.ex.memory.buffer, this.ptr, 88), tick * CM_STEP);
    return { counts: this.core.counts(), decoys: this.core.scene() };
  }

  digest() { return this.core.digest(); }
  mass() { return this.core.mass(); }     // for the flight model's next mass refresh
}