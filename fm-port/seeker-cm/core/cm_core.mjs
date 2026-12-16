// Host side of cm-core.wasm for a Worker or Node.
//   const core = await CmCore.create(wasmBytes, imageBytes);   // image: UNIT.cmi
//   core.start({ sliders: { 'launcher.blk': 30 }, random: 1234567, unitId: 1 });
//   core.step(keyBits, pose88, tick * CM_STEP);                // after each flight-model tick
//   core.scene(); core.counts(); core.digest();
export const CM_STEP = 0.02083333395421505;   // the game's 1/48 s as a float
export const KEY_FLARE = 1, KEY_CHAFF = 2;
const ROW = 60;

// The start image of one jet out of cm-units.bin (already gunzipped). null: the jet has no
// dispensers in its common weapons.
export function unitImage(pack, unit) {
  const view = new DataView(pack.buffer, pack.byteOffset, pack.byteLength);
  if (view.getUint32(0, false) !== 0x434d5031) throw new Error('not a countermeasure unit pack');   // 'CMP1'
  const size = view.getUint32(4, true), index = JSON.parse(new TextDecoder().decode(pack.subarray(8, 8 + size)));
  const own = index.units[unit];
  if (!own) return null;
  const at = 8 + size, [c0, cn] = index.common, out = new Uint8Array(4 + cn + own[1]);
  out.set([0x43, 0x4d, 0x49, 0x31]);                                                                 // 'CMI1'
  out.set(pack.subarray(at + c0, at + c0 + cn), 4);
  out.set(pack.subarray(at + own[0], at + own[0] + own[1]), 4 + cn);
  return out;
}

export class CmCore {
  static async create(wasm, image) {
    const { instance } = await WebAssembly.instantiate(wasm, {});
    const core = new CmCore();
    core.x = instance.exports;
    core.x._initialize();
    core.image = image;
    core.at = core.x.cm_buffer();
    return core;
  }

  view() { return new DataView(this.x.memory.buffer, this.at, this.x.cm_buffer_size()); }
  bytes() { return new Uint8Array(this.x.memory.buffer, this.at, this.x.cm_buffer_size()); }

  // Loads the jet and its rounds. sliders: value per launcher file; default half and half.
  start({ sliders = {}, random = 1234567, unitId = 1 } = {}) {
    this.bytes().set(this.image);
    const tail = this.x.cm_load(this.image.length);
    if (!tail) throw new Error('countermeasure image not readable');
    const size = new DataView(this.image.buffer, this.image.byteOffset).getUint32(this.image.length - 4, true);
    this.info = JSON.parse(new TextDecoder().decode(this.image.subarray(this.image.length - 4 - size, this.image.length - 4)));
    const first = {};
    for (const gun of this.info.guns) first[gun.launcher] ??= gun.capacity;   // a slider's range is its first dispenser's capacity
    this.info.guns.forEach((gun, index) => {
      const kind = gun.groups.map((set) => (set.includes('flr') && set.includes('chff') ? 2 : set[0] === 'chff' ? 1 : 0));
      let load = [gun.capacity, 0];
      if (gun.groups.length > 1) {
        const top = first[gun.launcher], value = sliders[gun.launcher] ?? this.x.cm_slider_default(top);
        if (!this.x.cm_slider(value, top, gun.capacity)) throw new Error(`bad slider value ${value} for ${gun.launcher}`);
        const v = this.view(); load = [v.getInt32(0, true), v.getInt32(4, true)];
      }
      gun.kind = kind; gun.load = load;
      this.x.cm_gun(index, gun.flat, load[0], load[1], kind[0], kind[1] ?? 0);
    });
    this.x.cm_start(random, unitId);
    return this.info;
  }

  // A throwaway flight with releases, so the browser has compiled the code before tick 1.
  // start() afterwards loads the image again and clears everything.
  warm(ticks = 120) {
    this.start();
    const pose = new Uint8Array(88), v = new DataView(pose.buffer);
    v.setFloat64(8, 3000, true); v.setFloat32(36, 1, true); v.setFloat64(40, 250, true);
    for (let k = 1; k <= ticks; k++) this.step(k % 4 === 2 && k < 40 ? KEY_FLARE | KEY_CHAFF : 0, pose, k * CM_STEP);
  }

  step(keyBits, pose, time) {
    this.bytes().set(pose);
    const code = this.x.cm_step(keyBits, time);
    if (code) throw new Error(`countermeasure core stopped: code ${code} at ${this.x.cm_fault().toString(16)}`);
  }

  // Bytes for the flight model: 36 per dispenser (its resource row), and the drag sum.
  mass() {
    const n = this.x.cm_mass();
    return { rows: this.bytes().slice(0, 36 * n), drag: this.view().getFloat32(36 * n, true) };
  }

  // Rounds left: flares and chaff over all dispensers. A fixed mix counts as `mixed`.
  counts() {
    const out = { flares: 0, chaff: 0, mixed: 0 };
    this.info.guns.forEach((gun, index) => gun.kind.forEach((kind, group) => {
      out[kind === 2 ? 'mixed' : kind ? 'chaff' : 'flares'] += this.x.cm_remaining(index, group);
    }));
    return out;
  }

  scene() {
    const n = this.x.cm_scene(), v = this.view(), out = [];
    for (let i = 0; i < n; i++) {
      const p = i * ROW, f = (o) => v.getFloat32(p + o, true), type = this.info.types[v.getUint8(p + 4) - 1];
      const gun = this.info.guns[v.getUint8(p + 5)];
      out.push({
        id: v.getUint32(p, true), chaff: this.chaff(type), gun: gun.flat, birth: f(8), lifetime: f(12),
        position: [f(16), f(20), f(24)], attitude: [f(28), f(32), f(36), f(40)], velocity: [f(44), f(48), f(52)], cloudRadius: f(56),
      });
    }
    return out;
  }

  chaff(type) { return (this.info.kinds ?? {})[type.join('/')] === 'chff'; }
  digest() { return BigInt.asUintN(64, this.x.cm_digest()).toString(16).padStart(16, '0'); }
}
