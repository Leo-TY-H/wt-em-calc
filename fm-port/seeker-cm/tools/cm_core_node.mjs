// Replays a pose file and key script through cm-core.wasm, as the page would.
// node cm_core_node.mjs WASM IMAGE|PACK.gz:UNIT POSES KEYS   ("=N" idle ticks are implied by the pose count)
import { readFileSync } from 'node:fs';
import { gunzipSync } from 'node:zlib';
import { CmCore, CM_STEP, unitImage } from '../core/cm_core.mjs';
const [wasm, image, poses, keys] = process.argv.slice(2);
const [, pack, unit] = image.match(/^(.*\.gz):(\w+)$/) ?? [];
const start = pack ? unitImage(new Uint8Array(gunzipSync(readFileSync(pack))), unit) : new Uint8Array(readFileSync(image));
const core = await CmCore.create(readFileSync(wasm), start);
core.start();
const pose = new Uint8Array(readFileSync(poses)), n = pose.length / 88, script = keys.split('=')[0];
const bits = { R: 1, T: 2, B: 3 };
let worst = 0, sum = 0;
for (let k = 1; k <= n; k++) {
  const t0 = performance.now();
  core.step(bits[script[k - 1]] ?? 0, pose.subarray((k - 1) * 88, k * 88), k * CM_STEP);
  const ms = performance.now() - t0; sum += ms; worst = Math.max(worst, ms);
  if (k === script.length || k === n) console.log(`tick ${k}: live ${core.scene().length}, digest ${core.digest()}, counts ${JSON.stringify(core.counts())}`);
}
console.log(JSON.stringify(core.scene()[0]));
console.log(`${n} ticks, mean ${(sum / n).toFixed(3)} ms, worst ${worst.toFixed(3)} ms`);
