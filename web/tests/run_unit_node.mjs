// Node runner for the pure-module unit tests (no browser needed): kitUnit.js (shared console kit),
// then unit.js, which also runs gncUnit.js. Usage: node web/tests/run_unit_node.mjs
// Exit code 0 when everything passes. Path independent (resolved from import.meta.url).
import { register } from 'node:module';
import { pathToFileURL, fileURLToPath } from 'node:url';

const here = new URL('.', import.meta.url);
const webRoot = new URL('../', here);

// The browser pages map the bare specifiers "three" and "uplot" with an import map; mirror that.
const maps = {
  three: new URL('vendor/three/three.module.js', webRoot).href,
  uplot: new URL('vendor/uplot/uPlot.esm.js', webRoot).href,
};
const hooks = 'const maps = ' + JSON.stringify(maps) + ';\n' +
  'export async function resolve(spec, ctx, next) { if (maps[spec]) return { url: maps[spec], shortCircuit: true }; return next(spec, ctx); }\n';
register('data:text/javascript,' + encodeURIComponent(hooks), import.meta.url);

// Minimal browser stubs: the DOM modules only need to load, and unit.js writes its summary to #out.
const out = { textContent: '' };
globalThis.window = globalThis;
globalThis.document = { getElementById: () => out, addEventListener() {}, removeEventListener() {}, createElement: () => ({ style: {}, append() {}, classList: {} }) };

let exitCode = 0;

// ---- kit tests ----
let pass = 0, fail = 0, cur = '';
const ok = (c, m) => { if (c) pass++; else { fail++; console.log('FAIL', cur, m); } };
const approx = (a, b, m, t = 1e-4) => ok(Math.abs(a - b) <= t * Math.max(1, Math.abs(b)), m + ' ' + a + ' vs ' + b);
const approxArr = (a, b, m, t = 1e-4) => { ok(a.length === b.length, m); a.forEach((x, i) => approx(x, b[i], m + '[' + i + ']', t)); };
const test = (n, f) => { cur = n; try { f(); } catch (e) { fail++; console.log('EXC', n, e && e.stack || e); } };
const testAsync = async (n, f) => { cur = n; try { await f(); } catch (e) { fail++; console.log('EXC', n, e && e.stack || e); } };
const { runKitTests } = await import(new URL('kitUnit.js', here).href);
await runKitTests({ ok, approx, approxArr, test, testAsync });
console.log('kitUnit: ' + pass + ' passed, ' + fail + ' failed');
if (fail) exitCode = 1;

// ---- existing suites (unit.js includes gncUnit.js) ----
await import(new URL('unit.js', here).href);
const r = globalThis.__results;
console.log('unit.js (with gncUnit.js): ' + r.passed + ' passed, ' + r.failed + ' failed');
for (const f of r.failures) console.log('FAIL', f);
if (r.failed) exitCode = 1;

// ---- camera effects (standalone suite, uses node:fs; it reports failures through process.exitCode) ----
await import(new URL('unit_camera_effects.js', here).href);
if (process.exitCode) exitCode = 1;

// ---- camera viewer feed modules ----
const feed = (await import(new URL('unit_camera_feed.js', here).href)).runCameraFeedTests();
console.log('unit_camera_feed: ' + feed.passed + ' passed, ' + feed.failed + ' failed');
if (feed.failed) exitCode = 1;

// ---- ship.glb flap rest angles (needs the file system, so Node only) ----
// The rig's restAngle must match the mesh: the fold of each flap's mid surface, the bisector of the
// area-weighted normals of its windward and leeward skins, projected on the body x-y plane.
{
  const { readFileSync } = await import('node:fs');
  const { SHIP_FLAPS } = await import(new URL('js/modelRig.js', webRoot).href);
  const glb = readFileSync(new URL('assets/models/ship.glb', webRoot));
  const jsonLength = glb.readUInt32LE(12);
  const gltf = JSON.parse(glb.subarray(20, 20 + jsonLength).toString('utf8'));
  const bin = glb.subarray(28 + jsonLength);
  const read = (index) => {
    const a = gltf.accessors[index], view = gltf.bufferViews[a.bufferView];
    const width = a.type === 'VEC3' ? 3 : 1;
    const size = a.componentType === 5123 ? 2 : 4;
    const get = { 5123: 'readUInt16LE', 5125: 'readUInt32LE', 5126: 'readFloatLE' }[a.componentType];
    const stride = view.byteStride || size * width;
    const start = (view.byteOffset || 0) + (a.byteOffset || 0);
    return Array.from({ length: a.count }, (_, i) =>
      Array.from({ length: width }, (_, j) => bin[get](start + i * stride + j * size)));
  };
  let bad = 0;
  for (const flap of SHIP_FLAPS) {
    const node = gltf.nodes.find((n) => n.name === flap.node);
    if (!node || node.rotation || node.scale || node.matrix) {
      bad++; console.log('FAIL', flap.node, 'must exist with a translation only');
      continue;
    }
    const skins = [[0, 0], [0, 0]]; // normal sums in the body x-y plane: +x skin, -x skin
    for (const prim of gltf.meshes[node.mesh].primitives) {
      const p = read(prim.attributes.POSITION), index = read(prim.indices);
      for (let i = 0; i < index.length; i += 3) {
        const [a, b, c] = [p[index[i][0]], p[index[i + 1][0]], p[index[i + 2][0]]];
        const u = b.map((v, k) => v - a[k]), v = c.map((w, k) => w - a[k]);
        const n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        const body = [n[0], -n[2], n[1]]; // model frame to body
        if (Math.abs(body[2]) >= 0.5 * Math.hypot(...body)) continue; // end caps
        const fold = Math.atan2(flap.side * body[1], body[0]) * 180 / Math.PI;
        const skin = fold > -50 && fold < 80 ? 0 : (fold > 130 || fold < -100 ? 1 : -1);
        if (skin < 0) continue; // edge faces
        skins[skin][0] += (skin ? -1 : 1) * body[0];
        skins[skin][1] += (skin ? -1 : 1) * flap.side * body[1];
      }
    }
    const rest = skins.reduce((sum, s) => sum + Math.atan2(s[1], s[0]), 0) / 2 * 180 / Math.PI;
    const rig = flap.restAngle * 180 / Math.PI;
    console.log('ship.glb ' + flap.node + ': mesh rest ' + rest.toFixed(2) + ' deg, rig ' + rig.toFixed(2) + ' deg');
    if (!(Math.abs(rest - rig) < 0.3)) { bad++; console.log('FAIL', flap.node, 'rest angle differs from the mesh'); }
  }
  if (bad) exitCode = 1;
}

console.log(exitCode ? 'FAILED' : 'ALL PASSED');
process.exit(exitCode);
