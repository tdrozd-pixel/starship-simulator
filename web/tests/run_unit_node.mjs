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

console.log(exitCode ? 'FAILED' : 'ALL PASSED');
process.exit(exitCode);
