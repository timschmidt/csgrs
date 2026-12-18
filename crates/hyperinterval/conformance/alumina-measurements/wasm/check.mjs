import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

const file = process.argv[2] ?? new URL(
  "target/wasm32-unknown-unknown/release/interval_measurement_wasm.wasm",
  import.meta.url,
);
const module = await WebAssembly.compile(await readFile(file));
const imports = Object.create(null);
for (const { module: namespace, name, kind } of WebAssembly.Module.imports(module)) {
  assert.equal(kind, "function");
  (imports[namespace] ??= Object.create(null))[name] = () => {
    throw new Error(`measurement called ${namespace}.${name}`);
  };
}

// The common denominator is positive after checking the status.
function gcd(a, b) {
  while (b) [a, b] = [b, a % b];
  return a;
}

// The public Rational display uses signed mixed numbers with a reduced remainder.
function endpoint(numerator, denominator) {
  const magnitude = numerator < 0n ? -numerator : numerator;
  const sign = numerator < 0n ? "-" : "";
  const whole = magnitude / denominator;
  const remainder = magnitude % denominator;
  if (!remainder) return sign + whole;

  const a = gcd(remainder, denominator);
  return sign + (whole ? whole + " " : "") + `${remainder / a}/${denominator / a}`;
}

function expected(n, u, d) {
  if (d === 0n) return -1n;
  if (u < 0n) return 0n;
  const text = `${endpoint(n - u, d)} ${endpoint(n + u, d)} mm`;
  let hash = 0xcbf29ce484222325n;
  for (const byte of Buffer.from(text)) {
    hash = BigInt.asUintN(64, (hash ^ BigInt(byte)) * 0x100000001b3n);
  }
  return BigInt.asIntN(64, hash);
}

// Compare exact rationals independently of formatting and digest collisions.
// The ABI returns i64 words. Recover unsigned magnitudes before comparison.
function checkBounds(api, n, u, d) {
  const word = selector => BigInt.asUintN(64, api.measurement_word(n, u, d, selector));
  const at = `measurement(${n}, ${u}, ${d})`;
  const status = d === 0n ? 1n : u < 0n ? 2n : 0n;
  assert.equal(word(0), status, at);
  if (status !== 0n) return;

  const lower = n - u, upper = n + u;
  const signs = (lower < 0n ? 1n : 0n) | (upper < 0n ? 2n : 0n);
  assert.equal(word(1), signs, at);
  for (const [selector, numerator] of [[2, lower], [4, upper]]) {
    const magnitude = numerator < 0n ? -numerator : numerator;
    const factor = gcd(magnitude, d);
    assert.equal(word(selector), magnitude / factor, at);
    assert.equal(word(selector + 1), d / factor, at);
  }
}

const cases = [];
for (let n = -32n; n <= 32n; n++) {
  for (let u = -4n; u <= 8n; u++) {
    for (const d of [1n, 2n, 3n, 7n, 31n]) cases.push([n, u, d]);
  }
}
const min = -(1n << 63n);
const max = -min - 1n;
for (const n of [min, min + 1n, -1n, 0n, 1n, max]) {
  for (const u of [-1n, 0n, 1n, max]) {
    for (const d of [0n, 1n, 2n, 3n, 7n, (1n << 64n) - 1n]) cases.push([n, u, d]);
  }
}

assert.equal(cases.length, 4369);
for (const ordered of [cases, [...cases].reverse()]) {
  const { exports } = await WebAssembly.instantiate(module, imports);
  for (const [n, u, d] of ordered) {
    checkBounds(exports, n, u, d);
    const digest = exports.measurement(n, u, d);
    assert.notEqual(digest, -2n, `unexpected kernel error for (${n}, ${u}, ${d})`);
    assert.equal(digest, expected(n, u, d), `measurement(${n}, ${u}, ${d})`);
  }
}
// A trapped call can leave an open guest stack frame. Discard that instance.
for (const [n, u, d, selector] of [
  [0n, -1n, 0n, 1], [0n, -1n, 1n, 2], [1n, 1n, 1n, 6],
]) {
  const { exports } = await WebAssembly.instantiate(module, imports);
  assert.throws(() => exports.measurement_word(n, u, d, selector), WebAssembly.RuntimeError);
}
console.log(`${cases.length} measurement cases passed in each of two fresh instances.`);
