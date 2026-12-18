// Shared Node/browser verifier. Expected endpoint bits come from oracle.py.
import { instantiate, stdFunctions } from "./instantiate.mjs";

// The corpus width identifies the input encoding for both kinds of query.
function endpointQuery(api, width, operation, flags, [a, b, c, d], exponent) {
  if (operation === 21) {
    const convert = api[`convert${width}`];
    return selector => convert(selector, flags & 1, a, b);
  }
  const query = api[`query${width}`];
  return selector => query(operation, selector, flags, a, b, c, d, exponent);
}

export async function verify(bytes, corpus, wasiPreview1 = false) {
  const module = await WebAssembly.compile(bytes);
  const imports = WebAssembly.Module.imports(module);
  const { exports: api } = await instantiate(module, wasiPreview1);
  const result = verifyInstance(api, corpus);
  let endpointTraps = 0;
  for (const width of [32, 64]) {
    // Empty, nonfinite, reversed, overflow, zero divisor and empty domain.
    const failures = [1, 16, 17, 18, 19, 20].map(status => [undefined, status]);
    // Widening always fits. Narrowing can overflow at either endpoint.
    const conversionFailures = width === 32 ? [1, 16, 17] : [1, 16, 17, 18];
    for (const status of conversionFailures) failures.push([21, status]);
    if (!corpus.cases.some(row => row[0] === width && row[1] === 21 && row[8] === 0)) {
      throw new Error(`Missing successful binary${width} format conversion`);
    }
    for (const [requiredOperation, status] of failures) {
      const row = corpus.cases.find(row => row[0] === width && row[8] === status &&
        (requiredOperation === undefined ? row[1] !== 21 : row[1] === requiredOperation));
      if (!row) throw new Error(`Missing binary${width} oracle case for operation ${requiredOperation ?? "arithmetic"}, status ${status}`);
      const [, operation, flags, a, b, c, d, exponent] = row;
      const inputs = [a, b, c, d].map(width === 32 ? Number : BigInt);
      for (const selector of [1, 2]) {
        // A trap may leave the guest stack pointer inside the aborted call.
        const instance = await instantiate(module, wasiPreview1);
        const query = endpointQuery(instance.exports, width, operation, flags, inputs, exponent);
        if (query(0) !== BigInt(status)) {
          throw new Error(`Fresh binary${width} instance did not reproduce status ${status}`);
        }
        try {
          query(selector);
        } catch (error) {
          if (!(error instanceof WebAssembly.RuntimeError)) throw error;
          endpointTraps++;
          continue;
        }
        throw new Error(`Binary${width} returned endpoint ${selector} for status ${status}`);
      }
    }
  }
  return { ...result, endpoint_traps: endpointTraps, imports };
}

// The generator adds one case per operation per random sample. Count
// deterministic edge, pair, exponent-band and special fixtures separately.
function checkCounts(counts, samples) {
  if (!Number.isSafeInteger(samples) || samples < 0) throw new Error("Invalid sample count");
  for (const width of [32, 64]) {
    // 26 finite boundaries and five nonfinite inputs for every operation.
    const required = Array(22).fill(31 + samples);
    const add = (operations, n) => { for (const op of operations) required[op] += n; };
    add([0, 1, 4, 6, 7, 12, 13, 20, 21], 31 * 4); // empty flags
    add([1, 2, 3, 4, 7, 15, 16, 17], 26 ** 2);
    add([0, 1, 2, 3, 4, 5, 6, 7, 14, 15, 16, 17, 18, 20, 21], width === 32 ? 254 + 23 : 2046 + 52);
    add([7, 7, 15, 16, 1], 1); // cancellation, underflow and half-subnormal
    required[19] += 4 * 5 + 3 * 9 + 8 * 7 + 5 * 2; // powers
    if (width === 64) required[21] += (23 + 254 + 1) * 9; // narrowing boundaries
    for (const [op, n] of required.entries()) {
      if (counts[`${width}/${op}`] !== n) throw new Error(`Expected ${n} binary${width} cases for operation ${op}`);
    }
  }
}

// JSON numbers lose integer precision above 2^53. Preserve large seeds as text.
function checkSeed(seed) {
  if (!Number.isSafeInteger(seed) && !(typeof seed === "string" && /^-?\d+$/.test(seed))) {
    throw new Error("Invalid or inexact seed");
  }
}

// Reject values that the Wasm boundary would silently truncate or coerce.
function word(value, width) {
  return typeof value === "string" && value.length <= 2 + width / 4 && /^0x[0-9a-f]+$/.test(value);
}

function unsigned(value, max) {
  return Number.isInteger(value) && value >= 0 && value <= max;
}

export function verifyInstance(api, corpus) {
  if (api.qualification() !== 3) throw new Error("Both IEEE backends must be qualified");
  checkSeed(corpus.seed);
  const pending = new Set();
  const statuses = {};
  const counts = {};
  for (const [index, row] of corpus.cases.entries()) {
    const [width, operation, flags, a, b, c, d, exponent, expected, lower, upper, outerLower, outerUpper] = row;
    const resultWidth = operation === 21 ? (width === 32 ? 64 : 32) : width;
    const success = expected === 0 || expected === 2;
    if (![32, 64].includes(width) || !unsigned(operation, 21) || !unsigned(flags, 3) ||
        !unsigned(exponent, 0xffffffff) || ![a, b, c, d].every(bits => word(bits, width)) ||
        ![0, 1, 2, 16, 17, 18, 19, 20].includes(expected) || (expected === 2 && operation !== 6) ||
        !(row.length === (success ? 11 : 9) || (row.length === 13 && operation === 19 && expected === 0)) ||
        !row.slice(9).every(bits => word(bits, resultWidth))) {
      throw new Error(`Invalid arithmetic case ${index}`);
    }
    // The generator queries both first endpoints once per distinct input tuple.
    for (const point of [a, c]) pending.add(JSON.stringify([width, flags, a, b, c, d, point]));
    const inputs = [a, b, c, d].map(width === 32 ? Number : BigInt);
    const call = endpointQuery(api, width, operation, flags, inputs, exponent);
    const status = Number(call(0));
    if (status !== expected) throw new Error(`Case ${index}: status ${status} != ${expected}; ${JSON.stringify(row)}`);
    if (status === 0 || status === 2) {
      const lo = BigInt.asUintN(64, call(1)), hi = BigInt.asUintN(64, call(2));
      if (outerLower === undefined) {
        if (lo !== BigInt(lower) || hi !== BigInt(upper)) {
          throw new Error(`Case ${index}: bits [${lo.toString(16)},${hi.toString(16)}] != [${lower},${upper}]; ${JSON.stringify(row)}`);
        }
      } else {
        const sign = 1n << BigInt(width - 1);
        const rank = bits => bits < sign ? bits : -(bits - sign);
        const infinity = width === 32 ? 0x7f800000n : 0x7ff0000000000000n;
        const finite = bits => bits < 2n * sign && bits !== sign && (bits & (sign - 1n)) < infinity;
        if (![lo, hi, ...row.slice(9).map(BigInt)].every(finite) ||
            rank(BigInt(lower)) > rank(BigInt(upper)) ||
            rank(lo) < rank(BigInt(outerLower)) || rank(lo) > rank(BigInt(lower)) ||
            rank(hi) < rank(BigInt(upper)) || rank(hi) > rank(BigInt(outerUpper))) {
          throw new Error(`Case ${index}: power bounds [${lo.toString(16)},${hi.toString(16)}] outside endpoint allowances; ${JSON.stringify(row)}`);
        }
      }
    }
    const key = `${width}/${operation}`;
    counts[key] = (counts[key] ?? 0) + 1;
    statuses[status] = (statuses[status] ?? 0) + 1;
  }
  checkCounts(counts, corpus.samples_per_width);
  for (const [index, row] of corpus.properties.entries()) {
    const [width, flags, a, b, c, d, point, expected] = row;
    if (row.length !== 8 || !word(expected, 64) ||
        !pending.delete(JSON.stringify(row.slice(0, 7)))) {
      throw new Error(`Unexpected or duplicate property ${index}`);
    }
    const inputs = [a, b, c, d, point].map(width === 32 ? Number : BigInt);
    const actual = BigInt.asUintN(64, api[`properties${width}`](flags, ...inputs));
    if (actual !== BigInt(expected)) throw new Error(`Property ${index}: ${actual.toString(16)} != ${expected}; ${JSON.stringify(row)}`);
  }
  if (pending.size) throw new Error(`Missing ${pending.size} interval properties`);
  return { cases: corpus.cases.length, properties: corpus.properties.length, counts, statuses, seed: corpus.seed };
}

export async function verifyLattice(bytes, corpus, wasiPreview1 = false) {
  const module = await WebAssembly.compile(bytes);
  const { exports: api } = await instantiate(module, wasiPreview1, stdFunctions);
  if (api.float_qualification() !== 0) throw new Error("Lattice consumer still rejects IEEE ingress");
  checkSeed(corpus.seed);
  const dimensions = [0, 1, 2, 3, 4, 16, 64, 256, 1024];
  const seen = new Set();
  let floating = 0, fixed = 0;
  for (const row of corpus.lattice) {
    const [width, dimension, seed, lower, upper, lo, hi] = row;
    const key = [width, dimension, seed].join();
    if (row.length !== 7 || ![32, 64].includes(width) || !dimensions.includes(dimension) ||
        !unsigned(seed, 16) || seen.has(key) || !word(lower, width) || !word(upper, width) ||
        !Number.isSafeInteger(lo) || !Number.isSafeInteger(hi)) {
      throw new Error(`Unexpected or duplicate lattice case ${key}`);
    }
    seen.add(key);
    for (const soa of [0, 1]) {
      for (const endpoint of [0, 1]) {
        const actual = BigInt.asUintN(64, api.floating(soa, width === 64 ? 1 : 0, dimension, seed, endpoint));
        const expected = BigInt(endpoint ? upper : lower);
        if (actual !== expected) throw new Error(`Lattice IEEE mismatch: ${[width, dimension, seed, soa, endpoint, actual, expected]}`);
        const fixedActual = api.fixed(soa, width === 64 ? 1 : 0, dimension, seed, endpoint);
        const fixedExpected = BigInt(endpoint ? hi : lo) << (width === 64 ? 24n : 0n);
        if (fixedActual !== fixedExpected) throw new Error(`Lattice fixed mismatch: ${[width, dimension, seed, soa, endpoint, fixedActual, fixedExpected]}`);
      }
      floating++;
      fixed++;
    }
  }
  if (seen.size !== 2 * dimensions.length * 17) throw new Error("Incomplete lattice grid");
  return { floating_chains: floating, fixed_chains: fixed, seed: corpus.seed };
}

export async function verifyEgress(bytes, _corpus, wasiPreview1 = false) {
  const module = await WebAssembly.compile(bytes);
  const imports = WebAssembly.Module.imports(module);
  const { exports: api } = await instantiate(module, wasiPreview1, stdFunctions);
  const cases = api.verify_dyadic_egress();
  if (cases !== 56) throw new Error(`Expected all 56 exact conversion cases, got ${cases}`);
  return { dyadic_egress_cases: cases, imports };
}

if (typeof process !== "undefined" && process.argv[1]?.endsWith("check.mjs")) {
  const fs = await import("node:fs/promises");
  const [wasm, corpus, mode] = process.argv.slice(2).filter(arg => arg !== "--wasi-p1");
  if (!wasm || !corpus) throw new Error("Usage: node check.mjs MODULE.wasm CORPUS.json");
  const run = mode === "--egress" ? verifyEgress : mode === "--lattice" ? verifyLattice : verify;
  const report = await run(await fs.readFile(wasm), JSON.parse(await fs.readFile(corpus, "utf8")), process.argv.includes("--wasi-p1"));
  console.log(JSON.stringify({ ...report, node: process.version, versions: process.versions }, null, 2));
}
