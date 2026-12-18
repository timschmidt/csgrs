// Exercise the real guest ABI with damaged copies of a generated corpus.
import assert from "node:assert/strict";
import { mkdtemp, readFile, rm } from "node:fs/promises";
import { test } from "node:test";
import { execFileSync, spawnSync } from "node:child_process";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { fileURLToPath } from "node:url";

import { verifyInstance, verifyLattice } from "./check.mjs";

const dir = process.argv[2];
const corpus = JSON.parse(await readFile(`${dir}/corpus.json`, "utf8"));
const { instance } = await WebAssembly.instantiate(await readFile(`${dir}/interval_float.wasm`));
const lattice = await readFile(`${dir}/interval_layout.wasm`);
const check = overrides => verifyInstance(instance.exports, { ...corpus, ...overrides });

test("the original arithmetic, property and lattice schedules pass", async () => {
  const report = check({});
  assert.equal(report.cases, 61575);
  assert.equal(report.properties, 13866);
  const chains = await verifyLattice(lattice, corpus);
  assert.equal(chains.floating_chains, 612);
  assert.equal(chains.fixed_chains, 612);
});

for (const [name, change] of [
  ["omitted arithmetic case", { cases: corpus.cases.slice(1) }],
  ["missing properties", { properties: [] }],
  ["duplicated property", { properties: [corpus.properties[1], ...corpus.properties.slice(1)] }],
  ["incorrect sample count", { samples_per_width: 199 }],
  ["imprecise numeric seed", { seed: 2 ** 53 }],
]) {
  test(name, () => assert.throws(() => check(change)));
}

for (const [name, edit] of [
  ["truncated input at the i32 boundary", row => { row[3] = "0x100000000"; }],
  ["wrapped opcode", row => { row[1] = 2 ** 32; }],
  ["wrapped exponent", row => { row[7] += 2 ** 32; }],
  ["power tolerance applied to an identity", row => { row[9] = "0x1"; row.push("0x0", "0x0"); }],
]) {
  test(name, () => {
    const first = [...corpus.cases[0]];
    edit(first);
    assert.throws(() => check({ cases: [first, ...corpus.cases.slice(1)] }));
  });
}

for (const [name, rows] of [
  ["empty lattice", []],
  ["duplicated lattice input", [corpus.lattice[1], ...corpus.lattice.slice(1)]],
  ["unsupported lattice width", [[16, ...corpus.lattice[0].slice(1)], ...corpus.lattice.slice(1)]],
]) {
  test(name, async () => assert.rejects(verifyLattice(lattice, { ...corpus, lattice: rows })));
}

test("the generator rejects negative counts and preserves large replay seeds", async t => {
  const work = await mkdtemp(join(tmpdir(), "interval-oracle-"));
  t.after(() => rm(work, { recursive: true, force: true }));
  const oracle = fileURLToPath(new URL("oracle.py", import.meta.url));
  const output = join(work, "custom.json");
  const invalid = spawnSync("python3", [oracle, output, "--samples", "-1"], { encoding: "utf8" });
  assert.equal(invalid.status, 2);
  assert.match(invalid.stderr, /--samples must be nonnegative/);
  const seed = "9007199254740993";
  execFileSync("python3", [oracle, output, "--seed", seed, "--samples", "0"]);
  const report = check(JSON.parse(await readFile(output, "utf8")));
  assert.equal(report.cases, 52775);
  assert.equal(report.seed, seed);
});

for (const [name, edit] of [
  ["reversed inner power interval", row => { [row[9], row[10]] = [row[10], row[9]]; }],
  ["nonfinite outer power endpoint", row => { row[12] = "0x7f800000"; }],
]) {
  test(name, () => {
    const cases = corpus.cases.slice();
    const i = cases.findIndex(row => row[0] === 32 && row.length === 13 && row[9] !== row[10]);
    cases[i] = [...cases[i]];
    edit(cases[i]);
    assert.throws(() => check({ cases }), /power bounds/);
  });
}
