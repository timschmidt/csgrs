import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";

const distances = [
  "geometry2.line_point_distance", "geometry2.segment_point_distance",
  "geometry3.point_distance", "geometry3.line_point_distance",
  "geometry3.segment_point_distance", "geometry3.plane_point_distance",
];

const arrays = [
  ...[2, 3, 4].flatMap((n) => ["add", "subtract"].map((op) => "vector" + n + "." + op)),
  "vector3.cross",
  ...[3, 4].flatMap((n) => ["add", "subtract", "multiply", "transpose"]
    .map((op) => "matrix" + n + "." + op)),
];

test("polynomial and geometric eligibility survives Criterion report generation", (t) => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "csgrs-criterion-"));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  const expected = {
    "rational.reciprocal": "divergent-family",
    "rational.reciprocal.checked": "divergent-family",
    "rational.absolute.checked": "matched",
    "complex.norm_squared": "adapted",
    "complex.norm_squared.checked": "adapted",
    "complex.add.checked": "matched",
    "complex.subtract.checked": "matched",
    "complex.multiply.checked": "matched",
    "complex.divide.checked": "matched",
    "matrix3.inverse": "historical-mismatch",
    "matrix4.inverse": "historical-mismatch",
    "matrix3.determinant": "divergent-family",
    "matrix3.determinant_projection": "divergent-family",
    "matrix4.determinant_projection": "divergent-family",
    "matrix4.determinant": "divergent-family",
    "matrix3.inverse_products": "divergent-family",
    "matrix4.inverse_products": "divergent-family",
    "triangulation.delaunay_complex": "adapted",
    "triangulation.delaunay_complex.checked": "adapted",
    "geometry2.between": "historical-mismatch",
    "geometry2.line_relation_3": "historical-proxy",
    "geometry2.segment_relation_3": "historical-proxy",
    "geometry3.line_relation_4": "historical-proxy",
    "geometry3.segment_relation_2": "historical-proxy",
    "geometry3.plane_relation_7": "historical-mismatch",
    "geometry2.strict_between": "matched",
    "geometry2.line_side": "divergent-family",
    "geometry2.line_intersection": "matched",
    "geometry3.plane_plane_dimension": "divergent-family",
    "real.sign": "historical-proxy",
    "real.sin_sign": "matched",
    "polynomial.root_count": "historical-proxy",
    "polynomial.root_count_interval": "historical-proxy",
    "polynomial.root_isolation": "adapted",
    "polynomial.discriminant": "historical-mismatch",
    "polynomial.cubic_discriminant": "divergent-family",
    "polynomial.sturm_total": "matched",
    "polynomial.sturm_closed_1_2": "matched",
    "polynomial.isolate_cubic": "adapted",
    "polynomial.resultant": "divergent-family",
    "polynomial.evaluate": "matched",
    "polynomial.derivative": "historical-proxy",
    "polynomial.gcd": "historical-proxy",
    "polynomial.square_free": "historical-proxy",
    "bivariate.evaluate": "matched",
    "bivariate.resultant": "historical-mismatch",
    "polynomial.horner_at_7": "matched",
    "polynomial.sum_at_7": "matched",
    "polynomial.difference_at_7": "matched",
    "polynomial.product_at_7": "matched",
    "polynomial.composition_at_7": "matched",
    "polynomial.monic_remainder_at_7": "divergent-family",
    "polynomial.second_derivative_at_7": "matched",
    "polynomial.shared_factor_resultant": "divergent-family",
    "polynomial.gcd_degree": "divergent-family",
    "polynomial.square_free_degree": "matched",
    "bivariate.difference_at_3_7": "matched",
    "bivariate.eliminate_second_at_7": "matched",
    "geometry3.triangle_relation_1": "historical-mismatch",
    "geometry3.triangle_relation_3": "historical-mismatch",
    "geometry3.triangle_relation_5": "historical-mismatch",
    "geometry3.triangle_relation_4": "divergent-family",
    "geometry3.triangle_intersects_line": "divergent-family",
    "geometry3.triangle_contains": "divergent-family",
  };
  for (let i = 0; i <= 4; i++) expected["polynomial.binary_" + i] = "historical-proxy";
  for (const suffix of ["", ".checked"]) {
    for (const id of [
      "geometry2.line_intersection", "geometry2.circle_point_distance", "geometry2.point_distance",
      "curve.line_length", "curve.line_contains_point", "curve.circle_point_distance",
      "mesh.plane_point_classification", "path.line_length", "path.line_endpoint_equality",
    ]) expected[id + suffix] = "matched";
    for (const id of [
      "geometry2.circle_line", "geometry2.circle_segment", "curve.line_side",
      "mesh.triangle_contains_point", "mesh.triangle_contains_point_strictly",
      "mesh.triangle_boundary_point", "mesh.triangle_triangle_intersection",
      "path.circle_segment_intersection",
    ]) expected[id + suffix] = "divergent-family";
    for (const id of [
      "geometry2.circle_circle_distance", "curve.line_intersection_topology",
      "curve.line_intersection_witness", "curve.segment_dispatch", "curve.supporting_line_circle",
      "curve.circle_circle_relation", "path.line_axis_classification", "path.line_parameter_order",
      "path.circle_point_membership", "path.circle_circle_relation",
    ]) expected[id + suffix] = "adapted";
  }
  const projections = [
    "real.negate", "real.absolute", "real.sqrt", "real.cbrt",
    "real.root_n", "real.exp", "real.ln", "real.log2",
    "real.log10", "real.sin", "real.cos", "real.tan",
    "real.asin", "real.acos", "real.atan", "real.square",
    "real.exp2", "real.exp10", "real.cot", "real.add",
    "real.subtract", "real.multiply", "real.divide", "real.powi",
    "real.pi", "real.e",
  ];
  for (const id of projections) {
    expected[id] = "historical-proxy";
    expected[id + ".checked"] = id === "real.acos" ? "divergent-family" : "matched";
  }
  for (const id of distances) {
    expected[id] = "historical-proxy";
    expected[id + ".checked"] = "matched";
  }
  const measures = ["vector2.wedge", "geometry2.area", "geometry3.volume"];
  for (const id of measures) expected[id] = "historical-proxy";
  for (const id of [
    "vector2.wedge_projection", "geometry2.determinant_projection", "geometry3.determinant_projection",
    "geometry2.orientation.checked", "geometry3.orientation.checked", "geometry2.incircle.checked",
  ]) expected[id] = "matched";
  const vectors = [2, 3, 4].flatMap((n) => ["vector" + n + ".norm", "vector" + n + ".dot"]);
  for (const id of vectors) {
    expected[id] = "historical-proxy";
    expected[id + "_projection"] = "adapted";
  }
  for (const id of arrays) {
    expected[id] = "historical-proxy";
    expected[id + "_projection"] = "matched";
  }
  for (const operation of Object.keys(expected)) {
    for (const implementation of ["exactCorelib", "exactCorelib-retained", "hypersolve"]) {
      const directory = path.join(root, operation, implementation, "new");
      fs.mkdirSync(directory, { recursive: true });
      const files = {
        benchmark: { full_id: operation + "/" + implementation },
        estimates: {
          median: { point_estimate: 1, confidence_interval: { lower_bound: 1, upper_bound: 1 } },
        },
        sample: { times: [1], iters: [1] },
        tukey: [0, 0, 2, 2],
      };
      for (const [name, contents] of Object.entries(files)) {
        fs.writeFileSync(path.join(directory, name + ".json"), JSON.stringify(contents));
      }
    }
  }
  const analyzer = fileURLToPath(new URL("./analyze-criterion.mjs", import.meta.url));
  for (const tier of ["adapter", "retained"]) {
    const output = execFileSync(process.execPath, [analyzer, root, "json", tier], {
      encoding: "utf8",
    });
    const { rows } = JSON.parse(output);
    const statuses = Object.fromEntries(rows.map((row) => [row.operation, row.semanticStatus]));
    for (const id of [...vectors, ...measures, ...arrays, ...projections, ...distances]) {
      expected[id] = tier === "adapter" ? "historical-mismatch" : "historical-proxy";
    }
    for (const id of distances) {
      expected[id + ".checked"] = tier === "adapter" ? "adapted" : "matched";
    }
    assert.deepEqual(statuses, {
      ...expected,
      "bivariate.resultant": tier === "adapter" ? "historical-proxy" : "historical-mismatch",
      "real.sign": tier === "adapter" ? "historical-proxy" : "matched",
    });
  }
});

test("both memory tables qualify archived polynomial and geometry workloads", () => {
  const analyzer = fileURLToPath(new URL("./analyze-memory.mjs", import.meta.url));
  const input = fileURLToPath(new URL("../results/memory-sweep-2026-08-21.tsv", import.meta.url));
  const analyze = (format) => execFileSync(process.execPath, [analyzer, input, format], {
    encoding: "utf8",
  });
  const { comparableOperations } = JSON.parse(analyze("json"));
  const markdown = analyze("markdown");
  const check = (id, expected) => {
    assert.equal(comparableOperations.find((item) => item.operation === id).semanticStatus, expected);
    assert.equal(markdown.split(`${id} (${expected})`).length - 1, 2);
  };
  for (let i = 0; i <= 4; i++) check("polynomial.binary_" + i, "historical-proxy");
  for (const n of [2, 3, 4]) {
    check("vector" + n + ".norm", "historical-proxy");
    check("vector" + n + ".dot", "historical-proxy");
  }
  for (const order of [3, 4]) {
    check("matrix" + order + ".inverse", "historical-mismatch");
    check("matrix" + order + ".determinant", "divergent-family");
  }
  for (const id of arrays) check(id, "historical-proxy");
  check("real.sqrt", "historical-proxy");
  check("rational.reciprocal", "divergent-family");
  check("complex.norm_squared", "adapted");
  check("polynomial.derivative", "historical-proxy");
  check("polynomial.gcd", "historical-proxy");
  check("polynomial.square_free", "historical-proxy");
  check("bivariate.resultant", "historical-mismatch");
  check("polynomial.discriminant", "historical-mismatch");
  check("polynomial.root_count", "historical-proxy");
  check("polynomial.root_count_interval", "historical-proxy");
  check("polynomial.root_isolation", "adapted");
  assert.equal(comparableOperations.find((item) => item.operation === "real.sign").semanticStatus, undefined);
  check("geometry2.circle_segment", "divergent-family");
  check("curve.segment_dispatch", "adapted");
  check("mesh.triangle_boundary_point", "divergent-family");
  check("path.line_axis_classification", "adapted");
  check("path.circle_segment_intersection", "divergent-family");
  check("triangulation.delaunay_complex", "adapted");
  for (const id of ["vector2.wedge", "geometry2.area", "geometry3.volume"]) {
    check(id, "historical-proxy");
  }
  for (const id of distances) check(id, "historical-proxy");
  check("geometry2.between", "historical-mismatch");
  for (const [prefix, count] of [
    ["geometry2.line", 7], ["geometry2.segment", 4], ["geometry3.line", 5],
    ["geometry3.segment", 4], ["geometry3.plane", 8],
  ]) {
    for (let i = 0; i < count; i++) {
      const expected = prefix === "geometry3.plane" ? "historical-mismatch"
        : i >= 5 ? "divergent-family" : "historical-proxy";
      check(`${prefix}_relation_${i}`, expected);
    }
  }
  for (let i = 0; i <= 6; i++) {
    const id = `geometry3.triangle_relation_${i}`;
    const expected = [1, 3, 5].includes(i) ? "historical-mismatch" : "divergent-family";
    check(id, expected);
  }
});

test("memory reports pair only identical work and accept materialized-only runs", (t) => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "csgrs-memory-"));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  const input = path.join(root, "rows.tsv");
  const analyzer = fileURLToPath(new URL("./analyze-memory.mjs", import.meta.url));
  const archive = new URL("../results/memory-sweep-2026-08-21.tsv", import.meta.url);
  const [header, ...lines] = fs.readFileSync(archive, "utf8").trimEnd().split("\n");
  const fixtures = lines.filter((line) => line.includes("\tline-point\tmaterialized\t8\t"));
  assert.equal(fixtures.length, 2);
  const run = (rows) => {
    fs.writeFileSync(input, [header, ...rows].join("\n"));
    return JSON.parse(execFileSync(process.execPath, [analyzer, input, "json"], {
      encoding: "utf8", stdio: "pipe",
    }));
  };
  for (const suffix of ["", ".checked"]) {
    const rows = fixtures.map((line) => line.replace("line-point", "line-point" + suffix));
    const report = run(rows);
    assert.equal(report.comparableOperationCount, 0);
    assert.equal(report.measurementRows, 2);
    assert.deepEqual(report.largestStreaming, []);
    assert.deepEqual(report.materializedOutputs, []);
    for (const format of ["markdown", "summary"]) {
      const text = execFileSync(process.execPath, [analyzer, input, format], { encoding: "utf8" });
      assert.ok(text.includes("line-point" + suffix));
      assert.doesNotMatch(text, /Largest streaming/);
    }
    assert.throws(() => run([...rows, rows[0]]), /duplicate/);
    const changed = rows[1].split("\t");
    changed[4] = "3";
    changed[5] = "24";
    assert.throws(() => run([rows[0], changed.join("\t")]), /repetitions/);
    changed[5] = "16";
    assert.throws(() => run([rows[0], changed.join("\t")]), /work_items/);
  }
  const streaming = lines.filter((line) => line.includes("\tline-point\tstreaming\t32\t"));
  assert.equal(streaming.length, 2);
  assert.deepEqual(run([...streaming, ...fixtures]).materializedOutputs, []);
});

function criterionPair(t) {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "csgrs-pair-"));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  const analyzer = fileURLToPath(new URL("./analyze-criterion.mjs", import.meta.url));
  function run(format = "json") {
    return execFileSync(process.execPath, [analyzer, root, format], {
      encoding: "utf8", stdio: "pipe",
    });
  }
  function write(label, id, edit = () => {}) {
    const directory = path.join(root, label, "new");
    fs.mkdirSync(directory, { recursive: true });
    const files = {
      benchmark: { full_id: id },
      estimates: {
        median: { point_estimate: 2, confidence_interval: {
          lower_bound: 1, upper_bound: 3, confidence_level: 0.95,
        } },
      },
      sample: { times: [1, 3, 4, 10], iters: [1, 1, 4, 2] },
      tukey: [-2, 0, 4, 6],
    };
    edit(files);
    for (const [name, contents] of Object.entries(files)) {
      fs.writeFileSync(path.join(directory, name + ".json"), JSON.stringify(contents));
    }
  }
  return { run, write };
}

test("empty campaigns and ambiguous Criterion identities cannot select a winner", t => {
  const { run, write } = criterionPair(t);
  assert.throws(() => run(), /empty/i);
  write("exact", "rational.add/exactCorelib");
  assert.throws(() => run(), /incomplete/);
  write("rust", "rational.add/hyper");
  const { overall } = JSON.parse(run());
  assert.equal(overall.samples, 8);
  assert.equal(overall.outliers, 2);
  assert.equal(overall.medianRatio, 1);
  write("extra", "rational.add/hyper");
  assert.throws(() => run(), /duplicate/i);
  write("extra", "rational.add/hypersolve");
  assert.throws(() => run(), /multiple/i);
  write("extra", "rational.add/unrelated");
  assert.throws(() => run(), /implementation/i);
});

for (const [name, edit] of [
  ["empty sample", f => { f.sample = { times: [], iters: [] }; }],
  ["truncated iterations", f => f.sample.iters.pop()],
  ["zero iterations", f => { f.sample.iters[0] = 0; }],
  ["fractional iterations", f => { f.sample.iters[0] = 1.5; }],
  ["string timing", f => { f.sample.times[0] = "1"; }],
  ["negative timing", f => { f.sample.times[0] = -1; }],
  ["missing fence", f => f.tukey.pop()],
  ["inverted fences", f => f.tukey.reverse()],
  ["missing estimate", f => { delete f.estimates.median.point_estimate; }],
  ["stale estimate", f => { f.estimates.median.point_estimate = 2.5; }],
  ["zero median", f => { f.estimates.median.point_estimate = 0; }],
  ["reversed bounds", f => { f.estimates.median.confidence_interval.upper_bound = 0.5; }],
  ["mixed confidence", f => { f.estimates.median.confidence_interval.confidence_level = 0.9; }],
]) {
  test("reject " + name + " before summarizing a Criterion pair", t => {
    const { run, write } = criterionPair(t);
    write("exact", "rational.add/exactCorelib");
    write("rust", "rational.add/hyper", edit);
    assert.throws(() => run(), /rational.add\/hyper/);
  });
}

test("Markdown only labels a 95% interval when both reports specify it", t => {
  const { run, write } = criterionPair(t);
  for (const level of [undefined, 0.9, 0.95]) {
    for (const label of ["exactCorelib", "hyper"]) {
      write(label, "rational.add/" + label, f => {
        f.estimates.median.confidence_interval.confidence_level = level;
      });
    }
    assert.equal(run("markdown").includes("[95% CI]"), level === 0.95);
  }
});

test("finite medians must also yield representable speed ratios", t => {
  const { run, write } = criterionPair(t);
  for (const [label, value] of [["exactCorelib", 1e300], ["hyper", 1e-300]]) {
    write(label, "rational.add/" + label, f => {
      f.sample = { times: [value, value], iters: [1, 1] };
      f.tukey = Array(4).fill(value);
      f.estimates.median = {
        point_estimate: value, confidence_interval: { lower_bound: value, upper_bound: value },
      };
    });
  }
  assert.throws(() => run(), /unrepresentable median ratio/);
});

test("memory reports reject corrupt counters before producing a summary", (t) => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "csgrs-counters-"));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  const input = path.join(root, "rows.tsv");
  const analyzer = fileURLToPath(new URL("./analyze-memory.mjs", import.meta.url));
  const archive = new URL("../results/memory-sweep-2026-08-21.tsv", import.meta.url);
  const [header, exact, hyper] = fs.readFileSync(archive, "utf8").split("\n");
  const columns = header.split("\t");
  function run(changes, labels = columns) {
    const rows = [exact, hyper].map(line => line.split("\t").map(
      (value, i) => changes[columns[i]] ?? value,
    ));
    fs.writeFileSync(input, [labels, ...rows].map(row => row.join("\t")).join("\n"));
    return JSON.parse(execFileSync(process.execPath, [analyzer, input, "json"], {
      encoding: "utf8", stdio: "pipe",
    }));
  }
  assert.equal(run({}).pairedConfigurations, 1);
  for (const value of ["", " ", "NaN", "Infinity", "0.5", "1e2", "0x10", "-1", "9007199254740993"]) {
    assert.throws(() => run({ operation_allocated_bytes: value }), /operation_allocated_bytes/, value);
  }
  for (const [key, value] of Object.entries({
    mode: "unknown", workload: "", fixture_live_bytes: "-4", checksum: "1.5",
    operation_peak_growth_bytes: "12", operation_ephemeral_peak_bytes: "7",
    operation_live_delta_bytes: "-1", residual_live_bytes: "88",
  })) {
    assert.throws(() => run({ [key]: value }), new RegExp(key));
  }
  assert.throws(() => run({
    operation_allocated_bytes: "9007199254740991", operation_reallocated_bytes: "1",
  }), /traffic/);
  for (const label of ["", "fixture_live_bytes", "misspelled"]) {
    assert.throws(() => run({}, columns.map(c => c === "checksum" ? label : c)), /header/);
  }
  const shrinking = run({
    fixture_live_bytes: "12", operation_live_bytes: "5", operation_peak_live_bytes: "14",
    operation_peak_growth_bytes: "2", operation_ephemeral_peak_bytes: "2",
    operation_live_delta_bytes: "-7",
  });
  assert.equal(shrinking.largestStreaming[0].operationGrowth.exactBytes, -7);
  // The derived growth columns can both be zero even when a reported
  // peak is smaller than the live payload carried into or out of a phase.
  for (const phase of ["fixture", "operation", "drop"]) {
    const peak = phase + "_peak_live_bytes";
    const changes = { [peak]: "0" };
    if (phase === "operation") {
      changes.operation_peak_growth_bytes = "0";
      changes.operation_ephemeral_peak_bytes = "0";
    }
    assert.throws(() => run(changes), new RegExp(peak));
  }
  for (const [start, end] of [[12, 5], [5, 12]]) {
    assert.throws(() => run({
      fixture_live_bytes: String(start), operation_live_bytes: String(end),
      operation_peak_live_bytes: "10", operation_live_delta_bytes: String(end - start),
      operation_peak_growth_bytes: String(Math.max(0, 10 - start)),
      operation_ephemeral_peak_bytes: "0",
    }), /operation_peak_live_bytes/);
  }
});

test("memory rows identify one catalog call or a complete generated traversal", t => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "csgrs-traversals-"));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  const input = path.join(root, "rows.tsv");
  const analyzer = fileURLToPath(new URL("./analyze-memory.mjs", import.meta.url));
  const archive = new URL("../results/memory-sweep-2026-08-21.tsv", import.meta.url);
  const [header, exact, hyper] = fs.readFileSync(archive, "utf8").split("\n");
  function run(id, cases, native, rust, mode = "streaming") {
    const rows = [exact, hyper].map((line, index) => {
      const fields = line.split("\t");
      fields.splice(1, 5, id, mode, cases, 2, 2 * cases);
      fields[fields.length - 1] = index === 0 ? native : rust;
      return fields.join("\t");
    });
    fs.writeFileSync(input, [header, ...rows].join("\n"));
    return execFileSync(process.execPath, [analyzer, input], { stdio: "pipe" });
  }
  for (const [id, cases, native] of [
    ["rational.add.checked", 1, 2],
    ["line-point.checked", 8, 30],
    ["triangle-point.checked", 7, 10],
    ["triangle-pair.checked", 7, 30],
  ]) {
    run(id, cases, native, 2 * cases);
    assert.throws(() => run(id, cases, native - 1, 2 * cases), /checksum/);
    assert.throws(() => run(id, cases, native, 2 * cases + 1), /checksum/);
  }
  assert.throws(() => run("real.sqrt.checked", 2, 4, 4), /fixed operation/);
  assert.throws(() => run("real.sqrt.checked", 1, 2, 2, "materialized"), /fixed operation/);
});
