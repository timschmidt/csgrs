#!/usr/bin/env node

import fs from "node:fs";
import path from "node:path";
import { measurementWarning } from "./measurement-status.mjs";

const criterionRoot = path.resolve(process.argv[2] ?? "target/criterion");
const format = process.argv[3] ?? "summary";
const tier = process.argv[4] ?? "adapter";

if (!new Set(["adapter", "retained"]).has(tier)) {
  throw new Error(`unknown benchmark tier ${tier}; expected adapter or retained`);
}

const exactImplementation =
  tier === "retained" ? "exactCorelib-retained" : "exactCorelib";

function walk(directory, results = []) {
  for (const entry of fs.readdirSync(directory, { withFileTypes: true })) {
    const candidate = path.join(directory, entry.name);
    if (entry.isDirectory()) {
      walk(candidate, results);
    } else if (entry.name === "benchmark.json" && path.basename(directory) === "new") {
      results.push(candidate);
    }
  }
  return results;
}

function readJson(file) {
  return JSON.parse(fs.readFileSync(file, "utf8"));
}

function family(operation) {
  if (operation.startsWith("rational.")) return "rational";
  if (operation.startsWith("real.")) return "real";
  if (operation.startsWith("complex.")) return "complex";
  if (/^vector[234]\./.test(operation)) return "vectors";
  if (/^matrix[34]\./.test(operation)) return "matrices";
  if (operation.startsWith("geometry2.")) return "geometry-2d";
  if (operation.startsWith("geometry3.")) return "geometry-3d";
  if (operation.startsWith("polynomial.") || operation.startsWith("bivariate.")) {
    return "polynomials";
  }
  if (operation.startsWith("triangulation.")) return "triangulation";
  if (operation.startsWith("curve.")) return "curves";
  if (operation.startsWith("mesh.")) return "meshes";
  if (operation.startsWith("path.")) return "paths";
  return "other";
}

function semanticStatus(operation) {
  if (/^matrix[34]\.determinant$/.test(operation)) return "divergent-family";
  // Only the old one-shot adapter rounded the expression before deciding its sign.
  if (tier === "adapter" && operation === "real.sign") return "historical-proxy";
  const warning = measurementWarning(operation, tier);
  if (warning) return warning;
  if (operation.startsWith("triangulation.")) return "adapted";
  return "matched";
}

function quantile(sorted, fraction) {
  if (sorted.length === 0) return Number.NaN;
  const position = (sorted.length - 1) * fraction;
  const lower = Math.floor(position);
  const upper = Math.ceil(position);
  if (lower === upper) return sorted[lower];
  return sorted[lower] + (sorted[upper] - sorted[lower]) * (position - lower);
}

function geometricMean(values) {
  return Math.exp(values.reduce((sum, value) => sum + Math.log(value), 0) / values.length);
}

// Criterion 0.5 computes the median on elapsed time per iteration. Read
// those samples once for the estimate check, outlier count and row count.
function readMeasurement(directory, id) {
  const sample = readJson(path.join(directory, "sample.json"));
  const { times, iters } = sample;
  if (!Array.isArray(times) || !Array.isArray(iters) || !times.length || times.length !== iters.length) {
    throw new Error(`missing or unpaired samples for ${id}`);
  }
  const values = times.map((time, i) => {
    if (!Number.isFinite(time) || time <= 0 || !Number.isSafeInteger(iters[i]) || iters[i] <= 0) {
      throw new Error(`invalid sample ${i} for ${id}`);
    }
    return time / iters[i];
  }).sort((a, b) => a - b);

  const fences = readJson(path.join(directory, "tukey.json"));
  if (!Array.isArray(fences) || fences.length !== 4 ||
      fences.some((v, i) => !Number.isFinite(v) || (i > 0 && v < fences[i - 1]))) {
    throw new Error(`invalid Tukey fences for ${id}`);
  }
  const median = readJson(path.join(directory, "estimates.json")).median;
  const medianNs = median?.point_estimate;
  const { lower_bound: lowerNs, upper_bound: upperNs, confidence_level: level } = median?.confidence_interval ?? {};
  if (![medianNs, lowerNs, upperNs].every(v => Number.isFinite(v) && v > 0) ||
      lowerNs > upperNs || !Number.isFinite((upperNs - lowerNs) / medianNs) ||
      (level !== undefined && !(Number.isFinite(level) && level > 0 && level < 1))) {
    throw new Error(`invalid median or confidence interval for ${id}`);
  }
  if (medianNs !== quantile(values, 0.5)) {
    throw new Error(`median does not match samples for ${id}`);
  }
  return {
    id, medianNs, lowerNs, upperNs, level,
    relativeCiWidth: (upperNs - lowerNs) / medianNs,
    outliers: values.filter(value => value < fences[1] || value > fences[2]).length,
    sampleCount: values.length,
  };
}

// The other native tier may coexist with the selected tier. Each full ID
// must identify one run and each operation must have just one Rust peer.
const seen = new Set();
const grouped = new Map();
for (const benchmarkFile of walk(criterionRoot)) {
  const id = readJson(benchmarkFile).full_id;
  const parsed = typeof id === "string" && /^([^/\s]+)\/([^/\s]+)$/.exec(id);
  if (!parsed) throw new Error(`invalid benchmark ID in ${benchmarkFile}`);
  if (seen.has(id)) throw new Error(`duplicate benchmark ID ${id}`);
  seen.add(id);
  const [, operation, implementation] = parsed;
  const entry = grouped.get(operation) ?? {};
  const measurement = readMeasurement(path.dirname(benchmarkFile), id);
  if (implementation === exactImplementation) {
    entry.exact = measurement;
  } else if (implementation.startsWith("hyper")) {
    if (entry.hyper) throw new Error(`multiple Hyper measurements: ${entry.hyper.id}, ${id}`);
    entry.hyper = measurement;
  } else if (implementation !== "exactCorelib" && implementation !== "exactCorelib-retained") {
    throw new Error(`unknown benchmark implementation in ${id}`);
  }
  grouped.set(operation, entry);
}
if (!grouped.size) throw new Error(`empty Criterion campaign at ${criterionRoot}`);

const rows = [...grouped.entries()]
  .map(([operation, pair]) => {
    if (!pair.exact || !pair.hyper) {
      throw new Error(`incomplete benchmark pair for ${operation}`);
    }
    const ratio = pair.exact.medianNs / pair.hyper.medianNs;
    if (!Number.isFinite(ratio) || !Number.isFinite(1 / ratio)) {
      throw new Error(`unrepresentable median ratio for ${operation}`);
    }
    if (pair.exact.level !== pair.hyper.level) {
      throw new Error(`different confidence levels for ${pair.exact.id} and ${pair.hyper.id}`);
    }
    let intervalWinner = "overlap";
    if (pair.exact.lowerNs > pair.hyper.upperNs) intervalWinner = "hyper";
    if (pair.exact.upperNs < pair.hyper.lowerNs) intervalWinner = "exactCore";
    return {
      operation,
      family: family(operation),
      semanticStatus: semanticStatus(operation),
      exactNs: pair.exact.medianNs,
      exactLowerNs: pair.exact.lowerNs,
      exactUpperNs: pair.exact.upperNs,
      hyperNs: pair.hyper.medianNs,
      hyperLowerNs: pair.hyper.lowerNs,
      hyperUpperNs: pair.hyper.upperNs,
      ratio,
      intervalWinner,
      exactRelativeCiWidth: pair.exact.relativeCiWidth,
      hyperRelativeCiWidth: pair.hyper.relativeCiWidth,
      exactOutliers: pair.exact.outliers,
      hyperOutliers: pair.hyper.outliers,
      exactSampleCount: pair.exact.sampleCount,
      hyperSampleCount: pair.hyper.sampleCount,
    };
  })
  .sort((left, right) => left.operation.localeCompare(right.operation));

function summarize(selected) {
  const ratios = selected.map((row) => row.ratio).sort((a, b) => a - b);
  const samples = selected.reduce(
    (sum, row) => sum + row.exactSampleCount + row.hyperSampleCount,
    0,
  );
  const outliers = selected.reduce(
    (sum, row) => sum + row.exactOutliers + row.hyperOutliers,
    0,
  );
  return {
    count: selected.length,
    exactWins: selected.filter((row) => row.intervalWinner === "exactCore").length,
    hyperWins: selected.filter((row) => row.intervalWinner === "hyper").length,
    overlaps: selected.filter((row) => row.intervalWinner === "overlap").length,
    geometricMeanRatio: geometricMean(ratios),
    medianRatio: quantile(ratios, 0.5),
    p10Ratio: quantile(ratios, 0.1),
    p90Ratio: quantile(ratios, 0.9),
    medianRelativeCiWidth: quantile(
      selected
        .flatMap((row) => [row.exactRelativeCiWidth, row.hyperRelativeCiWidth])
        .sort((a, b) => a - b),
      0.5,
    ),
    pairsWithAnyCiAbove10Pct: selected.filter(
      (row) => row.exactRelativeCiWidth > 0.1 || row.hyperRelativeCiWidth > 0.1,
    ).length,
    pairsWithAnyCiAbove25Pct: selected.filter(
      (row) => row.exactRelativeCiWidth > 0.25 || row.hyperRelativeCiWidth > 0.25,
    ).length,
    ratioBuckets: {
      exactAtLeast1_25x: selected.filter((row) => row.ratio < 0.8).length,
      within25Pct: selected.filter((row) => row.ratio >= 0.8 && row.ratio <= 1.25)
        .length,
      hyper1_25To2x: selected.filter((row) => row.ratio > 1.25 && row.ratio <= 2)
        .length,
      hyper2To10x: selected.filter((row) => row.ratio > 2 && row.ratio <= 10).length,
      hyper10To100x: selected.filter((row) => row.ratio > 10 && row.ratio <= 100)
        .length,
      hyperAbove100x: selected.filter((row) => row.ratio > 100).length,
    },
    samples,
    outliers,
    outlierRate: samples === 0 ? Number.NaN : outliers / samples,
  };
}

const familyNames = [...new Set(rows.map((row) => row.family))];
const families = Object.fromEntries(
  familyNames.map((name) => [name, summarize(rows.filter((row) => row.family === name))]),
);
const semanticStatuses = Object.fromEntries(
  [...new Set(rows.map((row) => row.semanticStatus))].map((status) => [
    status,
    summarize(rows.filter((row) => row.semanticStatus === status)),
  ]),
);
const result = {
  criterionRoot,
  generatedAt: new Date().toISOString(),
  tier,
  exactImplementation,
  overall: summarize(rows),
  families,
  semanticStatuses,
  fastestExactCore: [...rows].sort((a, b) => a.ratio - b.ratio).slice(0, 15),
  fastestHyper: [...rows].sort((a, b) => b.ratio - a.ratio).slice(0, 15),
  rows,
};

if (format === "json") {
  process.stdout.write(`${JSON.stringify(result, null, 2)}\n`);
} else if (format === "tsv") {
  process.stdout.write(
      "operation\tfamily\texact_median_ns\texact_ci_low_ns\texact_ci_high_ns\t" +
      "hyper_median_ns\thyper_ci_low_ns\thyper_ci_high_ns\texact_over_hyper_ratio\t" +
      "interval_winner\tsemantic_status\texact_outliers\thyper_outliers\n",
  );
  for (const row of rows) {
    process.stdout.write(
      [
        row.operation,
        row.family,
        row.exactNs,
        row.exactLowerNs,
        row.exactUpperNs,
        row.hyperNs,
        row.hyperLowerNs,
        row.hyperUpperNs,
        row.ratio,
        row.intervalWinner,
        row.semanticStatus,
        row.exactOutliers,
        row.hyperOutliers,
      ].join("\t") + "\n",
    );
  }
} else if (format === "markdown") {
  const duration = (nanoseconds) => {
    if (nanoseconds < 1_000) return `${nanoseconds.toFixed(2)} ns`;
    if (nanoseconds < 1_000_000) return `${(nanoseconds / 1_000).toFixed(2)} µs`;
    return `${(nanoseconds / 1_000_000).toFixed(2)} ms`;
  };
  const interval = (row, prefix) =>
    `${duration(row[`${prefix}Ns`])} ` +
    `[${duration(row[`${prefix}LowerNs`])}, ${duration(row[`${prefix}UpperNs`])}]`;
  const advantage = (row) =>
    row.ratio >= 1
      ? `Hyper ${row.ratio.toFixed(2)}×`
      : `exactCore ${(1 / row.ratio).toFixed(2)}×`;

  const ci = rows.every(row => grouped.get(row.operation).exact.level === 0.95) ? "95% CI" : "CI";
  process.stdout.write(
    `| Operation | Semantic status | exactCore median [${ci}] | ` +
      `Hyper median [${ci}] | Median advantage | CI result |\n`,
  );
  process.stdout.write("|---|---|---:|---:|---:|---|\n");
  for (const row of rows) {
    process.stdout.write(
      `| \`${row.operation}\` | ${row.semanticStatus} | ${interval(row, "exact")} | ` +
        `${interval(row, "hyper")} | ${advantage(row)} | ${row.intervalWinner} |\n`,
    );
  }
} else {
  process.stdout.write(
    `${JSON.stringify({ overall: result.overall, families, semanticStatuses }, null, 2)}\n`,
  );
}
