import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";

test("polynomial and triangle eligibility survives Criterion report generation", (t) => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "csgrs-criterion-"));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  const expected = {
    "polynomial.root_count": "matched",
    "polynomial.resultant": "divergent-family",
    "geometry3.triangle_relation_1": "historical-mismatch",
    "geometry3.triangle_relation_3": "historical-mismatch",
    "geometry3.triangle_relation_5": "historical-mismatch",
    "geometry3.triangle_relation_4": "divergent-family",
    "geometry3.triangle_intersects_line": "divergent-family",
    "geometry3.triangle_contains": "divergent-family",
  };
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
    assert.deepEqual(statuses, expected);
  }
});

test("both memory tables qualify archived triangle workloads", () => {
  const analyzer = fileURLToPath(new URL("./analyze-memory.mjs", import.meta.url));
  const input = fileURLToPath(new URL("../results/memory-sweep-2026-08-21.tsv", import.meta.url));
  const analyze = (format) => execFileSync(process.execPath, [analyzer, input, format], {
    encoding: "utf8",
  });
  const { comparableOperations } = JSON.parse(analyze("json"));
  const markdown = analyze("markdown");
  for (let i = 0; i <= 6; i++) {
    const id = `geometry3.triangle_relation_${i}`;
    const expected = [1, 3, 5].includes(i) ? "historical-mismatch" : "divergent-family";
    assert.equal(comparableOperations.find((item) => item.operation === id).semanticStatus, expected);
    assert.equal(markdown.split(`${id} (${expected})`).length - 1, 2);
  }
});
