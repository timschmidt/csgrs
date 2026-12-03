import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";

test("polynomial family eligibility survives Criterion report generation", (t) => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "csgrs-criterion-"));
  t.after(() => fs.rmSync(root, { recursive: true, force: true }));
  const expected = {
    "polynomial.root_count": "matched",
    "polynomial.resultant": "divergent-family",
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
