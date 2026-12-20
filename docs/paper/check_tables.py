#!/usr/bin/env python3
"""Recalculate the manuscript's three tables from pinned E46 and E51 logs."""

import argparse
from decimal import Decimal
import gzip
import hashlib
import io
import json
from pathlib import Path
import re
from statistics import median
import subprocess
import tarfile

REVISION = "b20000e377626a41b6ff8e6f87aee2b20ebd7865"
VARIANTS = ("baseline", "candidate")


def records(repo, series, names):
    """Read selected regular files in one pass without unpacking or running binaries."""
    def read(filename):
        path = f"docs/evidence/2026-10-17-circle-support-reuse-{series}/{filename}"
        return subprocess.check_output(["git", "-C", repo, "show", f"{REVISION}:{path}"])

    if series == "index":
        index = json.loads(gzip.decompress(read("archive-members-v1.json.gz")))
        data = read("raw-evidence-v1.tar.xz")
    else:
        index = json.loads(read("archive-members-v1.json"))["members"]
        data = read("raw-evidence-v1.tar.gz")
    found = {}
    with tarfile.open(fileobj=io.BytesIO(data), mode="r|*") as archive:
        for item in archive:
            if item.name not in names:
                continue
            if not item.isfile() or item.name in found:
                raise ValueError(f"expected one regular file for {item.name}")
            raw = archive.extractfile(item).read()
            if hashlib.sha256(raw).hexdigest() != index[item.name]["sha256"]:
                raise ValueError(f"member digest mismatch for {item.name}")
            found[item.name] = raw.decode()
    if names - found.keys():
        raise ValueError(f"missing members {sorted(names - found.keys())}")
    return found


def phases(logs, stem, kind):
    """Require a completed certified process and retain the two decimal timers."""
    text = logs[stem + ".stdout"]
    if (json.loads(logs[stem + ".result.json"])["exit_code"] != 0
            or "test result: ok. 1 passed; 0 failed;" not in text
            or f"CIRCLE_{kind}_CERTAINTY Certified" not in text.splitlines()):
        raise ValueError(f"invalid process outcome for {stem}")
    samples = [json.loads(row, parse_float=Decimal) for row in
               re.findall(rf"CIRCLE_{kind}_SAMPLE (.+)", text)]
    if [sample["phase"] for sample in samples] != ["cold", "warm"]:
        raise ValueError(f"expected cold and warm samples for {stem}")
    return samples


def timings(repo):
    """Rebuild the small-batch and grouped rows in the published column order."""
    sizes = (1, 4, 8, 9, 16, 31, 32, 33, 64, 128)
    shifts = (64, 65536, 1048576)
    small = {(n, r, v): f"run/cost-matched-v1/n{n}-r{r}-{v}"
             for n in sizes for r in range(7) for v in VARIANTS}
    shared = {(b, g, v, p): f"grouped-repeat/b{b}-g{g}-p{p}-{v}"
              for b in shifts for g in range(7) for v in VARIANTS for p in range(8)}
    logs = records(repo, "index", {stem + suffix
                   for stem in (*small.values(), *shared.values())
                   for suffix in (".stdout", ".result.json")})
    for n in sizes:
        times = [[], [], [], []]
        queries = set()
        for r in range(7):
            for column, variant in enumerate(VARIANTS):
                stem = small[n, r, variant]
                for i, sample in enumerate(phases(logs, stem, "SMALL")):
                    if sample["count"] != n or sample["queries"] < 65536:
                        raise ValueError(f"unexpected workload for {stem}")
                    queries.add(sample["queries"])
                    times[2 * i + column].append(sample["seconds"])
        if len(queries) != 1:
            raise ValueError(f"unequal query counts at size {n}")
        yield " & ".join([str(n)] + [f"{median(t):.6f}" for t in times])
    for bits in shifts:
        baseline, candidate = [], []
        for g in range(7):
            for variant, totals in zip(VARIANTS, (baseline, candidate)):
                total = Decimal(0)
                for p in range(8):
                    stem = shared[bits, g, variant, p]
                    _, warm = phases(logs, stem, "SHARED")
                    if warm["coefficient_shift_bits"] != bits or warm["queries"] != 20000:
                        raise ValueError(f"unexpected workload for {stem}")
                    total += warm["seconds"]
                totals.append(total)
        a, b = median(baseline), median(candidate)
        positive = sum(y > x for x, y in zip(baseline, candidate))
        if 10 * b > 11 * a and positive == 7 and min(candidate) > max(baseline):
            raise ValueError(f"historical rejection threshold crossed at {bits} bits")
        yield (f"{bits} & {1000*a:.6f} & {1000*b:.6f} & "
               f"{100*(b/a-1):+.4f}\\% & {positive}/7")


def suites(repo):
    """Keep the two overlapping library runs separate."""
    names = {mode: f"run/{mode}/tests.stdout" for mode in ("no-feature", "all-feature")}
    logs = records(repo, "full-library", set(names.values()))
    for mode, name in names.items():
        summary = re.findall(r"test result: ok\. (\d+) passed; 0 failed; (\d+) ignored; "
                             r"0 measured; 0 filtered out", logs[name])
        if len(summary) != 1:
            raise ValueError(f"missing or ambiguous terminal summary for {mode}")
        passed, ignored = summary[0]
        yield f"{mode} & {passed} & 0 & {ignored}"


def check(repo, tables):
    """Reject missing, reordered, duplicated or changed data rows."""
    expected = [row + r"\\" for row in (*timings(repo), *suites(repo))]
    blocks = re.findall(r"\\midrule\n(.*?)\\bottomrule", tables, re.DOTALL)
    rows = [block.splitlines() for block in blocks]
    if [len(group) for group in rows] != [10, 3, 2]:
        raise ValueError("expected ten batch sizes, three shifts and two library modes")
    actual = [row.strip() for group in rows for row in group]
    if actual != expected:
        raise ValueError("table data differ from the retained observations")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path, help="local csgrs-evidence repository")
    check(parser.parse_args().evidence, Path(__file__).with_name("results.tex").read_text())
    print("Verified 476 process records, two library summaries and 15 table rows.")
