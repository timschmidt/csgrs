"""Independent native scalar and complex production denominators and line gates."""

import hashlib
from pathlib import Path


def native_source_groups(root):
    """List the production files whose line coverage is gated separately for each family."""
    groups = {}
    for label, name in (("native_elliptic", "elliptic_integrals.rs"),
                        ("native_legendre", "legendre_integrals.rs"),
                        ("native_inverse_legendre", "inverse_legendre.rs"),
                        ("native_jacobi", "jacobi.rs")):
        sources = [root / "crates/hyperreal/src" / part / name
                   for part in ("computable/approximation", "computable/node", "real/arithmetic")]
        if label == "native_jacobi":
            sources.append(root / "crates/hyperreal/src/computable/node/log_argument.rs")
        groups[label] = sources
    groups["native_parameter_domain"] = [root / "crates/hyperreal/src/computable/node/ring_native_domain.rs"]
    groups["native_complex_elementary"] = [root / "crates/hyperlattice/src/complex/elementary.rs"]
    groups["native_complex_jacobi"] = [root / "crates/hyperlattice/src/complex/jacobi.rs"]
    groups["native_square_quotient"] = [root / "crates/hyperreal/src/computable/node/shared_square_quotient.rs"]
    groups["native_relations"] = [root / "crates/hyperreal/src/computable/node" / name
                                 for name in ("ring_native_relations.rs", "ring_native_reduction.rs",
                                              "ring_native_projection.rs", "ring_parameter_atoms.rs",
                                              "ring_native_division.rs")]
    return groups


def coverage_totals(rows, label):
    """Sum integral executable and covered counts, requiring a nonempty denominator."""
    count = covered = 0
    for row in rows:
        n, hit = row["count"], row["covered"]
        if type(n) is not int or type(hit) is not int or not 0 <= hit <= n:
            raise SystemExit(f"Invalid measured counts for {label}")
        count += n
        covered += hit
    if not count:
        raise SystemExit(f"Empty measurement for {label}")
    return {"count": count, "covered": covered, "percent": 100 * covered / count}


def native_elliptic_coverage(export, root):
    """Aggregate LLVM file summaries per family, requiring every file and a nonempty denominator."""
    groups = {}
    for label, sources in native_source_groups(root).items():
        files = {
            str(Path(file["filename"]).resolve().relative_to(root)): file["summary"]
            for dataset in export["data"] for file in dataset["files"]
            if Path(file["filename"]).resolve() in sources
        }
        if len(files) != len(sources):
            raise SystemExit(f"LLVM did not report every {label} implementation file")
        totals = {metric: coverage_totals((summary[metric] for summary in files.values()), label)
                  for metric in ("lines", "regions", "functions")}
        groups[label] = {
            "scope": f"{label} implementation files and listed helpers; shared dispatch and structural matching excluded",
            "files": files, "totals": totals,
            "source_sha256": {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in sources},
        }
    return groups


def check_native_elliptic_coverage(groups):
    """Require at least 95 percent production line coverage in each scalar or complex family."""
    # Keep the existing Carlson floor independent: new lines cannot mask a
    # regression in its denominator. Each later family gets its own floor.
    for label in ("native_elliptic", "native_legendre", "native_inverse_legendre", "native_jacobi",
                  "native_complex_jacobi", "native_square_quotient", "native_relations", "native_complex_elementary", "native_parameter_domain"):
        if groups[label]["totals"]["lines"]["percent"] < 95:
            raise SystemExit(f"{label} production line coverage is below the 95% gate")


def inverse_line_ranges(root):
    """Initialize the three inverse-file counters and their first inline-test boundaries."""
    native_sources = [root / "crates/hyperreal/src/computable/approximation/inverse_isometric_latitude.rs",
                      root / "crates/hyperreal/src/computable/approximation/certified_interval.rs",
                      root / "crates/hyperreal/src/real/arithmetic/isometric_latitude.rs"]
    counters = {}
    for path in native_sources:
        lines = enumerate(path.read_text().splitlines(), 1)
        boundary = next((n for n, line in lines if line.strip() == "#[cfg(test)]"), None)
        counters[str(path)] = {"count": 0, "covered": 0, "test_boundary": boundary}
    return counters


def exponential_line_ranges(root):
    """Initialize counters for the complete approximation and public exp functions."""
    exp_ranges = {}
    for path, start_marker, end_marker in [
        (root / "crates/hyperreal/src/computable/approximation/exp_sqrt.rs",
         "fn exp(", "fn expm1("),
        (root / "crates/hyperreal/src/real/arithmetic/elementary_functions.rs",
         "    pub fn exp(", "    /// Raise two to this Real exponent."),
    ]:
        lines = path.read_text().splitlines()
        start = next(i for i, line in enumerate(lines, 1) if line.startswith(start_marker))
        end = next(i for i, line in enumerate(lines, 1) if i > start and line.startswith(end_marker))
        exp_ranges[str(path)] = {"start": start, "end_exclusive": end, "count": 0, "covered": 0}
    return exp_ranges


def native_function_ranges(root):
    """Locate each selected production function by its source markers. Line ranges are one-based and half-open."""
    selectors = {
        "native_parameter_ring": [
            ("crates/hyperreal/src/computable/node/ring_polynomial.rs", "    fn multiply(", "    fn reduce_root_squares("),
            ("crates/hyperreal/src/computable/node/ring_quotient.rs", "    fn expand_quotient_uncached(", "    fn invert_admitted_quotient("),
        ],
        "native_atan2": [
            ("crates/hyperreal/src/real/arithmetic/elementary_functions.rs", "    pub fn atan2(", "    /// Resolve structural axes first"),
            ("crates/hyperreal/src/real/arithmetic/elementary_functions.rs", "    fn atan2_value(", "    /// The hyperbolic sine"),
        ],
        "computable_atan2": [
            ("crates/hyperreal/src/computable/node/roots_inverse_hyperbolic.rs", "    pub fn atan2(", "    /// Construct `2*atan("),
        ],
        "native_atan_deferred": [
            ("crates/hyperreal/src/computable/node/roots_inverse_hyperbolic.rs", "    fn atan_deferred(", "    fn asin_rational_deferred("),
        ],
    }
    groups = {}
    for label, entries in selectors.items():
        groups[label] = []
        for name, start_marker, end_marker in entries:
            path = root / name
            lines = path.read_text().splitlines()
            start = next(i for i, line in enumerate(lines, 1) if line.startswith(start_marker))
            end = next(i for i, line in enumerate(lines, 1) if i > start and line.startswith(end_marker))
            groups[label].append({"path": str(path), "start": start, "end_exclusive": end})
    return groups


def executable_lines(listing, paths):
    """Yield selected path, line number and hit status from a labeled LLVM listing.

    Every file header ends the preceding section, including headers for
    unselected files. A numbered source row can itself end with a colon.
    Rows without an execution count are outside the denominator.
    """
    active = None
    for line in listing.splitlines():
        fields = line.split("|", 2)
        if len(fields) == 3 and fields[0].strip().isdigit():
            count = fields[1].strip()
            if active is not None and count:
                yield active, int(fields[0]), count != "0"
        elif line.endswith(":"):
            path = line[:-1]
            active = path if path in paths else None


def count_function_lines(annotated, groups, root):
    """Count each physical executable line once in every complete named function.

    `annotated` is one `llvm-cov show` listing, or one listing per test
    executable. A line is executable when any listing maps it, and covered
    when any listing executed it. Separate listings are needed because
    llvm-cov loads each function name only once across all `--object`
    arguments: an unexecuted copy of an inline function in an earlier object
    can mask the executed copy in a later one, and the order follows Cargo's
    hashed artifact paths.
    """
    counts = {label: [dict(entry, measured={}) for entry in entries]
              for label, entries in groups.items()}
    paths = {entry["path"] for entries in groups.values() for entry in entries}
    for listing in [annotated] if isinstance(annotated, str) else annotated:
        for active, number, hit in executable_lines(listing, paths):
            for entries in counts.values():
                for entry in entries:
                    if entry["path"] == active and entry["start"] <= number < entry["end_exclusive"]:
                        entry["measured"][number] = entry["measured"].get(number, False) or hit
    report = {}
    for label, entries in counts.items():
        files = {}
        for entry in entries:
            if not entry["measured"]:
                raise SystemExit(f"LLVM reported no {label} function executable lines")
            path = str(Path(entry["path"]).relative_to(root))
            row = {key: entry[key] for key in ("start", "end_exclusive")}
            row.update(count=len(entry["measured"]), covered=sum(entry["measured"].values()),
                       uncovered=sorted(n for n, hit in entry["measured"].items() if not hit))
            files.setdefault(path, []).append(row)
        total = {key: sum(row[key] for rows in files.values() for row in rows)
                 for key in ("count", "covered")}
        total["percent"] = 100 * total["covered"] / total["count"]
        report[label] = {
            "scope": "complete named production functions; physical executable lines",
            "regions_functions_branches": "not measured separately for these function ranges",
            "files": files,
            "physical_executable_lines": total,
            "source_sha256": {path: hashlib.sha256((root / path).read_bytes()).hexdigest()
                              for path in files},
        }
    return report


def check_source_hashes(group, base, paths, label):
    """Bind every digest to its expected source path before reading measured counts."""
    hashes = group["source_sha256"]
    if hashes.keys() != set(paths):
        raise SystemExit(f"Incomplete source hashes for {label}")
    for path, digest in hashes.items():
        if digest != hashlib.sha256((base / path).read_bytes()).hexdigest():
            raise SystemExit(f"Measured production source changed for {label}: {path}")


def check_replayed_production_coverage(report, root):
    """Verify the crate totals, native inverse gate and reported exponential ranges on replay."""
    crate = root / "crates/hyperspatial"
    sources = {str(p.relative_to(crate)) for p in (crate / "src").rglob("*.rs")}
    check_source_hashes(report, crate, sources, "hyperspatial")
    # The crate root only declares modules and re-exports; LLVM can omit it.
    files = report["files"]
    if not sources - {"src/lib.rs"} <= files.keys() <= sources:
        raise SystemExit("Incomplete measured files for hyperspatial")
    for metric in ("lines", "regions", "functions"):
        total = coverage_totals((row[metric] for row in files.values()), "hyperspatial")
        if report["totals"][metric] != total or (metric == "lines" and total["percent"] < 95):
            raise SystemExit(f"Inconsistent or failing hyperspatial {metric} total")

    for label, ranges in (("native_inverse", inverse_line_ranges(root)),
                          ("native_exponential", exponential_line_ranges(root))):
        group = report[label]
        expected = {str(Path(path).relative_to(root)): row for path, row in ranges.items()}
        check_source_hashes(group, root, expected, label)
        rows = group["files"]
        if rows.keys() != expected.keys():
            raise SystemExit(f"Incomplete measured files for {label}")
        for path, bounds in expected.items():
            row = rows[path]
            if any(row[k] != v for k, v in bounds.items() if k not in ("count", "covered")):
                raise SystemExit(f"Changed measured range for {label}: {path}")
            if not row["count"]:
                raise SystemExit(f"Empty measurement for {label}: {path}")
        total = coverage_totals(rows.values(), label)
        if label == "native_inverse" and (
                group["physical_executable_lines"] != total or total["percent"] < 95):
            raise SystemExit("Inconsistent or failing native_inverse line total")


def check_native_function_coverage(report):
    """Check each group's complete source ranges, hashes and measured 95% floor."""
    root = Path(__file__).resolve().parents[3]
    for label, ranges in native_function_ranges(root).items():
        group = report[label]
        expected = {}
        for entry in ranges:
            path = str(Path(entry["path"]).relative_to(root))
            expected.setdefault(path, []).append((entry["start"], entry["end_exclusive"]))

        files = group["files"]
        check_source_hashes(group, root, expected, label)
        if files.keys() != expected.keys():
            raise SystemExit(f"Incomplete measured sources for {label}")

        for path, spans in expected.items():
            rows = files[path]
            measured = [(row["start"], row["end_exclusive"]) for row in rows]
            if sorted(measured) != sorted(spans):
                raise SystemExit(f"Incomplete function ranges for {label}: {path}")
            for row in rows:
                start, end = row["start"], row["end_exclusive"]
                # Older reports retain counts without individual missed line numbers.
                missed = row.get("uncovered")
                if not 0 < row["count"] <= end - start:
                    raise SystemExit(f"Inconsistent executable line count for {label}: {path}")
                if missed is not None and (
                        len(missed) != row["count"] - row["covered"]
                        or len(set(missed)) != len(missed)
                        or any(type(n) is not int or not start <= n < end for n in missed)):
                    raise SystemExit(f"Inconsistent uncovered lines for {label}: {path}")

        total = coverage_totals((row for rows in files.values() for row in rows), label)
        if group["physical_executable_lines"] != total or total["percent"] < 95:
            raise SystemExit(f"{label} production function line coverage is inconsistent or below "
                             f"the 95% gate: {total}, files {files}")
