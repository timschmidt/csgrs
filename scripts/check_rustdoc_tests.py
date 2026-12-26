#!/usr/bin/env python3
"""Check function docs on rustc --test -Zunpretty=expanded output.

Use one libtest expansion per file. Optionally supply the same test
executable's unfiltered --list -Z unstable-options --format=json output
to verify qualified names, source spans and ignored flags. Rustdoc JSON
under cfg(test) omits the harness functions. Check the descriptor and entry point
formats before attributing prose to a function. Exit 1 for missing prose
and 2 for an empty, incomplete or unrecognized inventory.
"""

import argparse
from collections import Counter
import json
from pathlib import Path
import re
import sys


# Only parse the attributes between a descriptor and its function. In
# particular, doc(hidden) on the compiler-generated static is irrelevant.
ATTRIBUTE = re.compile(
    r'\s*(?:'
    r'///(?!/)(?P<line>[^\n]*)'
    r'|/\*\*(?!\*)(?P<block>.*?)\*/'
    r'|#\[\s*doc\s*=\s*(?:"(?P<text>(?:[^"\\]|\\.)*)"'
    r'|r(?P<hash>#*)"(?P<raw>.*?)"(?P=hash))\s*\]'
    r'|#\[(?:[^\]"]|"(?:[^"\\]|\\.)*")*\])', re.S,
)


def function_documented(tail, name):
    """Read contiguous outer attributes, including multiline panic messages."""
    pos = 0
    documented = False
    while match := ATTRIBUTE.match(tail, pos):
        if match["text"] is not None:
            prose = json.loads('"' + match["text"] + '"', strict=False)
        else:
            prose = match["line"] or match["block"] or match["raw"] or ""
        documented |= bool(prose.strip())
        pos = match.end()
    header = re.match(r"\s*(?:pub(?:\([^)]+\))?\s+)?fn\s+(\w+)\s*\(\s*\)", tail[pos:])
    if not header or header[1] != name.rsplit("::", 1)[-1]:
        raise ValueError(f"unrecognized function following descriptor for {name}")
    return documented


def libtest_names(listing):
    """Count names in a plain test-only listing for stable WASI runners."""
    lines = listing.splitlines()
    summary = lines and re.fullmatch(r"(\d+) tests?, 0 benchmarks", lines[-1])
    if not summary or len(lines) < 3 or lines[-2] != "":
        raise ValueError("expected a complete libtest --list report without benchmarks")
    names = Counter()
    for line in lines[:-2]:
        name, _, kind = line.rpartition(": ")
        if not name or kind != "test":
            raise ValueError(f"invalid libtest entry: {line!r}")
        names[name] += 1
    if sum(names.values()) != int(summary[1]):
        raise ValueError("libtest --list count disagrees with its entries")
    return names


def check_test_list(expanded, listing):
    """Match each compiler descriptor to its location in a complete JSON discovery stream.

    Different targets can have identical qualified test names. Source locations
    distinguish their registrations, but cannot identify different builds of
    the same source when the registered names, spans and flags all agree.
    """
    def event(fields):
        """Reject ambiguous JSON objects before reading counts or test identities."""
        record = dict(fields)
        if len(record) != len(fields):
            raise ValueError("duplicate libtest discovery field")
        return record

    records = [json.loads(line, object_pairs_hook=event) for line in listing.splitlines()]
    if (len(records) < 3 or not all(isinstance(r, dict) for r in records)
            or records[0] != {"type": "suite", "event": "discovery"}):
        raise ValueError("expected a complete nonempty libtest JSON discovery report")
    found = Counter()
    ignored = 0
    for row in records[1:-1]:
        name, path, skip = row.get("name"), row.get("source_path"), row.get("ignore")
        span = tuple(row.get(k) for k in ("start_line", "start_col", "end_line", "end_col"))
        if (row.get("type") != "test" or row.get("event") != "discovered"
                or not isinstance(name, str) or not name or not isinstance(path, str) or not path
                or type(skip) is not bool or not all(type(n) is int and n > 0 for n in span)):
            raise ValueError(f"invalid libtest discovery entry: {row!r}")
        found[name, path, span, skip] += 1
        ignored += skip
    end = records[-1]
    size = len(records) - 2
    counts = {"tests": size, "benchmarks": 0, "total": size, "ignored": ignored}
    if (end.get("type") != "suite" or end.get("event") != "completed"
            or any(type(end.get(k)) is not int or end[k] != n for k, n in counts.items())):
        raise ValueError("libtest discovery summary disagrees with its entries")
    if found != expanded:
        raise ValueError(f"libtest registrations disagree: missing from expansion {dict(found - expanded)}, "
                         f"unexpected in expansion {dict(expanded - found)}")


def test_coverage(expanded, *, test_list=None):
    """Return qualified names, source locations and presence of nonblank docs."""
    harness = re.search(r"test::test_main_(?:static|env_args)\(&\[(.*?)\]\)\s*}\s*\Z",
                        expanded, re.S)
    if not harness:
        raise ValueError("expected a complete libtest expansion")
    entries = Counter(entry.strip() for entry in harness[1].split(","))
    blocks = re.split(r'(?m)^\s*name: test::StaticTestName\("', expanded[:harness.start()])
    rows = []
    registrations = Counter()
    for block in blocks[1:]:
        name = block.partition('"')[0]
        call = re.search(r'test::assert_test_result\(\s*(\w+)\(\)\)\),\s*};', block)
        if not call or call[1] != name.rsplit("::", 1)[-1]:
            raise ValueError(f"invalid test descriptor for {name}")
        descriptor = block[:call.start()]
        ignore = re.search(r"(?m)^\s*ignore: (true|false),", descriptor)
        source = re.search(
            r'source_file: ("(?:[^"\\]|\\.)+"),\s*start_line: (\d+)usize,\s*start_col: (\d+)usize,'
            r'\s*end_line: (\d+)usize,\s*end_col: (\d+)usize,', descriptor)
        if not source or not ignore:
            raise ValueError(f"missing test location or ignore flag for {name}")
        path = json.loads(source[1])
        span = tuple(map(int, source.groups()[1:]))
        registrations[name, path, span, ignore[1] == "true"] += 1
        rows.append((name, path, span[0], function_documented(block[call.end():], name)))
    if not rows or entries != Counter("&" + row[0].rsplit("::", 1)[-1] for row in rows):
        raise ValueError("test descriptors disagree with the libtest entry point")
    if test_list is not None:
        check_test_list(registrations, test_list)
    return rows


def main():
    """Report missing tests by qualified name and compiler source location."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("expansion", type=Path)
    parser.add_argument("--test-list", type=Path,
                        help="stdout from the matching binary --list -Z unstable-options --format=json")
    args = parser.parse_args()
    try:
        listing = args.test_list.read_text(encoding="utf-8") if args.test_list else None
        rows = test_coverage(args.expansion.read_text(encoding="utf-8"), test_list=listing)
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        return 2
    missing = [row for row in rows if not row[3]]
    for name, source, line, _ in sorted(missing):
        print(f"{source}:{line}: missing test documentation for {name}")
    print(f"{len(rows) - len(missing)}/{len(rows)} documented tests")
    return int(bool(missing))


if __name__ == "__main__":
    sys.exit(main())
