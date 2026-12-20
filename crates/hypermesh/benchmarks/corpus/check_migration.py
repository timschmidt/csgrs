"""Check registered replacements and optionally replay the historical source inventory."""

import argparse
from collections import defaultdict
import hashlib
from pathlib import Path
import subprocess
import tomllib


def check_sources(root, ledger):
    """Verify each pre-cutover blob and count standalone test attributes in its exact bytes."""
    revision = ledger["workspace_source_commit"]
    for source in ledger["removed_source"]:
        path = source["path"]
        blob = subprocess.check_output(
            ["git", "cat-file", "blob", f"{revision}:./{path}"], cwd=root
        )
        if hashlib.sha256(blob).hexdigest() != source["sha256"]:
            raise SystemExit(f"{path} differs from the pinned source digest")
        count = sum(line.strip() == b"#[test]" for line in blob.splitlines())
        if count != source["test_count"]:
            raise SystemExit(f"{path} contains {count} test attributes, expected {source['test_count']}")
        print(f"Verified {path} at {revision} with {count} test attributes.")


def main():
    """Check selected historical evidence, then list each replacement harness once."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check-sources", action="store_true",
        help="also check pre-cutover files in a checkout with workspace history",
    )
    args = parser.parse_args()
    corpus = Path(__file__).resolve().parent
    with (corpus / "implementation-test-migration.toml").open("rb") as stream:
        ledger = tomllib.load(stream)
    if args.check_sources:
        check_sources(corpus.parent.parent, ledger)
    harnesses = defaultdict(lambda: defaultdict(set))
    for mapping in ledger["mapping"]:
        for reference in mapping["replacement_tests"]:
            if reference.startswith("tests/"):
                source, name = reference.split("::", 1)
                target = Path(source)
                if target.parent != Path("tests") or target.suffix != ".rs":
                    raise ValueError(f"invalid integration test reference {reference}")
                harness = ("--test", target.stem)
            else:
                harness, name = ("--lib",), reference
            harnesses[harness][name].add(mapping["id"])

    missing = []
    for harness, expected in sorted(harnesses.items()):
        listing = subprocess.run(
            ["cargo", "test", "--locked", "--all-features", *harness, "--", "--list", "--format=terse"],
            cwd=corpus.parent.parent,
            stdout=subprocess.PIPE,
            text=True,
            check=True,
        )
        registered = {
            line.removesuffix(": test")
            for line in listing.stdout.splitlines()
            if line.endswith(": test")
        }
        for name in sorted(expected.keys() - registered):
            missing.append(f"{' '.join(harness)}: {name} ({', '.join(sorted(expected[name]))})")
    if missing:
        raise SystemExit("Unregistered migration tests\n" + "\n".join(missing))
    print(f"Verified {sum(map(len, harnesses.values()))} test names in {len(harnesses)} harnesses.")


if __name__ == "__main__":
    main()
