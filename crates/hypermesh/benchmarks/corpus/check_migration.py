"""Check migration ledger names against native all-feature Rust test harnesses."""

from collections import defaultdict
from pathlib import Path
import subprocess
import tomllib


def main():
    """List each referenced harness once and report missing tests with their mapping IDs."""
    corpus = Path(__file__).resolve().parent
    with (corpus / "implementation-test-migration.toml").open("rb") as stream:
        ledger = tomllib.load(stream)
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
