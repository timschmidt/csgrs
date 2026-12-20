#!/usr/bin/env python3
"""Install the pinned verifier or check Hyperreal's current production proofs."""

import argparse
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile
import zipfile

from check_verification_acceptance import check_acceptance, qualification_inputs, unique_fields
from verus_dependencies import prepare_dependencies, check_dependency_identity, sha256

ROOT = Path(__file__).resolve().parents[1]
PIN = json.loads((ROOT / "verification/toolchain.json").read_text())
INSTALL = ROOT / "target/verus" / PIN["version"]
DEFAULT_VERUS = INSTALL / "verus-x86-linux/verus"
REPORTS = ROOT / "target/verification"


def verifier():
    """Locate the executable and require its reported version and commit to match the pin."""
    path = Path(os.environ.get("VERUS", DEFAULT_VERUS)).expanduser().resolve()
    if not path.is_file():
        raise RuntimeError("Verus is missing; run python3 scripts/verify_verus.py install or set VERUS")
    result = subprocess.run(
        [str(path), "--version", "--output-json"], check=True, text=True, capture_output=True
    )
    version = json.loads(result.stdout)["verus"]
    if version["version"] != PIN["version"] or version["commit"] != PIN["commit"]:
        raise RuntimeError(f"Expected pinned Verus {PIN['version']}, got {version}")
    return path


def unpack_archive(archive, unpacked):
    """Extract the checksum-verified release below a single resolved directory."""
    unpacked = unpacked.resolve()
    with zipfile.ZipFile(archive) as bundle:
        for entry in bundle.infolist():
            destination = (unpacked / entry.filename).resolve()
            if not destination.is_relative_to(unpacked):
                raise RuntimeError(f"Invalid archive path: {entry.filename}")
            bundle.extract(entry, unpacked)
            if not entry.is_dir():
                # Keep only ordinary file permission bits from the archive.
                destination.chmod((entry.external_attr >> 16) & 0o777 or 0o644)


def install(archive):
    """Install the pinned Linux x86-64 release under target/verus. Check the archive digest before extracting into staging."""
    if (platform.system(), platform.machine()) != ("Linux", "x86_64"):
        raise RuntimeError("The checked-in installer currently pins Linux x86_64 only")
    installed = subprocess.run(
        ["rustup", "toolchain", "list"], check=True, text=True, capture_output=True
    ).stdout
    if PIN["rust_toolchain"] not in installed.split():
        subprocess.run(
            ["rustup", "toolchain", "install", PIN["rust_toolchain"], "--profile", "minimal", "--no-self-update"],
            check=True,
        )
    if DEFAULT_VERUS.exists():
        version = subprocess.run(
            [str(DEFAULT_VERUS), "--version", "--output-json"], check=True, text=True, capture_output=True
        )
        if json.loads(version.stdout)["verus"]["commit"] != PIN["commit"]:
            raise RuntimeError(f"Unexpected existing installation at {INSTALL}")
        print(DEFAULT_VERUS)
        return
    INSTALL.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="install-", dir=INSTALL.parent) as temporary:
        temporary = Path(temporary)
        if archive is None:
            archive = temporary / PIN["archive"]
            subprocess.run(
                ["curl", "--fail", "--location", "--proto", "=https", "--tlsv1.2",
                 "--retry", "3", "--output", str(archive), PIN["url"]],
                check=True,
            )
        if sha256(archive) != PIN["sha256"]:
            raise RuntimeError("Verus archive SHA-256 does not match the pinned upstream asset")
        unpacked = temporary / "unpacked"
        unpacked.mkdir()
        unpack_archive(archive, unpacked)
        for name in ["verus", "rust_verify", "z3", "cargo-verus"]:
            (unpacked / "verus-x86-linux" / name).chmod(0o755)
        shutil.move(str(unpacked), INSTALL)
    print(DEFAULT_VERUS)


def read_scope(root):
    """Validate the scope of this run before counting contracts or open obligations."""
    scope = json.loads((root / "verification/scope.json").read_text(), object_pairs_hook=unique_fields)
    if not isinstance(scope, dict):
        raise RuntimeError("Expected a proof scope object")

    def entries(key):
        """An absent inventory cannot establish coverage or completion."""
        rows = scope.get(key)
        if not isinstance(rows, list) or not rows:
            raise RuntimeError(f"Expected a nonempty list for {key}")
        return rows

    def record(name, seen, kind):
        """Require a distinct nonblank identifier in the given inventory."""
        if not isinstance(name, str) or not name.strip() or name != name.strip() or name in seen:
            raise RuntimeError(f"Invalid or duplicate {kind}: {name!r}")
        seen.add(name)

    names = set()
    for key in ("verified_executable_contracts", "verified_model_theorems"):
        for name in entries(key):
            record(name, names, "proof name")
    areas = set()
    for group in entries("obligations"):
        if not isinstance(group, dict):
            raise RuntimeError("Expected an obligation object")
        record(group.get("area"), areas, "obligation area")
        status = group.get("status")
        if not isinstance(status, str) or not status.strip():
            raise RuntimeError(f"Missing status for {group['area']}")
    return scope


def verify(require_complete):
    """Verify the connected production kernels and models, check proof and dependency identity, and write the report. The completion gate additionally requires baseline qualification."""
    def source_hashes():
        """Bind the assessment itself alongside the inputs it must qualify."""
        return qualification_inputs(ROOT, include_assessment=True)

    before = source_hashes()
    scope = read_scope(ROOT)
    path = verifier()
    REPORTS.mkdir(parents=True, exist_ok=True)
    dependency_args, dependencies = prepare_dependencies(ROOT, PIN, REPORTS)
    command = [
        str(path), "--edition=2024", "--crate-type=lib", "--crate-name=hyperreal_proofs",
        "--no-cheating", "--output-json", *dependency_args, "verification/lib.rs",
    ]
    result = subprocess.run(command, cwd=ROOT, text=True, capture_output=True)
    (REPORTS / "verus.json").write_text(result.stdout)
    (REPORTS / "verus.stderr").write_text(result.stderr)
    if result.stderr:
        print(result.stderr, file=sys.stderr, end="")
    if result.returncode:
        raise RuntimeError(f"Verus failed (exit {result.returncode}); see {REPORTS}")
    report = json.loads(result.stdout)
    verified = report["verification-results"]
    if not (
        verified["success"] and verified["is-verifying-entire-crate"]
        and verified["verified"] > 0 and verified["errors"] == 0
        and not verified["encountered-error"] and not verified["encountered-vir-error"]
    ):
        raise RuntimeError(f"Incomplete or failed verification: {verified}")
    details = report["func-details"]
    for name in scope["verified_executable_contracts"] + scope["verified_model_theorems"]:
        if f"hyperreal_proofs::{name}" not in details:
            raise RuntimeError(f"Expected contract or theorem missing from Verus output: {name}")
    if before != source_hashes():
        raise RuntimeError("Sources changed while Verus was running; rerun verification")
    check_dependency_identity(dependencies)
    evidence = {
        "command": command,
        "verus": report["verus"],
        "verification_results": verified,
        "sources": before,
        "scope": scope,
        "dependencies": dependencies,
    }
    (REPORTS / "evidence.json").write_text(json.dumps(evidence, indent=2) + "\n")
    print(f"Verus: {verified['verified']} verification units verified, 0 errors; "
          f"{len(scope['verified_executable_contracts'])} production contracts; "
          f"{len(scope['verified_model_theorems'])} arithmetic model theorems.")
    pending = [item for item in scope["obligations"] if item["status"] != "complete"]
    if pending:
        print(f"Full-crate proof incomplete: {len(pending)} obligation groups remain open.")
    if require_complete:
        failures = ["The full-crate proof obligation audit is incomplete"] if pending else []
        try:
            check_acceptance(ROOT)
        except (RuntimeError, OSError, ValueError, TypeError) as error:
            failures.append(str(error))
        if failures:
            raise RuntimeError("The 100% completion gate is not satisfied: " + "; ".join(failures))
        if before != source_hashes():
            raise RuntimeError("Sources changed while checking baseline acceptance; rerun verification")
        check_dependency_identity(dependencies)


def main():
    """Dispatch the install and verify commands with their optional local archive or completion gate."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    installer = commands.add_parser("install", help="install the pinned official Verus release")
    installer.add_argument("--archive", type=Path, help="use a local archive, still checking its SHA-256")
    checker = commands.add_parser("verify", help="verify all currently connected proof modules")
    checker.add_argument("--require-complete", action="store_true", help="also require the full proof audit and source-bound baseline qualification")
    args = parser.parse_args()
    if args.command == "install":
        install(args.archive)
    else:
        verify(args.require_complete)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, subprocess.CalledProcessError, OSError, ValueError, KeyError) as error:
        sys.exit(f"error: {error}")
