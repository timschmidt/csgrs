#!/usr/bin/env python3
"""Validate archive bytes, staged blobs, entry-point syntax and source paths.

This legacy check requires a staged relocation and its original compatibility
links. It invokes the archived dependency checker after validation. For the
split import use replay-import.sh instead. See INTEGRATION.md for the known
historical discrepancy.
"""
import argparse
import ast
import collections
import concurrent.futures
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

REPO = Path(__file__).resolve().parents[1]
ARCHIVE = REPO / 'audits'


# Use the same framed Git reader as the repository evidence manifest.
sys.path.insert(0, str(REPO.parents[1] / "scripts"))
from evidence_archive import blob_digests


def sibling(name):
    """Load one of the hyphenated comparison checks beside this script."""
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def index_check(manifest):
    """Compare stage-zero mode, size and digest for each record, hashing shared blobs once."""
    index = sibling('verify-import').staged_entries(REPO)
    expected = collections.defaultdict(set)
    for entry in manifest['files']:
        key = 'audits/' + entry['destination']
        if key not in index:
            raise ValueError('missing staged artifact: ' + key)
        mode, oid = index[key]
        if mode != ('100755' if entry['mode'] & 0o111 else '100644'):
            raise ValueError('staged mode mismatch: ' + key)
        expected[oid].add((entry['sha256'], entry['bytes']))
    for oid, digest in blob_digests(REPO, expected).items():
        if expected[oid] != {digest}:
            raise ValueError('staged byte transformation: ' + oid)
    return {'artifacts': len(manifest['files']), 'distinct_blobs': len(expected),
            'staged_bytes_match_original': True}


def syntax_check(manifest):
    """Parse selected top-level and qualification scripts without running the probes."""
    files = []
    for row in manifest['files']:
        p = Path(row['destination'])
        if p.suffix not in {'.mjs', '.py', '.sh'}:
            continue
        if not (len(p.parts) == 2 and p.parts[0] == 'tmp' or '-qualification/' in str(p)):
            continue
        if any(x in p.parts for x in ('snapshot', 'source', 'before-source',
                                     'hyperreal', 'hypersolve', 'hypercurve')):
            continue
        files.append(p)

    def check(p):
        """Use the matching language parser for one archived script."""
        file = ARCHIVE / p
        if p.suffix == '.py':
            ast.parse(file.read_bytes(), str(file))
        else:
            command = ['node', '--check', str(file)] if p.suffix == '.mjs' else ['bash', '-n', str(file)]
            subprocess.run(command, capture_output=True, check=True)

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as executor:
        list(executor.map(check, files))
    return {'checked': len(files), 'by_extension': dict(collections.Counter(p.suffix for p in files))}


def rust_targets():
    """Check the first package in each representative Cargo manifest for missing source files."""
    paths = ['tmp/realistic-audit', 'tmp/boehm-reals-audit',
             'tmp/published-reals-audit', 'tmp/interval-computable-audit',
             'workspace/exact-real-references/escardo-qualification']
    results = []
    for path in paths:
        result = subprocess.run(['cargo', 'metadata', '--manifest-path',
                                 str(ARCHIVE / path / 'Cargo.toml'), '--no-deps',
                                 '--format-version', '1'], capture_output=True, text=True, check=True)
        package = json.loads(result.stdout)['packages'][0]
        missing = [t['src_path'] for t in package['targets'] if not Path(t['src_path']).is_file()]
        if missing:
            raise ValueError(f"missing Cargo target sources in {path}: {missing}")
        results.append({'package': package['name'], 'targets': len(package['targets'])})
    return results


def main():
    """Run the original relocation checks before reporting the dependency checker output."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    manifest = json.loads((ARCHIVE / 'migration.json').read_text())
    migration = sibling('consolidate-audits')
    migration.verify(manifest)
    report = {'scope': 'migration integrity, staged files and representative entry points',
              'archive': migration.summary(manifest), 'index': index_check(manifest),
              'syntax': syntax_check(manifest), 'rust_packages': rust_targets()}
    result = subprocess.run(['node', str(ARCHIVE / 'workspace/exact-real-references/constructible-qualification/verify-dependencies.mjs')],
                            capture_output=True, text=True, check=True)
    report['dependency_archives'] = json.loads(result.stdout)
    print(json.dumps(report, indent=2))
    if args.output:
        args.output.write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
