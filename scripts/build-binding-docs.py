#!/usr/bin/env python3
"""Build a local csgrs reference with offline wasm-bindgen trait links.

The default uses the normal locked generator. Use --generator-patch
only to compare the earlier comment-only proposal in an isolated build.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile

from check_rustdoc_derived import MemberDocs, derived_definitions
from document_rustdoc_generated import DESCRIBE, MEMBERS, binding_version, documented_bindings


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = "wasm-bindgen-macro-support-0.2.126"


def prepare_generator(work):
    """Copy the locked crate into scratch space after checking its archive digest."""
    checksum = binding_version()
    home = Path(os.environ.get("CARGO_HOME", Path.home() / ".cargo"))
    for archive in (home / "registry/cache").glob(f"*/{PACKAGE}.crate"):
        with archive.open("rb") as source:
            if hashlib.file_digest(source, "sha256").hexdigest() != checksum:
                continue
            source.seek(0)
            with tarfile.open(fileobj=source, mode="r:gz") as crate:
                crate.extractall(work, filter="data")
            break
    else:
        raise ValueError(f"expected the locked {PACKAGE}.crate in the Cargo cache")
    generator = work / PACKAGE
    apply_prose(generator, ROOT / "docs/research/wasm-bindgen-rustdoc.patch")
    return generator


def apply_prose(generator, patch):
    """Apply the proposed comments independently of any enclosing Git checkout."""
    code = generator / "src/codegen.rs"
    before = code.read_bytes().splitlines(keepends=True)
    # Otherwise Git can silently skip paths outside the current repository subdirectory.
    env = dict(os.environ, GIT_CEILING_DIRECTORIES=str(generator.parent))
    subprocess.run(["git", "apply", "--include=src/codegen.rs", patch],
                   cwd=generator, env=env, check=True)
    original = iter(before)
    line = next(original)
    after = code.read_bytes().splitlines(keepends=True)
    for candidate in after:
        if candidate == line:
            line = next(original, None)
        elif not candidate.startswith(b"                ///"):
            raise ValueError("unexpected change to binding generator")
    if line is not None or after == before:
        raise ValueError("incomplete binding documentation patch")


def link_descriptors(report, html):
    """Resolve Rustdoc's fragment-only links to the two hidden descriptor traits.

    Public Rustdoc omits the path to a hidden trait. Restrict the repair to
    the corresponding impl on the defining page. Leave all prose untouched.
    """
    for page, key, owner, _ in derived_definitions(report, "function"):
        trait, name = key[1:3]
        if (trait, name) not in MEMBERS or trait not in (DESCRIBE, DESCRIBE + "Vector"):
            continue
        path = html / page
        text = path.read_text(encoding="utf-8")
        fragment = f'href="#tymethod.{name}"'
        if fragment not in text:
            continue
        short = trait.split("::")[-1]
        title = report["paths"][owner]["path"][-1]
        start = text.index(f'id="impl-{short}-for-{title}"')
        end = text.find('<section id="impl-', start)
        if text.count(fragment) != 1 or fragment not in text[start:end]:
            raise ValueError(f"{page} ambiguous descriptor link for {name}")
        target = html.parent / "wasm_bindgen/describe" / f"trait.{short}.html"
        url = Path(os.path.relpath(target, path.parent)).as_posix()
        path.write_text(text.replace(fragment, f'href="{url}#tymethod.{name}"'), encoding="utf-8")


def verify_bindings(report, html):
    """Require direct prose, a unique signature and a working local trait link."""
    targets = {}
    pages = {}
    for kind, page, key in documented_bindings(report):
        trait, name = key[1:3]
        if (kind, page) not in pages:
            pages[kind, page] = MemberDocs.read(html / page, associated_types=kind == "assoc_type")
        parser = pages[kind, page]
        matches = list(parser.matches(*key))
        if len(matches) != 1 or not matches[0][1] or not parser.valid_anchor(matches[0][0], name):
            raise ValueError(f"{page} expected one documented {trait}::{name}")
        anchor, _ = matches[0]
        link, = (entry[1] for entry in parser.members if entry[4] == anchor)
        path, fragment = link.split("#")
        target = (html / page).parent / path
        if target not in targets:
            targets[target] = MemberDocs.read(target, associated_types=False).ids
        if targets[target][fragment] != 1:
            raise ValueError(f"{page} missing or ambiguous trait destination {link}")


def build(destination, public, wasm, generator_patch=False):
    """Publish the verified tree by renaming a completed sibling on the same filesystem."""
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(destination)
    with tempfile.TemporaryDirectory(dir=destination.parent) as folder:
        work = Path(folder).resolve()
        binding_version()
        cargo = ["cargo", "+nightly"]
        if generator_patch:
            paths = json.dumps([str(prepare_generator(work))], ensure_ascii=False)
            cargo.extend(["--config", "paths=" + paths])
        args = ["--frozen", "-p", "csgrs", "--lib", "--no-default-features", "--features", "csgrs/wasm",
                "--target-dir", work / "target"]
        output = work / "target"
        if wasm:
            args.extend(["--target", "wasm32-unknown-unknown"])
            output /= "wasm32-unknown-unknown"
        html = output / "doc"
        subprocess.run([*cargo, "rustdoc", *args, "--", "-Zunstable-options",
                        "--document-private-items", "--output-format", "json"], cwd=ROOT, check=True)
        inventory = work / "csgrs.json"
        (html / "csgrs.json").rename(inventory)
        # The descriptor module is hidden and the vector traits live in a private
        # module. Build their defining pages before selecting csgrs visibility.
        flags = os.environ.get("CARGO_ENCODED_RUSTDOCFLAGS")
        if flags is None:
            flags = "\x1f".join(os.environ.get("RUSTDOCFLAGS", "").split())
        hidden = "\x1f".join(filter(None, [flags, "-Zunstable-options", "--document-hidden-items"]))
        env = dict(os.environ, CARGO_ENCODED_RUSTDOCFLAGS=hidden + "\x1f--document-private-items")
        subprocess.run([*cargo, "doc", *args, "--no-deps", "-p", "wasm-bindgen"],
                       cwd=ROOT, env=env, check=True)
        # Showing hidden items in csgrs itself would suppress the public pages
        # of inlined curve exports. Restore the requested view before linking.
        subprocess.run([*cargo, "doc", *args, "--no-deps",
                        *([] if public else ["--document-private-items"])], cwd=ROOT, check=True)
        report = json.loads(inventory.read_bytes())
        if public:
            link_descriptors(report, html / "csgrs")
            subprocess.run([sys.executable, "-B", ROOT / "scripts/test-csgrs-rustdoc.py",
                            inventory, html / "csgrs"], cwd=ROOT, check=True)
        verify_bindings(report, html / "csgrs")
        if not public:
            inventory.rename(html / "csgrs.json")
        source = "isolated generator patch" if generator_patch else "ordinary locked generator"
        (html / "BINDING-DOCS.txt").write_text(
            f"Offline reference with {PACKAGE}, {source}.\n"
            "Includes internal dependency pages for local navigation.\n", encoding="utf-8")
        html.rename(destination)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path, help="New directory with an existing parent.")
    parser.add_argument("--public", action="store_true",
                        help="Public csgrs HTML. Omit the private JSON. "
                             "Both modes include internal wasm-bindgen documentation.")
    parser.add_argument("--wasm", action="store_true", help="Target wasm32-unknown-unknown.")
    parser.add_argument("--generator-patch", action="store_true",
                        help="Compare the earlier isolated generator patch.")
    args = parser.parse_args()
    try:
        build(args.destination, args.public, args.wasm, args.generator_patch)
    except (OSError, ValueError, tarfile.TarError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"cannot build binding documentation ({error})\n")
    print(f"Verified 96 generated members at {args.destination}/csgrs/index.html")
