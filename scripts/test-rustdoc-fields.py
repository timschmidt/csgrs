#!/usr/bin/env python3
"""Regression checks for documentation inventory scope and compiler item attribution."""

import hashlib
import json
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import unittest

from paired_rustdoc import inventory_header
from check_rustdoc_derived import check_pages, derived_methods, export_pages
from document_rustdoc_generated import DESCRIBE, VECTOR, binding_note, check_binding, eq_fields, reference
from check_rustdoc_fields import field_coverage
from check_rustdoc_html import check_introduction
from check_rustdoc_items import item_coverage
from check_rustdoc_links import BLOB, check_crate, repair_interval_links


class RenderedLinkTests(unittest.TestCase):
    """Exercise paths that the compiler accepted but the browser could not follow."""

    def test_inlined_interval_implementation_members(self):
        """The private build must link each implementation to the inlined declaration."""
        with tempfile.TemporaryDirectory() as folder:
            crate = Path(folder) / "hyperlattice"
            sibling = Path(folder) / "hyperlattice_interval"
            for root in (crate, sibling):
                root.mkdir()
                (root / "index.html").touch()
            page = crate / "trait.IntervalArithmetic.html"
            prefix = "../hyperlattice_interval/foreigntype.backend.html"
            links = (
                f'<a href="{prefix}#associatedtype.Width">Width</a>'
                f'<a href="{prefix}#tymethod.width">width</a>'
            ) * 6
            width = '<section id="tymethod.width"></section>'
            declaration = '<section id="associatedtype.Width"></section>'
            for invalid in ("", width * 2):
                page.write_text(declaration + invalid + links)
                with self.assertRaisesRegex(ValueError, "cannot uniquely resolve"):
                    repair_interval_links(crate)
                self.assertEqual(page.read_text(), declaration + invalid + links)
            page.write_text(declaration + width + links)
            self.assertEqual(len(check_crate(crate, check_siblings=True)[1]), 2)
            self.assertEqual(repair_interval_links(crate), 12)
            self.assertEqual(page.read_text(), declaration + width + links.replace(prefix, ""))
            self.assertEqual(repair_interval_links(crate), 0)
            self.assertEqual(check_crate(crate, check_siblings=True), (2, []))

    def test_inlined_function_uses_exported_page(self):
        """A private definition exists only at its own path, even when inlined at the root."""
        with tempfile.TemporaryDirectory() as folder:
            crate = Path(folder) / "hyperlimit"
            child = crate / "predicates"
            child.mkdir(parents=True)
            (crate / "index.html").write_text('<a href="fn.classify_ball_sign.html">classify</a>')
            (crate / "fn.classify_ball_sign.html").touch()
            (child / "fn.classify_ball_sign_with_policy.html").touch()
            source = child / "fn.certified_ball_sign_with_policy.html"
            source.write_text('<a href="../fn.classify_ball_sign_with_policy.html">classify</a>')
            pages, errors = check_crate(crate)
            self.assertEqual(pages, 4)
            self.assertEqual(errors, [
                "hyperlimit/predicates/fn.certified_ball_sign_with_policy.html: "
                "missing local page hyperlimit/fn.classify_ball_sign_with_policy.html"
            ])
            source.write_text('<a href="../fn.classify_ball_sign.html?mode=all#examples">use</a>')
            self.assertEqual(check_crate(crate), (4, []))

    def test_included_markdown_and_module_links(self):
        """A repository file does not accompany the HTML copy of a README."""
        with tempfile.TemporaryDirectory() as folder:
            repo = Path(folder)
            (repo / "guide.md").touch()
            crate = repo / "doc" / "example"
            crate.mkdir(parents=True)
            with self.assertRaisesRegex(ValueError, "missing a crate index"):
                check_crate(crate)
            index = crate / "index.html"
            # Inlined interval types once retained this literal crate-relative URL.
            for target in ("guide.md", "self", "crate#replay-needs-the-source-type", BLOB + "missing.md"):
                with self.subTest(target=target):
                    index.write_text(f'<a href="{target}">guide</a>')
                    self.assertEqual(len(check_crate(crate, repo)[1]), 1)
            index.write_text(
                f'<a href="{BLOB}guide.md">guide</a>'
                '<!-- <a href="missing.html">comment</a> -->'
                '<a href="../other/index.html">dependency</a>'
                '<a href="#examples">local</a>'
            )
            self.assertEqual(check_crate(crate, repo), (1, []))


class IntroductionTests(unittest.TestCase):
    """Check the type's rendered prose independently of its member documentation."""

    def test_inlined_type_introduction(self):
        """A documented field cannot supply the type's opening paragraph."""
        field = '<div class="docblock"><p>Parameter of the visit.</p></div>'
        with tempfile.TemporaryDirectory() as folder:
            page = Path(folder) / "struct.Visit.html"
            page.write_text(field)
            self.assertEqual(check_introduction(page), f"{page} has no introduction")
            start = '<details class="toggle top-doc"><div class="docblock"><p>'
            end = '</p></div></details>' + field
            intro = 'One <code>Visit</code>\non a curve.'
            page.write_text(start + intro + end)
            self.assertIsNone(check_introduction(page))
            page.write_text(start + intro + '\nOne Visit\non a curve.' + end)
            self.assertEqual(check_introduction(page), f"{page} repeats its introduction")

    def test_flags_overloads_follow_the_trait(self):
        """Rust 1.88 and 1.100 assign the same Output anchor to different operators."""
        script = Path(__file__).with_name("test-voxelis-rustdoc.py")
        check = runpy.run_path(str(script))["check_page"]
        expected = {"BitAnd::Output": ("associatedtype.Output", "Intersection."),
                    "BitOr::Output": ("associatedtype.Output", "Union.")}
        intro = '<details class="top-doc"><p>VTM encoding.</p><table>'
        first = '<tr><td><a href="#impl-BitAnd-for-Flags">BitAnd::Output</a></td><td>Both bits.</td></tr>'
        second = '<tr><td><a href="#impl-BitOr-for-Flags">BitOr::Output</a></td><td>Either bit.</td></tr>'
        body = ('</table></details><details><section class="impl" id="impl-BitAnd-for-Flags"></section>'
                '<section class="associatedtype trait-impl" id="associatedtype.Output-2"></section>'
                '<div class="docblock"><p>Intersection.</p></div></details>'
                '<details><section class="impl" id="impl-BitOr-for-Flags"></section>'
                '<section class="associatedtype trait-impl" id="associatedtype.Output"></section>'
                '<div class="docblock"><p>Union.</p></div></details>')
        with tempfile.TemporaryDirectory() as folder:
            page = Path(folder) / "struct.Flags.html"
            page.write_text(intro + first + second + body)
            check(page, expected, private=False, guide=set(expected))
            for broken in [
                first.replace("#impl-BitAnd-for-Flags", "#associatedtype.Output"),
                first.replace("#impl-BitAnd-for-Flags", "#impl-BitOr-for-Flags"),
                first.replace("Both bits.", ""), first + first, "",
            ]:
                with self.subTest(broken=broken), self.assertRaises(ValueError):
                    page.write_text(intro + broken + second + body)
                    check(page, expected, private=False, guide=set(expected))
            page.write_text(intro + first + second + body.replace("associatedtype.Output-2", "method.fmt"))
            with self.assertRaisesRegex(ValueError, "signature"):
                check(page, expected, private=False, guide=set(expected))

            for broken in ("", "Union.", "Read more"):
                with self.subTest(prose=broken), self.assertRaisesRegex(ValueError, "direct prose"):
                    page.write_text(intro + first + second + body.replace("Intersection.", broken))
                    check(page, expected, private=False, guide=set(expected))

    def test_flags_field_requires_its_own_prose(self):
        """The guide cannot replace the private word's source or rendered documentation."""
        script = runpy.run_path(str(Path(__file__).with_name("test-voxelis-rustdoc.py")))
        for missing in (None, " ", "``"):
            with self.subTest(missing=missing), self.assertRaisesRegex(ValueError, "Flags.0"):
                script["direct_docs"]({"docs": missing}, "Flags.0")
        expected = {"Flags.0": ("structfield.0", "Word in host order.")}
        intro = ('<details class="top-doc"><p>VTM encoding.</p><table>'
                 '<tr><td>Flags.0</td><td>Word in host order.</td></tr></table></details>')
        field = '<span id="structfield.0">0: u16</span>'
        with tempfile.TemporaryDirectory() as folder:
            page = Path(folder) / "struct.Flags.html"
            page.write_text(intro)
            script["check_page"](page, expected, private=False, guide=set(expected))
            page.write_text(intro + field)
            with self.assertRaisesRegex(ValueError, "direct prose"):
                script["check_page"](page, expected, private=True, guide=set(expected))
            page.write_text(intro + field + '<div class="docblock">Word in host order.</div>')
            script["check_page"](page, expected, private=True, guide=set(expected))
            with self.assertRaisesRegex(ValueError, "visibility"):
                script["check_page"](page, expected, private=False, guide=set(expected))

    def test_export_with_intra_doc_link(self):
        """A linked code span contributes just its visible text to the summary."""
        with tempfile.TemporaryDirectory() as folder:
            page = Path(folder) / "fn.compare.html"
            page.write_text(
                '<details class="top-doc"><p>See <a href="enum.Sign.html">'
                '<code>Sign</code></a>.</p></details>'
            )
            self.assertIsNone(check_introduction(page, "See [`Sign`]."))
            self.assertIsNotNone(check_introduction(page, "See [`Order`]."))

    def test_export_summary_stops_before_definition(self):
        """A forwarding sentence belongs in a separate paragraph below the export summary."""
        with tempfile.TemporaryDirectory() as folder:
            page = Path(folder) / "enum.ScientificCase.html"
            summary = "Selects the format's `e` or `E` marker."
            first = '<details class="top-doc"><p>Selects the format’s <code>e</code> or <code>E</code> marker.'
            rest = "Formats scientific notation.</p></details>"
            page.write_text(first + "\n" + rest)
            self.assertEqual(
                check_introduction(page, summary),
                f"{page}: expected only the export summary in the first paragraph",
            )
            page.write_text(first + "</p><p>" + rest)
            self.assertIsNone(check_introduction(page, summary))


class DerivedMethodTests(unittest.TestCase):
    """Keep a compiler-derived equality method separate from handwritten overloads."""

    def setUp(self):
        """Model an external trait implemented on a private local type."""
        self.report = {
            "includes_private": True,
            "root": 1,
            "index": {
                "1": {"name": "geometry", "crate_id": 0, "attrs": [],
                      "span": {"filename": "src/lib.rs"}},
                "2": {"crate_id": 0, "attrs": ["automatically_derived"],
                      "inner": {"impl": {"trait": {"id": 7}, "items": [3],
                                         "for": {"resolved_path": {"id": 8}}}}},
                "3": {"name": "eq", "crate_id": 0, "attrs": [], "inner": {"function": {}},
                      "span": {"filename": "src/root.rs", "begin": [12, 3], "end": [12, 12]}},
            },
            "paths": {
                "7": {"kind": "trait", "crate_id": 2, "path": ["core", "cmp", "PartialEq"]},
                "8": {"kind": "enum", "crate_id": 0, "path": ["geometry", "root", "Root"]},
            },
        }
        self.method = (
            '<details class="toggle method-toggle"><summary><section id="method.eq" class="method trait-impl">'
            '<a class="src rightside" href="../../src/geometry/root.rs.html#12">Source</a>'
            '<a href="../core/cmp/trait.PartialEq.html#tymethod.eq" class="fn">eq</a>'
            '</section></summary><div class="docblock">Equality <code>==</code>. '
            '<a href="#">Read more</a></div></details>'
        )

    def test_derived_method_requires_a_unique_matching_section_id(self):
        """Allow numbered overloads but reject unreachable or misleading fragments."""
        pages = derived_methods(self.report)
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            numbered = self.method.replace('id="method.eq"', 'id="method.eq-12"')
            page.write_text(numbered)
            self.assertEqual(check_pages(pages, directory), [])
            for broken in (self.method.replace('id="method.eq"', ""),
                           self.method.replace('id="method.eq"', 'id="method.ne"'),
                           self.method.replace('id="method.eq"', 'id="associatedtype.eq"'),
                           numbered.replace("eq-12", "eq-extra"),
                           numbered + '<span id="method.eq-12"></span>'):
                with self.subTest(broken=broken):
                    page.write_text(broken)
                    error, = check_pages(pages, directory)
                    self.assertIn("PartialEq::eq", error)
                    self.assertIn("section", error)

    def test_rust_188_derive_marker(self):
        """Format 45 surrounds the derive marker with attribute syntax."""
        expected = derived_methods(self.report)
        self.report["index"]["2"]["attrs"] = ["#[automatically_derived]"]
        self.assertEqual(derived_methods(self.report), expected)
        self.report["index"]["2"]["attrs"] = ['#[doc = "automatically_derived"]']
        with self.assertRaisesRegex(ValueError, "no automatically derived methods"):
            derived_methods(self.report)

    def test_match_source_and_trait_within_one_method(self):
        """Sibling documentation and another overload cannot cover the derived method."""
        pages = derived_methods(self.report)
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            self.assertEqual(check_pages(pages, directory), ["root/enum.Root.html missing owner page"])
            other = self.method.replace("#12", "#41-44").replace('id="method.eq"', 'id="method.eq-1"')
            page.write_text(self.method + other)
            self.assertEqual(check_pages(pages, directory), [])
            for broken in [
                self.method.replace("Equality <code>==</code>. ", ""),
                self.method.replace("trait.PartialEq", "trait.Other"),
                self.method.replace("tymethod.eq", "tymethod.ne"),
                self.method.replace("root.rs", "other.rs"),
                self.method.replace("trait-impl", "inherent"),
                self.method + self.method,
            ]:
                with self.subTest(broken=broken):
                    page.write_text(broken + other)
                    self.assertEqual(len(check_pages(pages, directory)), 1)

    def test_derived_exports_need_each_inlined_copy(self):
        """Check named copies independently, including links through a renamed export."""
        index = self.report["index"]
        index["1"]["inner"] = {"module": {"items": [4, 5, 6, 7]}}
        index["4"] = dict(index["1"], name="root", visibility="default",
                          inner={"module": {"items": [8]}})
        index["8"] = dict(index["1"], name="Root", visibility="public", inner={"enum": {}})
        for key, name in (("5", "Root"), ("6", "RootKey"), ("7", "Link")):
            binding = {"id": 8, "name": name, "is_glob": False, "source": "root::Root"}
            index[key] = dict(index["1"], name=None, visibility="public", inner={"use": binding})
        listing = ('<dt><a class="enum" href="enum.Root.html">Root</a></dt>'
                   '<dt><a class="enum" href="enum.RootKey.html">Root<wbr>Key</a></dt>'
                   '<dt id="reexport.Link"><a class="enum" href="enum.RootKey.html">Root</a></dt>'
                   '<dt><a class="mod" href="root/index.html">root</a></dt>')
        heading = '<h1>Enum <span class="enum">Root</span></h1>'
        renamed = heading.replace("Root", "Root<wbr>Key") + self.method
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            inventory = directory / "fixture.json"
            inventory.write_text(json.dumps(self.report))
            (directory / "root").mkdir()
            (directory / "root/index.html").write_text(listing.split("</dt>")[0] + "</dt>")
            (directory / "root/enum.Root.html").write_text(heading + self.method)
            (directory / "enum.Root.html").write_text(heading + self.method)
            alias = directory / "enum.RootKey.html"
            alias.write_text(renamed)
            module = directory / "index.html"
            module.write_text(listing)

            def run(*flags):
                """Use the CLI so a failed export also fails the combined report."""
                return subprocess.run(
                    [sys.executable, str(Path(__file__).with_name("check_rustdoc_derived.py")),
                     str(inventory), str(directory), *flags], capture_output=True, text=True,
                )

            for mode, count in (("private", 3), ("public", 2)):
                result = run("--exports", mode)
                self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
                self.assertIn(f"{count} derived methods on {count} {mode} pages", result.stdout)
            for broken in (renamed.replace("Equality <code>==</code>. ", ""),
                           heading + self.method, renamed.replace("#12", "#13")):
                with self.subTest(broken=broken):
                    alias.write_text(broken)
                    self.assertEqual(run().returncode, 0)
                    for mode in ("private", "public"):
                        result = run("--exports", mode)
                        self.assertEqual(result.returncode, 1, result.stderr)
                        self.assertIn("enum.RootKey.html", result.stdout)
            alias.unlink()
            self.assertEqual(run("--exports", "public").returncode, 1)
            alias.write_text(renamed)
            swapped = listing.replace('href="enum.Root.html">Root<', 'href="enum.RootKey.html">Root<', 1)
            swapped = swapped.replace('href="enum.RootKey.html">Root<wbr>', 'href="enum.Root.html">Root<wbr>')
            for broken in (listing.replace("enum.RootKey.html", "missing.html"),
                           swapped, listing + listing, listing.replace("reexport.Link", "reexport.Other"),
                           listing.replace('href="enum.RootKey.html">Root</a>', 'href="root/enum.Root.html">Root</a>')):
                with self.subTest(broken=broken):
                    module.write_text(broken)
                    self.assertEqual(run("--exports", "public").returncode, 1)

    def test_defining_module_needs_its_own_link_even_with_an_inline_alias(self):
        """Neither the page on disk nor an alias for the same ID proves reachability."""
        index = self.report["index"]
        index["1"]["inner"] = {"module": {"items": [4, 5]}}
        index["4"] = dict(index["1"], name="root", visibility="public",
                          inner={"module": {"items": [8]}})
        index["8"] = dict(index["1"], name="Root", visibility="public", inner={"enum": {}})
        binding = {"id": 4, "name": "plane", "is_glob": False, "source": "root"}
        index["5"] = dict(index["1"], name=None, visibility="public", inner={"use": binding})
        direct = '<dt><a class="mod" href="root/index.html">root</a></dt>'
        alias = direct.replace("root", "plane")
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            for name in ("root", "plane"):
                module = directory / name
                module.mkdir()
                (module / "index.html").write_text('<dt><a class="enum" href="enum.Root.html">Root</a></dt>')
                (module / "enum.Root.html").write_text('<h1><span class="enum">Root</span></h1>' + self.method)
            listing = directory / "index.html"
            methods = derived_methods(self.report)
            for mode in ("public", "private"):
                listing.write_text(direct + alias)
                pages, _, errors = export_pages(self.report, directory, mode, methods, {})
                self.assertEqual(errors, [])
                self.assertEqual(len(pages), 2)
                self.assertEqual(check_pages(pages, directory, check_titles=True), [])
                redirected = direct.replace("root/index", "plane/index")
                two_links = redirected.removesuffix("</dt>") + direct.removeprefix("<dt>")
                for broken in ("", direct * 2, redirected, two_links):
                    with self.subTest(mode=mode, broken=broken):
                        listing.write_text(broken + alias)
                        _, _, errors = export_pages(self.report, directory, mode, methods, {})
                        self.assertEqual(errors, ["root/index.html expected one matching module link"])

    def test_module_aliases_and_globs_retain_each_derived_signature(self):
        """Check a type on its own page, through an inlined module and through a glob."""
        index = self.report["index"]
        index["1"]["inner"] = {"module": {"items": [4, 5, 6]}}
        index["4"] = dict(index["1"], name="root", visibility="crate",
                          inner={"module": {"items": [8]}})
        index["8"] = dict(index["1"], name="Root", visibility="public", inner={"enum": {}})
        for key, name, glob in (("5", "boolean", False), ("6", "root", True)):
            binding = {"id": 4, "name": name, "is_glob": glob, "source": "root"}
            index[key] = dict(index["1"], name=None, visibility="public", inner={"use": binding})
        self.report["paths"]["4"] = {"kind": "module", "crate_id": 0, "path": ["geometry", "root"]}
        entry = '<dt><a class="enum" href="enum.Root.html">Root</a></dt>'
        direct = '<dt><a class="mod" href="root/index.html">root</a></dt>'
        inline = '<dt><a class="mod" href="boolean/index.html">bool<wbr>ean</a></dt>'
        linked = '<dt><code>pub use <a class="mod" href="root/index.html">root</a>::*;</code></dt>'
        heading = '<h1>Enum <span class="enum">Root</span></h1>'
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for owner in (root, root / "root", root / "boolean"):
                owner.mkdir(exist_ok=True)
                (owner / "index.html").write_text(entry)
                (owner / "enum.Root.html").write_text(heading + self.method)
            module = root / "index.html"
            module.write_text(direct + inline + entry)
            for mode, count in (("public", 2), ("private", 3)):
                pages, _, errors = export_pages(self.report, root, mode, derived_methods(self.report), {})
                self.assertEqual(errors, [])
                self.assertEqual(len(pages), count)
                self.assertEqual(check_pages(pages, root, check_titles=True), [])
                for path in ("boolean/enum.Root.html", "enum.Root.html"):
                    page = root / path
                    page.write_text(heading + self.method.replace("tymethod.eq", "tymethod.ne"))
                    error, = check_pages(pages, root, check_titles=True)
                    self.assertIn(path, error)
                    page.write_text(heading + self.method)
            module.write_text(direct + inline + linked)
            pages, _, errors = export_pages(self.report, root, "private", derived_methods(self.report), {})
            self.assertEqual(errors, [])
            self.assertEqual(set(pages), {Path("root/enum.Root.html"), Path("boolean/enum.Root.html")})
            for broken in (inline + inline + linked, inline + linked + linked, inline,
                           inline + linked.replace("root/index", "other/index"),
                           inline.replace("boolean/index", "root/index") + linked):
                with self.subTest(broken=broken):
                    module.write_text(direct + broken)
                    self.assertTrue(export_pages(self.report, root, "private", derived_methods(self.report), {})[2])

    def test_glob_through_an_exported_module_keeps_private_items_local(self):
        """Resolve a nested glob at the alias and reject recursive expansion."""
        index = self.report["index"]
        index["1"]["inner"] = {"module": {"items": [4, 5, 6]}}
        index["4"] = dict(index["1"], name="root", visibility="crate",
                          inner={"module": {"items": [8]}})
        index["5"] = dict(index["1"], name="hidden", visibility="crate",
                          inner={"module": {"items": [9]}})
        index["8"] = dict(index["1"], name="Root", visibility="public", inner={"enum": {}})
        for key, target, name, glob in (("6", 5, "alias", False), ("9", 4, "root", True)):
            binding = {"id": target, "name": name, "is_glob": glob, "source": index[str(target)]["name"]}
            index[key] = dict(index["1"], name=None, visibility="public", inner={"use": binding})
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            (directory / "index.html").write_text('<dt><a class="mod" href="alias/index.html">alias</a></dt>')
            (directory / "alias").mkdir()
            (directory / "alias/index.html").write_text('<dt><a class="enum" href="enum.Root.html">Root</a></dt>')
            methods = derived_methods(self.report)
            pages, _, errors = export_pages(self.report, directory, "public", methods, {})
            self.assertEqual(errors, [])
            self.assertEqual(pages, {Path("alias/enum.Root.html"): methods[Path("root/enum.Root.html")]})
            index["8"]["visibility"] = "crate"
            self.assertEqual(export_pages(self.report, directory, "public", methods, {}), ({}, {}, []))
            index["9"]["inner"]["use"].update(id=5, name="hidden", source="hidden")
            with self.assertRaisesRegex(ValueError, "cyclic module"):
                export_pages(self.report, directory, "public", methods, {})

    def test_path_modules_retain_the_rendered_source_directory(self):
        """Rustdoc flattens excess parents while preserving the remaining directory path."""
        span = self.report["index"]["3"]["span"]
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            for filename in ["src/../shared/root.rs", "src/sub/../../shared/root.rs",
                             "src/sub/../shared/root.rs"]:
                with self.subTest(filename=filename):
                    span["filename"] = filename
                    pages = derived_methods(self.report)
                    page.write_text(self.method.replace("root.rs", "shared/root.rs"))
                    self.assertEqual(check_pages(pages, directory), [])
                    for wrong in ["root.rs", "other/root.rs", "../shared/root.rs"]:
                        page.write_text(self.method.replace("root.rs", wrong))
                        self.assertEqual(len(check_pages(pages, directory)), 1)

    def test_distinct_sources_cannot_share_a_rendered_path(self):
        """Two different files can yield the same Rustdoc source link after parent removal."""
        index = self.report["index"]
        member = index["3"]
        span = dict(member["span"], filename="src/../root.rs")
        index["4"] = dict(member, span=span)
        index["2"]["inner"]["impl"]["items"].append(4)
        with self.assertRaisesRegex(ValueError, "ambiguous source"):
            derived_methods(self.report)

    def test_defining_link_must_name_the_member(self):
        """A trait URL alone cannot verify the signature attached to its label."""
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            page.write_text(self.method.replace(">eq</a>", ">ne</a>"))
            error, = check_pages(derived_methods(self.report), directory)
            self.assertIn("0 matching signatures", error)

    def test_hidden_html_with_ordinary_inventory(self):
        """Catch a locally derived hidden method even on an otherwise complete page."""
        extra = self.method.replace("PartialEq.html#tymethod.eq", "Eq.html#method.assert_fields_are_eq")
        extra = extra.replace(">eq<", ">assert_fields_are_eq<").replace("method.eq", "method.assert_fields_are_eq")
        pages = derived_methods(self.report)
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            page.write_text(self.method + extra)
            error, = check_pages(pages, directory)
            self.assertIn("unexpected local Eq", error)
            # Fieldless derives inherit the default method defined in core.
            page.write_text(self.method + extra.replace("geometry/root.rs", "core/cmp.rs"))
            self.assertEqual(check_pages(pages, directory), [])
            page.write_text(self.method + extra.replace("assert_fields_are_eq", "assert_receiver_is_total_eq"))
            error, = check_pages(pages, directory)
            self.assertIn("unexpected local Eq::assert_receiver_is_total_eq", error)

    def test_missing_eq_owner_cannot_publish_a_partial_companion(self):
        """One inventoried assertion cannot cover a second owner in a mixed build."""
        html = self.eq_reference_fixture()
        self.report["paths"]["12"] = dict(self.report["paths"]["8"], path=["geometry", "Second"])
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "html"
            crate = root / "geometry"
            (crate / "root").mkdir(parents=True)
            (crate / "root/enum.Root.html").write_text(html)
            inventory = root.parent / "private.json"
            inventory.write_text(json.dumps(self.report))
            page = crate / "enum.Second.html"
            output = root.parent / "annotated"
            for name in ("assert_fields_are_eq", "assert_receiver_is_total_eq"):
                local = html.replace("assert_fields_are_eq", name).replace("root.rs", "second.rs")
                page.write_text(local.replace("geometry/second.rs", "core/cmp.rs"))
                self.assertIn("Root::assert_fields_are_eq", reference([inventory], root))
                page.write_text(local)
                with self.subTest(name=name), self.assertRaisesRegex(ValueError, "enum.Second.html.*" + name):
                    reference([inventory], root, annotated_root=output)
                self.assertFalse(output.exists())
                self.assertEqual(page.read_text(), local)

    def test_unlisted_assertion_beside_a_valid_one(self):
        """A stale second signature on a checked page must also prevent publication."""
        html = self.eq_reference_fixture()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root / "private.json"
            inventory.write_text(json.dumps(self.report))
            extra = html[html.index("<details"):].replace("assert_fields_are_eq", "assert_receiver_is_total_eq")
            page.write_text(html + extra)
            with self.assertRaisesRegex(ValueError, "unexpected local Eq::assert_receiver_is_total_eq"):
                reference([inventory], root)

    def test_unlisted_assertion_without_inventory_methods(self):
        """Diagnose the stray local method even when the inventory contains no others."""
        html = self.eq_reference_fixture()
        self.report["index"]["2"]["inner"]["impl"]["items"] = []
        del self.report["index"]["3"]
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            page.write_text(html)
            inventory = root / "private.json"
            inventory.write_text(json.dumps(self.report))
            checker = Path(__file__).with_name("check_rustdoc_derived.py")
            result = subprocess.run([sys.executable, "-B", checker, inventory, root / "geometry"],
                                    text=True, capture_output=True)
            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertIn("enum.Root.html unexpected local Eq::assert_fields_are_eq", result.stdout)
            self.assertIn("0 defining pages, 1 error\n", result.stdout)
            with self.assertRaisesRegex(ValueError, "unexpected local Eq"):
                reference([inventory], root)

    def test_hidden_signature_has_no_description(self):
        """A hidden compiler method with only a stability notice remains undocumented."""
        self.report["paths"]["7"]["path"][-1] = "Eq"
        member = self.report["index"]["3"]
        member["name"] = "assert_fields_are_eq"
        member["attrs"] = [{"other": "#[doc(hidden)]"}]
        pages = derived_methods(self.report)
        method = self.method.split("</summary>")[0].replace(
            "trait.PartialEq.html#tymethod.eq", "trait.Eq.html#method.assert_fields_are_eq"
        ).replace(">eq<", ">assert_fields_are_eq<").replace("method.eq", "method.assert_fields_are_eq")
        method += ('</summary><span class="item-info"><div class="stab unstable">'
                   'Nightly-only <code>derive_eq_internals</code></div></span></details>')
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            page.write_text(method)
            error, = check_pages(pages, directory)
            self.assertIn("core::cmp::Eq::assert_fields_are_eq", error)
            self.assertIn("1 matching signature", error)
            self.assertIn("1 without prose", error)
            page.write_text(self.method)
            error, = check_pages(pages, directory)
            self.assertIn("0 matching signatures", error)

    def test_bare_signature_cannot_borrow_adjacent_prose(self):
        """Rustdoc emits a bare trait section for some generated WASM methods."""
        pages = derived_methods(self.report)
        bare = self.method[self.method.index("<section"):self.method.index("</summary>")]
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            page.write_text(bare + '<div class="docblock">Neighbor.</div>')
            error, = check_pages(pages, directory)
            self.assertIn("1 matching signature", error)
            self.assertIn("1 without prose", error)
            page.write_text(self.method + bare)
            error, = check_pages(pages, directory)
            self.assertIn("2 matching signatures", error)
            other = bare.replace("trait.PartialEq", "trait.Other").replace("method.eq", "method.eq-1")
            page.write_text(self.method + other)
            self.assertEqual(check_pages(pages, directory), [])

    def test_duplicate_signature_with_only_one_description(self):
        """A documented copy must not conceal a second toggle without prose."""
        pages = derived_methods(self.report)
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            without_prose = self.method.replace("Equality <code>==</code>. ", "")
            page.write_text(self.method + without_prose)
            error, = check_pages(pages, directory)
            self.assertIn("2 matching signatures", error)
            self.assertIn("1 without prose", error)

    def test_description_belongs_to_the_method_body(self):
        """Neither navigation text nor signature markup is a method description."""
        pages = derived_methods(self.report)
        empty = self.method.replace("Equality <code>==</code>. ", "")
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            for broken in [
                empty.replace("Read more", "Read <span>more</span>"),
                empty.replace("</section>", '<div class="docblock">header</div></section>'),
                empty.replace('<a href="#">Read more</a>', self.method.replace('id="method.eq"', 'id="method.eq-1"')),
            ]:
                with self.subTest(broken=broken):
                    page.write_text(broken)
                    self.assertEqual(len(check_pages(pages, directory)), 1)
            page.write_text(self.method.replace("Equality", "Read more about equality"))
            self.assertEqual(check_pages(pages, directory), [])

    def test_associated_type_needs_its_own_defining_link_and_description(self):
        """A reference in the type expression cannot certify the definition."""
        self.report["paths"]["7"]["path"] = ["wasm_bindgen", "convert", "traits", "IntoWasmAbi"]
        self.report["index"]["3"]["name"] = "into_abi"
        trait = "wasm_bindgen/convert/traits/trait.IntoWasmAbi"
        method = self.method.replace("core/cmp/trait.PartialEq", trait)
        method = method.replace("method.eq", "method.into_abi").replace(">eq<", ">into_abi<")
        impl = self.report["index"]["2"]["inner"]["impl"]
        impl["items"].append(4)
        self.report["index"]["4"] = dict(
            self.report["index"]["3"], name="Abi", inner={"assoc_type": {}}
        )
        link = f'<a class="associatedtype" href="../{trait}.html#associatedtype.Abi">'
        section = (
            '<section id="associatedtype.Abi-1" class="associatedtype trait-impl">'
            '<a class="src" href="../../src/geometry/root.rs.html#12">Source</a>'
            f'type {link}Abi</a> = u32</section>'
        )
        body = '<div class="docblock">Representation for transport.</div>'
        item = f'<details class="toggle"><summary>{section}</summary>{body}</details>'
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            inventory = directory / "fixture.json"
            inventory.write_text(json.dumps(self.report))

            def run(html):
                """Invoke the same complete check used on compiler output."""
                page.write_text(method + html)
                return subprocess.run(
                    [sys.executable, str(Path(__file__).with_name("check_rustdoc_derived.py")),
                     str(inventory), str(directory)],
                    capture_output=True, text=True,
                )

            good = run(item.replace("= u32", "= " + link.replace("Abi", "Other") + "Other</a>"))
            self.assertEqual(good.returncode, 0, good.stderr)
            self.assertIn("1 derived associated type", good.stdout)
            for broken in [
                section,
                item.replace(body, ""),
                item.replace("associatedtype.Abi-1", "method.Abi-1"),
                item.replace("associatedtype.Abi-1", "associatedtype.Other"),
                item + '<div id="associatedtype.Abi-1"></div>',
                item.replace("#12", "#13"),
                item.replace(link, '<a class="associatedtype">').replace("= u32", f"= {link}Abi</a>"),
                item.replace(link, link.replace("IntoWasmAbi", "Other")).replace("= u32", f"= {link}Abi</a>"),
                item + section,
            ]:
                with self.subTest(broken=broken):
                    result = run(broken)
                    self.assertEqual(result.returncode, 1, result.stderr)
                    self.assertIn("wasm_bindgen::convert::traits::IntoWasmAbi::Abi", result.stdout)

            # An associated type can be the only generated member in the inventory.
            impl["items"] = [4]
            inventory.write_text(json.dumps(self.report))
            self.assertEqual(run(item).returncode, 0)
            self.assertEqual(run(section).returncode, 1)
            impl["items"] = []
            inventory.write_text(json.dumps(self.report))
            self.assertEqual(run(item).returncode, 2)

    def test_foreign_from_uses_local_argument_page(self):
        """A derived conversion to an external type belongs on its local input's page."""
        impl = self.report["index"]["2"]["inner"]["impl"]
        self.report["paths"]["7"]["path"] = ["core", "convert", "From"]
        self.report["paths"]["9"] = {"kind": "struct", "crate_id": 3, "path": ["js", "Value"]}
        impl["trait"]["args"] = {"angle_bracketed": {"args": [{"type": impl["for"]}]}}
        impl["for"] = {"resolved_path": {"id": 9}}
        self.report["index"]["3"]["name"] = "from"
        pages = derived_methods(self.report)
        method = self.method.replace("cmp/trait.PartialEq", "convert/trait.From").replace(
            "method.eq", "method.from").replace(">eq<", ">from<")
        heading = (
            '<details class="toggle implementors-toggle"><summary><section class="impl">'
            'impl From&lt;<a title="enum geometry::root::Root">Root</a>&gt; for '
            '<a title="struct js::Value">Value</a></section></summary>'
        )
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            page = directory / "root/enum.Root.html"
            page.parent.mkdir()
            page.write_text(heading + method + "</details>")
            self.assertEqual(check_pages(pages, directory), [])
            for broken in [
                heading.replace("js::Value", "other::Value") + method + "</details>",
                heading.replace("geometry::root::Root", "geometry::other::Root") + method + "</details>",
                heading + "</details>" + method,
                heading + method.replace("root.rs", "other.rs") + "</details>",
            ]:
                with self.subTest(broken=broken):
                    page.write_text(broken)
                    self.assertEqual(len(check_pages(pages, directory)), 1)
        impl["trait"]["args"]["angle_bracketed"]["args"][0]["type"] = impl["for"]
        with self.assertRaisesRegex(ValueError, "unresolved type"):
            derived_methods(self.report)

    tuple_field = '<span id="variant.Known.field.0" class="section-header"><code>0: usize</code></span>'

    def page_head(self):
        """Bind a synthetic page to the inventory at the point it is rendered."""
        digest = hashlib.sha256(json.dumps(self.report).encode()).hexdigest()
        return f"<head>{inventory_header(digest)}</head>"

    def eq_reference_fixture(self):
        """Supply an enum with one tuple field and a fieldless variant."""

        self.report["paths"]["7"]["path"][-1] = "Eq"
        index = self.report["index"]
        member = index["3"]
        member["name"] = "assert_fields_are_eq"
        member["attrs"] = [{"other": "#[doc(hidden)]"}]
        receiver = {"borrowed_ref": {"lifetime": None, "is_mutable": False, "type": {"generic": "Self"}}}
        member["inner"]["function"] = {
            "sig": {"inputs": [["self", receiver]], "output": None, "is_c_variadic": False},
            "header": {"is_const": False, "is_unsafe": False, "is_async": False, "abi": "Rust"},
            "generics": {"params": [], "where_predicates": []},
            "has_body": True,
        }
        index["8"] = {"inner": {"enum": {"has_stripped_variants": False, "variants": [9, 10]}}}
        index["9"] = {"name": "Known", "inner": {"variant": {"kind": {"tuple": [11]}}}}
        index["10"] = {"name": "Other", "inner": {"variant": {"kind": "plain"}}}
        index["11"] = {"name": "0", "inner": {"struct_field": {"primitive": "usize"}}}
        for key in ("8", "9", "10", "11"):
            index[key].update(crate_id=0, attrs=[])
        html = self.method.replace("PartialEq.html#tymethod.eq", "Eq.html#method.assert_fields_are_eq")
        html = html.replace(">eq<", ">assert_fields_are_eq<").replace(
            'id="method.eq"', 'id="method.assert_fields_are_eq-2"')
        html = html.replace("Equality <code>==</code>. ", "")
        return ('<section id="variant.Known" class="variant"><h3>Known(usize)</h3></section>'
                + self.tuple_field +
                '<section id="variant.Other" class="variant"></section>' + html)

    def test_inventory_must_be_unique_and_in_the_head(self):
        """A duplicated, missing or misplaced digest cannot establish the build pair."""
        html = self.eq_reference_fixture()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "html"
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root.parent / "private.json"
            inventory.write_text(json.dumps(self.report))
            output = root.parent / "output"
            header = self.page_head()
            meta = header.removeprefix("<head>").removesuffix("</head>")
            for broken in (
                "", "<head></head>" + meta, f"<head><!--{meta}--></head>",
                "<head></head>" + header, "<body>" + header, "<head>" + header,
                f"<head>{meta}{meta}</head>", header.replace("content=", 'content="other" content='),
                header.replace("name=", 'name="other" name='), header.replace("sha256", "different"),
            ):
                page.write_text(broken + html)
                with self.subTest(header=broken), self.assertRaisesRegex(ValueError, "inventory"):
                    reference([inventory], root, annotated_root=output)
                self.assertFalse(output.exists())
            page.write_text(header + html)
            self.assertIn("Known.0", reference([inventory], root))
            inventory.write_bytes(inventory.read_bytes() + b"\n")
            with self.assertRaisesRegex(ValueError, "inventory"):
                reference([inventory], root)

    def test_eq_note_requires_the_compiler_receiver_and_unit_result(self):
        """Hidden status and a method name alone cannot justify the field-check note."""
        html = self.eq_reference_fixture()
        function = self.report["index"]["3"]["inner"]["function"]
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            page.write_text(html)
            inventory = root / "private.json"
            for section, key, wrong in (
                ("sig", "inputs", []),
                ("sig", "inputs", [["self", {"generic": "Self"}]]),
                ("sig", "output", {"primitive": "bool"}),
                ("sig", "is_c_variadic", True),
                ("header", "is_unsafe", True),
                ("header", "is_async", True),
                ("header", "abi", "C"),
                ("generics", "params", [{"name": "T"}]),
                (None, "has_body", False),
            ):
                with self.subTest(section=section, key=key, wrong=wrong):
                    target = function[section] if section else function
                    original = target[key]
                    target[key] = wrong
                    inventory.write_text(json.dumps(self.report))
                    target[key] = original
                    with self.assertRaisesRegex(ValueError, "changed Eq"):
                        reference([inventory], root)

    def test_eq_mixed_enum_needs_each_variant_even_without_fields(self):
        """Names of empty variants distinguish layouts with identical payload anchors."""
        html = self.eq_reference_fixture()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root / "private.json"
            inventory.write_text(json.dumps(self.report))
            for broken in (
                html.replace("variant.Other", "variant.Extra"),
                html.replace('id="variant.Other"', ""),
                html + '<section id="variant.Other"></section>',
                html.replace('id="variant.Known"', 'id="variant.Stale"'),
            ):
                with self.subTest(broken=broken):
                    page.write_text(broken)
                    with self.assertRaisesRegex(ValueError, "variant anchors"):
                        reference([inventory], root)

    def test_verify_published_notes_requires_matching_owner_and_position(self):
        """A stale note, duplicate or detached explanation cannot document this build."""
        html = self.eq_reference_fixture()
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "html"
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            page.write_text(html)
            inventory = root.parent / "private.json"
            inventory.write_text(json.dumps(self.report))
            output = root.parent / "annotated"
            expected = reference([inventory], root, annotated_root=output)
            self.assertEqual(reference([inventory], root, verify_annotated_root=output), expected)
            copy = output / page.relative_to(root)
            rendered = copy.read_text()
            note = rendered[rendered.index("<aside"):rendered.index("</aside>") + len("</aside>")]
            for broken in (
                html,
                rendered + note,
                html + note,
                rendered.replace("Known.0", "Known.1"),
                rendered.replace("root.rs.html#12", "root.rs.html#13"),
                rendered.replace('data-member="method.', 'data-member="unrelated.'),
            ):
                with self.subTest(broken=broken):
                    copy.write_text(broken)
                    with self.assertRaisesRegex(ValueError, "enum.Root.html"):
                        reference([inventory], root, verify_annotated_root=output)
                    self.assertEqual(copy.read_text(), broken)
                    self.assertEqual(page.read_text(), html)
            copy.unlink()
            with self.assertRaises(FileNotFoundError):
                reference([inventory], root, verify_annotated_root=output)
            with self.assertRaises(ValueError):
                reference([inventory], root, annotated_root=output, verify_annotated_root=output)

    def test_rust_188_hidden_eq_checks(self):
        """The older Eq derive emits a local method even for a fieldless enum."""
        name = "assert_receiver_is_total_eq"
        html = self.eq_reference_fixture().replace("assert_fields_are_eq", name)
        index = self.report["index"]
        index["2"]["attrs"] = ["#[automatically_derived]"]
        index["3"].update(name=name, attrs=["#[doc(hidden)]"])
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root / "private.json"
            page.write_text(self.page_head() + html)
            inventory.write_text(json.dumps(self.report))
            result = reference([inventory], root)
            self.assertIn("#method.assert_receiver_is_total_eq-2", result)
            self.assertIn("`Known.0`", result)
            self.assertNotIn("assert_fields_are_eq", result)
            index["9"]["inner"]["variant"]["kind"] = "plain"
            inventory.write_text(json.dumps(self.report))
            with self.assertRaisesRegex(ValueError, "field anchors"):
                reference([inventory], root)
            page.write_text(self.page_head() + html.replace(self.tuple_field, "").replace('Known(usize)', 'Known'))
            self.assertIn("no fields", reference([inventory], root))
            self.assertEqual(len(check_pages(derived_methods(self.report), root / "geometry")), 1)
            index["3"]["attrs"] = []
            inventory.write_text(json.dumps(self.report))
            with self.assertRaisesRegex(ValueError, "changed Eq"):
                reference([inventory], root)

    def test_rust_195_fieldless_eq_check(self):
        """Rust 1.95 emits an empty assert_fields_are_eq for a fieldless enum."""
        html = self.eq_reference_fixture()
        self.report["index"]["9"]["inner"]["variant"]["kind"] = "plain"
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root / "private.json"
            inventory.write_text(json.dumps(self.report))
            plain = self.page_head() + html.replace(self.tuple_field, "").replace('Known(usize)', 'Known')
            page.write_text(plain)
            notes = reference([inventory], root)
            self.assertIn("#method.assert_fields_are_eq-2", notes)
            self.assertIn("no fields", notes)
            self.assertEqual(len(check_pages(derived_methods(self.report), root / "geometry")), 1)
            for stale in (html, plain.replace("variant.Other", "variant.Unknown")):
                with self.subTest(stale=stale):
                    page.write_text(stale)
                    with self.assertRaises(ValueError):
                        reference([inventory], root)

    def test_eq_reference_requires_the_actual_unique_signature(self):
        """Link a compiler check to the right owner, source, payload and section."""
        html = self.eq_reference_fixture()
        index = self.report["index"]
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            page.write_text(html)
            inventory = root / "private.json"
            inventory.write_text(json.dumps(self.report))
            result = reference([inventory], root)
            self.assertIn("geometry/root/enum.Root.html#method.assert_fields_are_eq-2", result)
            self.assertIn("`Known.0`", result)
            self.assertEqual(page.read_text(), html)
            # Supplemental prose can never satisfy the raw checker.
            self.assertEqual(len(check_pages(derived_methods(self.report), root / "geometry")), 1)
            with self.assertRaisesRegex(ValueError, "duplicate crate"):
                reference([inventory, inventory], root)
            for broken in [
                html + '<div id="method.assert_fields_are_eq-2"></div>',
                html.replace('id="method.assert_fields_are_eq-2"', ""),
                html.replace("method.assert_fields_are_eq-2", "method.ne"),
                html.replace("#12", "#13"), html + html,
            ]:
                page.write_text(broken)
                with self.assertRaises(ValueError):
                    reference([inventory], root)
            page.write_text(html)
            index["8"]["inner"]["enum"]["has_stripped_variants"] = True
            inventory.write_text(json.dumps(self.report))
            with self.assertRaisesRegex(ValueError, "incomplete variants"):
                reference([inventory], root)

    def test_eq_fields_must_match_rendered_owner(self):
        """A stale build can have the right derive line but a different payload."""
        html = self.eq_reference_fixture()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root / "private.json"
            inventory.write_text(json.dumps(self.report))
            for broken in (
                html.replace("Known.field.0", "Known.field.1"),
                html.replace("Known.field.0", "Other.field.0"),
                html + '<span id="variant.Known.field.0"></span>',
                html + '<span id="variant.Other.field.extra"></span>',
            ):
                with self.subTest(broken=broken):
                    page.write_text(broken)
                    with self.assertRaisesRegex(ValueError, "field"):
                        reference([inventory], root)
            self.report["paths"]["8"]["kind"] = "struct"
            index = self.report["index"]
            index["8"]["inner"] = {"struct": {"kind": {"plain": {
                "fields": [11], "has_stripped_fields": False}}}}
            index["11"]["name"] = "occurrence"
            inventory.write_text(json.dumps(self.report))
            page = page.with_name("struct.Root.html")
            page.write_text(self.page_head() + '<span id="structfield.occurrence"><code>occurrence: usize</code></span>'
                            + html[html.index("<details"):])
            self.assertIn("`occurrence`", reference([inventory], root))
            good = page.read_text()
            for stale in (good.replace("usize", "isize"), good.replace("<code>occurrence: usize</code>", "")):
                page.write_text(stale)
                with self.assertRaisesRegex(ValueError, "field"):
                    reference([inventory], root)
            page.write_text(good)
            index["11"]["name"] = "mismatched"
            inventory.write_text(json.dumps(self.report))
            with self.assertRaisesRegex(ValueError, "field"):
                reference([inventory], root)

    def test_named_variant_field_requires_matching_type_link(self):
        """Identical leaf names do not identify a type across modules."""
        html = self.eq_reference_fixture().replace("Known(usize)", "Known")
        index = self.report["index"]
        index["9"]["inner"]["variant"]["kind"] = {"struct": {"fields": [11], "has_stripped_fields": False}}
        index["11"]["name"] = "payload"
        index["11"]["inner"]["struct_field"] = {
            "resolved_path": {"id": 14, "path": "left::Slot", "args": None}}
        self.report["paths"]["14"] = {"crate_id": 0, "kind": "struct", "path": ["geometry", "left", "Slot"]}
        html = html.replace("Known.field.0", "Known.field.payload").replace(
            "0: usize", 'payload: <a title="struct geometry::left::Slot">Slot</a>')
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "html"
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root.parent / "private.json"
            inventory.write_text(json.dumps(self.report))
            page.write_text(html)
            self.assertIn("`Known.payload`", reference([inventory], root))
            output = root.parent / "output"
            for stale in (html.replace("::left::", "::right::"), html.replace(">Slot<", ">Other<"),
                          html.replace("payload: ", "old: "), html.replace("title=", "data-title=")):
                page.write_text(stale)
                with self.assertRaisesRegex(ValueError, "field"):
                    reference([inventory], root, annotated_root=output)
                self.assertFalse(output.exists())

    def test_projected_field_checks_trait_and_local_reexport(self):
        """A projection can mix an inlined type and an unlinked external trait."""
        html = self.eq_reference_fixture().replace(self.tuple_field, "")
        index = self.report["index"]
        index["1"]["inner"] = {"module": {"items": [15]}}
        index["15"] = {"crate_id": 0, "attrs": [], "inner": {"use": {"name": "Flags", "id": 13, "is_glob": False}}}
        self.report["external_crates"] = {"1": {"html_root_url": None}}
        self.report["paths"]["13"] = {"crate_id": 1, "kind": "struct", "path": ["flags", "Flags"]}
        self.report["paths"]["14"] = {"crate_id": 1, "kind": "trait", "path": ["flags", "PublicFlags"]}
        index["11"]["inner"]["struct_field"] = {"qualified_path": {
            "self_type": {"resolved_path": {"id": 13, "path": "Flags", "args": None}},
            "trait": {"id": 14, "path": "flags::PublicFlags", "args": None},
            "name": "Internal", "args": None}}
        html = html.replace("Known(usize)", 'Known(&lt;<a title="struct geometry::Flags">Flags</a>'
                            ' as PublicFlags&gt;::Internal)')
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root / "private.json"
            inventory.write_text(json.dumps(self.report))
            page.write_text(html)
            self.assertIn("`Known.0`", reference([inventory], root))
            for stale in (html.replace("Internal", "External"), html.replace("PublicFlags", "Other"),
                          html.replace("geometry::Flags", "outside::Flags"),
                          html.replace("PublicFlags", '<a title="trait other::PublicFlags">PublicFlags</a>')):
                page.write_text(stale)
                with self.assertRaisesRegex(ValueError, "field"):
                    reference([inventory], root)
            page.write_text(html)
            index["11"]["inner"]["struct_field"] = {"unknown": {}}
            inventory.write_text(json.dumps(self.report))
            with self.assertRaisesRegex(ValueError, "unsupported field"):
                reference([inventory], root)

    def test_tuple_without_field_anchors_needs_complete_arity(self):
        """Undocumented tuple fields appear only in the variant's type list."""
        html = self.eq_reference_fixture()
        html = html.replace(self.tuple_field, '')
        index = self.report["index"]
        index["9"]["inner"]["variant"]["kind"]["tuple"].append(12)
        index["12"] = dict(index["11"], name="1")
        pair = {"tuple": [{"primitive": "u8"}, {"primitive": "u16"}]}
        pointer = {"function_pointer": {
            "sig": {"inputs": [["_", {"primitive": "usize"}]] * 2,
                    "output": {"tuple": [{"primitive": "u32"}] * 2}, "is_c_variadic": False},
            "generic_params": [],
            "header": {"is_const": False, "is_unsafe": False, "is_async": False, "abi": "Rust"},
        }}
        self.report["paths"]["13"] = {"crate_id": 1, "kind": "enum", "path": ["core", "result", "Result"]}
        result = {"resolved_path": {"id": 13, "path": "Result", "args": {"angle_bracketed": {
            "args": [{"type": {"primitive": p}} for p in ("u8", "usize")], "constraints": []}}}}
        array = {"array": {"type": {"primitive": "u8"}, "len": "2"}}
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root / "private.json"
            for types, fields in [
                ("(u8, u16), fn(usize, usize) -&gt; (u32, u32)", (pair, pointer)),
                ('<a title="enum core::result::Result">Result</a>&lt;u8, <a>usize</a>&gt;, [u8; 2]', (result, array)),
            ]:
                for key, field in zip(("11", "12"), fields):
                    index[key]["inner"] = {"struct_field": field}
                inventory.write_text(json.dumps(self.report))
                good = self.page_head() + html.replace("<h3>Known(usize)</h3>", f'<h3 class="code-header">Known({types})</h3>')
                page.write_text(good)
                self.assertIn("`Known.0`, `Known.1`", reference([inventory], root))
                for stale in ("u8", "u8, u8, u8", "u8, Vec&lt;u8", types.replace("usize", "isize"),
                              types.replace("u16", "u32").replace("; 2", "; 3")):
                    with self.subTest(stale=stale), self.assertRaisesRegex(ValueError, "field"):
                        page.write_text(good.replace(types, stale))
                        reference([inventory], root)

    def test_tuple_anchors_do_not_excuse_a_stale_heading(self):
        """Every rendered tuple position must agree with the JSON even when anchors exist."""
        html = self.eq_reference_fixture()
        self.report["index"]["11"]["inner"]["struct_field"] = {
            "tuple": [{"primitive": "u8"}, {"primitive": "u16"}]}
        html = html.replace("0: usize", "0: (u8, u16)")
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            inventory = root / "private.json"
            inventory.write_text(json.dumps(self.report))
            for signature in ["Known((u8, u16))", "Known(u8, u16)", "Known()", "Known",
                              "Other(u8)", "Known(u8, Vec&lt;u8)", "Known((u8, i16))"]:
                with self.subTest(signature=signature):
                    heading = f'<h3 class="code-header">{signature}</h3>'
                    page.write_text(html.replace("<h3>Known(usize)</h3>", heading))
                    if signature == "Known((u8, u16))":
                        self.assertIn("`Known.0`", reference([inventory], root))
                    else:
                        with self.assertRaisesRegex(ValueError, "field"):
                            reference([inventory], root)

    def test_rendered_index_requires_each_exact_member_and_note(self):
        """A correct annotated page cannot repair a stale or misdirected index."""
        html = self.eq_reference_fixture()
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "html"
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            page.write_text(html)
            inventory = root.parent / "private.json"
            inventory.write_text(json.dumps(self.report))
            output = root.parent / "annotated"
            markdown = root.parent / "members.md"
            expected = reference([inventory], root, annotated_root=output)
            markdown.write_text(expected, encoding="utf-8")
            subprocess.run(["rustdoc", "--edition=2024", "-Dwarnings", markdown, "-o", output],
                           check=True)
            index = output / "members.html"
            content = index.read_text(encoding="utf-8")
            options = dict(verify_annotated_root=output, verify_index=index)
            self.assertEqual(reference([inventory], root, **options), expected)
            original_index = root / "members.html"
            original_index.write_text(content, encoding="utf-8")
            self.assertEqual(reference([inventory], root, verify_index=original_index), expected)
            if sys.platform != "win32":
                with self.subTest(location="symlink outside the HTML root"):
                    alias = root.parent / "alias.html"
                    alias.symlink_to(index)
                    with self.assertRaisesRegex(ValueError, "index"):
                        reference([inventory], root, verify_annotated_root=output, verify_index=alias)
            with self.assertRaisesRegex(ValueError, "index"):
                reference([inventory], root, verify_index=index)
            with self.assertRaisesRegex(ValueError, "index"):
                reference([inventory], root, annotated_root=root.parent / "other", verify_index=index)
            self.assertFalse((root.parent / "other").exists())
            start = content.index('<li><a href="geometry/')
            row = content[start:content.index("</li>", start) + 5]
            for bad in (
                content.replace(row, ""),
                content.replace(row, row * 2),
                content.replace("#method.assert_fields_are_eq-2", "#method.assert_fields_are_eq"),
                content.replace("geometry/root/enum.Root.html", "geometry/root/enum.Other.html"),
                content.replace("Root::assert_fields_are_eq", "Other::assert_fields_are_eq"),
                content.replace("Known.0", "Known.1"),
                content.replace("<code>Known.0</code>", "Known.0"),
                content.replace('<a href="geometry/', '<a href="wrong.html" href="geometry/'),
                content.replace('<a href="geometry/', '<a href href="geometry/'),
                content.replace("<code>geometry</code>", "<code>elsewhere</code>"),
                content.replace("never compares", "always compares"),
                content.replace("<head>", '<head><base href="../">'),
                content[:start] + row[:-5],
            ):
                with self.subTest(edit=bad[start:start + len(row)]):
                    self.assertNotEqual(content, bad)
                    index.write_text(bad, encoding="utf-8")
                    with self.assertRaisesRegex(ValueError, "index"):
                        reference([inventory], root, **options)
                    self.assertEqual(index.read_text(encoding="utf-8"), bad)
            index.unlink()
            with self.assertRaises(FileNotFoundError):
                reference([inventory], root, **options)

    def test_eq_notes_cover_inlined_export_independently(self):
        """A defining page cannot supply the field list or anchor for a second copy."""
        html = self.eq_reference_fixture()
        index = self.report["index"]
        index["1"]["inner"] = {"module": {"items": [4, 5]}}
        index["4"] = dict(index["1"], name="root", visibility="crate",
                          inner={"module": {"items": [8]}})
        index["8"].update(name="Root", visibility="public")
        alias = {"id": 8, "name": "Heap", "is_glob": False, "source": "root::Root"}
        index["5"] = dict(index["1"], name=None, visibility="public", inner={"use": alias})
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "html"
            crate = root / "geometry"
            (crate / "root").mkdir(parents=True)
            inventory = root.parent / "private.json"
            inventory.write_text(json.dumps(self.report))
            for path, name in ((crate, "Heap"), (crate / "root", "Root")):
                (path / "index.html").write_text(self.page_head() + f'<dt><a class="enum" href="enum.{name}.html">{name}</a></dt>')
                (path / f"enum.{name}.html").write_text(f'<h1><span class="enum">{name}</span></h1>' + html)
            listing = crate / "index.html"
            entry = listing.read_text()
            with self.assertRaisesRegex(ValueError, "root/index.html"):
                reference([inventory], root, exports=True)
            listing.write_text(entry + '<dt><a class="mod" href="root/index.html">root</a></dt>')
            stale = crate / "enum.Stale.html"
            stale.write_text(html)
            self.assertNotIn("Stale", reference([inventory], root))
            with self.assertRaisesRegex(ValueError, "enum.Stale.html.*unexpected local Eq"):
                reference([inventory], root, exports=True)
            stale.unlink()
            output = root.parent / "annotated"
            self.assertNotIn("geometry::Heap", reference([inventory], root))
            for relative in ("index.html", "root/index.html", "enum.Heap.html", "root/enum.Root.html"):
                path = crate / relative
                valid = path.read_text()
                path.write_text(valid.replace(self.page_head(), "<head></head>"))
                with self.subTest(unpaired=relative), self.assertRaisesRegex(ValueError, "inventory"):
                    reference([inventory], root, exports=True, annotated_root=output)
                self.assertFalse(output.exists())
                path.write_text(valid)
            notes = reference([inventory], root, exports=True, annotated_root=output)
            self.assertIn("geometry::Heap::assert_fields_are_eq", notes)
            self.assertIn("geometry::root::Root::assert_fields_are_eq", notes)
            for path in ("geometry/enum.Heap.html", "geometry/root/enum.Root.html"):
                self.assertEqual((output / path).read_text().count("generated-member-note"), 1)
                self.assertNotIn("generated-member-note", (root / path).read_text())
            self.assertEqual(reference([inventory], root, exports=True, verify_annotated_root=output), notes)
            copied_listing = output / "geometry/index.html"
            copied_listing.write_text(entry)
            with self.assertRaisesRegex(ValueError, "index.html"):
                reference([inventory], root, exports=True, verify_annotated_root=output)
            copied_listing.write_text(listing.read_text())
            alias_page = output / "geometry/enum.Heap.html"
            alias_page.write_text(alias_page.read_text().replace("Known.0", "Known.1"))
            with self.assertRaisesRegex(ValueError, "enum.Heap.html"):
                reference([inventory], root, exports=True, verify_annotated_root=output)
            page = crate / "enum.Heap.html"
            good = page.read_text()
            for broken in (good.replace("Heap", "Other"), good.replace("Known.field.0", "Known.field.1"),
                           good.replace("trait.Eq", "trait.Other"),
                           good.replace("Known(usize)", "Known(isize)"),
                           good.replace("0: usize", "0: isize")):
                with self.subTest(broken=broken), self.assertRaises(ValueError):
                    page.write_text(broken)
                    reference([inventory], root, exports=True)

    def test_annotated_copy_preserves_original_and_raw_counts(self):
        """Show field checks beside their signatures without crediting them as Rustdoc."""
        html = self.eq_reference_fixture()
        html = self.page_head() + html
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "html"
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            page.write_text(html)
            inventory = root.parent / "private.json"
            inventory.write_text(json.dumps(self.report))
            output = root.parent / "annotated"
            expected = reference([inventory], root)
            self.assertEqual(reference([inventory], root, annotated_root=output), expected)
            self.assertEqual(page.read_text(), html)
            copy = output / page.relative_to(root)
            rendered = copy.read_text()
            self.assertIn("</summary><aside", rendered)
            self.assertIn("<code>Known.0</code>", rendered)
            self.assertIn("compile time", rendered)
            self.assertIn('data-member="method.assert_fields_are_eq-2"', rendered)
            pages = derived_methods(self.report)
            original = check_pages(pages, root / "geometry")
            self.assertEqual(len(original), 1)
            self.assertEqual(check_pages(pages, output / "geometry"), original)
            repeated = root.parent / "repeated"
            with self.assertRaisesRegex(ValueError, "already annotated"):
                reference([inventory], output, annotated_root=repeated)
            self.assertFalse(repeated.exists())
            for invalid in (root, root / "inside", output):
                with self.assertRaises((ValueError, FileExistsError)):
                    reference([inventory], root, annotated_root=invalid)
            self.assertEqual(copy.read_text(), rendered)
            self.assertEqual(page.read_text(), html)
            page.write_text(html.replace("Known.field.0", "Known.field.1"))
            rejected = root.parent / "rejected"
            with self.assertRaises(ValueError):
                reference([inventory], root, annotated_root=rejected)
            self.assertFalse(rejected.exists())

    def test_eq_reference_rejects_missing_and_unrelated_fields(self):
        """A tuple position needs a real field declaration from the inventory."""
        owner = {"crate_id": 0, "inner": {"struct": {"kind": {"tuple": [4]}}}}
        index = {"4": {"crate_id": 0, "name": "0", "inner": {"struct_field": {"primitive": "u32"}}}}
        self.assertEqual(eq_fields(index, owner), [("0", {"primitive": "u32"})])
        index["4"]["inner"] = {"function": {}}
        with self.assertRaisesRegex(ValueError, "field"):
            eq_fields(index, owner)
        owner["inner"]["struct"]["kind"] = {"plain": {"fields": [], "has_stripped_fields": True}}
        with self.assertRaisesRegex(ValueError, "incomplete fields"):
            eq_fields(index, owner)

    def test_vector_descriptions_require_the_reviewed_binding_contract(self):
        """A safe inbound function or a different ABI cannot inherit the same explanation."""
        trait = "wasm_bindgen::convert::traits::VectorFromWasmAbi"
        self.assertIn("truncate", binding_note("enum", trait, "vector_from_abi"))
        self.assertIn("NaN becomes zero", binding_note("enum", trait, "vector_from_abi"))
        self.assertIn("saturate", binding_note("enum", trait, "vector_from_abi"))
        self.assertIn("borrow", binding_note("struct", trait, "vector_from_abi"))
        member = {"function": {"header": {"is_unsafe": False}}}
        with self.assertRaisesRegex(ValueError, "safety"):
            check_binding({}, trait, "vector_from_abi", member)
        with self.assertRaisesRegex(ValueError, "representation"):
            check_binding({}, trait, "Abi", {"assoc_type": {"type": {"primitive": "u32"}}})

    def test_descriptor_notes_require_no_arguments_or_return_value(self):
        """Descriptor emission cannot explain an API that returns a value or consumes input."""
        for trait, name in [(DESCRIBE, "describe"), (DESCRIBE + "Vector", "describe_vector")]:
            function = {"header": {"is_unsafe": False, "abi": "Rust", "is_async": False},
                        "sig": {"inputs": [], "output": None, "is_c_variadic": False}}
            check_binding({}, trait, name, {"function": function})
            for part, value in [("output", {"primitive": "u32"}), ("inputs", [["x", {}]])]:
                changed = dict(function, sig={**function["sig"], part: value})
                with self.subTest(name=name, part=part), self.assertRaisesRegex(ValueError, "signature"):
                    check_binding({}, trait, name, {"function": changed})

    def test_descriptor_guide_must_identify_and_link_back_to_the_same_signature(self):
        """Hidden descriptor traits need a unique two-way link, full path and direct member prose."""
        for trait, name in [(DESCRIBE, "describe"), (DESCRIBE + "Vector", "describe_vector")]:
            self.report["paths"]["7"]["path"] = trait.split("::")
            self.report["index"]["3"]["name"] = name
            pages = derived_methods(self.report)
            guide = (f'<a id="tymethod.{name}" href="#method.{name}">'
                     f'<code>{trait}::{name}</code></a>')
            member = (self.method.replace('id="method.eq"', f'id="method.{name}"')
                      .replace('../core/cmp/trait.PartialEq.html#tymethod.eq', f'#tymethod.{name}')
                      .replace('>eq</a>', f'>{name}</a>'))
            with tempfile.TemporaryDirectory() as folder:
                root = Path(folder)
                page = root / "root/enum.Root.html"
                page.parent.mkdir()
                page.write_text(guide + member)
                self.assertEqual(check_pages(pages, root), [])
                for broken in [
                    member, guide * 2 + member, guide + member * 2,
                    guide.replace(trait, "other::Trait") + member,
                    guide.replace("#method.", "#method.other_") + member,
                    guide + member.replace("tymethod.", "tymethod.other_"),
                    guide + member.replace("#12", "#13"),
                    guide + member.replace("Equality <code>==</code>.", ""),
                    guide + member.replace(f'>{name}</a>', '>other</a>'),
                    guide + member + f'<a id="method.{name}"></a>',
                ]:
                    with self.subTest(html=broken):
                        page.write_text(broken)
                        self.assertTrue(check_pages(pages, root))

    def test_binding_pages_require_local_trait_destinations(self):
        """A fragment-only link or missing trait anchor cannot certify a descriptor."""
        builder = runpy.run_path(str(Path(__file__).with_name("build-binding-docs.py")))
        verify = builder["verify_bindings"]
        self.report["paths"]["7"]["path"] = DESCRIBE.split("::")
        item = self.report["index"]["3"]
        item.update(name="describe", docs="Emit the type descriptor.")
        item["inner"]["function"] = {
            "header": {"is_unsafe": False, "abi": "Rust", "is_async": False},
            "sig": {"inputs": [], "output": None, "is_c_variadic": False},
        }
        trait = "wasm_bindgen/describe/trait.WasmDescribe.html"
        section = '<section id="impl-WasmDescribe-for-Root"></section>' + (
            self.method.replace('id="method.eq"', 'id="method.describe"')
            .replace('../core/cmp/trait.PartialEq.html#tymethod.eq', f'../../{trait}#tymethod.describe')
            .replace('>eq</a>', '>describe</a>'))
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            page = root / "geometry/root/enum.Root.html"
            page.parent.mkdir(parents=True)
            target = root / trait
            target.parent.mkdir(parents=True)
            fragment = section.replace(f"../../{trait}", "")
            page.write_text(fragment * 2)
            with self.assertRaisesRegex(ValueError, "ambiguous descriptor"):
                builder["link_descriptors"](self.report, root / "geometry")
            page.write_text(fragment)
            with self.assertRaisesRegex(ValueError, "expected one documented"):
                verify(self.report, root / "geometry")
            builder["link_descriptors"](self.report, root / "geometry")
            self.assertEqual(page.read_text(), section)
            for count in [0, 2]:
                target.write_text('<section id="tymethod.describe"></section>' * count)
                with self.assertRaisesRegex(ValueError, "trait destination"):
                    verify(self.report, root / "geometry")
            target.write_text('<section id="tymethod.describe"></section>')
            repaired = page.read_text()
            page.write_text(repaired.replace('id="method.describe"', 'id="method.other"'))
            with self.assertRaisesRegex(ValueError, "expected one documented"):
                verify(self.report, root / "geometry")
            page.write_text(repaired)
            # This single valid definition cannot represent all 16 binding families.
            with self.assertRaisesRegex(ValueError, "binding exports"):
                verify(self.report, root / "geometry")

    def test_conversion_notes_require_owned_elements_and_direction(self):
        """Preserving safety and Abi alone cannot prove the ownership or conversion direction."""
        paths = {"1": {"path": ["alloc", "boxed", "Box"]},
                 "2": {"path": (VECTOR + "FromWasmAbi").split("::")},
                 "3": {"path": (VECTOR + "IntoWasmAbi").split("::")}}
        element = {"resolved_path": {"id": 4}}
        args = {"angle_bracketed": {"args": [{"type": {"slice": element}}], "constraints": []}}
        boxed = {"resolved_path": {"id": 1, "args": args}}
        for inbound, name in [(True, "vector_from_abi"), (False, "vector_into_abi")]:
            direction = 2 if inbound else 3
            trait = "::".join(paths[str(direction)]["path"])
            projection = {"name": "Abi", "self_type": {"generic": "Self"}, "trait": {"id": direction}}
            abi = {"qualified_path": projection}
            source, target = (abi, boxed) if inbound else (boxed, abi)
            header = {"is_unsafe": inbound, "abi": "Rust", "is_async": False}
            sig = {"inputs": [["x", source]], "output": target, "is_c_variadic": False}
            function = {"header": header, "sig": sig}
            check_binding(paths, trait, name, {"function": function}, owner="4")
            for change in [dict(inputs=[]), dict(output={"primitive": "bool"}),
                           dict(inputs=[["x", target]], output=source)]:
                changed = dict(function, sig={**sig, **change})
                with self.subTest(name=name, change=change), self.assertRaisesRegex(ValueError, "signature"):
                    check_binding(paths, trait, name, {"function": changed}, owner="4")
            with self.assertRaisesRegex(ValueError, "signature"):
                check_binding(paths, trait, name, {"function": function}, owner="5")
            projection["trait"]["id"] = 3 if inbound else 2
            with self.assertRaisesRegex(ValueError, "signature"):
                check_binding(paths, trait, name, {"function": function}, owner="4")

    def test_private_derivations_required(self):
        """An empty selection or public-only report cannot certify private coverage."""
        self.report["includes_private"] = False
        with self.assertRaisesRegex(ValueError, "document-private-items"):
            derived_methods(self.report)
        self.report["includes_private"] = True
        self.report["index"]["2"]["attrs"] = []
        with self.assertRaisesRegex(ValueError, "no automatically derived"):
            derived_methods(self.report)


class BindingBuildTests(unittest.TestCase):
    """The optional Rustdoc build must change only comments in the disposable source."""

    def test_generator_nested_in_a_checkout(self):
        """Git must apply the patch inside the copied crate even below a repository root."""
        builder = runpy.run_path(str(Path(__file__).with_name("build-binding-docs.py")))
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder).resolve()
            subprocess.run(["git", "init", "--quiet", root], check=True)
            generator = root / "work" / "generator"
            source = generator / "src/codegen.rs"
            source.parent.mkdir(parents=True)
            patch = root / "docs.patch"
            original = "impl Descriptor {\n    fn describe() {}\n}\n"
            for addition in ["/// Emit the descriptor.", "fn extra() {}"]:
                source.write_text(original)
                patch.write_text("--- a/src/codegen.rs\n+++ b/src/codegen.rs\n@@ -1,3 +1,4 @@\n"
                                 f" impl Descriptor {{\n+                {addition}\n"
                                 "     fn describe() {}\n }\n")
                if addition.startswith("///"):
                    builder["apply_prose"](generator, patch)
                    self.assertIn(addition, source.read_text())
                else:
                    with self.assertRaisesRegex(ValueError, "unexpected change"):
                        builder["apply_prose"](generator, patch)


class FieldCoverageTests(unittest.TestCase):
    """A private root crate and a dependency may contribute items to the same index."""

    def setUp(self):
        """Represent a record field, a tuple payload and an undocumented external field."""

        def item(kind, name, docs, crate=0):
            """Build a rustdoc item with its field name and authored source location."""
            return {
                "crate_id": crate,
                "name": name,
                "visibility": "default",
                "attrs": [],
                "docs": docs,
                "inner": {kind: {}},
                "span": {"filename": "src/lib.rs", "begin": [4, 1]},
            }

        self.report = {
            "includes_private": True,
            "root": 1,
            "index": {
                "1": item("module", "example", None),
                "2": item("struct_field", "x", "Horizontal displacement."),
                "3": item("struct_field", "0", "  "),
                "4": item("struct_field", "0", None, 8),
                "5": dict(item("variant", "Arc", "A directed arc."), inner={"variant": {"kind": "plain"}}),
            },
        }

    def test_stripped_payloads_invalidate_both_inventories(self):
        """A private build can still omit hidden fields, tuple slots or whole variants."""
        index = self.report["index"]
        index["1"]["docs"] = "Geometry operations."
        index["3"]["docs"] = "Selected root."
        record = {"fields": [2], "has_stripped_fields": True}
        for inner in [
            {"struct": {"kind": {"plain": record}}},
            {"struct": {"kind": {"tuple": [3, None]}}},
            {"variant": {"kind": {"struct": record}}},
            {"variant": {"kind": {"tuple": [None]}}},
            {"union": record},
            {"enum": {"variants": [5], "has_stripped_variants": True}},
        ]:
            index["6"] = dict(index["5"], name="Shape", inner=inner, span=None)
            for check in (item_coverage, field_coverage):
                with self.subTest(inner=inner, check=check.__name__):
                    with self.assertRaisesRegex(ValueError, "Shape.*--document-hidden-items"):
                        check(self.report, {"src/lib.rs"})
                    # A dependency's public inventory can legitimately omit its internals.
                    index["6"]["crate_id"] = 1
                    check(self.report, set())
                    index["6"]["crate_id"] = 0

    def test_payload_references_must_resolve_to_local_declarations(self):
        """A wrong kind, repeated ID, foreign field or shifted tuple index cannot supply prose."""
        index = self.report["index"]
        for inner in [
            {"enum": {"variants": [2], "has_stripped_variants": False}},
            {"enum": {"variants": [5, 5], "has_stripped_variants": False}},
            {"struct": {"kind": {"tuple": [2]}}},
            {"union": {"fields": [4], "has_stripped_fields": False}},
            {"variant": {"kind": {"struct": {"fields": [99], "has_stripped_fields": False}}}},
        ]:
            index["6"] = dict(index["5"], name="Shape", inner=inner)
            for check in (item_coverage, field_coverage):
                with self.subTest(inner=inner, check=check.__name__):
                    with self.assertRaisesRegex(ValueError, "Shape"):
                        check(self.report, set())

    def test_complete_payloads_count_once_and_report_the_field_source(self):
        """A generated payload can live in another file and still contribute its own gap."""
        index = self.report["index"]
        index["1"]["docs"] = "Geometry operations."
        index["3"]["span"]["filename"] = "generated.rs"
        index["5"]["inner"] = {"variant": {"kind": {"tuple": [3]}}}
        index["6"] = dict(index["5"], name="Shape", inner={"enum": {
            "variants": [5], "has_stripped_variants": False}})
        index["7"] = dict(index["5"], name="Storage", inner={"union": {
            "fields": [2], "has_stripped_fields": False}})
        self.assertEqual(field_coverage(self.report, set()), (2, ["generated.rs:4: undocumented field 0"]))
        self.assertEqual(field_coverage(self.report, {"src/lib.rs"}), (1, []))
        result = item_coverage(self.report, set())
        self.assertEqual(sum(g["total"] for g in result["groups"]), 6)
        self.assertEqual([m["source"] for m in result["missing"]], ["generated.rs"])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "inventory.json"
            index["5"]["inner"]["variant"]["kind"]["tuple"] = [None]
            del index["3"]
            path.write_text(json.dumps(self.report))
            for kind in ("fields", "items"):
                script = Path(__file__).with_name(f"check_rustdoc_{kind}.py")
                result = subprocess.run([sys.executable, script, path], capture_output=True, text=True)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn("Arc", result.stderr)
                self.assertIn("--document-hidden-items", result.stderr)
                self.assertEqual(result.stdout, "")

    def test_tuple_payload_must_have_its_own_docs(self):
        """Variant prose cannot cover an undocumented numbered payload."""
        scope = {"src/lib.rs"}
        self.assertEqual(field_coverage(self.report, scope),
                         (2, ["src/lib.rs:4: undocumented field 0"]))
        self.report["index"]["3"]["docs"] = "Source traversal of the selected arc."
        self.assertEqual(field_coverage(self.report, scope), (2, []))

    def test_unlocated_field_is_counted_without_a_source_selector(self):
        """Unlocated tuple fields still belong to their crate-wide inventory."""
        del self.report["index"]["3"]["span"]
        self.assertEqual(field_coverage(self.report, set()), (2, ["<unknown>:?: undocumented field 0"]))
        self.assertEqual(field_coverage(self.report, {"src/lib.rs"}), (1, []))

    def test_missing_source_and_public_only_inventory(self):
        """A mistyped selector or a public-only build cannot pass the private check."""
        self.assertEqual(field_coverage(self.report, {"missing.rs"}),
                         (0, ["source absent from local inventory: missing.rs"]))
        self.report["includes_private"] = False
        with self.assertRaisesRegex(ValueError, "document-private-items"):
            field_coverage(self.report, set())

    def test_inventory_preserves_generated_members_and_visibility(self):
        """Private helpers and generated trait members remain separate from dependency items."""
        index = self.report["index"]
        index["6"] = dict(index["2"], name="helper", docs=" ", inner={"function": {}},
                          visibility={"restricted": {"path": "::geometry", "parent": 1}})
        index["7"] = dict(index["6"], name="clone", span=None)
        index["8"] = dict(index["1"], name=None, attrs=["automatically_derived"],
                          inner={"impl": {"trait": {"path": "Clone"}, "items": [7]}})
        index["9"] = dict(index["1"], name=None, inner={"use": {"name": "Arc"}})
        index["10"] = dict(index["1"], name="hook", docs=None, inner={"function": {}})
        index["11"] = dict(index["8"], attrs=[], inner={"impl": {"trait": {"path": "Hook"}, "items": [10]}})
        index["12"] = dict(index["5"], name="Limits", visibility="public", inner={"trait": {}})
        index["13"] = dict(index["5"], name="Opaque", inner="extern_type", visibility="public")
        result = item_coverage(self.report, set())
        missing = {(row["name"], row["role"], row["visibility"]) for row in result["missing"]}
        self.assertEqual(missing, {
            ("example", "declaration", "default"), ("0", "declaration", "default"),
            ("helper", "declaration", "restricted"), ("clone", "derived trait member", "restricted"),
            ("hook", "trait implementation member", "default")
        })
        self.assertEqual(sum(row["total"] for row in result["groups"]), 9)
        self.assertEqual(sum(row["documented"] for row in result["groups"]), 4)
        self.assertEqual([(row["kind"], row["total"]) for row in result["anonymous"]],
                         [("impl", 2), ("use", 1)])
        self.assertEqual(next(row for row in result["missing"] if row["name"] == "clone")["source"],
                         "<unknown>")
        index["8"]["attrs"] = ["#[automatically_derived]"]
        self.assertEqual(item_coverage(self.report, set()), result)

    def test_renamed_reexport_docs_belong_to_the_binding(self):
        """Rustdoc stores the exposed name in the use payload, including for a private source module."""
        index = self.report["index"]
        alias = {"source": "storage::Face", "name": "Boundary", "id": 5, "is_glob": False}
        index["6"] = dict(index["5"], name=None, visibility="public", docs=None, inner={"use": alias})
        index["7"] = dict(index["6"], docs="Name used by the solver.",
                          inner={"use": dict(alias, name="SolverFace")})
        index["8"] = dict(index["6"], inner={"use": dict(alias, source="storage", name="storage", is_glob=True)})
        index["9"] = dict(index["6"], inner={"use": dict(alias, name="_")})
        index["10"] = dict(index["6"], visibility={"restricted": {"path": "crate", "parent": 1}},
                           inner={"use": dict(alias, name="InternalFace", source="other::Face", id=90)})
        coverage = item_coverage(self.report, {"src/lib.rs"})
        missing = [(row["name"], row["visibility"], row["role"]) for row in coverage["missing"]
                   if row["kind"] == "use"]
        self.assertEqual(missing, [("Boundary", "public", "named re-export"),
                                   ("InternalFace", "restricted", "named re-export")])
        targets = {row["name"]: (row["target_path"], row["target_has_docs"]) for row in coverage["missing"]
                   if row["role"] == "named re-export"}
        self.assertEqual(targets, {"Boundary": ("storage::Face", True), "InternalFace": ("other::Face", None)})
        index["5"]["docs"] = " "
        missing_target = item_coverage(self.report, set())["missing"]
        self.assertIs(next(row for row in missing_target if row["name"] == "Boundary")["target_has_docs"], False)
        groups = {row["visibility"]: (row["documented"], row["total"]) for row in coverage["groups"]
                  if row["kind"] == "use"}
        self.assertEqual(groups, {"public": (1, 2), "restricted": (0, 1)})
        self.assertEqual(coverage["anonymous"], [{"source": "src/lib.rs", "kind": "use", "total": 2}])
        self.assertEqual(field_coverage(self.report, set()), (2, ["src/lib.rs:4: undocumented field 0"]))

    def test_json_cli_distinguishes_missing_docs_sources_and_invalid_input(self):
        """One invocation audits exactly the selected local span paths from one build."""
        index = self.report["index"]
        index["1"]["docs"] = "Geometry operations."
        index["3"]["docs"] = "Selected root."
        index["4"]["span"] = {"filename": "dependency.rs", "begin": [1, 1]}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "inventory.json"
            cmd = [sys.executable, str(Path(__file__).with_name("check_rustdoc_items.py")), str(path)]
            path.write_text(json.dumps(self.report), encoding="utf-8")
            clean = subprocess.run(cmd + ["--json", "--source", "src/lib.rs"], capture_output=True, text=True)
            self.assertEqual(clean.returncode, 0, clean.stderr)
            self.assertEqual(json.loads(clean.stdout)["missing"], [])
            absent = subprocess.run(cmd + ["--json", "--source", "dependency.rs"], capture_output=True, text=True)
            self.assertEqual(absent.returncode, 1)
            self.assertEqual(json.loads(absent.stdout)["absent_sources"], ["dependency.rs"])
            index["5"]["docs"] = None
            path.write_text(json.dumps(self.report), encoding="utf-8")
            gap = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(gap.returncode, 1)
            self.assertIn("src/lib.rs:4: undocumented variant Arc", gap.stderr)
            self.report["includes_private"] = False
            path.write_text(json.dumps(self.report), encoding="utf-8")
            invalid = subprocess.run(cmd + ["--json"], capture_output=True, text=True)
            self.assertEqual(invalid.returncode, 2)
            self.assertIn("--document-private-items", invalid.stderr)

    def test_same_named_consumer_cannot_stand_in_for_an_example(self):
        """An example included as a module can match a selector and the crate name."""
        index = self.report["index"]
        consumer = "tests/flow_noise_evolution.rs"
        included = "tests/../examples/flow_noise_evolution.rs"
        example = "examples/flow_noise_evolution.rs"
        index["1"].update(name="flow_noise_evolution", docs="Exercise the shipped example.")
        index["1"]["span"]["filename"] = consumer
        index["2"].update(inner={"module": {}}, name="example")
        index["2"]["span"]["filename"] = included
        index["3"]["docs"] = "Source parameter."
        selected = item_coverage(self.report, {included})
        self.assertEqual(selected["absent_sources"], [])
        self.assertEqual(selected["root_source"], consumer)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "inventory.json"
            cmd = [sys.executable, str(Path(__file__).with_name("check_rustdoc_items.py")),
                   str(path), "--json", "--require-root", example]
            for actual in (consumer, included, None, example):
                with self.subTest(actual=actual):
                    index["1"]["span"] = {"filename": actual, "begin": [1, 1]} if actual else None
                    path.write_text(json.dumps(self.report), encoding="utf-8")
                    args = [*cmd, "--source", included] if actual == consumer else cmd
                    result = subprocess.run(args, capture_output=True, text=True)
                    if actual == example:
                        self.assertEqual(result.returncode, 0, result.stderr)
                        self.assertEqual(json.loads(result.stdout)["root_source"], example)
                    else:
                        self.assertEqual(result.returncode, 2, result.stderr)
                        self.assertIn("expected crate root", result.stderr)
                        self.assertEqual(result.stdout, "")

    def test_source_tree_detects_omitted_files_without_filtering_generated_items(self):
        """Match nested paths to local compiler spans, even with a relocated source tree."""
        index = self.report["index"]
        index["1"]["docs"] = "Geometry operations."
        index["3"]["docs"] = "Selected root."
        index["4"]["span"]["filename"] = "src/nested/jet.rs"  # dependency only
        index["5"]["span"]["filename"] = "src/jet.rs"
        with tempfile.TemporaryDirectory() as directory:
            tree = Path(directory) / "relocated"
            (tree / "nested").mkdir(parents=True)
            for file in ("lib.rs", "jet.rs", "nested/jet.rs", "nested/notes.md"):
                (tree / file).touch()
            path = Path(directory) / "inventory.json"
            cmd = [sys.executable, str(Path(__file__).with_name("check_rustdoc_items.py")),
                   str(path), "--json", "--require-source-tree", str(tree)]

            def check(status):
                """Run the CLI with a fresh inventory and assert the outcome before reading JSON."""
                path.write_text(json.dumps(self.report), encoding="utf-8")
                result = subprocess.run(cmd, capture_output=True, text=True)
                self.assertEqual(result.returncode, status, result.stderr)
                return json.loads(result.stdout) if status != 2 else None

            self.assertEqual(check(1)["absent_sources"], ["src/nested/jet.rs"])
            index["2"]["span"]["filename"] = "src/nested/jet.rs"
            self.assertEqual(check(0)["absent_sources"], [])
            for span in (None, {"filename": "out/generated.rs", "begin": [2, 1]}):
                index["3"].update(span=span, docs=None)
                self.assertEqual([row["name"] for row in check(1)["missing"]], ["0"])
            (tree / "lib.rs").unlink()
            check(2)
            (tree / "lib.rs").touch()
            cmd.extend(["--source", "src/lib.rs"])
            check(2)

    def test_unnamed_exports_alone_fail_the_inventory(self):
        """A documented target cannot cover an undocumented glob or underscore binding."""
        index = self.report["index"]
        index["1"]["docs"] = "Geometry operations."
        index["3"]["docs"] = "Selected root."
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "inventory.json"
            cmd = [sys.executable, str(Path(__file__).with_name("check_rustdoc_items.py")), str(path)]
            for name, role in (("Side", "glob"), ("_", "underscore")):
                with self.subTest(role=role):
                    binding = {"source": "model::Side", "name": name, "is_glob": name != "_", "id": 5}
                    index["6"] = dict(index["5"], name=None, visibility="public", docs=" ",
                                      inner={"use": binding})
                    path.write_text(json.dumps(self.report))
                    result = subprocess.run(cmd, capture_output=True, text=True)
                    self.assertEqual(result.returncode, 1)
                    self.assertIn(f"src/lib.rs:4: undocumented {role} re-export of model::Side", result.stderr)
                    data = subprocess.run(cmd + ["--json"], capture_output=True, text=True)
                    self.assertEqual(data.returncode, 1)
                    self.assertEqual(json.loads(data.stdout)["missing"], [])
                    self.assertFalse(json.loads(data.stdout)["unnamed_reexports"][0]["documented"])
                    index["6"]["docs"] = "Make side cases available."
                    path.write_text(json.dumps(self.report))
                    clean = subprocess.run(cmd, capture_output=True, text=True)
                    self.assertEqual(clean.returncode, 0, clean.stderr)

    def test_glob_and_underscore_targets_remain_traceable(self):
        """Retain a glob's enum and an underscore trait's external path when only the path is indexed."""
        index = self.report["index"]
        self.report["paths"] = {"5": {"kind": "enum", "path": ["example", "model", "Side"], "crate_id": 0},
                                "90": {"kind": "trait", "path": ["other", "Locate"], "crate_id": 1}}
        index["5"] = dict(index["5"], name="Side", inner={"enum": {"variants": [], "has_stripped_variants": False}})
        for key, path, name, target, glob, docs in [
            ("6", "model::Side", "Side", 5, True, "Expose the side cases."),
            ("7", "other::Locate", "_", 90, False, None),
            ("8", "unresolved::methods", "methods", None, True, None),
        ]:
            index[key] = dict(index["1"], name=None, visibility="public", docs=docs,
                              inner={"use": {"source": path, "name": name, "id": target, "is_glob": glob}})
        result = item_coverage(self.report, {"src/lib.rs"})
        self.assertEqual(result["anonymous"], [{"source": "src/lib.rs", "kind": "use", "total": 3}])
        self.assertEqual([(r["role"], r["target_path"], r["resolved_path"], r["target_kind"],
                           r["visibility"], r["documented"], r["target_in_index"])
                          for r in result["unnamed_reexports"]], [
            ("glob", "model::Side", ["example", "model", "Side"], "enum", "public", True, True),
            ("underscore", "other::Locate", ["other", "Locate"], "trait", "public", False, False),
            ("glob", "unresolved::methods", None, None, "public", False, False),
        ])
        self.assertEqual(item_coverage(self.report, {"missing.rs"})["unnamed_reexports"], [])


if __name__ == "__main__":
    unittest.main()
