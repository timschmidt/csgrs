#!/usr/bin/env python3
"""Regression checks for source attribution and numbered fields in rustdoc JSON."""

import unittest

from check_rustdoc_fields import field_coverage


class FieldCoverageTests(unittest.TestCase):
    """A private root crate and a dependency may contribute items to the same index."""

    def setUp(self):
        """Represent a record field, a tuple payload and an undocumented external field."""

        def item(kind, name, docs, crate=0):
            """Build a rustdoc item with its field name and authored source location."""
            return {
                "crate_id": crate,
                "name": name,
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
                "5": item("variant", "Arc", "A directed arc."),
            },
        }

    def test_tuple_payload_must_have_its_own_docs(self):
        """Variant prose cannot cover an undocumented numbered payload."""
        scope = {"src/lib.rs"}
        self.assertEqual(field_coverage(self.report, scope),
                         (2, ["src/lib.rs:4: undocumented field 0"]))
        self.report["index"]["3"]["docs"] = "Source traversal of the selected arc."
        self.assertEqual(field_coverage(self.report, scope), (2, []))

    def test_missing_source_and_public_only_inventory(self):
        """A mistyped selector or a public-only build cannot pass the private check."""
        self.assertEqual(field_coverage(self.report, {"missing.rs"}),
                         (0, ["source absent from local inventory: missing.rs"]))
        self.report["includes_private"] = False
        with self.assertRaisesRegex(ValueError, "document-private-items"):
            field_coverage(self.report, set())


if __name__ == "__main__":
    unittest.main()
