"""Exercise measurement availability, counter identity and report units through the renderer."""
from html.parser import HTMLParser
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import render


def document():
    """Two measurements straddle a later counter registration and scalar availability."""
    resources = dict(peak=0, stack=None, allocations=0, reallocations=0, allocated=0,
                     retained=0, residue=0, succeeded=True)
    points = [[1, 100, 100, 100, 1, "ok", None, dict(resources, shape=None, counters=[2])],
              [2, 200, 200, 200, 1, "ok", None,
               dict(resources, shape=dict(nodes=0, depth=0, bits=0), counters=[3, 5, 7])]]
    return dict(format="perf-atlas/1", metric="resources", crate="example", quick=True,
                os="A&B", arch="native", seed=1, elapsed_s=1,
                settings=dict(peak_ceiling_bytes=1024, stack_measured=False),
                counters=["a+b", "a b", "a+b"], operations=[
                    dict(name="step", group="g", description="", magnitude="n",
                         series=[dict(kind="scalar", points=points)], fuzz=[], grids=[])])


class Links(HTMLParser):
    """Collect fragment ids and link targets as a browser parses rendered markup."""
    def __init__(self):
        """Start with an empty list of targets and destinations."""
        super().__init__()
        self.hrefs = []
        self.ids = []

    def handle_starttag(self, tag, attrs):
        """Read quoted attributes after HTML entity decoding."""
        attrs = dict(attrs)
        if "id" in attrs:
            self.ids.append(attrs["id"])
        if tag == "a":
            self.hrefs.append(attrs["href"])


class ResourceReports(unittest.TestCase):
    """Check report navigation and metrics as observed in retained HTML and projected rows."""

    def test_missing_and_zero_shapes(self):
        """Leave a missing width unmeasured and plot a completed zero at the display floor."""
        doc = document()
        read = next(row[-1] for row in render.MEASURES if row[0] == "depth-bits")
        rows = render.project(doc, read)["operations"][0]["series"][0]["points"]
        self.assertEqual([(r[1], r[5]) for r in rows], [(None, "unmeasured"), (render.ZERO, "ok")])

    def test_zero_display_floor_is_never_a_ratio_denominator(self):
        """A drop to zero followed by a rise has no finite multiplicative valley or cliff."""
        points = [[i, v, v, v, 1, "ok", None, {}] for i, v in enumerate([2, render.ZERO, 4])]
        self.assertEqual(render.anomalies(points), [])
        points[1][1] = 1
        self.assertCountEqual([k for k, *_ in render.anomalies(points)], ["cliff", "valley"])

    def test_counter_pages_keep_registration_slots_and_units(self):
        """Colliding names and late registration retain independent columns and working links."""
        doc = document()
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            render.render_resources(out, [doc])
            links = Links()
            links.feed((out / "index.html").read_text())
            counters = [out / href for href in links.hrefs if href.startswith("counter-")]
            self.assertEqual(len(set(counters)), 3)
            pages = [p.read_text() for p in counters]
            for count in [3, 5, 7]:
                self.assertEqual(sum(f"<td>{count}</td>" in page for page in pages), 1)
            self.assertIn("A&amp;B", pages[0])
            self.assertEqual(render.fmt_ns(100), "100 ns")

    def test_colliding_operation_highlights_reach_their_own_cards(self):
        """Two operations with the same slug each have one linked failure per input document."""
        doc = document()
        first = doc["operations"][0]
        first["series"][0]["points"][0][5] = "error"
        first["name"] = "a+b"
        doc["operations"].append(dict(first, name="a b"))
        links = Links()
        links.feed(render.render([doc, doc]))
        self.assertEqual(len(links.ids), len(set(links.ids)))
        targets = [name for name in links.ids if name.startswith("op-")]
        self.assertEqual(len(targets), 4)
        self.assertCountEqual(["#" + name for name in targets],
                              [href for href in links.hrefs if href.startswith("#op-")])

    def test_cli_rejects_incompatible_metrics_even_under_optimization(self):
        """Reject unknown tags, unknown metrics and mixed units before writing a report."""
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for changes in [[dict(format="legacy")], [dict(metric="duration")],
                            [dict(metric="time"), dict(metric="resources")]]:
                with self.subTest(changes=changes):
                    paths = []
                    for i, change in enumerate(changes):
                        path = root / f"{i}.json"
                        path.write_text(json.dumps(dict(document(), **change)))
                        paths.append(path)
                    result = subprocess.run([sys.executable, "-O", render.__file__, root / "out", *paths],
                                            capture_output=True, text=True)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertNotIn("Traceback", result.stderr)
                    self.assertFalse((root / "out").exists())


if __name__ == "__main__":
    unittest.main()
