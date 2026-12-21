"""Exercise native scalar borrowing, bounds release and Python loader publication."""
import ctypes
import gc
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import weakref

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bindings/python"))
import csgrs


class Ownership(unittest.TestCase):
    """Check owner liveness before native code can observe borrowed addresses."""

    def test_library_search(self):
        """Prefer explicit selections and a workspace build, preserving legacy fallback."""
        with TemporaryDirectory() as directory, patch.dict(os.environ, CSGRS_LIBRARY=""):
            root = Path(directory).resolve()
            module = root / "bindings/python/csgrs.py"
            legacy = root / "ffi/target/release/libcsgrs_ffi.so"
            current = root / "target/release/libcsgrs_ffi.so"
            with patch.object(csgrs, "__file__", str(module)), patch.object(ctypes, "CDLL") as open_library:
                for expected in (legacy, current, "configured", "explicit"):
                    if isinstance(expected, Path):
                        expected.parent.mkdir(parents=True)
                        expected.touch()
                    else:
                        os.environ["CSGRS_LIBRARY"] = "configured"
                    with patch.object(csgrs, "_lib", None):
                        csgrs.load("explicit" if expected == "explicit" else None)
                    open_library.assert_called_once_with(str(expected))
                    open_library.reset_mock()

    def test_load_retry(self):
        """An absent diagnostic symbol must leave the cache available for a retry."""
        with patch.object(csgrs, "_lib", None):
            with patch.object(ctypes, "CDLL", return_value=object()):
                with self.assertRaises(AttributeError):
                    csgrs.load("missing-symbol")
            self.assertIsNone(csgrs._lib)
            library = csgrs.load()
            self.assertIs(library.csgrs_last_error_message.restype, ctypes.c_char_p)
            self.assertIs(csgrs.load("ignored"), library)

    def test_publication(self):
        """Observe the cache during symbol resolution without a scheduling race."""
        observed = []

        class Library:
            """Stand-in for a library that resolves its diagnostic symbol lazily."""

            @property
            def csgrs_last_error_message(self):
                """Record any library another caller could already see."""
                observed.append(csgrs._lib)
                return lambda: None

        with patch.object(csgrs, "_lib", None), patch.object(ctypes, "CDLL", return_value=Library()):
            csgrs.load("stand-in")
            self.assertEqual(observed, [None])

    def test_retain(self):
        """Packing and nested ctypes array copies must retain exactly the borrowed lifetime."""
        family = csgrs.RealFamily
        for pack in (family.scalar, lambda x: family.vec2((x, x)),
                     lambda x: (csgrs.Vec3Real * 1)(family.vec3((x, x, x))),
                     lambda x: family.matrix4([x] * 16)):
            with self.subTest(pack=pack):
                owner = csgrs.Real.one()
                ref = weakref.ref(owner)
                value = pack(owner)
                del owner
                gc.collect()
                self.assertIsNotNone(ref())
                del value
                gc.collect()
                self.assertIsNone(ref())

    def test_geometry(self):
        """Pass temporary scalar rows through both constructors and reuse exact output."""
        def rows(points):
            """Check each row survived conversion before yielding control to native code."""
            refs = []
            for point in points:
                row = tuple(map(csgrs.Real.from_i128, point))
                refs.extend(map(weakref.ref, row))
                yield row
                del row
            gc.collect()
            self.assertTrue(all(ref() is not None for ref in refs))

        region = csgrs.CurveRegionReal.polygon(rows([(0, 0), (1, 0), (0, 1)]))
        mesh = csgrs.TriangleMeshReal.polyhedron(rows([(0, 0, 0), (1, 0, 0), (0, 1, 0)]), [[0, 1, 2]])
        matrix = csgrs.RealFamily.matrix4([csgrs.Real.from_i128(int(i % 5 == 0)) for i in range(16)])
        gc.collect()
        boxes = [item.transform(matrix).bounding_box() for item in (region, mesh)]
        del region, mesh
        for box in boxes:
            try:
                for corner, expected in ((box.mins, (0, 0, 0)), (box.maxs, (1, 1, 0))):
                    for axis, number in zip("xyz", expected):
                        out = csgrs.I128()
                        csgrs._call("csgrs_real_to_i128", getattr(corner, axis), ctypes.byref(out))
                        self.assertEqual(out.to_int(), number)
            finally:
                box.close()
            self.assertFalse(any(getattr(corner, axis) for corner in (box.mins, box.maxs) for axis in "xyz"))
            box.close()

    def test_raw_matrix(self):
        """Keep support for manually borrowed pointers and native rejection of nulls."""
        one, zero = csgrs.Real.one(), csgrs.Real.zero()
        region = csgrs.CurveRegionReal.square(zero)
        values = [one.ptr if i % 5 == 0 else zero.ptr for i in range(16)]
        self.assertIsNone(region.transform(csgrs.RealFamily.matrix4(values)).bounding_box())
        values[0] = None
        with self.assertRaises(csgrs.CsgrsError) as error:
            region.transform(csgrs.RealFamily.matrix4(values))
        self.assertEqual(error.exception.status, 1)

    def test_failure_cleanup(self):
        """Release temporary coefficients after failure without poisoning a retry."""
        owner = csgrs.Real.one()
        ref = weakref.ref(owner)
        matrix = csgrs.RealFamily.matrix4([owner] * 15 + [None])
        del owner
        mesh = csgrs.TriangleMeshReal.cube(csgrs.Real.one())
        with self.assertRaises(csgrs.CsgrsError) as error:
            mesh.transform(matrix)
        self.assertEqual(error.exception.status, 1)
        self.assertIsNotNone(ref())
        del matrix
        gc.collect()
        self.assertIsNone(ref())
        box = mesh.bounding_box()
        with patch.object(csgrs, "_free", side_effect=AttributeError("missing symbol")):
            with self.assertRaises(AttributeError):
                box.close()
        self.assertTrue(box.mins.x)
        box.close()
        self.assertFalse(box.mins.x)


if __name__ == "__main__":
    unittest.main()
