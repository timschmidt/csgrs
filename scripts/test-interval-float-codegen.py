#!/usr/bin/env python3
"""Check strict interval code inspection with small GNU objdump transcripts."""

import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import check_interval_float_codegen as checker


class StrictFloatInspection(unittest.TestCase):
    """Exercise the qualification command without requiring a cross toolchain."""

    def setUp(self):
        """Provide all six client entry points, the opaque check and two generic bodies."""
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.output = root / "inspection"
        self.binary = root / "float_cost"
        self.binary.write_bytes(b"fixture")
        self.generic = "hyperinterval::bounds::Bounds<T>::hull"
        self.names = [f"hyperinterval_strict_{kind}{width}"
                      for kind in ("chain", "surface", "sqrt") for width in (32, 64)]
        self.names.extend(["hyperinterval::ieee::finite", self.generic, self.generic])

    def inspect(self, *, first, arm=False):
        """Stub the compiler and binutils processes while retaining real artifact writes."""
        target = "aarch64-unknown-linux-gnu" if arm else "x86_64-unknown-linux-gnu"
        transcript = []
        for i, name in enumerate(self.names):
            address = f"{i * 16:04x}"
            transcript.append(f"{address} <{name}>:")
            if i == 7:
                transcript.extend(first)
            else:
                code = "d65f03c0" if arm else "c3"
                transcript.append(f"  {address}:\t{code}\tret")

        def build(command, **kwargs):
            """Write Cargo's executable selection to its supplied JSON stream."""
            artifact = {"reason": "compiler-artifact", "target": {"name": "float_cost"},
                        "executable": str(self.binary)}
            print(json.dumps(artifact), file=kwargs["stdout"])

        def capture(command, **kwargs):
            """Return the active compiler target and the requested disassembly."""
            if command[0] == "rustc":
                return f"host: {target}\n"
            if command[0] == "objdump":
                return "\n".join(transcript)
            return ""

        with patch.object(sys, "argv", ["inspect", "--output", str(self.output)]), \
                patch.object(checker.subprocess, "run", build), \
                patch.object(checker.subprocess, "check_output", capture):
            checker.main()

    def test_first_instance(self):
        """An allowed second instantiation cannot mask a forbidden first one."""
        with self.assertRaisesRegex(SystemExit, "native floating"):
            self.inspect(first=["  0070:\tf2 0f 58 c1\taddsd %xmm1,%xmm0"])
        report = json.loads((self.output / "report.json").read_text())
        self.assertEqual([f["symbol"] for f in report["findings"]], [self.generic])
        self.assertEqual(report["findings"][0]["address"], "0070")

    def test_comparison_alias(self):
        """Recognize an x86 comparison predicate written as part of the mnemonic."""
        with self.assertRaisesRegex(SystemExit, "native floating"):
            self.inspect(first=["  0070:  0f c2 c1 01   cmpltps %xmm1,%xmm0"])

    def test_arm_arithmetic(self):
        """AArch64 floating arithmetic must be visible even in an earlier generic body."""
        with self.assertRaisesRegex(SystemExit, "native floating"):
            self.inspect(first=["  0070:\t1e612800\tfadd d0, d0, d1"], arm=True)

    def test_host_selection(self):
        """Pin Cargo to the inspected host even when the checkout configures another target."""
        self.inspect(first=["  0070:\tc3\tret"])
        command = json.loads((self.output / "command.json").read_text())
        self.assertIn("--target", command)
        self.assertEqual(command[command.index("--target") + 1], "x86_64-unknown-linux-gnu")

    def test_moves_and_continuations(self):
        """Keep all bodies while admitting register bit moves and wrapped x86 bytes."""
        self.inspect(first=["  0070:\t48 b8 01 02 03 04 05\tmovabs $0x807060504030201,%rax",
                            "  0077:\t06 07 08", "  007a:\t66 0f 28 c1\tmovapd %xmm1,%xmm0"])
        report = json.loads((self.output / "report.json").read_text())
        self.assertEqual((self.output / "kernel.asm").read_text().count(self.generic), 2)
        self.assertEqual(len(report["bodies"]), len(self.names))
        self.assertEqual(report["bodies"][7]["instructions"], 2)

    def test_arm_bit_transfer(self):
        """A scalar register bit transfer does not depend on FPCR rounding."""
        self.inspect(first=["  0070:\t9e670000\tfmov d0, x0"], arm=True)
        self.assertEqual(json.loads((self.output / "report.json").read_text())["findings"], [])

    def test_empty_entry(self):
        """A header without instructions is insufficient even for a unique client symbol."""
        self.names[7] = "hyperinterval_strict_extra"
        with self.assertRaisesRegex(SystemExit, "instruction"):
            self.inspect(first=[])
        self.assertFalse((self.output / "report.json").exists())

    def test_no_decoded_instruction(self):
        """An empty or undecoded body cannot count as inspected."""
        with self.assertRaisesRegex(SystemExit, "instruction"):
            self.inspect(first=["  0070:\t0f 0b\t(bad)"])
        self.assertFalse((self.output / "report.json").exists())

    def test_previous_results(self):
        """Protect a prior qualification from a failed or repeated run."""
        self.output.mkdir()
        artifact = self.output / "report.json"
        artifact.write_bytes(b"saved")
        with self.assertRaisesRegex(SystemExit, "nonempty"):
            self.inspect(first=["  0070:\tc3\tret"])
        self.assertEqual(artifact.read_bytes(), b"saved")


if __name__ == "__main__":
    unittest.main()
