"""Verify the nested workspace's package notices, source roots, launch targets and LLDB summaries."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import unittest
from xml.etree import ElementTree
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[1]
EDITOR = ROOT / ".vscode"


def cargo(*args):
    """Query the checked-in workspace and fail on lockfile drift or a build error."""
    return subprocess.check_output(["cargo", *args], cwd=ROOT, text=True)


class WorkspacePackages(unittest.TestCase):
    """Check package provenance and the dependency boundary of the Bevy examples."""

    def test_bevy_library_has_no_default_dependencies(self):
        """The documentation-only library can build without a renderer or voxel storage."""
        tree = cargo("tree", "--locked", "-p", "voxelis-bevy", "--edges", "normal",
                     "--depth", "1", "--prefix", "none", "--format", "{p}")
        self.assertEqual([line.split()[0] for line in tree.splitlines()], ["voxelis-bevy"])

    def test_voxelis_notices(self):
        """Verify the Cargo file list and exact contents against the bundled upstream texts."""
        metadata = json.loads(cargo("metadata", "--locked", "--no-deps", "--format-version=1"))
        notices = {name: (ROOT / name).read_bytes() for name in ("LICENSE-APACHE", "LICENSE-MIT", "NOTICE")}
        for package in metadata["packages"]:
            directory = Path(package["manifest_path"]).parent
            if directory == ROOT:
                continue
            with self.subTest(package=package["name"]):
                files = cargo("package", "--list", "--offline", "--locked",
                              "--allow-dirty", "-p", package["name"]).splitlines()
                self.assertFalse(notices.keys() - set(files), "missing package notices")
                for name, expected in notices.items():
                    self.assertEqual((directory / name).read_bytes(), expected, name)


class Launch(unittest.TestCase):
    """Resolve each configured package, target and argument against the workspace."""

    def test_project_roots(self):
        """Resolve the checked-in IntelliJ module and compare its source roots with Cargo."""
        project = ElementTree.parse(ROOT / ".idea/modules.xml")
        module, = project.findall(".//module")
        path = module.attrib["filepath"]
        self.assertEqual(module.attrib["fileurl"], "file://" + path)
        file = Path(path.replace("$PROJECT_DIR$", str(ROOT)))
        self.assertTrue(file.is_file(), path)
        content, = ElementTree.parse(file).findall(".//content")

        def local(folder):
            """Resolve a module-relative file URL using the actual .iml directory."""
            url = folder.attrib["url"]
            self.assertTrue(url.startswith("file://$MODULE_DIR$"))
            return Path(url.removeprefix("file://").replace("$MODULE_DIR$", str(file.parent))).resolve()

        self.assertEqual(local(content), ROOT)
        self.assertIn(ROOT / "target", [local(f) for f in content.findall("excludeFolder")])
        metadata = json.loads(cargo("metadata", "--locked", "--no-deps", "--format-version=1"))
        expected = set()
        for package in metadata["packages"]:
            directory = Path(package["manifest_path"]).parent
            for target in package["targets"]:
                if "custom-build" in target["kind"]:
                    continue
                source = Path(target["src_path"]).relative_to(directory)
                test = bool({"test", "bench"}.intersection(target["kind"]))
                expected.add((directory / source.parts[0], str(test).lower()))
        actual = [(local(f), f.attrib["isTestSource"]) for f in content.findall("sourceFolder")]
        self.maxDiff = None
        self.assertCountEqual(actual, expected)

    def test_profiles(self):
        """Check the Cargo selectors and require the test profile to select actual tests."""
        doc = json.loads((EDITOR / "launch.json").read_text())
        packages = cargo("metadata", "--locked", "--no-deps", "--format-version=1")
        targets = {(p["name"], t["name"], kind) for p in json.loads(packages)["packages"]
                   for t in p["targets"] for kind in t["kind"]}
        prompts = {item["id"] for item in doc["inputs"] if item["type"] == "promptString"}
        self.assertTrue(doc["configurations"])
        self.assertIn({"name": "voxelis", "kind": "lib"},
                      [c["cargo"]["filter"] for c in doc["configurations"]])
        for config in doc["configurations"]:
            with self.subTest(profile=config["name"]):
                args = config["cargo"]["args"]
                package, = [a.split("=", 1)[1] for a in args if a.startswith("--package=")]
                target = config["cargo"]["filter"]
                name, kind = target["name"], target["kind"]
                self.assertIn((package, name, kind), targets)
                self.assertIn("--lib" if kind == "lib" else f"--{kind}={name}", args)
                params = config["args"]
                if kind == "lib":
                    self.assertEqual(args[0], "test")
                    self.assertIn("--no-run", args)
                    listing = cargo(*[a for a in args if a != "--no-run"], "--", *params, "--list")
                    self.assertIn(": test", listing)
                    for owner in ("block_id", "traversal_depth"):
                        self.assertIn(f"core::{owner}::tests::", listing)
                if package in ("vtm-viewer", "vtm-voxelize"):
                    keys = ["model"] if package == "vtm-viewer" else ["depth", "chunk", "mesh", "output"]
                    self.assertEqual(params, ["${input:" + k + "}" for k in keys])
                    for param in params:
                        self.assertIn(param, {"${input:" + key + "}" for key in prompts})

    def test_workspace_import(self):
        """Resolve the LLDB import from the editor's workspace root."""
        settings = json.loads((EDITOR / "settings.json").read_text())
        command, = settings["lldb.launch.initCommands"]
        self.assertTrue(command.startswith("command script import "))
        self.assertEqual(ROOT / command.split()[-1], EDITOR / "lldb_formatters.py")


class Summaries(unittest.TestCase):
    """Exercise registration and packed fields without requiring a debugger in CI."""

    def setUp(self):
        """Load the real extension against a stand-in for the embedded LLDB module."""
        spec = importlib.util.spec_from_file_location("lldb_formatters", EDITOR / "lldb_formatters.py")
        self.module = importlib.util.module_from_spec(spec)
        self.api = Mock()
        with patch.dict(sys.modules, lldb=self.api):
            spec.loader.exec_module(self.module)

    def test_registration(self):
        """The command interpreter fills a result object even though HandleCommand returns no text."""
        debugger = Mock()
        debugger.HandleCommand.return_value = None
        interpreter = debugger.GetCommandInterpreter.return_value
        result = self.api.SBCommandReturnObject.return_value
        result.Succeeded.return_value = True
        register = getattr(self.module, "__lldb_init_module")
        register(debugger, {})
        commands = [c.args[0] for c in interpreter.HandleCommand.call_args_list]
        self.assertEqual(len(commands), 2)
        for command, name in zip(commands, ("block_id::BlockId", "traversal_depth::TraversalDepth")):
            self.assertIn("voxelis::core::" + name, command)
        result.Succeeded.return_value = False
        result.GetError.return_value = "registration failed"
        with self.assertRaisesRegex(RuntimeError, "registration failed"):
            register(debugger, {})

    def test_unnamed_field(self):
        """Accept a single unnamed tuple member through a reference, but never an invalid target."""
        value = Mock()
        value.TypeIsPointerType.return_value = False
        value.GetType.return_value.IsReferenceType.return_value = True
        target = value.Dereference.return_value
        target.GetNumChildren.return_value = 1
        target.GetChildMemberWithName.return_value.IsValid.return_value = False
        field = target.GetChildAtIndex.return_value
        field.GetByteSize.return_value = 2
        field.GetValueAsUnsigned.return_value = 6
        self.api.SBError.return_value.Success.return_value = True
        self.assertEqual(self.module.format_depth(value, {}), "TraversalDepth(current: 0, max: 6)")
        target.GetChildAtIndex.assert_called_once_with(0)
        target.IsValid.return_value = False
        self.assertIsNone(self.module.format_depth(value, {}))

    def test_packed_values(self):
        """Preserve sentinels, independent masks and byte order, including pointer access."""
        value = Mock()
        value.TypeIsPointerType.return_value = True
        value.Dereference.return_value.GetNumChildren.return_value = 1
        field = value.Dereference.return_value.GetChildMemberWithName.return_value
        self.api.SBError.return_value.Success.return_value = True
        for raw, expected in [
            (0, "Id(EMPTY)"), (2**64 - 1, "Id(INVALID)"),
            (0x800001C80000007B, "Id(L, i: 0000007B, g: 01C8)"),
            (6189777433860767867, "Id(B, i: 0000007B, g: 01C8, m: CD, t: AB)"),
        ]:
            field.GetByteSize.return_value = 8
            field.GetValueAsUnsigned.return_value = raw
            self.assertEqual(self.module.format_blockid(value, {}), expected)
        field.GetByteSize.return_value = 2
        field.GetValueAsUnsigned.return_value = 774
        self.assertEqual(self.module.format_depth(value, {}), "TraversalDepth(current: 3, max: 6)")
        self.assertIsNone(self.module.format_blockid(value, {}))
        self.api.SBError.return_value.Success.return_value = False
        self.assertIsNone(self.module.format_depth(value, {}))


if __name__ == "__main__":
    unittest.main()
