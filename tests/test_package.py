"""Generic packaging regression tests using synthetic files only."""
import contextlib
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
import package


class PackageTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.build = self.root / "build/chosen"
        self.output = self.root / "build/packages/result.zip"
        self.tracked = ["README.md", "tools/source.py"]
        self.write("README.md", b"source documentation")
        self.write("tools/source.py", b"print('current working tree')\n")
        self.make_target("f103")
        self.make_target("h750")
        self.tracked_patch = patch.object(package, "_tracked_paths", side_effect=lambda root: sorted(self.tracked))
        self.tracked_patch.start()
        self.addCleanup(self.tracked_patch.stop)

    def write(self, relative, data):
        path = self.root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        return path

    def make_target(self, target):
        data = ("synthetic " + target).encode("ascii")
        directory = self.build / target
        directory.mkdir(parents=True, exist_ok=True)
        (directory / ("dart_" + target + ".bin")).write_bytes(data)
        manifest = {"version": "fixture", "target": package.TARGET_DEVICES[target],
                    "flash_bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(),
                    "extra_metadata": "preserved"}
        (directory / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")

    def create(self, **kwargs):
        return package.create_package(self.root, self.build, self.output, **kwargs)

    def alter_manifest(self, target_name, **changes):
        path = self.build / target_name / "manifest.json"
        manifest = json.loads(path.read_text(encoding="utf-8"))
        manifest.update(changes)
        path.write_text(json.dumps(manifest), encoding="utf-8")

    def test_selected_build_and_targets_have_matching_release_hashes(self):
        self.write("build/chosen/f103/dart_f103.hex", b"optional fixture")
        self.write("build/other/h750/dart_h750.bin", b"unselected stale file")
        result = self.create(targets=("f103",))
        self.assertEqual(result["targets"], ["f103"])
        self.assertEqual(result["sha256"], hashlib.sha256(self.output.read_bytes()).hexdigest())
        with ZipFile(self.output) as archive:
            names = set(archive.namelist())
            self.assertIn("dart_firmware/README.md", names)
            self.assertNotIn("dart_firmware/build/other/h750/dart_h750.bin", names)
            self.assertFalse(any("h750" in name for name in names))
            release = json.loads(archive.read("release.json"))
            self.assertEqual(release["build_directory"], str(self.build.resolve()))
            target = release["targets"]["f103"]
            self.assertEqual(target["manifest"]["extra_metadata"], "preserved")
            self.assertEqual(set(target["artifacts"]), {"manifest.json", "dart_f103.bin", "dart_f103.hex"})
            for entry in target["artifacts"].values():
                data = archive.read(entry["archive_path"])
                self.assertEqual(entry["bytes"], len(data))
                self.assertEqual(entry["sha256"], hashlib.sha256(data).hexdigest())

    def test_default_targets_include_both_without_other_builds(self):
        self.create()
        with ZipFile(self.output) as archive:
            release = json.loads(archive.read("release.json"))
            self.assertEqual(set(release["targets"]), {"f103", "h750"})

    def test_mismatched_manifest_is_rejected_without_overwriting(self):
        cases = [{"sha256": "0" * 64}, {"flash_bytes": 999}, {"flash_bytes": True},
                 {"target": package.TARGET_DEVICES["h750"]}]
        for changes in cases:
            with self.subTest(changes=changes):
                self.make_target("f103")
                self.alter_manifest("f103", **changes)
                self.output.parent.mkdir(parents=True, exist_ok=True)
                self.output.write_bytes(b"previous delivery")
                with self.assertRaises(ValueError):
                    self.create()
                self.assertEqual(self.output.read_bytes(), b"previous delivery")
                self.assertEqual(list(self.output.parent.glob("*.tmp")), [])

    def test_missing_manifest_or_binary_fails_before_creating_output(self):
        for name in ("manifest.json", "dart_f103.bin"):
            with self.subTest(name=name):
                self.make_target("f103")
                (self.build / "f103" / name).unlink()
                with self.assertRaises(FileNotFoundError):
                    self.create()
                self.assertFalse(self.output.exists())

    def test_non_object_manifest_is_rejected(self):
        (self.build / "f103/manifest.json").write_text("[]", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "object"):
            self.create()

    def test_only_tracked_sources_and_no_local_files_are_packaged(self):
        excluded = ["CMakeUserPresets.json", ".env", ".env.local", ".vscode/settings.json",
                    "green_light_detector/dependencies/local.dll", "green_light_detector/runtime/runtime.dll",
                    "build/other/manifest.json", "tools/__pycache__/source.pyc", ".codex/session.json"]
        for relative in excluded:
            self.write(relative, b"excluded local fixture")
        self.tracked.extend(excluded)
        self.write("tools/untracked.py", b"not tracked")
        self.create()
        with ZipFile(self.output) as archive:
            names = set(archive.namelist())
            for relative in excluded + ["tools/untracked.py"]:
                self.assertNotIn("dart_firmware/" + relative, names)
            self.assertEqual(archive.read("dart_firmware/tools/source.py"), b"print('current working tree')\n")

    def test_unsafe_tracked_paths_are_rejected(self):
        for relative in ("../escape.txt", "/absolute.txt", "C:/absolute.txt", "tools\\escape.txt"):
            with self.subTest(relative=relative):
                self.tracked[:] = [relative]
                with self.assertRaisesRegex(ValueError, "Unsafe"):
                    self.create()
                self.assertFalse(self.output.exists())

    def test_source_symlink_cannot_leave_repository(self):
        with tempfile.TemporaryDirectory() as external:
            outside = Path(external) / "outside.txt"
            outside.write_bytes(b"external fixture")
            link = self.root / "tools/link.txt"
            self.tracked.append("tools/link.txt")
            self.assert_link_rejected(link, outside, "outside")

    def test_artifact_symlink_cannot_leave_selected_build(self):
        outside = self.write("outside.hex", b"external artifact fixture")
        link = self.build / "f103/dart_f103.hex"
        self.assert_link_rejected(link, outside, "outside")

    def test_source_link_cannot_alias_an_excluded_local_file(self):
        outside = self.write(".env", b"excluded fixture")
        link = self.root / "tools/link.txt"
        self.tracked.append("tools/link.txt")
        self.assert_link_rejected(link, outside, "excluded")

    def assert_link_rejected(self, link, destination, message):
        try:
            link.symlink_to(destination)
        except OSError:
            # Windows may deny creating symlinks. Exercise the same boundary
            # check with a mocked canonical path, without elevated privileges.
            link.write_bytes(b"placeholder")
            original_resolve = Path.resolve
            canonical = destination.resolve()

            def resolve(path, *args, **kwargs):
                return canonical if path == link else original_resolve(path, *args, **kwargs)

            with patch.object(Path, "resolve", resolve), self.assertRaisesRegex(ValueError, message):
                self.create()
        else:
            with self.assertRaisesRegex(ValueError, message):
                self.create()

    def test_zip_write_failure_preserves_previous_archive_and_cleans_temporary(self):
        self.output.parent.mkdir(parents=True)
        self.output.write_bytes(b"previous delivery")
        with patch.object(package.ZipFile, "writestr", side_effect=OSError("fixture write error")):
            with self.assertRaisesRegex(OSError, "fixture write error"):
                self.create()
        self.assertEqual(self.output.read_bytes(), b"previous delivery")
        self.assertEqual(list(self.output.parent.glob("*.tmp")), [])

    def test_output_cannot_overwrite_tracked_input(self):
        self.output = self.write("tracked.zip", b"source fixture")
        self.tracked.append("tracked.zip")
        with self.assertRaisesRegex(ValueError, "overwrite"):
            self.create()
        self.assertEqual(self.output.read_bytes(), b"source fixture")

    def test_invalid_or_duplicate_targets_are_rejected(self):
        for targets in ((), ("unknown",), ("f103", "f103")):
            with self.subTest(targets=targets):
                with self.assertRaises(ValueError):
                    self.create(targets=targets)

    def test_main_accepts_explicit_paths_and_returns_failure_for_bad_manifest(self):
        args = ["--build-dir", str(self.build), "--targets", "f103", "--output", str(self.output)]
        with patch.object(package, "ROOT", self.root), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(package.main(args), 0)
        self.alter_manifest("f103", sha256="0" * 64)
        with patch.object(package, "ROOT", self.root), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(package.main(args), 1)

    def test_import_has_no_filesystem_or_git_side_effects(self):
        spec = importlib.util.spec_from_file_location("package_import_fixture", TOOLS / "package.py")
        module = importlib.util.module_from_spec(spec)
        with patch.object(Path, "mkdir", side_effect=AssertionError("unexpected mkdir")), \
                patch.object(subprocess, "run", side_effect=AssertionError("unexpected git")), \
                patch.object(ZipFile, "__init__", side_effect=AssertionError("unexpected archive")):
            spec.loader.exec_module(module)

    def test_git_paths_are_nul_delimited(self):
        self.tracked_patch.stop()
        completed = subprocess.CompletedProcess([], 0, b"tools/source.py\0README.md\0README.md\0", b"")
        with patch.object(subprocess, "run", return_value=completed) as run:
            self.assertEqual(package._tracked_paths(self.root), ["README.md", "tools/source.py"])
            self.assertEqual(run.call_args.args[0], ["git", "-C", str(self.root), "ls-files", "-z"])


if __name__ == "__main__":
    unittest.main()
