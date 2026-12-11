"""Package tracked sources and one explicitly selected, verified build."""
import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath, PureWindowsPath
import subprocess
import sys
import tempfile
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]
TARGET_DEVICES = {"f103": "STM32F103C8T6", "h750": "STM32H750VBT6"}
EXCLUDED_PARTS = {
    ".git", ".vscode", ".venv", ".codex", ".agents", ".aws", ".ssh",
    "__pycache__", "recordings", "dependencies", "runtime", "build", "cmakefiles",
}


def _sha256(data):
    return hashlib.sha256(data).hexdigest()


def _tracked_paths(root):
    result = subprocess.run(
        ["git", "-C", str(root), "ls-files", "-z"],
        check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
    )
    return sorted({os.fsdecode(path) for path in result.stdout.split(b"\0") if path})


def _source_path(relative):
    path = PurePosixPath(relative)
    if (path.is_absolute() or PureWindowsPath(relative).drive or "\\" in relative
            or ".." in path.parts or not path.parts):
        raise ValueError("Unsafe tracked path: " + relative)
    lowered = [part.casefold() for part in path.parts]
    if any(part in EXCLUDED_PARTS for part in lowered):
        return None
    if any(part == ".env" or part.startswith(".env.") for part in lowered):
        return None
    if path.name.casefold() == "cmakeuserpresets.json":
        return None
    return path


def _read_contained(path, boundary, source=False):
    resolved = path.resolve(strict=True)
    try:
        resolved.relative_to(boundary)
    except ValueError as error:
        raise ValueError("File points outside its selected directory: " + str(path)) from error
    if source and _source_path(resolved.relative_to(boundary).as_posix()) is None:
        raise ValueError("Source points to an excluded local file: " + str(path))
    if not resolved.is_file():
        raise ValueError("Expected a file: " + str(path))
    return resolved.read_bytes()


def _relative_to_root(path, root):
    path = Path(path)
    return (path if path.is_absolute() else root / path).resolve()


def create_package(root, build_dir=None, output=None, targets=("f103", "h750")):
    """Validate all inputs before atomically replacing the requested ZIP."""
    root = Path(root).resolve(strict=True)
    build_dir = _relative_to_root(build_dir or "build/native", root)
    output = _relative_to_root(output or "build/packages/飞镖程序与说明.zip", root)
    if output.suffix.casefold() != ".zip":
        raise ValueError("Output must be a .zip file")
    targets = tuple(targets)
    if not targets or len(set(targets)) != len(targets):
        raise ValueError("Select at least one target, without duplicates")
    if any(target not in TARGET_DEVICES for target in targets):
        raise ValueError("Unknown target; choose f103 or h750")

    entries = []
    input_paths = set()
    release = {"format_version": 1, "build_directory": str(build_dir), "targets": {}}
    for target in targets:
        directory = build_dir / target
        manifest_path = directory / "manifest.json"
        manifest_bytes = _read_contained(manifest_path, build_dir)
        manifest = json.loads(manifest_bytes.decode("utf-8-sig"))
        if not isinstance(manifest, dict):
            raise ValueError("Manifest must be an object: " + str(manifest_path))
        if manifest.get("target") != TARGET_DEVICES[target]:
            raise ValueError("Manifest target mismatch: " + target)
        binary_name = "dart_" + target + ".bin"
        binary = _read_contained(directory / binary_name, build_dir)
        size = manifest.get("flash_bytes")
        if type(size) is not int or size <= 0 or size != len(binary):
            raise ValueError("Manifest size mismatch: " + target)
        expected_hash = manifest.get("sha256")
        if not isinstance(expected_hash, str) or expected_hash.lower() != _sha256(binary):
            raise ValueError("Manifest SHA256 mismatch: " + target)

        artifacts = {}
        files = [(binary_name, binary), ("manifest.json", manifest_bytes)]
        for suffix in (".hex", ".elf", ".map"):
            artifact = directory / ("dart_" + target + suffix)
            if artifact.exists() or artifact.is_symlink():
                files.append((artifact.name, _read_contained(artifact, build_dir)))
        for name, data in files:
            path = directory / name
            archive_path = str(PurePosixPath("dart_firmware/build/selected") / target / name)
            entries.append((archive_path, data))
            input_paths.add(path.resolve())
            artifacts[name] = {"archive_path": archive_path, "bytes": len(data), "sha256": _sha256(data)}
        release["targets"][target] = {"manifest": manifest, "artifacts": artifacts}

    for relative in _tracked_paths(root):
        source = _source_path(relative)
        if source is None:
            continue
        path = root.joinpath(*source.parts)
        data = _read_contained(path, root, source=True)
        entries.append((str(PurePosixPath("dart_firmware") / source), data))
        input_paths.add(path.resolve())
    if output in input_paths:
        raise ValueError("Output would overwrite a package input: " + str(output))
    entries.append(("release.json", json.dumps(release, ensure_ascii=False, indent=2).encode("utf-8")))

    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(prefix=output.name + ".", suffix=".tmp", dir=output.parent, delete=False) as stream:
            temporary = Path(stream.name)
        with ZipFile(temporary, "w", ZIP_DEFLATED, compresslevel=6) as archive:
            for name, data in sorted(entries):
                archive.writestr(name, data)
        archive_hash = _sha256(temporary.read_bytes())
        os.replace(temporary, output)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    return {"archive": str(output), "sha256": archive_hash, "targets": list(targets)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=Path("build/native"),
                        help="One build directory containing the selected target subdirectories")
    parser.add_argument("--targets", nargs="+", choices=sorted(TARGET_DEVICES), default=["f103", "h750"])
    parser.add_argument("--output", type=Path, default=Path("build/packages/飞镖程序与说明.zip"))
    args = parser.parse_args(argv)
    try:
        result = create_package(ROOT, args.build_dir, args.output, args.targets)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        print("Packaging failed: " + str(error), file=sys.stderr)
        return 1
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
