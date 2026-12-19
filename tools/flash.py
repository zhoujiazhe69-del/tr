#!/usr/bin/env python3
"""Download a built firmware using the selected board's OpenOCD configuration."""
from pathlib import Path
import argparse
import shlex
import subprocess

root = Path(__file__).resolve().parents[1]


def main(argv=None):
    boards = sorted(path.parent.name for path in (root / "boards").glob("*/board.cmake"))
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--board", choices=boards, help="Target board (default: h723)")
    selection.add_argument("--build-dir", type=Path,
                           help="Read the board and configuration from this CMake build directory")
    parser.add_argument("--config", choices=["Debug", "Release"],
                        help="Build configuration for --board (default: Debug)")
    parser.add_argument("--dry-run", action="store_true", help="Print the command without accessing hardware")
    args = parser.parse_args(argv)

    if args.build_dir is None:
        board = args.board or "h723"
        build_type = args.config or "Debug"
        preset = f"{board}-{build_type.lower()}"
        build_dir = root / "build" / preset
        build_hint = f"cmake --preset {preset} && cmake --build --preset {preset}"
    else:
        if args.config is not None:
            parser.error("--config cannot be combined with --build-dir; the CMake cache selects it")
        build_dir = (root / args.build_dir).resolve()
        cache_path = build_dir / "CMakeCache.txt"
        try:
            lines = cache_path.read_text(encoding="utf-8").splitlines()
        except (OSError, UnicodeError) as error:
            parser.error(f"Cannot read {cache_path}: {error}")

        cache = {}
        for line in lines:
            if not line or line.startswith(("#", "//")) or "=" not in line:
                continue
            key, value = line.split("=", 1)
            cache[key.split(":", 1)[0]] = value

        source_dir = cache.get("CMAKE_HOME_DIRECTORY")
        if source_dir is None or Path(source_dir).resolve() != root.resolve():
            parser.error(f"Build directory does not belong to this project: {build_dir}")
        board = cache.get("BOARD")
        build_type = cache.get("CMAKE_BUILD_TYPE")
        if board not in boards:
            parser.error(f"Unsupported BOARD in {cache_path}: {board!r}")
        if build_type not in ("Debug", "Release"):
            parser.error(f"Unsupported CMAKE_BUILD_TYPE in {cache_path}: {build_type!r}")
        build_hint = shlex.join(["cmake", "--build", str(build_dir)])

    firmware = build_dir / "Code.elf"
    config = root / "boards" / board / "openocd.cfg"
    if not firmware.is_file():
        parser.error(f"Firmware not found: {firmware}. Build first: {build_hint}")
    if not config.is_file():
        parser.error(f"No download configuration: {config}")

    # Quote the filename for OpenOCD's Tcl interpreter; subprocess never invokes a shell.
    filename = '"' + ''.join('\\' + char if char in '\\"$[]' else char
                             for char in firmware.as_posix()) + '"'
    command = ["openocd", "-f", str(config), "-c", f"program {filename} verify reset exit"]
    print(f"Board: {board}; configuration: {build_type}; firmware: {firmware}", flush=True)
    print(shlex.join(command), flush=True)
    if not args.dry_run:
        subprocess.run(command, cwd=root, check=True)


if __name__ == "__main__":
    main()
