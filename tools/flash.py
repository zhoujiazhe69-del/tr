#!/usr/bin/env python3
"""Program the firmware from a CMake build directory over SWD or UART."""
from pathlib import Path
import argparse
import shlex
import subprocess

root = Path(__file__).resolve().parents[1]
CH340C_RESET_SEQUENCE = "rts,dtr,-dtr,,,,,,,,:-rts,dtr,-dtr"


def flash_uart(args, parser, build_dir, board, build_type):
    firmware = build_dir / "serial-flash.hex"
    build = ["cmake", "--build", str(build_dir), "--target", "serial-hex"]
    command = ["stm32flash", "-w", str(firmware), "-v"]
    if args.serial_reset == "ch340c":
        command.extend(["-i", CH340C_RESET_SEQUENCE])
    command.append(args.serial_port)

    print(f"Board: {board}; configuration: {build_type}; firmware: {firmware}", flush=True)
    print(shlex.join(build), flush=True)
    print(shlex.join(command), flush=True)
    if args.dry_run:
        return

    subprocess.run(build, cwd=root, check=True)
    if not firmware.is_file():
        parser.error(f"Firmware not found after building: {firmware}")
    subprocess.run(command, cwd=root, check=True)


def main(argv=None):
    boards = sorted(path.parent.name for path in (root / "boards").glob("*/board.cmake"))
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--board", choices=boards, help="Target board (default: h723)")
    selection.add_argument("--build-dir", type=Path,
                           help="Read the board and configuration from this CMake build directory")
    parser.add_argument("--config", choices=["Debug", "Release"],
                        help="Build configuration for --board (default: Debug)")
    parser.add_argument("--serial-port", help="Use stm32flash over this UART instead of OpenOCD; requires --build-dir")
    parser.add_argument("--serial-reset", choices=["manual", "ch340c"], help="UART bootloader entry and exit (default: manual)")
    parser.add_argument("--dry-run", action="store_true", help="Print the commands without building or accessing hardware")
    parser.add_argument("--show-target", action="store_true", help="Show the configured firmware without building; requires --build-dir")
    args = parser.parse_args(argv)
    if args.show_target and args.build_dir is None:
        parser.error("--show-target requires --build-dir")
    if args.serial_port is not None:
        if not args.serial_port.strip():
            parser.error("--serial-port requires a device path")
        if args.build_dir is None:
            parser.error("--serial-port requires --build-dir")
    elif args.serial_reset:
        parser.error("--serial-reset requires --serial-port")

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

        if args.show_target:
            print(f"{board.upper()}｜{cache.get('FIRMWARE_MODE', '用途未记录')}｜{build_type}")
            print(f"构建目录  {build_dir}")
            print(f"串口 HEX  {build_dir / 'serial-flash.hex'}")
            print(f"SWD ELF   {build_dir / 'Code.elf'}")
            return

    if build_dir.is_relative_to((root / "build" / "ai").resolve()) and not args.dry_run:
        parser.error("AI validation builds are preview-only. Rebuild the chosen preset for board programming.")

    if args.build_dir is not None and cache.get("FIRMWARE_MODE"):
        print(f"固件用途  {cache['FIRMWARE_MODE']}", flush=True)

    if args.serial_port:
        flash_uart(args, parser, build_dir, board, build_type)
        return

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
    try:
        main()
    except FileNotFoundError as error:
        raise SystemExit(f"Command not found: {error.filename}") from None
    except subprocess.CalledProcessError as error:
        raise SystemExit(error.returncode) from None
