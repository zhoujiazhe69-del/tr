"""Check board selection without connecting a programmer."""
from contextlib import redirect_stderr, redirect_stdout
import importlib.util
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location(
    "flash", Path(__file__).resolve().parents[1] / "tools" / "flash.py")
flash = importlib.util.module_from_spec(spec)
spec.loader.exec_module(flash)


class FlashSelectionTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name) / "project"
        for board in ("h723", "f407"):
            directory = self.root / "boards" / board
            directory.mkdir(parents=True)
            (directory / "board.cmake").touch()
            (directory / "openocd.cfg").touch()
        self.root_patch = patch.object(flash, "root", self.root)
        self.root_patch.start()
        self.addCleanup(self.root_patch.stop)

    def create_build(self, name, board="f407", build_type="Debug", source=None):
        directory = self.root / "build" / name
        directory.mkdir(parents=True)
        (directory / "Code.elf").touch()
        (directory / "CMakeCache.txt").write_text(
            f"BOARD:STRING={board}\n"
            f"CMAKE_BUILD_TYPE:STRING={build_type}\n"
            f"CMAKE_HOME_DIRECTORY:INTERNAL={source or self.root}\n",
            encoding="utf-8")
        return directory

    def test_cache_selects_board_and_firmware_for_both_configurations(self):
        for board in ("h723", "f407"):
            for build_type in ("Debug", "Release"):
                with self.subTest(board=board, build_type=build_type):
                    directory = self.create_build(f"output {board} {build_type}", board, build_type)
                    with patch.object(flash.subprocess, "run") as run, redirect_stdout(io.StringIO()):
                        flash.main(["--build-dir", str(directory)])
                    run.assert_called_once()
                    command = run.call_args.args[0]
                    self.assertEqual(command[:3], ["openocd", "-f",
                                                  str(self.root / "boards" / board / "openocd.cfg")])
                    self.assertIn(f'"{directory / "Code.elf"}"', command[-1])
                    self.assertEqual(run.call_args.kwargs, {"cwd": self.root, "check": True})

    def test_dry_run_does_not_access_hardware(self):
        directory = self.create_build("selected")
        output = io.StringIO()
        with patch.object(flash.subprocess, "run") as run, redirect_stdout(output):
            flash.main(["--build-dir", str(directory), "--dry-run"])
        run.assert_not_called()
        self.assertIn("Board: f407; configuration: Debug", output.getvalue())

    def test_invalid_build_metadata_never_runs_openocd(self):
        cases = [
            {"board": "unknown"},
            {"build_type": "Unknown"},
            {"source": self.root / "other-project"},
        ]
        for index, values in enumerate(cases):
            with self.subTest(values=values):
                directory = self.create_build(f"invalid-{index}", **values)
                with patch.object(flash.subprocess, "run") as run, redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        flash.main(["--build-dir", str(directory)])
                self.assertEqual(error.exception.code, 2)
                run.assert_not_called()

    def test_missing_firmware_never_runs_openocd(self):
        directory = self.create_build("missing-firmware")
        (directory / "Code.elf").unlink()
        with patch.object(flash.subprocess, "run") as run, redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                flash.main(["--build-dir", str(directory)])
        run.assert_not_called()

    def test_explicit_board_interface_is_preserved(self):
        directory = self.create_build("f407-release", "f407", "Release")
        with patch.object(flash.subprocess, "run") as run, redirect_stdout(io.StringIO()):
            flash.main(["--board", "f407", "--config", "Release"])
        self.assertIn(str(self.root / "boards/f407/openocd.cfg"), run.call_args.args[0])
        self.assertIn(str(directory / "Code.elf"), run.call_args.args[0][-1])

    def test_uart_builds_its_own_hex_before_programming(self):
        directory = self.create_build("f407-pump-test")
        firmware = directory / "serial-flash.hex"

        def run_command(command, **kwargs):
            if command[0] == "cmake":
                firmware.touch()

        with patch.object(flash.subprocess, "run", side_effect=run_command) as run, redirect_stdout(io.StringIO()):
            flash.main(["--build-dir", str(directory), "--serial-port", "/dev/ttyUSB0",
                        "--serial-reset", "ch340c"])

        build, program = [call.args[0] for call in run.call_args_list]
        self.assertEqual(build, ["cmake", "--build", str(directory), "--target", "serial-hex"])
        self.assertEqual(program, ["stm32flash", "-w", str(firmware), "-v",
                                   "-i", flash.CH340C_RESET_SEQUENCE, "/dev/ttyUSB0"])

    def test_uart_build_failure_never_opens_port_even_with_old_hex(self):
        directory = self.create_build("test-build")
        (directory / "serial-flash.hex").touch()
        error = flash.subprocess.CalledProcessError(1, ["cmake"])
        with patch.object(flash.subprocess, "run", side_effect=error) as run, redirect_stdout(io.StringIO()):
            with self.assertRaises(flash.subprocess.CalledProcessError):
                flash.main(["--build-dir", str(directory), "--serial-port", "/dev/ttyUSB0"])
        run.assert_called_once()

    def test_empty_uart_port_does_not_fall_back_to_swd(self):
        directory = self.create_build("regular")
        with patch.object(flash.subprocess, "run") as run, redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                flash.main(["--build-dir", str(directory), "--serial-port", ""])
        run.assert_not_called()

    def test_ai_builds_cannot_reach_either_programmer(self):
        directory = self.create_build("ai/f407-pump-test/check")
        for transport in ([], ["--serial-port", "/dev/ttyUSB0"]):
            with self.subTest(transport=transport):
                with patch.object(flash.subprocess, "run") as run, redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit):
                        flash.main(["--build-dir", str(directory), *transport])
                run.assert_not_called()

    def test_uart_preview_can_show_an_ai_build_without_running_commands(self):
        directory = self.create_build("ai/h723-debug/check", "h723")
        output = io.StringIO()
        with patch.object(flash.subprocess, "run") as run, redirect_stdout(output):
            flash.main(["--build-dir", str(directory), "--serial-port", "/dev/ttyUSB0", "--dry-run"])
        run.assert_not_called()
        self.assertIn(f"stm32flash -w {directory / 'serial-flash.hex'} -v /dev/ttyUSB0", output.getvalue())

    def test_show_target_reports_configured_mode_without_building(self):
        directory = self.create_build("f407-pump-test")
        (directory / "Code.elf").unlink()
        with (directory / "CMakeCache.txt").open("a", encoding="utf-8") as cache:
            cache.write("FIRMWARE_MODE:INTERNAL=气泵上电测试（PF0–PF3）\n")

        output = io.StringIO()
        with patch.object(flash.subprocess, "run") as run, redirect_stdout(output):
            flash.main(["--build-dir", str(directory), "--show-target"])
        run.assert_not_called()
        self.assertIn("F407｜气泵上电测试（PF0–PF3）｜Debug", output.getvalue())
        self.assertIn(str(directory / "serial-flash.hex"), output.getvalue())


if __name__ == "__main__":
    unittest.main()
