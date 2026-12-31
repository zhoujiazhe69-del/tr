#!/usr/bin/env python3
"""Check BSP, lift, gripper and remote control without STM32 hardware or the ARM toolchain."""
from pathlib import Path
import argparse
import os
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
boards = sorted(path.parent.name for path in (root / "boards").glob("*/board.cmake"))
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--board", choices=boards, default="h723")
args = parser.parse_args()
board = root / "boards" / args.board
fakes = root / "tests" / "fakes" / args.board
output = root / "build" / "host-tests" / args.board
output.mkdir(parents=True, exist_ok=True)
compiler = shutil.which(os.environ.get("CC", "cc"))
if not compiler:
    raise SystemExit("A host C compiler (cc or CC) is required")

cases = {
    "dji_cycle": ["tests/test_dji_cycle.c", "User/Device/Motor/dji_motor.c", "User/Alogorithm/pid.c"],
    "bsp_can": ["tests/test_bsp_can.c", "BSP/bsp_can.c"],
    "bsp_uart": [root / "tests/test_bsp_uart.c", board / "bsp/bsp_uart_port.c",
                 fakes / "uart_test_backend.c"],
}
for name, sources in cases.items():
    executable = output / name
    command = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-g",
               "-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
    for directory in [fakes, root / "tests", root / "BSP", "User/Device/Motor", "User/Alogorithm"]:
        command += ["-I", str(root / directory)]
    command += [str(root / source) for source in sources]
    subprocess.run(command + ["-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True)

lift_sources = ["User/test/arm_dm.c", "tests/test_attitude.c", "User/test/lift.c",
                "User/Device/Motor/dji_motor.c", "User/Alogorithm/pid.c"]
lift_variants = {
    "attitude_unconfigured": ["-DLIFT1_ID=0U", "-DLIFT2_ID=0U"],
    "attitude_default": [],
    "attitude": ["-DLIFT1_ID=1U", "-DLIFT2_ID=1U"],
    "attitude_id8": ["-DLIFT1_ID=3U", "-DLIFT2_ID=8U"],
}
for name, definitions in lift_variants.items():
    executable = output / name
    command = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-g",
               "-fsanitize=address,undefined", "-fno-omit-frame-pointer"] + definitions
    for directory in ["tests/fakes/remote", "BSP", "User/test", "User/Device/Motor", "User/Alogorithm"]:
        command += ["-I", str(root / directory)]
    command += [str(root / source) for source in lift_sources]
    subprocess.run(command + ["-lm", "-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True)

remote_sources = ["tests/test_remote.c", "User/test/remote.c", "User/test/arm_linkage.c",
                  "User/Device/Remote/remote_revice.c",
                  "User/Control/Chassis/chassis_control.c", "User/Lib/qmath.c",
                  "User/Device/Motor/dji_motor.c", "User/Alogorithm/pid.c"]
remote_variants = {
    "remote_unconfigured": [],
    "remote_scaled": ["-DLIFT2_LEVEL_2_ECD=5000", "-DLIFT2_LEVEL_3_ECD=9000"],
    "remote_can1": ["-DREMOTE_LF_ID=1U", "-DREMOTE_RF_ID=2U",
                    "-DREMOTE_RB_ID=4U", "-DREMOTE_LB_ID=3U"],
    "remote_high_ids": ["-DREMOTE_LF_ID=8U", "-DREMOTE_RF_ID=5U",
                        "-DREMOTE_RB_ID=6U", "-DREMOTE_LB_ID=7U"],
}
for name, definitions in remote_variants.items():
    executable = output / name
    command = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-g",
               "-fsanitize=address,undefined", "-fno-omit-frame-pointer"] + definitions
    for directory in ["tests/fakes/remote", "BSP", "User/test", "User/Device/Remote",
                      "User/Device/Motor", "User/Control/Chassis", "User/Alogorithm", "User/Lib"]:
        command += ["-I", str(root / directory)]
    command += [str(root / source) for source in remote_sources]
    subprocess.run(command + ["-lm", "-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True)

grip_sources = ["User/test/arm_dm.c", "tests/test_grip.c", "User/test/Arm_control.c",
                "User/Device/Motor/dji_motor.c", "User/Alogorithm/pid.c"]
grip_variants = {
    "grip_default": ["-DTEST_BALL_DEFAULTS"],
    "grip_unconfigured": ["-DSKY_ARM_DM_ID=0U", "-DSKY_ARM_M3508_ID=0U"],
    "ball_partial": ["-DTEST_BALL_INVALID", "-DBALL_GRIP_RAD=NAN"],
    "ball_configured": ["-DBALL_OPEN_RAD=0.0f", "-DBALL_GRIP_RAD=-0.35f"],
    "grip_configured": ["-include", str(root / "tests/grip_test_config.h"),
                        "-DSKY_ARM_M3508_ID=8U"],
    "grip_turn": ["-DSKY_ARM_M3508_ID=8U",
                  "-DSKY_ARM_DM_DIR=-1", "-DSKY_ARM_M3508_DIR=1"],
}
for name, definitions in grip_variants.items():
    executable = output / name
    command = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-g",
               "-fsanitize=address,undefined", "-fno-omit-frame-pointer"] + definitions
    for directory in ["tests/fakes/remote", "BSP", "User/test", "User/Device/Motor", "User/Alogorithm"]:
        command += ["-I", str(root / directory)]
    command += [str(root / source) for source in grip_sources]
    subprocess.run(command + ["-lm", "-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
