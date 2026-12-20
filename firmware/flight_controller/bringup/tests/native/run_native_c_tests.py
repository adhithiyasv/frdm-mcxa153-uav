import os
import shlex
import shutil
import subprocess
import tempfile
from pathlib import Path


BRINGUP = Path(__file__).resolve().parents[2]
SOURCES = (
    "actuator_hal_hil.c",
    "failsafe.c",
    "flight_controller.c",
    "hil_protocol.c",
    "imu_processing.c",
    "motor_mixer.c",
    "pilot_mapper.c",
    "pid.c",
    "protocol.c",
    "self_test.c",
    "sensor_hal_hil.c",
)


def compiler_command():
    configured = os.environ.get("CC")
    if configured:
        command = shlex.split(configured)
        if command and shutil.which(command[0]):
            return command
        raise RuntimeError(f"Configured C compiler not found: {configured}")

    for candidate in ("gcc", "clang", "cc"):
        compiler = shutil.which(candidate)
        if compiler:
            return [compiler]
    raise RuntimeError("A C compiler (gcc, clang, or cc) is required.")


def main():
    command = compiler_command()
    harness = Path(__file__).with_name("harness_main.c")
    with tempfile.TemporaryDirectory(prefix="firmware-native-tests-") as temp_dir:
        executable = Path(temp_dir) / "firmware-self-tests"
        compile_command = command + [
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-pedantic",
            "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer",
            "-DFC_MODE_HIL=1",
            f"-I{BRINGUP}",
            str(harness),
            *(str(BRINGUP / source) for source in SOURCES),
            "-lm",
            "-o",
            str(executable),
        ]
        subprocess.run(compile_command, check=True, cwd=BRINGUP)
        subprocess.run([str(executable)], check=True, cwd=BRINGUP)


if __name__ == "__main__":
    main()
