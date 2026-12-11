"""Compile and run the real trigger module without the MCU or a battery."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "V11_BMS" / "src"

with tempfile.TemporaryDirectory(prefix="dyson-trigger-") as directory:
    cc = shlex.split(os.environ.get("CC", "cc"))
    for mode in (0, 1, 2):
        binary = Path(directory) / f"trigger_mode_{mode}"
        subprocess.run(
            [*cc, "-std=c99", "-Wall", "-Wextra", "-Werror",
             f"-DTRIGGER_TOGGLE_MODE={mode}", "-I", str(SRC),
             str(SRC / "trigger.c"), str(ROOT / "tests" / "check_trigger.c"),
             "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)
        print(f"Trigger mode {mode}: PASS")
