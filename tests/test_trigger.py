"""Run trigger unit and BMS request-boundary tests without hardware."""
import os
from pathlib import Path
import re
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

    # Copy the live handlers verbatim into the fixture; the rest of bms.c
    # requires the target-specific ASF headers. Match file-scope definitions,
    # not prototypes; fail loudly if the source layout changes.
    bms_source = (SRC / "bms.c").read_text(encoding="utf-8")
    handlers = []
    for name in (
        "bms_trigger_active", "bms_force_fault", "bms_handle_idle",
        "bms_handle_vacuum_running", "bms_handle_charger_connected",
        "bms_handle_charger_unplugged",
    ):
        definitions = list(re.finditer(
            rf"^(?:static )?(?:void|bool) {name}\([^\n]*\)\n\{{\n.*?^\}}$",
            bms_source, re.MULTILINE | re.DOTALL,
        ))
        if len(definitions) != 1:
            raise RuntimeError(f"Expected one definition of {name}, got {len(definitions)}")
        match = definitions[0]
        line = bms_source.count("\n", 0, match.start()) + 1
        handlers.extend([f'#line {line} "V11_BMS/src/bms.c"', match.group()])
    temporary = Path(directory)
    (temporary / "bms_trigger_handlers.inc").write_text(
        "\n".join(handlers) + "\n", encoding="utf-8",
    )
    binary = temporary / "bms_trigger_mode_2"
    subprocess.run(
        [*cc, "-std=c99", "-Wall", "-Wextra", "-Werror",
         "-DTRIGGER_TOGGLE_MODE=2", "-I", str(SRC), "-I", directory,
         str(SRC / "trigger.c"), str(ROOT / "tests" / "check_bms_trigger.c"),
         "-o", str(binary)],
        check=True,
    )
    subprocess.run([str(binary)], check=True)
    print("BMS motor request (mode 2): PASS")
