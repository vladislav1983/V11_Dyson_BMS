"""Compile the protocol and SoC routines from the firmware as host C tests."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

SRC = Path(__file__).resolve().parents[1] / "V11_BMS" / "src"


def read_source(name):
    return (SRC / name).read_text(encoding="utf-8")


def definition(source, name):
    """Select a definition (not a prototype) from the current source layout."""
    match = re.search(
        rf"(?m)^(?:static )?\w+\s+{name}\([^;\n]*\)\s*\n\{{.*?^\}}",
        source, re.DOTALL,
    )
    if not match:
        raise ValueError(f"Definition not found: {name}")
    return match.group()


def production_source():
    protocol = read_source("dsn_protocol.c")
    constants = []
    for name in ("FRAME_DELIM", "STUFF_ESCAPE", "STUFF_DELIM_REPLACE", "STUFF_ESCAPE_REPLACE"):
        match = re.search(rf"(?m)^#define\s+{name}\s+[^\n]+", protocol)
        if not match:
            raise ValueError(f"Constant not found: {name}")
        constants.append(match.group())
    errors = re.search(r"(?ms)^enum BMS_ERROR_CODE\s*\{.*?^\};", read_source("bms.h"))
    if not errors:
        raise ValueError("BMS error enum not found")
    return "\n".join((
        "#include <stdint.h>",
        *constants,
        errors.group(),
        "static enum BMS_ERROR_CODE bms_error;",
        "static struct { int32_t total_pack_capacity; int32_t current_charge_level; } eeprom_data;",
        definition(protocol, "frame_stuff"),
        definition(read_source("bms.c"), "bms_get_soc_x100"),
    ))


CHECKS = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void check_frame_stuff(void)
{
    uint8_t plain[] = {0x21, 0x23, 0xAA, 0xAA};
    const uint8_t expected_plain[] = {FRAME_DELIM, 0x21, 0x23, FRAME_DELIM};
    assert(frame_stuff(plain, 2, sizeof plain) == sizeof expected_plain);
    assert(memcmp(plain, expected_plain, sizeof plain) == 0);

    const uint8_t input[] = {0x21, FRAME_DELIM, STUFF_ESCAPE, 0xAA, 0xAA,
                             0xAA, 0xAA, 0xA5};
    uint8_t escaped[sizeof input];
    memcpy(escaped, input, sizeof input);
    const uint8_t expected_escaped[] = {
        FRAME_DELIM, 0x21, STUFF_ESCAPE, STUFF_DELIM_REPLACE,
        STUFF_ESCAPE, STUFF_ESCAPE_REPLACE, FRAME_DELIM, 0xA5,
    };
    assert(frame_stuff(escaped, 3, 7) == 7);
    assert(memcmp(escaped, expected_escaped, sizeof escaped) == 0);

    const uint8_t rejected[] = {1, 2, FRAME_DELIM, 0xA5, 0xA5, 0xA5};
    uint8_t short_output[sizeof rejected];
    memcpy(short_output, rejected, sizeof rejected);
    assert(frame_stuff(short_output, 3, 4) == 0); /* no room for delimiters */
    assert(frame_stuff(short_output, 3, 5) == 0); /* no room for an escape */
    assert(frame_stuff(short_output, 1, 6) == 0); /* below minimum input */
    assert(memcmp(short_output, rejected, sizeof rejected) == 0);
    puts("frame_stuff: PASS");
}

static void check_soc(void)
{
    bms_error = BMS_ERR_NONE;
    eeprom_data.total_pack_capacity = 2000000;
    eeprom_data.current_charge_level = 1000000;
    assert(bms_get_soc_x100() == 5000);
    eeprom_data.current_charge_level = 2100000;
    assert(bms_get_soc_x100() == 10000);
    eeprom_data.current_charge_level = 1000;
    assert(bms_get_soc_x100() == 100);
    eeprom_data.current_charge_level = -1000;
    assert(bms_get_soc_x100() == 100);
    eeprom_data.current_charge_level = 1000000;
    eeprom_data.total_pack_capacity = 0;
    assert(bms_get_soc_x100() == 100);
    eeprom_data.total_pack_capacity = 2000000;
    bms_error = BMS_ERR_PACK_DISCHARGED;
    assert(bms_get_soc_x100() == 0);
    bms_error = BMS_ERR_UNDERVOLTAGE;
    assert(bms_get_soc_x100() == 0);
    puts("state of charge: PASS");
}

int main(void)
{
    check_frame_stuff();
    check_soc();
    return 0;
}
"""


def main():
    cc = shlex.split(os.environ.get("CC", "cc"))
    with tempfile.TemporaryDirectory(prefix="dyson-host-tests-") as directory:
        source = Path(directory) / "host_regressions.c"
        binary = Path(directory) / "host_regressions"
        source.write_text(production_source() + CHECKS, encoding="utf-8")
        subprocess.run(
            [*cc, "-std=c99", "-Wall", "-Wextra", "-Werror", str(source), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
