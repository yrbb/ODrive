"""Compare a feature-disabled build with the stable baseline using the same toolchain.

Each directory must contain autogen/, build/obj/ and hall_ab_build.sh generated
by Tup. This check does not flash hardware or rebuild either firmware image.
"""
import argparse
import json
from pathlib import Path
import re
import shlex
import struct
import subprocess


def executable_sections(path):
    """Read ELF32 code and resolve relocation symbol names (ignore debug data)."""
    data = path.read_bytes()
    assert data[:6] == b"\x7fELF\x01\x01", "Expected little-endian ELF32: " + str(path)
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", data)
    sections = [struct.unpack_from("<IIIIIIIIII", data, header[6] + i * header[11])
                for i in range(header[12])]

    def payload(section):
        return data[section[4]:section[4] + section[5]]

    names = payload(sections[header[13]])

    def string(table, offset):
        return table[offset:].split(b"\0", 1)[0].decode()

    result = {}
    for i, section in enumerate(sections):
        if section[1] != 1 or not section[2] & 4:  # SHT_PROGBITS, SHF_EXECINSTR
            continue
        relocations = []
        for rel in sections:
            if rel[1] != 9 or rel[7] != i:  # SHT_REL, sh_info = target section
                continue
            symbols = sections[rel[6]]
            symbol_names = payload(sections[symbols[6]])
            for offset in range(rel[4], rel[4] + rel[5], rel[9]):
                address, info = struct.unpack_from("<II", data, offset)
                symbol = struct.unpack_from("<IIIBBH", data, symbols[4] + (info >> 8) * symbols[9])
                name = string(symbol_names, symbol[0])
                if not name and 0 < symbol[5] < len(sections):
                    name = string(names, sections[symbol[5]][0])
                relocations.append((address, info & 255, name, symbol[1]))
        result[string(names, section[0])] = (payload(section), relocations)
    return result


def preprocessed_timer_source(directory):
    source = "Board/v3/Src/tim.c"
    command = next(line for line in (directory / "hall_ab_build.sh").read_text().splitlines()
                   if " -c " + source + " " in line)
    args = shlex.split(command[1:-1])
    args.remove("-c")
    index = args.index("-o")
    del args[index:index + 2]
    text = subprocess.check_output(args + ["-E", "-P"], cwd=directory, text=True)
    # Added conditional source blocks shift diagnostic line numbers, which can
    # change immediate widths and branch offsets without changing timer logic.
    text = re.sub(r'_Error_Handler\(("[^"\n]*"),\s*\d+\)', r'_Error_Handler(\1, LINE)', text)
    return re.sub(r"\s+", "", text)


def compare(baseline, legacy):
    for name in ("interfaces.hpp", "function_stubs.hpp", "endpoints.hpp", "type_info.hpp"):
        assert (baseline / "autogen" / name).read_bytes() == (legacy / "autogen" / name).read_bytes(), name
    objects = sorted(path.relative_to(baseline) for path in (baseline / "build/obj").glob("*.o"))
    assert objects, "No baseline object files"
    assert set(objects) == {path.relative_to(legacy) for path in (legacy / "build/obj").glob("*.o")}
    identical = 0
    timer_differences = []
    for path in objects:
        old, new = executable_sections(baseline / path), executable_sections(legacy / path)
        for name in old.keys() | new.keys():
            if old.get(name) == new.get(name):
                identical += 1
            elif path.name == "Board_v3_Src_timc.o":
                timer_differences.append(name)
            else:
                raise AssertionError("Executable code/relocations changed: " + str(path) + ": " + name)
    assert preprocessed_timer_source(baseline) == preprocessed_timer_source(legacy), "Timer logic changed"
    return {"passed": True, "objects": len(objects), "identical_code_sections": identical,
            "identical_generated_interface_files": 4,
            "timer_sections_with_diagnostic_line_changes": sorted(timer_differences),
            "timer_preprocessed_logic_identical": True}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("legacy", type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.baseline.resolve(), args.legacy.resolve()), indent=2))
