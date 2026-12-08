#!/usr/bin/env python3
# protocol coverage check: introspects the installed codrone_edu protocol.py
# (the DataType enum and every class with getSize/toArray) and checks that
# each one is covered by docs/protocol.md and by crates/cde-protocol, or is
# listed in docs/protocol.md as unused by the library. python 3.9+.
#
#   .venv/bin/python tools/fixtures/check_protocol_coverage.py
#
# exit code 0 when everything is covered, 1 otherwise.

import importlib
import inspect
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
DOC = REPO / "docs" / "protocol.md"
CRATE = REPO / "crates" / "cde-protocol" / "src"

# library classes that live under another name in the rust crate
CLASS_IN_RUST = {
    "Header": "Frame",  # frame.rs, the 4 header bytes
    "MonitorType": "Monitor",  # the Monitor payload is one struct on our side
    "Monitor0": "Monitor",
    "Monitor4": "Monitor",
    "Monitor8": "Monitor",
    "CpuID": "CpuId",
    "PairingCDEP": "PairingCdep",
}

# abstract base, not a payload
SKIP_CLASSES = {"ISerializable"}


def loose(name):
    """None_ / LED_rainbow / LedRainbow all compare equal"""
    return name.replace("_", "").lower()


# ---------------------------------------------------------------- library


def library():
    protocol = importlib.import_module("codrone_edu.protocol")
    storage = importlib.import_module("codrone_edu.storage")
    drone_src = inspect.getsource(importlib.import_module("codrone_edu.drone"))
    return protocol, storage, drone_src


def payload_classes(protocol):
    out = []
    for name, cls in inspect.getmembers(protocol, inspect.isclass):
        if cls.__module__ != protocol.__name__ or name in SKIP_CLASSES:
            continue
        if any(hasattr(cls, m) for m in ("getSize", "toArray", "to_array")):
            out.append(name)
    return sorted(out)


def used_data_types(protocol, storage, drone_src):
    """data types drone.py names, or that the library has a parser for"""
    names = {m.name for m in protocol.DataType}
    used = set(re.findall(r"DataType\.(\w+)", drone_src)) & names
    used.discard("None_")  # only the "nothing received" sentinel in check()
    parsed = {k.name for k, v in storage.Parser().d.items() if v is not None}
    return used | parsed


def used_classes(drone_src, classes):
    return {c for c in classes if re.search(r"\b{}\b".format(re.escape(c)), drone_src)}


# ---------------------------------------------------------------- our side


ROW = re.compile(r"^\|\s*`(\w+)`\s*\|\s*(0x[0-9A-Fa-f]{2})\s*\|")
CLASS_ROW = re.compile(r"^\|\s*`(\w+)`\s*\|\s*(\d+|-|var)\s*\|")


def doc_tables(text):
    """(packet rows, unused data type rows, unused class rows) from the doc.
    packet rows come from the '## Packet table' section, unused rows from a
    section whose heading says 'unused' ('class' in it for classes)"""
    packets, unused, unused_classes = {}, {}, set()
    section, heading = "", ""
    for line in text.splitlines():
        if line.startswith("## "):
            section = heading = line.lower()
            continue
        if line.startswith("#"):
            heading = line.lower()
            continue
        in_unused = "unused" in heading
        if in_unused and "class" in heading:
            crow = CLASS_ROW.match(line)
            if crow:
                unused_classes.add(crow.group(1))
            continue
        row = ROW.match(line)
        if not row:
            continue
        name, value = row.group(1), int(row.group(2), 16)
        if in_unused:
            unused[name] = value
        elif "packet table" in section:
            packets[name] = value
    return packets, unused, unused_classes


def rust_data_types():
    """{name: value} from the DataType wire_enum in ids.rs"""
    text = (CRATE / "ids.rs").read_text(encoding="utf-8")
    block = text[text.index("DataType: u8 {"):]
    block = block[:block.index("}")]
    return {m.group(1): int(m.group(2), 16) for m in re.finditer(r"(\w+)\s*=\s*0x([0-9A-Fa-f]+)", block)}


def rust_layouts():
    """{rust DataType name: [variant, ...]} from the packets! table"""
    text = (CRATE / "packet.rs").read_text(encoding="utf-8")
    out = {}
    for m in re.finditer(r"^\s*(\w+)\((\w+)\)\s*=\s*(\w+),", text, re.MULTILINE):
        out.setdefault(m.group(3), []).append(m.group(1))
    return out


def rust_types():
    names = set()
    for path in CRATE.glob("*.rs"):
        text = path.read_text(encoding="utf-8")
        names |= set(re.findall(r"^\s{4}(\w+) \{", text, re.MULTILINE))  # wire_struct! bodies
        names |= set(re.findall(r"pub (?:struct|enum) (\w+)", text))
    return names


# ---------------------------------------------------------------- the check


def check():
    protocol, storage, drone_src = library()
    lib_types = {m.name: m.value for m in protocol.DataType}
    classes = payload_classes(protocol)
    used = used_data_types(protocol, storage, drone_src)
    doc_packets, doc_unused, doc_unused_classes = doc_tables(DOC.read_text(encoding="utf-8"))
    ids = {loose(k): v for k, v in rust_data_types().items()}
    layouts = {loose(k): v for k, v in rust_layouts().items()}
    types = rust_types()
    problems = []

    for name, value in lib_types.items():
        if ids.get(loose(name)) != value:
            problems.append("DataType {} (0x{:02X}) missing from ids.rs".format(name, value))
        documented = doc_packets.get(name, doc_unused.get(name))
        if documented is None:
            problems.append("DataType {} not in docs/protocol.md".format(name))
        elif documented != value:
            problems.append("DataType {} documented as 0x{:02X}, library has 0x{:02X}".format(
                name, documented, value))
        if name in doc_packets and loose(name) not in layouts:
            problems.append("DataType {} is in the packet table but has no rust layout".format(name))
        if name in used and name not in doc_packets:
            problems.append("DataType {} is used by the library but not in the packet table".format(name))
        if name in doc_unused and name in used:
            problems.append("DataType {} is listed as unused but the library uses it".format(name))

    lib_used_classes = used_classes(drone_src, classes)
    for cls in classes:
        in_doc = "`{}`".format(cls) in DOC.read_text(encoding="utf-8")
        in_rust = CLASS_IN_RUST.get(cls, cls) in types
        if cls in doc_unused_classes:
            if cls in lib_used_classes:
                problems.append("class {} is listed as unused but drone.py uses it".format(cls))
            continue
        if not in_doc:
            problems.append("class {} not mentioned in docs/protocol.md".format(cls))
        if not in_rust:
            problems.append("class {} has no rust type".format(cls))

    counts = {
        "library DataTypes": len(lib_types),
        "used by the library (drone.py or a parser)": len(used),
        "in the packet table": len(doc_packets),
        "listed as unused": len(doc_unused),
        "in ids.rs": sum(1 for n in lib_types if loose(n) in ids),
        "with a typed rust layout": sum(1 for n in lib_types if loose(n) in layouts),
        "rust layouts (Packet variants)": sum(len(v) for v in layouts.values()),
        "library payload classes": len(classes),
        "classes with a rust type": sum(1 for c in classes if CLASS_IN_RUST.get(c, c) in types),
        "classes listed as unused": len(doc_unused_classes),
    }
    return counts, problems


def main():
    counts, problems = check()
    for label, n in counts.items():
        print("{:45s} {}".format(label, n))
    for p in problems:
        print("MISSING:", p)
    print("ok" if not problems else "{} problem(s)".format(len(problems)))
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
