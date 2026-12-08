# pytest: runs the protocol coverage check, so a DataType or payload class the
# installed codrone_edu has but docs/protocol.md or crates/cde-protocol lacks
# fails ci. skipped when codrone_edu isn't installed.

import sys
from pathlib import Path

import pytest

pytest.importorskip("codrone_edu")

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_protocol_coverage as cov  # noqa: E402


def test_every_data_type_and_class_is_covered():
    counts, problems = cov.check()
    assert problems == []
    assert counts["library DataTypes"] == counts["in ids.rs"]
    assert counts["in the packet table"] + counts["listed as unused"] == counts["library DataTypes"]


def test_doc_table_parser_reads_rows_and_unused_sections():
    text = "\n".join([
        "## Device IDs",
        "| `Drone` | 0x10 | not a packet row |",
        "## Packet table",
        "### System",
        "| `State` | 0x40 | 8 | x |",
        "## Data types unused by the library",
        "| `Echo` | 0x17 | - |",
        "### Classes unused by the library",
        "| `Vector` | 6 | x |",
        "## Enums",
        "| `Stop` | 0x01 | not a packet row |",
    ])
    packets, unused, unused_classes = cov.doc_tables(text)
    assert packets == {"State": 0x40}
    assert unused == {"Echo": 0x17}
    assert unused_classes == {"Vector"}
