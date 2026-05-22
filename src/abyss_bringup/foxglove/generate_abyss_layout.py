#!/usr/bin/env python3
"""Generate the modern-layout backup from the import-safe layout shape."""

import json
from pathlib import Path

from generate_abyss_legacy_layout import layout


OUTPUT = Path(__file__).with_name("abyss_rov_debug.modern.layout.json")


def main():
    OUTPUT.write_text(json.dumps(layout, indent=2, ensure_ascii=False) + "\n")
    print(OUTPUT)


if __name__ == "__main__":
    main()
