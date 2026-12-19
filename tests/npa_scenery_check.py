"""Trace absent npa_audit runway keys through enabled scenery without modifying it."""
import csv
import sys
from collections import Counter
from pathlib import Path


def surfaces(root, missing):
    packs = (root / "Custom Scenery/scenery_packs.ini").read_text(encoding="utf-8-sig")
    for line in packs.splitlines():
        if not line.startswith("SCENERY_PACK "):
            continue
        pack = line[13:].strip()
        if pack == "*GLOBAL_AIRPORTS*":
            pack = "Global Scenery/Global Airports"
        path = root / pack / "Earth nav data/apt.dat"
        if not path.is_file():
            continue
        airport = ""
        with path.open("rb") as source:
            for raw in source:
                if not raw.startswith((b"1 ", b"16 ", b"17 ", b"99", b"100 ", b"1302 icao_code ")):
                    continue
                fields = raw.decode("utf-8", "ignore").split()
                code = fields[0]
                if code in ("1", "16", "17", "99"):
                    airport = fields[4] if code == "1" and len(fields) >= 5 else ""
                elif airport and code == "1302" and len(fields) >= 3:
                    airport = fields[2]
                elif airport and code == "100" and len(fields) >= 21:
                    for index in (8, 17):
                        key = airport, fields[index]
                        if key in missing:
                            yield key, fields[2], pack


def main(root, coverage):
    with coverage.open(newline="", encoding="utf-8") as src:
        missing = {(r["airport"], r["runway"]) for r in csv.DictReader(src) if r["in_table"] == "0"}
    # Record the first exact match in pack order, including rows filtered
    # before airport priority and geometry checks in runways.py.
    matches = {}
    for key, surface, pack in surfaces(root, missing):
        matches.setdefault(key, (surface, pack))
    with coverage.with_name("missing_runways.csv").open("w", newline="", encoding="utf-8-sig") as dst:
        writer = csv.writer(dst)
        writer.writerow(["airport", "runway", "first_surface", "first_pack"])
        for key in sorted(missing):
            writer.writerow([*key, *matches.get(key, ("", ""))])
    print("missing", len(missing), "exact apt matches", len(matches), "unmatched", len(missing)-len(matches))
    print("first surface", Counter(value[0] for value in matches.values()))


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
