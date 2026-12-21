"""Compare portable replay to the guarded external snapshot on synthetic input."""

import csv
import math
from pathlib import Path
import subprocess
import sys

binary, road, frames, expected = map(Path, sys.argv[1:])
result = subprocess.run([str(binary), "--replay", str(road), str(frames)],
                        check=True, stdout=subprocess.PIPE, timeout=15)
actual = list(csv.reader(result.stdout.decode("utf-8").splitlines()))
reference = list(csv.reader(expected.read_text(encoding="utf-8").splitlines()))
if len(reference) != 11 or len(actual) != len(reference) or actual[0] != reference[0]:
    raise SystemExit("replay dimensions or headers changed")
for number, (row, target) in enumerate(zip(actual[1:], reference[1:]), start=1):
    if len(row) != len(target) or len(row) != len(reference[0]):
        raise SystemExit(f"frame {number} has the wrong width")
    for name, value, want in zip(reference[0], row, target):
        if not want and not value:
            continue
        if not math.isclose(float(value), float(want), abs_tol=1e-6, rel_tol=0):
            raise SystemExit(f"frame {number}, field {name} returned {value}, expected {want}")
print("All ten output rows match the archived branch replay within 1e-6.")
