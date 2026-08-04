#!/usr/bin/env python3
from pathlib import Path
import re
import sys

import matplotlib.pyplot as plt

if len(sys.argv) != 3:
    raise SystemExit(
        "Usage: plot_pixel_jacobian_sweep.py INPUT_LOG OUTPUT_PNG"
    )

input_path = Path(sys.argv[1])
output_path = Path(sys.argv[2])

pattern = re.compile(
    r"SWEEP camera=(\S+) h=([0-9.eE+-]+).*?"
    r"projection_scaled=([0-9.eE+-]+).*?"
    r"overall_scaled=([0-9.eE+-]+)"
)

series = {}

for line in input_path.read_text(
        encoding="utf-8", errors="replace").splitlines():
    match = pattern.search(line)
    if not match:
        continue

    camera = match.group(1)
    h = float(match.group(2))
    projection = float(match.group(3))
    overall = float(match.group(4))
    series.setdefault(camera, []).append((h, projection, overall))

if not series:
    raise SystemExit("No SWEEP rows were found in the input log")

for camera, rows in sorted(series.items()):
    rows.sort(reverse=True)
    x = [row[0] for row in rows]
    projection = [row[1] for row in rows]
    overall = [row[2] for row in rows]

    plt.loglog(
        x, projection,
        marker="o",
        label=f"{camera}: projection 2x2")
    plt.loglog(
        x, overall,
        marker="x",
        label=f"{camera}: full 2x18")

plt.xlabel("central-difference step h")
plt.ylabel("maximum scaled error")
plt.title("Pose-only pixel Jacobian step-size sweep")
plt.grid(True, which="both")
plt.legend()
plt.tight_layout()

output_path.parent.mkdir(parents=True, exist_ok=True)
plt.savefig(output_path, dpi=180)
print(output_path)
