#!/usr/bin/env python3
"""Report bounds and triangle count for an ASCII or binary STL file."""

import math
import struct
import sys
from pathlib import Path


def vertices(path: Path):
    size = path.stat().st_size
    with path.open("rb") as handle:
        header = handle.read(84)
        if len(header) >= 84:
            triangles = struct.unpack("<I", header[80:84])[0]
            if 84 + triangles * 50 == size:
                for _ in range(triangles):
                    record = handle.read(50)
                    values = struct.unpack("<12fH", record)
                    yield from ((values[3], values[4], values[5]),
                                (values[6], values[7], values[8]),
                                (values[9], values[10], values[11]))
                return
    with path.open("r", encoding="ascii", errors="ignore") as handle:
        for line in handle:
            fields = line.split()
            if len(fields) == 4 and fields[0] == "vertex":
                yield float(fields[1]), float(fields[2]), float(fields[3])


def main() -> int:
    for item in sys.argv[1:]:
        path = Path(item)
        mins = [math.inf, math.inf, math.inf]
        maxs = [-math.inf, -math.inf, -math.inf]
        count = 0
        for point in vertices(path):
            count += 1
            for axis in range(3):
                mins[axis] = min(mins[axis], point[axis])
                maxs[axis] = max(maxs[axis], point[axis])
        print(f"FILE={path}")
        print(f"TRIANGLES={count // 3}")
        print("BOUNDS=" + ",".join(f"{v:.6f}" for v in mins + maxs))
        print("SIZE=" + ",".join(f"{maxs[i]-mins[i]:.6f}" for i in range(3)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
