#!/usr/bin/env python3
"""Inspect STEP/IGES geometry and export a Gazebo-compatible STL mesh."""

import sys
from pathlib import Path

import FreeCAD as App
import Import
import Mesh


def main() -> int:
    if len(sys.argv) != 3:
        print("usage: freecadcmd inspect_convert_pipe.py INPUT OUTPUT_STL")
        return 2

    source = Path(sys.argv[1]).resolve()
    target = Path(sys.argv[2]).resolve()
    target.parent.mkdir(parents=True, exist_ok=True)

    doc = App.newDocument("pipe_import")
    Import.insert(str(source), doc.Name)
    doc.recompute()

    shape_objects = [obj for obj in doc.Objects if hasattr(obj, "Shape") and not obj.Shape.isNull()]
    if not shape_objects:
        raise RuntimeError(f"No valid shape objects found in {source}")

    xmin = min(obj.Shape.BoundBox.XMin for obj in shape_objects)
    ymin = min(obj.Shape.BoundBox.YMin for obj in shape_objects)
    zmin = min(obj.Shape.BoundBox.ZMin for obj in shape_objects)
    xmax = max(obj.Shape.BoundBox.XMax for obj in shape_objects)
    ymax = max(obj.Shape.BoundBox.YMax for obj in shape_objects)
    zmax = max(obj.Shape.BoundBox.ZMax for obj in shape_objects)

    Mesh.export(shape_objects, str(target))
    print(f"SOURCE={source}")
    print(f"OBJECTS={len(shape_objects)}")
    print(f"BOUNDS_MM={xmin:.6f},{ymin:.6f},{zmin:.6f},{xmax:.6f},{ymax:.6f},{zmax:.6f}")
    print(f"SIZE_MM={xmax-xmin:.6f},{ymax-ymin:.6f},{zmax-zmin:.6f}")
    print(f"OUTPUT={target}")
    App.closeDocument(doc.Name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
