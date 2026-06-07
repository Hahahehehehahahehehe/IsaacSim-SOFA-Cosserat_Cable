"""Generate legacy VTK UNSTRUCTURED_GRID tetra meshes for SOFA MeshVTKLoader."""
import argparse
from pathlib import Path

from generate_tetra_grid_scene import generate_points, generate_tetrahedra


def write_vtk(
    output: Path,
    nx: int,
    ny: int,
    nz: int,
    spacing_x: float,
    spacing_y: float,
    spacing_z: float,
    translate: tuple[float, float, float] = (0.0, 0.0, 0.0),
):
    output.parent.mkdir(parents=True, exist_ok=True)
    points = generate_points(nx, ny, nz, spacing_x, spacing_y, spacing_z)
    if translate != (0.0, 0.0, 0.0):
        tx, ty, tz = translate
        points = [(x + tx, y + ty, z + tz) for x, y, z in points]
    tetrahedra = generate_tetrahedra(nx, ny, nz)

    lines = [
        "# vtk DataFile Version 2.0",
        "Generated tetra mesh for SOFA bridge verification",
        "ASCII",
        "DATASET UNSTRUCTURED_GRID",
        f"POINTS {len(points)} float",
    ]
    lines.extend(f"{x} {y} {z}" for x, y, z in points)
    lines.append(f"CELLS {len(tetrahedra)} {len(tetrahedra) * 5}")
    lines.extend(f"4 {a} {b} {c} {d}" for a, b, c, d in tetrahedra)
    lines.append(f"CELL_TYPES {len(tetrahedra)}")
    lines.extend("10" for _ in tetrahedra)

    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text("\n".join(lines) + "\n", encoding="utf-8")

    surface_triangles = 4 * (nx * ny + nx * nz + ny * nz)
    print(f"wrote={output}")
    print(f"points={len(points)}")
    print(f"tetrahedra={len(tetrahedra)}")
    print(f"expected_surface_triangles={surface_triangles}")
    print(f"spacing={spacing_x} {spacing_y} {spacing_z}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--nx", type=int, default=4)
    parser.add_argument("--ny", type=int, default=2)
    parser.add_argument("--nz", type=int, default=2)
    parser.add_argument("--spacing", type=float, default=0.25)
    parser.add_argument("--spacing-x", type=float)
    parser.add_argument("--spacing-y", type=float)
    parser.add_argument("--spacing-z", type=float)
    parser.add_argument("--output", type=Path, default=Path("generated_scenes/imported_tetra_mesh.vtk"))
    parser.add_argument(
        "--translate",
        type=float,
        nargs=3,
        metavar=("TX", "TY", "TZ"),
        default=None,
        help="Add (tx,ty,tz) to every node after grid generation (meters).",
    )
    args = parser.parse_args()

    if args.nx <= 0 or args.ny <= 0 or args.nz <= 0:
        raise ValueError("Grid dimensions must be positive")
    spacing_x = args.spacing_x if args.spacing_x is not None else args.spacing
    spacing_y = args.spacing_y if args.spacing_y is not None else args.spacing
    spacing_z = args.spacing_z if args.spacing_z is not None else args.spacing
    if spacing_x <= 0 or spacing_y <= 0 or spacing_z <= 0:
        raise ValueError("Spacing values must be positive")

    translate = tuple(args.translate) if args.translate is not None else (0.0, 0.0, 0.0)
    write_vtk(args.output, args.nx, args.ny, args.nz, spacing_x, spacing_y, spacing_z, translate)


if __name__ == "__main__":
    main()
