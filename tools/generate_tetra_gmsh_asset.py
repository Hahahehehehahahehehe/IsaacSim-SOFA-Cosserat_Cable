"""Generate Gmsh 2.2 ASCII tetra meshes for SOFA MeshGmshLoader."""
import argparse
from pathlib import Path

from generate_tetra_grid_scene import generate_points, generate_tetrahedra


def write_msh(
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
        "$MeshFormat",
        "2.2 0 8",
        "$EndMeshFormat",
        "$Nodes",
        str(len(points)),
    ]
    lines.extend(f"{index} {x} {y} {z}" for index, (x, y, z) in enumerate(points, start=1))
    lines.extend(["$EndNodes", "$Elements", str(len(tetrahedra))])
    lines.extend(
        f"{element_id} 4 2 1 1 {a + 1} {b + 1} {c + 1} {d + 1}"
        for element_id, (a, b, c, d) in enumerate(tetrahedra, start=1)
    )
    lines.append("$EndElements")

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
    parser.add_argument("--output", type=Path, default=Path("generated_scenes/imported_tetra_mesh.msh"))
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
    write_msh(args.output, args.nx, args.ny, args.nz, spacing_x, spacing_y, spacing_z, translate)


if __name__ == "__main__":
    main()
