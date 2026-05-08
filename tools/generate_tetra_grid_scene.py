import argparse
from pathlib import Path


def point_index(i: int, j: int, k: int, nx: int, ny: int) -> int:
    return k * (nx + 1) * (ny + 1) + j * (nx + 1) + i


def generate_points(nx: int, ny: int, nz: int, spacing_x: float, spacing_y: float, spacing_z: float):
    return [
        (i * spacing_x, j * spacing_y, k * spacing_z)
        for k in range(nz + 1)
        for j in range(ny + 1)
        for i in range(nx + 1)
    ]


def generate_tetrahedra(nx: int, ny: int, nz: int):
    tetrahedra = []
    for k in range(nz):
        for j in range(ny):
            for i in range(nx):
                v000 = point_index(i, j, k, nx, ny)
                v100 = point_index(i + 1, j, k, nx, ny)
                v010 = point_index(i, j + 1, k, nx, ny)
                v110 = point_index(i + 1, j + 1, k, nx, ny)
                v001 = point_index(i, j, k + 1, nx, ny)
                v101 = point_index(i + 1, j, k + 1, nx, ny)
                v011 = point_index(i, j + 1, k + 1, nx, ny)
                v111 = point_index(i + 1, j + 1, k + 1, nx, ny)

                tetrahedra.extend(
                    [
                        (v000, v100, v110, v111),
                        (v000, v110, v010, v111),
                        (v000, v010, v011, v111),
                        (v000, v011, v001, v111),
                        (v000, v001, v101, v111),
                        (v000, v101, v100, v111),
                    ]
                )
    return tetrahedra


def fixed_face_indices(nx: int, ny: int, nz: int, fixed_face: str):
    if fixed_face == "x0":
        return [point_index(0, j, k, nx, ny) for k in range(nz + 1) for j in range(ny + 1)]
    if fixed_face == "x1":
        return [point_index(nx, j, k, nx, ny) for k in range(nz + 1) for j in range(ny + 1)]
    if fixed_face == "y0":
        return [point_index(i, 0, k, nx, ny) for k in range(nz + 1) for i in range(nx + 1)]
    if fixed_face == "y1":
        return [point_index(i, ny, k, nx, ny) for k in range(nz + 1) for i in range(nx + 1)]
    if fixed_face == "z0":
        return [point_index(i, j, 0, nx, ny) for j in range(ny + 1) for i in range(nx + 1)]
    if fixed_face == "z1":
        return [point_index(i, j, nz, nx, ny) for j in range(ny + 1) for i in range(nx + 1)]
    raise ValueError(f"Unsupported fixed face: {fixed_face}")


def format_flat_numbers(values):
    return "  ".join(" ".join(str(item) for item in value) for value in values)


def write_scene(
    output: Path,
    nx: int,
    ny: int,
    nz: int,
    spacing_x: float,
    spacing_y: float,
    spacing_z: float,
    total_mass: float,
    young_modulus: float,
    poisson_ratio: float,
    fixed_face: str,
):
    points = generate_points(nx, ny, nz, spacing_x, spacing_y, spacing_z)
    tetrahedra = generate_tetrahedra(nx, ny, nz)
    fixed_indices = fixed_face_indices(nx, ny, nz, fixed_face)

    output.write_text(
        f"""<?xml version="1.0" ?>
<Node name="root" gravity="0 -9.81 0" dt="0.01">
    <RequiredPlugin pluginName="Sofa.Component.AnimationLoop" />
    <RequiredPlugin pluginName="Sofa.Component.Constraint.Projective" />
    <RequiredPlugin pluginName="Sofa.Component.LinearSolver.Iterative" />
    <RequiredPlugin pluginName="Sofa.Component.Mass" />
    <RequiredPlugin pluginName="Sofa.Component.ODESolver.Backward" />
    <RequiredPlugin pluginName="Sofa.Component.SolidMechanics.FEM.Elastic" />
    <RequiredPlugin pluginName="Sofa.Component.StateContainer" />
    <RequiredPlugin pluginName="Sofa.Component.Topology.Container.Constant" />

    <DefaultAnimationLoop />
    <EulerImplicitSolver name="odeSolver" />
    <CGLinearSolver name="linearSolver" iterations="100" tolerance="1e-5" threshold="1e-5" />
    <MeshTopology name="topology" tetrahedra="{format_flat_numbers(tetrahedra)}" />
    <MechanicalObject name="state" template="Vec3" position="{format_flat_numbers(points)}" />
    <UniformMass name="mass" totalMass="{total_mass}" />
    <TetrahedronFEMForceField name="fem" youngModulus="{young_modulus}" poissonRatio="{poisson_ratio}" />
    <FixedProjectiveConstraint name="fixed" indices="{' '.join(str(index) for index in fixed_indices)}" />
</Node>
""",
        encoding="utf-8",
    )

    surface_triangles = 4 * (nx * ny + nx * nz + ny * nz)
    print(f"wrote={output}")
    print(f"points={len(points)}")
    print(f"tetrahedra={len(tetrahedra)}")
    print(f"expected_surface_triangles={surface_triangles}")
    print(f"spacing={spacing_x} {spacing_y} {spacing_z}")
    print(f"total_mass={total_mass}")
    print(f"young_modulus={young_modulus}")
    print(f"poisson_ratio={poisson_ratio}")
    print(f"fixed_face={fixed_face}")
    print(f"fixed_indices={' '.join(str(index) for index in fixed_indices)}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--nx", type=int, default=2)
    parser.add_argument("--ny", type=int, default=2)
    parser.add_argument("--nz", type=int, default=2)
    parser.add_argument("--spacing", type=float, default=0.5)
    parser.add_argument("--spacing-x", type=float)
    parser.add_argument("--spacing-y", type=float)
    parser.add_argument("--spacing-z", type=float)
    parser.add_argument("--total-mass", type=float, default=1.0)
    parser.add_argument("--young-modulus", type=float, default=1000.0)
    parser.add_argument("--poisson-ratio", type=float, default=0.3)
    parser.add_argument("--fixed-face", choices=("x0", "x1", "y0", "y1", "z0", "z1"), default="x0")
    parser.add_argument("--output", type=Path, default=Path("verify_sofa_tetra_grid.scn"))
    args = parser.parse_args()

    if args.nx <= 0 or args.ny <= 0 or args.nz <= 0:
        raise ValueError("Grid dimensions must be positive")
    spacing_x = args.spacing_x if args.spacing_x is not None else args.spacing
    spacing_y = args.spacing_y if args.spacing_y is not None else args.spacing
    spacing_z = args.spacing_z if args.spacing_z is not None else args.spacing
    if spacing_x <= 0 or spacing_y <= 0 or spacing_z <= 0:
        raise ValueError("Spacing values must be positive")
    if args.total_mass <= 0:
        raise ValueError("Total mass must be positive")
    if args.young_modulus <= 0:
        raise ValueError("Young modulus must be positive")
    if not 0 <= args.poisson_ratio < 0.5:
        raise ValueError("Poisson ratio must be in [0, 0.5)")
    write_scene(
        args.output,
        args.nx,
        args.ny,
        args.nz,
        spacing_x,
        spacing_y,
        spacing_z,
        args.total_mass,
        args.young_modulus,
        args.poisson_ratio,
        args.fixed_face,
    )


if __name__ == "__main__":
    main()
