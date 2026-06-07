import argparse
import contextlib
import io
import json
import mmap
import os
import statistics
import struct
import subprocess
import sys
import time
from pathlib import Path

from generate_tetra_grid_scene import write_scene
from generate_tetra_gmsh_asset import write_msh
from generate_tetra_vtk_asset import write_vtk


_ROOT_FALLBACK = Path(__file__).resolve().parent.parent
ROOT = Path(os.environ.get("PROJECT_ISSAC_ROOT", str(_ROOT_FALLBACK))).expanduser().resolve()
SERVER = ROOT / "tools" / "sofa_bridge_server.py"
METRIC_KEYS = (
    "load_ms",
    "positions_json_server_ms",
    "positions_json_total_ms",
    "positions_mmap_server_ms",
    "positions_mmap_total_ms",
    "triangles_ms",
    "step_ms_avg",
    "total_step_ipc_ms_avg",
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sizes", nargs="+", type=int, default=[2, 3, 4])
    parser.add_argument("--steps", type=int, default=5)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--spacing", type=float, default=0.5)
    parser.add_argument("--include-imported", action="store_true")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "generated_scenes")
    args = parser.parse_args()
    if args.repeat <= 0:
        raise ValueError("repeat must be positive")

    args.output_dir.mkdir(parents=True, exist_ok=True)

    cases = make_benchmark_cases(args)
    if args.repeat > 1:
        print_summary_header()
        for case in cases:
            results = [benchmark_scene(case["scene_path"], case["tetrahedra"], args.steps) for _ in range(args.repeat)]
            print_summary_row(case, results, args.repeat)
        return

    print(
        "asset,source,size,points,tetrahedra,surface_triangles,load_ms,"
        "positions_json_server_ms,positions_json_total_ms,"
        "positions_mmap_server_ms,positions_mmap_total_ms,"
        "triangles_ms,step_ms_avg,total_step_ipc_ms_avg"
    )
    for case in cases:
        result = benchmark_scene(case["scene_path"], case["tetrahedra"], args.steps)
        print_single_row(case, result)


def print_single_row(case: dict, result: dict):
    print(
        f"{case['asset']},{case['source']},{case['size_label']},"
        f"{result['points']},{result['tetrahedra']},{result['surface_triangles']},"
        f"{result['load_ms']:.3f},{result['positions_json_server_ms']:.3f},"
        f"{result['positions_json_total_ms']:.3f},"
        f"{result['positions_mmap_server_ms']:.3f},{result['positions_mmap_total_ms']:.3f},"
        f"{result['triangles_ms']:.3f},{result['step_ms_avg']:.3f},"
        f"{result['total_step_ipc_ms_avg']:.3f}"
    )


def print_summary_header():
    metric_columns = []
    for key in METRIC_KEYS:
        metric_columns.extend((f"{key}_mean", f"{key}_std"))
    print(
        "asset,source,size,repeat,points,tetrahedra,surface_triangles,"
        + ",".join(metric_columns)
    )


def print_summary_row(case: dict, results: list[dict], repeat: int):
    first = results[0]
    values = []
    for key in METRIC_KEYS:
        samples = [result[key] for result in results]
        values.append(f"{statistics.mean(samples):.3f}")
        values.append(f"{statistics.pstdev(samples):.3f}")
    print(
        f"{case['asset']},{case['source']},{case['size_label']},{repeat},"
        f"{first['points']},{first['tetrahedra']},{first['surface_triangles']},"
        + ",".join(values)
    )


def make_benchmark_cases(args):
    cases = []
    for size in args.sizes:
        scene_path = args.output_dir / f"benchmark_tetra_grid_{size}.scn"
        with contextlib.redirect_stdout(io.StringIO()):
            write_scene(
                scene_path,
                size,
                size,
                size,
                args.spacing,
                args.spacing,
                args.spacing,
                1.0,
                1000.0,
                0.3,
                "x0",
            )
        cases.append(
            {
                "asset": f"generated_grid_{size}",
                "source": "inline_scn",
                "size_label": f"{size}x{size}x{size}",
                "scene_path": scene_path,
                "tetrahedra": 6 * size**3,
            }
        )
    if args.include_imported:
        cases.extend(make_imported_tetra_mesh_cases(args.output_dir))
    return cases


def make_imported_tetra_mesh_cases(output_dir: Path):
    nx, ny, nz = 4, 2, 2
    spacing_x, spacing_y, spacing_z = 0.25, 0.2, 0.2
    vtk_path = output_dir / "benchmark_imported_tetra_mesh.vtk"
    gmsh_path = output_dir / "benchmark_imported_tetra_mesh.msh"
    vtk_scene_path = output_dir / "benchmark_imported_tetra_mesh_vtk.scn"
    gmsh_scene_path = output_dir / "benchmark_imported_tetra_mesh_gmsh.scn"

    with contextlib.redirect_stdout(io.StringIO()):
        write_vtk(vtk_path, nx, ny, nz, spacing_x, spacing_y, spacing_z)
        write_msh(gmsh_path, nx, ny, nz, spacing_x, spacing_y, spacing_z)
    write_imported_scene(vtk_scene_path, "MeshVTKLoader", vtk_path)
    write_imported_scene(gmsh_scene_path, "MeshGmshLoader", gmsh_path)

    tetrahedra = 6 * nx * ny * nz
    return [
        {
            "asset": "imported_tetra_mesh_vtk",
            "source": "vtk_loader",
            "size_label": f"{nx}x{ny}x{nz}",
            "scene_path": vtk_scene_path,
            "tetrahedra": tetrahedra,
        },
        {
            "asset": "imported_tetra_mesh_gmsh",
            "source": "gmsh_loader",
            "size_label": f"{nx}x{ny}x{nz}",
            "scene_path": gmsh_scene_path,
            "tetrahedra": tetrahedra,
        },
    ]


def write_imported_scene(output: Path, loader_type: str, mesh_path: Path):
    output.write_text(
        f"""<?xml version="1.0" ?>
<Node name="root" gravity="0 -9.81 0" dt="0.01">
    <RequiredPlugin pluginName="Sofa.Component.AnimationLoop" />
    <RequiredPlugin pluginName="Sofa.Component.Constraint.Projective" />
    <RequiredPlugin pluginName="Sofa.Component.IO.Mesh" />
    <RequiredPlugin pluginName="Sofa.Component.LinearSolver.Iterative" />
    <RequiredPlugin pluginName="Sofa.Component.Mass" />
    <RequiredPlugin pluginName="Sofa.Component.ODESolver.Backward" />
    <RequiredPlugin pluginName="Sofa.Component.SolidMechanics.FEM.Elastic" />
    <RequiredPlugin pluginName="Sofa.Component.StateContainer" />
    <RequiredPlugin pluginName="Sofa.Component.Topology.Container.Dynamic" />

    <DefaultAnimationLoop />
    <EulerImplicitSolver name="odeSolver" />
    <CGLinearSolver name="linearSolver" iterations="100" tolerance="1e-5" threshold="1e-5" />
    <{loader_type} name="meshLoader" filename="{mesh_path.as_posix()}" />
    <TetrahedronSetTopologyContainer name="topology" src="@meshLoader" />
    <MechanicalObject name="state" template="Vec3" src="@meshLoader" />
    <UniformMass name="mass" totalMass="0.8" />
    <TetrahedronFEMForceField name="fem" youngModulus="700" poissonRatio="0.35" />
    <FixedProjectiveConstraint name="fixed" indices="0 5 10 15 20 25 30 35 40" />
</Node>
""",
        encoding="utf-8",
    )


def benchmark_scene(scene_path: Path, tetrahedra: int, steps: int):
    proc = start_server()
    try:
        read_json(proc)
        load = request(proc, {"cmd": "load_scene", "scene": str(scene_path)})
        size = request(proc, {"cmd": "size"})
        json_start = time.perf_counter()
        positions_json = request(proc, {"cmd": "positions"})
        positions_json_total_ms = (time.perf_counter() - json_start) * 1000.0
        mmap_start = time.perf_counter()
        positions_mmap = request(proc, {"cmd": "positions_mmap"})
        positions_from_mmap = read_positions_mmap(positions_mmap)
        positions_mmap_total_ms = (time.perf_counter() - mmap_start) * 1000.0
        triangles = request(proc, {"cmd": "surface_triangles"})

        step_server_ms = []
        step_ipc_ms = []
        for _ in range(steps):
            start = time.perf_counter()
            step = request(proc, {"cmd": "step", "steps": 1})
            step_ipc_ms.append((time.perf_counter() - start) * 1000.0)
            step_server_ms.append(float(step["server_elapsed_ms"]))

        request(proc, {"cmd": "shutdown"})

        point_count = int(size["size"])
        if len(positions_json["positions"]) != point_count:
            raise RuntimeError(f"JSON positions count mismatch: {len(positions_json['positions'])} != {point_count}")
        if len(positions_from_mmap) != point_count:
            raise RuntimeError(f"mmap positions count mismatch: {len(positions_from_mmap)} != {point_count}")
        return {
            "points": point_count,
            "tetrahedra": tetrahedra,
            "surface_triangles": len(triangles["triangles"]),
            "load_ms": float(load["server_elapsed_ms"]),
            "positions_json_server_ms": float(positions_json["server_elapsed_ms"]),
            "positions_json_total_ms": positions_json_total_ms,
            "positions_mmap_server_ms": float(positions_mmap["server_elapsed_ms"]),
            "positions_mmap_total_ms": positions_mmap_total_ms,
            "triangles_ms": float(triangles["server_elapsed_ms"]),
            "step_ms_avg": sum(step_server_ms) / len(step_server_ms),
            "total_step_ipc_ms_avg": sum(step_ipc_ms) / len(step_ipc_ms),
        }
    finally:
        try:
            proc.terminate()
        except OSError:
            pass


def read_positions_mmap(response: dict):
    byte_size = int(response.get("byte_size", 0))
    point_count = int(response.get("point_count", 0))
    if byte_size <= 0 or point_count <= 0:
        return []

    with mmap.mmap(-1, byte_size, tagname=response["mmap_name"], access=mmap.ACCESS_READ) as mapped:
        data = mapped.read(byte_size)
    return [position for position in struct.iter_unpack("ddd", data)]


def start_server():
    env = os.environ.copy()
    env["PROJECT_ISSAC_ROOT"] = str(ROOT)
    return subprocess.Popen(
        [sys.executable, str(SERVER), "--root", str(ROOT)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
        errors="replace",
        env=env,
    )


def request(proc, payload: dict) -> dict:
    proc.stdin.write(json.dumps(payload) + "\n")
    proc.stdin.flush()
    return read_json(proc)


def read_json(proc) -> dict:
    while True:
        line = proc.stdout.readline()
        if line == "":
            raise RuntimeError(f"server exited with code {proc.poll()}")
        line = line.strip()
        if not line:
            continue
        try:
            return json.loads(line)
        except json.JSONDecodeError:
            continue


if __name__ == "__main__":
    main()
