import os
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
DEFAULT_VENV = ROOT / ".venv-isaacsim"


def main():
    venv = Path(os.environ.get("ISAACSIM_VENV", str(DEFAULT_VENV))).expanduser().resolve()
    scripts_python = venv / "Scripts" / "python.exe"
    pyvenv_cfg = venv / "pyvenv.cfg"
    site_packages = venv / "Lib" / "site-packages"
    isaacsim_pkg = site_packages / "isaacsim"
    kit_dir = isaacsim_pkg / "kit"
    kit_exe = kit_dir / "kit.exe"
    kit_python_dir = kit_dir / "python"

    print(f"isaacsim_venv={venv}")
    print(f"scripts_python={scripts_python} exists={scripts_python.exists()}")
    print(f"site_packages={site_packages} exists={site_packages.exists()}")
    print(f"isaacsim_package={isaacsim_pkg} exists={isaacsim_pkg.exists()}")
    print(f"kit_exe={kit_exe} exists={kit_exe.exists()}")
    print(f"kit_python_dir={kit_python_dir} exists={kit_python_dir.exists()}")

    if pyvenv_cfg.exists():
        cfg = pyvenv_cfg.read_text(encoding="utf-8", errors="replace")
        print("pyvenv_cfg_begin")
        print(cfg.rstrip())
        print("pyvenv_cfg_end")

    if not scripts_python.exists():
        raise SystemExit("Isaac Sim venv is missing Scripts/python.exe")

    env = os.environ.copy()
    env.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
    completed = subprocess.run(
        [
            str(scripts_python),
            "-c",
            "import sys; print(sys.version); import isaacsim; print(isaacsim.__file__)",
        ],
        cwd=str(ROOT),
        env=env,
        text=True,
        encoding="utf-8",
        errors="replace",
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    print("isaacsim_import_probe_begin")
    print(completed.stdout.rstrip())
    print("isaacsim_import_probe_end")
    if completed.returncode != 0:
        raise SystemExit(completed.returncode)


if __name__ == "__main__":
    main()
