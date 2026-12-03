"""Compile and run the firmware regression suites on the development machine."""

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
SUITES = ROOT / "test" / "host"


def compiler_environment():
    env = os.environ.copy()
    candidates = [env["CXX"]] if env.get("CXX") else ["g++", "clang++", "cl"]
    for candidate in candidates:
        executable = shutil.which(candidate)
        if executable:
            return executable, env
    if os.name == "nt" and not env.get("CXX"):
        vswhere = (Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "Microsoft Visual Studio"
                   / "Installer" / "vswhere.exe")
        if vswhere.is_file():
            installation = subprocess.check_output(
                [vswhere, "-latest", "-products", "*", "-requires",
                 "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                 "-property", "installationPath"], text=True).strip()
            devcmd = Path(installation) / "Common7" / "Tools" / "VsDevCmd.bat"
            if installation and devcmd.is_file():
                command = f'call "{devcmd}" -no_logo -arch=x64 >nul && set'
                output = subprocess.check_output(command, shell=True, text=True,
                                                 errors="replace")
                for line in output.splitlines():
                    key, sep, value = line.partition("=")
                    if key and sep:
                        env[key.upper()] = value
                executable = shutil.which("cl", path=env["PATH"])
                if executable:
                    return executable, env
    raise SystemExit("Install a C++17 compiler or set CXX to its executable.")


def source_path(name):
    if name.startswith("@"):
        path = ROOT / ".pio" / "libdeps" / "uno_r4_minima" / name[1:]
        if not path.exists():
            raise SystemExit(f"Missing {path}. Run pio run -e uno_r4_minima first.")
        return str(path)
    return str(ROOT / name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suites", nargs="*", help="Suite directory names (default: all)")
    args = parser.parse_args()
    manifests = ([SUITES / suite / "suite.json" for suite in args.suites]
                 if args.suites else sorted(SUITES.glob("*/suite.json")))
    if not manifests:
        raise SystemExit("No regression suites found.")
    compiler, env = compiler_environment()
    msvc = Path(compiler).stem.lower() in ("cl", "clang-cl")
    for manifest in manifests:
        spec = json.loads(manifest.read_text(encoding="utf-8-sig"))
        with tempfile.TemporaryDirectory(prefix="smartthc-test-") as directory:
            binary = Path(directory) / ("test.exe" if os.name == "nt" else "test")
            print(f"Running {manifest.parent.name}", flush=True)
            flags = ["/nologo", "/std:c++17", "/EHsc"] if msvc else ["-std=c++17"]
            flags += [("/D" if msvc else "-D") + d for d in spec.get("defines", [])]
            flags += [("/I" if msvc else "-I") + source_path(d) for d in spec["includes"]]
            sources = [source_path(s) for s in spec["sources"]]
            output = ["/Fe:" + str(binary)] if msvc else ["-o", str(binary)]
            subprocess.run([compiler, *flags, *sources, *output], cwd=directory,
                           env=env, check=True)
            subprocess.run([binary], cwd=directory, env=env, check=True)


if __name__ == "__main__":
    main()
