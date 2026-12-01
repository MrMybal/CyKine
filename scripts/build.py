#!/usr/bin/env python3
"""Portable build helper for CyKine.

Configures a CMake preset, builds it, optionally installs it. Auto-detects:
  * slangc (CYKINE_SLANG_DIR / SLANG_DIR / VULKAN_SDK / sibling Shaderixel checkout)
  * a Cyphys install (../Cyphys/build/install) when --with-cyphys=auto (default: off)
"""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
VS_CMAKE = Path(r"C:\Program Files\Microsoft Visual Studio\2022\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe")


def find_cmake() -> str:
    found = shutil.which("cmake")
    if found:
        return found
    if VS_CMAKE.exists():
        return str(VS_CMAKE)
    raise RuntimeError("cmake not found in PATH or Visual Studio 2022")


def find_slang_dir() -> str:
    for env in ("CYKINE_SLANG_DIR", "SLANG_DIR"):
        if os.environ.get(env):
            return os.environ[env]
    candidates = [ROOT.parent.parent / "Shaderixel" / "external" / "slang"]
    if os.environ.get("VULKAN_SDK"):
        candidates.append(Path(os.environ["VULKAN_SDK"]))
    for c in candidates:
        for exe in ("slangc.exe", "slangc"):
            if (c / "bin" / exe).exists() or (c / "Bin" / exe).exists():
                return str(c)
    return ""


def cyphys_prefixes() -> list:
    cyphys = ROOT.parent / "Cyphys" / "build" / "install"
    cyprisme = ROOT.parent / "Cyprism" / "build" / "install"
    if not (cyphys / "lib" / "cmake" / "Cyphys").exists():
        return []
    prefixes = [str(cyphys)]
    if cyprisme.exists():
        prefixes.append(str(cyprisme))
    return prefixes


def run(cmd):
    print(">>", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=ROOT, check=True)


def main() -> int:
    ap = argparse.ArgumentParser(description="Build CyKine")
    ap.add_argument("--preset", default="windows-x64-tests" if os.name == "nt" else "portable-tests")
    ap.add_argument("--config", default="Release")
    ap.add_argument("--with-cyphys", choices=["off", "on", "auto"], default="off",
                    help="CyKine::CyphysBridge (auto = enable when ../Cyphys/build/install exists)")
    ap.add_argument("--install-prefix", default="", help="optional cmake --install destination")
    ap.add_argument("--extra", nargs="*", default=[], help="extra -D options")
    args = ap.parse_args()

    cmake = find_cmake()
    cfg = [cmake, "--preset", args.preset]
    slang = find_slang_dir()
    if slang:
        cfg.append(f"-DCYKINE_SLANG_DIR={slang}")
    prefixes = cyphys_prefixes()
    if args.with_cyphys == "on" or (args.with_cyphys == "auto" and prefixes):
        if not prefixes:
            print("Cyphys install not found (../Cyphys/build/install)", file=sys.stderr)
            return 1
        base = "install" if os.name == "nt" else "install-linux"
        cyngine = [str(ROOT.parent / "CySkalyr" / "build" / base), str(ROOT.parent / "CySokl" / "build" / base)]
        cfg += ["-DCYKINE_ENABLE_CYPHYS=ON", "-DCMAKE_PREFIX_PATH=" + ";".join(prefixes + cyngine)]
        print("CyKine: enabling CyKine::CyphysBridge with", prefixes)
    cfg += [f"-D{e}" for e in args.extra]
    run(cfg)

    build_dir = ROOT / "build" / args.preset
    build = [cmake, "--build", str(build_dir), "--parallel"]
    if os.name == "nt":
        build += ["--config", args.config]
    run(build)

    if args.install_prefix:
        inst = [cmake, "--install", str(build_dir), "--prefix", args.install_prefix]
        if os.name == "nt":
            inst += ["--config", args.config]
        run(inst)
    return 0


if __name__ == "__main__":
    sys.exit(main())
