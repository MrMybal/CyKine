#!/usr/bin/env python3
"""End-to-end validation of CyKine.

  1. configure + build the test preset (warnings as errors), run ctest
     (contracts, regressions of every milestone, Slang layout + SPIR-V compile when slangc exists)
  2. optional scalar preset (CYKINE_ENABLE_SIMD=OFF) + ctest
     and AddressSanitizer preset (Windows, Debug: every target, examples included) + ctest
  3. optional Cyphys bridge preset when ../Cyphys/build/install exists
  4. cmake --install into build/install and build tests/consumer against it
  5. SIMD dispatch sweep (scripts/verify_simd.py)
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import build as cykbuild  # noqa: E402


def run(cmd, cwd=ROOT, env=None):
    print(">>", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=cwd, check=True, env=env)


def ctest_for(cmake: str) -> str:
    p = Path(cmake)
    exe = p.with_name("ctest.exe" if os.name == "nt" else "ctest")
    return str(exe) if exe.exists() else "ctest"


def build_and_test(cmake, preset, config, extra):
    cfg = [cmake, "--preset", preset] + extra
    run(cfg)
    build_dir = ROOT / "build" / preset
    cmd = [cmake, "--build", str(build_dir), "--parallel"]
    if os.name == "nt":
        cmd += ["--config", config]
    run(cmd)
    test = [ctest_for(cmake), "--test-dir", str(build_dir), "--output-on-failure"]
    if os.name == "nt":
        test += ["-C", config]
    run(test)
    return build_dir


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="Release")
    ap.add_argument("--skip-scalar", action="store_true")
    ap.add_argument("--skip-asan", action="store_true")
    ap.add_argument("--skip-cyphys", action="store_true")
    ap.add_argument("--skip-consumer", action="store_true")
    args = ap.parse_args()

    cmake = cykbuild.find_cmake()
    slang = cykbuild.find_slang_dir()
    extra = [f"-DCYKINE_SLANG_DIR={slang}"] if slang else []
    if not slang:
        print("slangc not found: Slang layout / SPIR-V checks will be skipped")
    windows = os.name == "nt"
    main_preset = "windows-x64-tests" if windows else "portable-tests"
    build_dir = build_and_test(cmake, main_preset, args.config, extra)

    if not args.skip_scalar and windows:
        build_and_test(cmake, "windows-x64-scalar", args.config, extra)

    if not args.skip_asan and windows:
        # Builds every target of the preset (tests, examples, measurements): an executable
        # left unsanitized fails to link against the sanitized libraries.
        build_and_test(cmake, "windows-x64-asan", "Debug", extra)

    prefixes = cykbuild.cyphys_prefixes()
    if not args.skip_cyphys and prefixes and windows:
        build_and_test(cmake, "windows-x64-cyphys", args.config, extra)
    elif not prefixes:
        print("Cyphys install not found: CyKine::CyphysBridge validation skipped")

    if not args.skip_consumer:
        prefix = ROOT / "build" / "install"
        inst = [cmake, "--install", str(build_dir), "--prefix", str(prefix)]
        if windows:
            inst += ["--config", args.config]
        run(inst)
        consumer_build = ROOT / "build" / "consumer"
        gen = ["-G", "Visual Studio 17 2022", "-A", "x64"] if windows else []
        run([cmake, "-S", str(ROOT / "tests" / "consumer"), "-B", str(consumer_build),
             f"-DCMAKE_PREFIX_PATH={prefix}"] + gen)
        cmd = [cmake, "--build", str(consumer_build)]
        if windows:
            cmd += ["--config", args.config]
        run(cmd)
        exe = consumer_build / (args.config if windows else "") / ("cykine_consumer.exe" if windows else "cykine_consumer")
        run([str(exe)])

    run([sys.executable, str(ROOT / "scripts" / "verify_simd.py"), "--build-dir", str(build_dir),
         "--config", args.config])
    print("CyKine validation: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
