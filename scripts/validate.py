#!/usr/bin/env python3
"""End-to-end validation of CyKine on the Cyngine base (CySkalyr 0.12.0, CySokl 0.3.1).

  1. configure + build the test preset (warnings as errors), run ctest
     (contracts, link test of the Cyngine base, job system stress, regressions of every milestone,
     Slang layout + SPIR-V compile when slangc exists)
  2. the same against the SHARED CySkalyr / CySokl prefixes
  3. Windows: scalar preset (CYKINE_ENABLE_SIMD=OFF), Debug preset and AddressSanitizer preset
     (every target, examples included); the Debug / ASan dependencies are built from their
     commits into build/deps by scripts/build_deps.py when missing
  4. optional Cyphys bridge preset (--with-cyphys)
  5. cmake --install into a SEPARATE prefix (--install-prefix, default build/install-check; the
     published prefix build/install is never touched here) and build tests/consumer against it
  6. tier sweep (scripts/verify_simd.py, CYSOKL_MAX_CPU_BACKEND)
"""

import argparse
import os
import shutil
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


def ensure_deps(variant: str) -> None:
    """Builds the Debug / sanitizer dependencies from their commits when they are missing."""
    if not (ROOT / "build" / "deps" / variant / "install" / "COMMITS.txt").exists():
        run([sys.executable, str(ROOT / "scripts" / "build_deps.py"), "--variant", variant])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="Release")
    ap.add_argument("--skip-scalar", action="store_true")
    ap.add_argument("--skip-asan", action="store_true")
    ap.add_argument("--skip-shared", action="store_true")
    ap.add_argument("--skip-debug", action="store_true")
    ap.add_argument("--with-cyphys", action="store_true", help="also build the CyKine::CyphysBridge preset")
    ap.add_argument("--skip-consumer", action="store_true")
    ap.add_argument("--install-prefix", default=str(ROOT / "build" / "install-check"))
    args = ap.parse_args()

    cmake = cykbuild.find_cmake()
    slang = cykbuild.find_slang_dir()
    extra = [f"-DCYKINE_SLANG_DIR={slang}"] if slang else []
    if not slang:
        print("slangc not found: Slang layout / SPIR-V checks will be skipped")
    windows = os.name == "nt"
    main_preset = "windows-x64-tests" if windows else "portable-tests"
    build_dir = build_and_test(cmake, main_preset, args.config, extra)

    if not args.skip_shared:
        build_and_test(cmake, "windows-x64-tests-shared" if windows else "portable-tests-shared", args.config,
                       extra)

    if not args.skip_scalar and windows:
        build_and_test(cmake, "windows-x64-scalar", args.config, extra)

    if not args.skip_debug and windows:
        ensure_deps("windows-debug")
        build_and_test(cmake, "windows-x64-debug", "Debug", extra)

    if not args.skip_asan and windows:
        # Builds every target of the preset (tests, examples, measurements): an executable
        # left unsanitized fails to link against the sanitized libraries.
        ensure_deps("windows-asan")
        build_and_test(cmake, "windows-x64-asan", "Debug", extra)

    # The bridge on Cyphys 0.3.1, static and shared (Cyphys' prefixes install, install-shared,
    # install-linux, install-linux-shared).
    if args.with_cyphys:
        cyphys = ROOT.parent / "Cyphys" / "build"
        if windows:
            flavours = [("install", "windows-x64-cyphys"), ("install-shared", "windows-x64-cyphys-shared")]
        else:
            flavours = [("install-linux", "portable-cyphys"), ("install-linux-shared", "portable-cyphys-shared")]
        for prefix_name, preset in flavours:
            if (cyphys / prefix_name / "lib" / "cmake" / "Cyphys").exists():
                build_and_test(cmake, preset, args.config, extra)
            else:
                print(f"Cyphys prefix {prefix_name} not found: {preset} skipped")

    if not args.skip_consumer:
        prefix = Path(args.install_prefix).resolve()
        if prefix == (ROOT / "build" / "install").resolve():
            print("refusing to overwrite the published prefix build/install from validate.py", file=sys.stderr)
            return 1
        inst = [cmake, "--install", str(build_dir), "--prefix", str(prefix)]
        if windows:
            inst += ["--config", args.config]
        run(inst)
        # A build directory of its own: a cached CyKine_DIR would silently pick another prefix.
        consumer_build = ROOT / "build" / ("consumer-" + prefix.name)
        if consumer_build.exists():
            shutil.rmtree(consumer_build)
        gen = ["-G", "Visual Studio 17 2022", "-A", "x64"] if windows else []
        base = "install" if windows else "install-linux"
        deps = [ROOT.parent / "CySkalyr" / "build" / base, ROOT.parent / "CySokl" / "build" / base]
        prefix_path = ";".join(str(p) for p in [prefix] + deps)
        run([cmake, "-S", str(ROOT / "tests" / "consumer"), "-B", str(consumer_build),
             f"-DCMAKE_PREFIX_PATH={prefix_path}", f"-DCyKine_DIR={prefix / 'lib' / 'cmake' / 'CyKine'}"] + gen)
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
