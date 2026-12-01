#!/usr/bin/env python3
"""Runs the SIMD-sensitive regression tests once per dispatch level.

Every Cyngine tier is forced through the CYSOKL_MAX_CPU_BACKEND environment
variable (scalar / sse2 / sse42 / avx2 / avx512 / neon / sve), which clamps the
tier of CySokl, CySkalyr and CyKine at once. A tier of another architecture
leaves the best one in place, so the sweep is safe on any machine. The tests
themselves also compare every ISA with the scalar reference bit for bit.
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LEVELS = ["scalar", "sse2", "sse42", "avx2", "avx512", "neon", "sve"]
TESTS = [
    "cykine_compression_simd_regression",
    "cykine_graph_motionmatch_regression",
    "cykine_unified_tier_batvat_regression",
    "cykine_cyngine_base_link",  # prints the tier each library actually runs
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", default=str(ROOT / "build" / ("windows-x64-tests" if os.name == "nt" else "portable-tests")))
    ap.add_argument("--config", default="Release")
    args = ap.parse_args()
    bdir = Path(args.build_dir)
    exe_dir = bdir / args.config if os.name == "nt" else bdir
    failures = 0
    for level in LEVELS:
        env = dict(os.environ, CYSOKL_MAX_CPU_BACKEND=level)
        for t in TESTS:
            exe = exe_dir / (t + (".exe" if os.name == "nt" else ""))
            if not exe.exists():
                print(f"skip {t} (not built)")
                continue
            r = subprocess.run([str(exe)], env=env, capture_output=True, text=True)
            status = "PASS" if r.returncode == 0 else "FAIL"
            failures += r.returncode != 0
            print(f"[{level:7}] {t:45} {status}")
            if r.returncode != 0:
                print(r.stdout[-2000:])
    print("verify_simd:", "PASS" if failures == 0 else f"FAIL ({failures})")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
