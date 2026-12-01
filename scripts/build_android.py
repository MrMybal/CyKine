#!/usr/bin/env python3
"""Cross-compiles CyKine for Android ARM64 (NEON, optional SVE) with the NDK.

Requires ANDROID_NDK_HOME (or --ndk) and Ninja. Uses the android-arm64 preset (static CySkalyr /
CySokl prefixes) or, with --shared, android-arm64-shared. API level 28.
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


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ndk", default=os.environ.get("ANDROID_NDK_HOME", os.environ.get("ANDROID_NDK_ROOT", "")))
    ap.add_argument("--api", default="28")
    ap.add_argument("--shared", action="store_true", help="link the shared CySkalyr / CySokl prefixes")
    args = ap.parse_args()
    if not args.ndk or not Path(args.ndk, "build", "cmake", "android.toolchain.cmake").exists():
        print("Android NDK not found: set ANDROID_NDK_HOME or pass --ndk", file=sys.stderr)
        return 1
    if shutil.which("ninja") is None:
        print("ninja not found in PATH", file=sys.stderr)
        return 1
    cmake = cykbuild.find_cmake()
    env = dict(os.environ, ANDROID_NDK_HOME=args.ndk)
    preset = "android-arm64-shared" if args.shared else "android-arm64"
    cfg = [cmake, "--preset", preset, f"-DANDROID_PLATFORM=android-{args.api}"]
    print(">>", " ".join(cfg))
    subprocess.run(cfg, cwd=ROOT, check=True, env=env)
    bld = [cmake, "--build", str(ROOT / "build" / preset), "--parallel"]
    print(">>", " ".join(bld))
    subprocess.run(bld, cwd=ROOT, check=True, env=env)
    return 0


if __name__ == "__main__":
    sys.exit(main())
