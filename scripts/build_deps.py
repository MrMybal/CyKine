#!/usr/bin/env python3
"""Builds CySokl and CySkalyr into build/deps/<variant>/install for the configurations their
installed prefixes do not provide (MSVC Debug, sanitizers).

The sources are taken from a COMMIT of each repository (git archive), never from its working
tree, which may be half-way through a change. Nothing is written to those repositories.

  python scripts/build_deps.py --variant windows-debug   # MSVC Debug       -> preset windows-x64-debug
  python scripts/build_deps.py --variant windows-asan    # MSVC Debug+ASan  -> preset windows-x64-asan
  python scripts/build_deps.py --variant linux-tsan      # GCC/Clang+TSan   -> preset portable-tsan

Where git cannot read the repositories (a Linux VM on a Windows drive), extract on the host with
--extract-only, then build in the VM with --use-extracted: the commits recorded at extraction
are kept, git is not called.
"""

import argparse
import io
import os
import subprocess
import sys
import tarfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import build as cykbuild  # noqa: E402

# Commits the port was validated against (CySokl 0.2.0, CySkalyr 0.10.0).
CYSOKL_COMMIT = "6893421"
CYSKALYR_COMMIT = "cb58923"

VARIANTS = {
    # name: (configuration, sanitizer option suffix or None)
    "windows-debug": ("Debug", None),
    "windows-asan": ("Debug", "SANITIZE_ADDRESS"),
    "linux-tsan": ("RelWithDebInfo", "SANITIZE_THREAD"),
}


def run(cmd, cwd=ROOT):
    print(">>", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=cwd, check=True)


def extracted_commit(dest: Path) -> str:
    stamp = dest / ".commit"
    if not stamp.exists():
        raise SystemExit(f"{dest} was not extracted (run --extract-only on the host first)")
    return stamp.read_text().strip()


def extract(repo: Path, commit: str, dest: Path) -> str:
    full = subprocess.run(["git", "-C", str(repo), "rev-parse", commit], check=True, capture_output=True,
                          text=True).stdout.strip()
    stamp = dest / ".commit"
    if stamp.exists() and stamp.read_text().strip() == full:
        return full
    if dest.exists():
        import shutil
        shutil.rmtree(dest)
    dest.mkdir(parents=True)
    data = subprocess.run(["git", "-C", str(repo), "archive", "--format=tar", full], check=True,
                          capture_output=True).stdout
    with tarfile.open(fileobj=io.BytesIO(data)) as tar:
        tar.extractall(dest)
    stamp.write_text(full + "\n")
    return full


def build(cmake, name, prefix_var, src: Path, bdir: Path, install: Path, config, sanitizer, windows,
          prefix_path=None):
    upper = name.upper()
    cfg = [cmake, "-S", src, "-B", bdir, f"-DCMAKE_INSTALL_PREFIX={install}",
           f"-D{upper}_BUILD_TESTS=OFF", f"-D{upper}_BUILD_EXAMPLES=OFF", f"-D{upper}_BUILD_MEASUREMENTS=OFF"]
    if sanitizer:
        cfg.append(f"-D{upper}_{sanitizer}=ON")
    if prefix_path:
        cfg.append(f"-D{prefix_var}={prefix_path}")
    if windows:
        cfg += ["-G", "Visual Studio 17 2022", "-A", "x64"]
    else:
        cfg += ["-G", "Ninja", f"-DCMAKE_BUILD_TYPE={config}"]
    run(cfg)
    run([cmake, "--build", bdir, "--parallel"] + (["--config", config] if windows else []))
    run([cmake, "--install", bdir] + (["--config", config] if windows else []))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", required=True, choices=sorted(VARIANTS))
    ap.add_argument("--cysokl", default=str(ROOT.parent / "CySokl"))
    ap.add_argument("--cyskalyr", default=str(ROOT.parent / "CySkalyr"))
    ap.add_argument("--cysokl-commit", default=CYSOKL_COMMIT)
    ap.add_argument("--cyskalyr-commit", default=CYSKALYR_COMMIT)
    ap.add_argument("--extract-only", action="store_true", help="extract the sources, do not build")
    ap.add_argument("--use-extracted", action="store_true", help="build the sources already extracted")
    args = ap.parse_args()

    config, sanitizer = VARIANTS[args.variant]
    windows = args.variant.startswith("windows")
    base = ROOT / "build" / "deps" / args.variant
    if args.extract_only:
        sokl = extract(Path(args.cysokl), args.cysokl_commit, base / "src" / "CySokl")
        skal = extract(Path(args.cyskalyr), args.cyskalyr_commit, base / "src" / "CySkalyr")
        print(f"CySokl {sokl}\nCySkalyr {skal}\nextracted to {base / 'src'}")
        return 0
    if windows != (os.name == "nt"):
        print(f"{args.variant} must be built on {'Windows' if windows else 'Linux'}", file=sys.stderr)
        return 1
    cmake = cykbuild.find_cmake()
    install = base / "install"
    if args.use_extracted:
        sokl = extracted_commit(base / "src" / "CySokl")
        skal = extracted_commit(base / "src" / "CySkalyr")
    else:
        sokl = extract(Path(args.cysokl), args.cysokl_commit, base / "src" / "CySokl")
        skal = extract(Path(args.cyskalyr), args.cyskalyr_commit, base / "src" / "CySkalyr")
    print(f"CySokl {sokl}\nCySkalyr {skal}")
    build(cmake, "cysokl", None, base / "src" / "CySokl", base / "build" / "CySokl", install, config, sanitizer,
          windows)
    build(cmake, "cyskalyr", "CMAKE_PREFIX_PATH", base / "src" / "CySkalyr", base / "build" / "CySkalyr", install,
          config, sanitizer, windows, prefix_path=install)
    (install / "COMMITS.txt").write_text(f"CySokl {sokl}\nCySkalyr {skal}\nconfig {config}\n")
    print(f"deps ready: {install}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
