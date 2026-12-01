#!/usr/bin/env python3
"""Compares the C++ layout of CyKine shared GPU structs with slangc reflection.

Usage: SlangLayoutCheck.py --slangc <slangc> --contracts <cykine_contracts exe>
                           --include <include dir> --probe <LayoutProbe.slang>
                           [--shaders <shaders dir>] --work <work dir>
Optionally compiles every shaders/cykine/*.slang entry point to SPIR-V.
"""

import argparse
import json
import subprocess
import sys
from pathlib import Path


def run(cmd):
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        print(" ".join(str(c) for c in cmd))
        print(proc.stdout)
        print(proc.stderr)
        raise SystemExit(f"command failed with exit code {proc.returncode}")
    return proc


def collect_structs(node, out):
    if isinstance(node, dict):
        if node.get("kind") == "struct" and "name" in node and "fields" in node:
            fields = {}
            end = 0
            for f in node["fields"]:
                b = f.get("binding", {})
                if b.get("kind") == "uniform":
                    fields[f["name"]] = b["offset"]
                    end = max(end, b["offset"] + b["size"])
            out[node["name"]] = {"size": end, "fields": fields}
        for v in node.values():
            collect_structs(v, out)
    elif isinstance(node, list):
        for v in node:
            collect_structs(v, out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--slangc", required=True)
    ap.add_argument("--contracts", required=True)
    ap.add_argument("--include", required=True)
    ap.add_argument("--probe", required=True)
    ap.add_argument("--shaders", default="")
    ap.add_argument("--work", required=True)
    args = ap.parse_args()

    work = Path(args.work)
    work.mkdir(parents=True, exist_ok=True)
    cpp_json = work / "cpp_layout.json"
    run([args.contracts, "--layout-json", str(cpp_json)])
    cpp = json.loads(cpp_json.read_text())

    refl = work / "slang_layout.json"
    run([args.slangc, args.probe, "-I", args.include, "-target", "spirv", "-entry", "probeMain",
         "-stage", "compute", "-o", str(work / "probe.spv"), "-reflection-json", str(refl)])
    slang = {}
    collect_structs(json.loads(refl.read_text()), slang)

    failures = 0
    for name, layout in cpp.items():
        s = slang.get(name)
        if s is None:
            print(f"FAIL {name}: missing in Slang reflection")
            failures += 1
            continue
        local = 0
        if s["size"] != layout["size"]:
            print(f"FAIL {name}: size C++={layout['size']} Slang={s['size']}")
            local += 1
        for field, offset in layout["fields"].items():
            if s["fields"].get(field) != offset:
                print(f"FAIL {name}.{field}: offset C++={offset} Slang={s['fields'].get(field)}")
                local += 1
        failures += local
        if local == 0:
            print(f"ok   {name}: {layout['size']} bytes, {len(layout['fields'])} fields")

    if args.shaders:
        shader_dir = Path(args.shaders)
        entries = {
            "CyKineBatEval.slang": "cykBatEvalMain",
            "CyKineVatEval.slang": "cykVatEvalMain",
            "CyKineSkinning.slang": "cykSkinningMain",
        }
        for file, entry in entries.items():
            src = shader_dir / file
            if not src.exists():
                continue
            out = work / (src.stem + ".spv")
            run([args.slangc, str(src), "-I", args.include, "-I", str(shader_dir), "-target", "spirv",
                 "-entry", entry, "-stage", "compute", "-o", str(out)])
            print(f"ok   {file} -> {out.name} ({out.stat().st_size} bytes SPIR-V)")

    print("Slang layout check:", "PASS" if failures == 0 else f"FAIL ({failures})")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
