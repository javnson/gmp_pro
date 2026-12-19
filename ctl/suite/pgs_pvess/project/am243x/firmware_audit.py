"""Read TI map resource usage, linker placement and controller object references."""
import argparse
import csv
from hashlib import sha256
from pathlib import Path
import re
import subprocess
import sys


def inspect(image, nm):
    linker = image.with_suffix(".map")
    text = linker.read_text()
    sizes = {section: int(length, 16) for length, section in
             re.findall(r"^  \w{8} +\w{8} +(\w{8}) +\w{8} +[rwx-]{3} +(\.\S+)", text, re.M)}
    memory = {region: int(used, 16) for region, used in
              re.findall(r"^  (MSRAM|FLASH) +\w{8} +\w{8} +(\w{8})", text, re.M)}
    if memory["FLASH"]:
        raise ValueError(f"Flash allocated: {image}")
    # Restrict the audit to the controller translation units, not FreeRTOS,
    # startup code, or lwIP, which have independent allocation requirements.
    objects = [image.parent / (stem + ".obj") for stem in ("pv", "ess", "multicore", "pil_device")]
    objects = [obj for obj in objects if obj.exists()]
    if not objects:
        raise FileNotFoundError("Controller objects missing")
    refs = set()
    for obj in objects:
        output = subprocess.check_output([nm, "--undefined-only", obj], text=True)
        refs.update(re.findall(r"^\s+U (\S+)", output, re.M))
    alloc = [s for s in refs if re.match(r"^(malloc|calloc|realloc|free|_Z(nw|na|dl|da)|__cxa_throw)", s)]
    soft = [s for s in refs if re.match(r"^__aeabi_[df](mul|div|add|sub|rsub)", s)]
    return dict(
        role=image.parent.name, image=image.name, msram=memory["MSRAM"], flash=memory["FLASH"],
        vectors=sizes[".vectors"], text=sizes[".text"], rodata=sizes[".rodata"], data=sizes[".data"],
        bss=sizes[".bss"], heap_reservation=sizes[".sysmem"], main_stack_reservation=sizes[".stack"],
        ctrl_alloc_throw_refs=" ".join(sorted(alloc)), ctrl_sw_fp_refs=" ".join(sorted(soft)),
        image_sha256=sha256(image.read_bytes()).hexdigest(), map_sha256=sha256(linker.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Build output root")
    parser.add_argument("--nm", type=Path, default=Path("C:/ti/ccs2002/ccs/tools/compiler/ti-cgt-armllvm_4.0.1.LTS/bin/tiarmnm.exe"))
    args = parser.parse_args()
    rows = [inspect(file, args.nm) for file in sorted(args.folder.rglob("pvess_*.out"))]
    if not rows:
        parser.error("No PVESS .out files")
    out = args.folder / "firmware_resources.csv"
    with out.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(out)
    return int(any(row["ctrl_alloc_throw_refs"] or row["ctrl_sw_fp_refs"] for row in rows))


if __name__ == "__main__":
    sys.exit(main())

