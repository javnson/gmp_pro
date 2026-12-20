"""Package RAM-linked LP-AM243 ELF files for the SDK's OSPI SBL without touching a board.

The unsigned .appimage and the SDK development .appimage.hs_fs share one payload.
Only HS-FS development signing is supported. No XIP sections or bootloaders are emitted.
"""

import argparse
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory


# AM243x SDK makefile_ccs_bootimage_gen core IDs, in the same order as load_multi.cjs.
DEVICE_ID = 55
SINGLE = [(4, 0x70080000, 0x701E0000)]
MULTI = [(4, 0x70080000, 0x70140000), (5, 0x70140000, 0x70180000), (6, 0x70180000, 0x701C0000)]


def check_elf(image: Path, start: int, end: int) -> None:
    """Check PT_LOAD ranges including BSS, which does not appear in the RPRC."""
    data = image.read_bytes()
    if (len(data) < 52 or data[:6] != b"\x7fELF\x01\x01"
            or struct.unpack_from("<HH", data, 16) != (2, 40)):
        raise ValueError(f"{image}: expected a little-endian ARM ELF32 executable")
    offset = struct.unpack_from("<I", data, 28)[0]
    stride, count = struct.unpack_from("<HH", data, 42)
    if stride != 32 or offset + count * stride > len(data):
        raise ValueError(f"{image}: invalid program headers")
    vectors = code = False
    for i in range(count):
        kind, pos, vma, addr, size, memsz, flags, _ = struct.unpack_from("<8I", data, offset + i * stride)
        if kind != 1:
            continue
        if vma != addr or size > memsz or pos + size > len(data):
            raise ValueError(f"{image}: invalid load segment at {addr:#x}")
        if addr == 0 and size == memsz == 64:
            vectors = True
        elif start <= addr and addr + memsz <= end:
            code |= bool(flags & 1 and size)
        else:
            raise ValueError(f"{image}: segment at {addr:#x} outside {start:#x}..{end:#x}")
    if not vectors or not code:
        raise ValueError(f"{image}: missing vectors or executable MSRAM segment")


def check_rprc(data: bytes, start: int, end: int) -> None:
    """Validate the addresses the SBL actually loads, per bootloader_priv.h."""
    magic, entry, _, count, _ = struct.unpack_from("<4s4I", data)
    if magic != b"RPRC" or (entry != 0 and not start <= entry < end):
        raise ValueError("Invalid RPRC header or entry point")
    pos = 20
    vectors = payload = False
    for _ in range(count):
        addr, size = struct.unpack_from("<QI", data, pos)
        pos += 20 + size
        if addr == 0 and size == 64:
            vectors = True
        elif start <= addr and addr + size <= end:
            payload |= size > 0
        else:
            raise ValueError(f"RPRC section outside the assigned RAM at {addr:#x}")
    if pos != len(data) or not vectors or not payload:
        raise ValueError("RPRC size mismatch or missing vectors/sections")


def signing_env() -> tuple[str, dict[str, str]]:
    """Allow the SDK signer to find OpenSSL in Git for Windows without changing user settings."""
    env = os.environ.copy()
    openssl = shutil.which("openssl")
    if not openssl:
        git = shutil.which("git")
        if git and os.name == "nt":
            folder = Path(git).resolve().parents[1] / "usr" / "bin"
            env["PATH"] = str(folder) + os.pathsep + env["PATH"]
        openssl = shutil.which("openssl", path=env["PATH"])
        if not openssl:
            raise FileNotFoundError("OpenSSL is required for the SDK HS-FS signer. Add openssl to PATH.")
    return openssl, env


def package(sdk: Path, ccs: Path, out: Path, images: list[Path]) -> None:
    """Run the same TI converters as the SDK CCS post-build, in an isolated directory."""
    if len(images) not in (1, 3):
        raise ValueError("Supply R5FSS0-0 alone or R5FSS0-0, R5FSS0-1, R5FSS1-0 in that order")
    cores = SINGLE if len(images) == 1 else MULTI
    for image, (_, start, end) in zip(images, cores):
        check_elf(image, start, end)
    node = ccs.resolve() / "tools/node" / ("node.exe" if os.name == "nt" else "node")
    tools = sdk.resolve() / "tools/boot"
    xip = tools / "xipGen" / {"win32": "xipGen.exe", "darwin": "xipGen.out.mac"}.get(sys.platform, "xipGen.out")
    signer = sdk.resolve() / "source/security/security_common/tools/boot/signing"
    openssl, env = signing_env()
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out.parent) as tmp:
        work = Path(tmp)
        parts = []
        expected = bytearray(struct.pack("<4s3I", b"MSTR", len(cores), DEVICE_ID, 0))
        body = bytearray()
        for image, (core, start, end) in zip(images, cores):
            part = f"core{core}.rprc"
            subprocess.run([node, tools / "out2rprc/elf2rprc.js", image.resolve(), "--out", "input.rprc"],
                           cwd=work, check=True)
            # The SDK's XIP splitter also merges adjacent non-XIP sections.
            # A RAM-linked program must leave the XIP file with just its header.
            subprocess.run([xip, "-i", "input.rprc", "-o", part, "-x", "xip.rprc",
                            "--flash-start-addr", "0x60000000"], cwd=work, check=True)
            if (work / "xip.rprc").stat().st_size != 20:
                raise ValueError(f"{image}: XIP sections are not supported")
            data = (work / part).read_bytes()
            check_rprc(data, start, end)
            expected.extend(struct.pack("<II", core, 24 + 8 * len(cores) + len(body)))
            body.extend(data)
            parts.append(f"{part}@{core}")
        expected.extend(b"\0\0\0\0MEND")
        expected.extend(body)
        raw = work / "image.appimage"
        signed = work / "image.appimage.hs_fs"
        subprocess.run([node, tools / "multicoreImageGen/multicoreImageGen.js",
                        "--devID", str(DEVICE_ID), "--out", raw.name, *parts], cwd=work, check=True)
        if raw.read_bytes() != expected:
            raise ValueError("TI multicore image contains an unexpected core table or payload")

        # The SDK signer passes file arguments through a shell. Give it simple local
        # names, including the SDK's public development key, even for paths with spaces.
        shutil.copyfile(signer / "app_degenerateKey.pem", work / "dev.pem")
        subprocess.run([sys.executable, "-B", signer / "appimage_x509_cert_gen.py",
                        "--bin", raw.name, "--authtype", "1", "--key", "dev.pem",
                        "--output", signed.name], cwd=work, env=env, check=True)
        blob = signed.read_bytes()
        if len(blob) <= len(expected) or not blob.endswith(expected):
            raise ValueError("HS-FS certificate or application payload missing")
        subprocess.run([openssl, "x509", "-inform", "DER", "-in", signed.name, "-noout"],
                       cwd=work, env=env, check=True)
        for result in (raw, signed):
            destination = out.parent / (out.name + result.name[len("image"):])
            result.replace(destination)
            print(f"{destination} ({destination.stat().st_size} bytes)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", type=Path, required=True, help="MCU+ SDK AM243x root")
    parser.add_argument("--ccs", type=Path, required=True, help="CCS root containing tools/node")
    parser.add_argument("--out", type=Path, required=True, help="Output path without .appimage suffix")
    parser.add_argument("images", type=Path, nargs="+", help="Coordinator ELF, optionally followed by PV and ESS ELFs")
    args = parser.parse_args()
    try:
        package(args.sdk, args.ccs, args.out, args.images)
    except (OSError, ValueError, struct.error, subprocess.CalledProcessError) as exc:
        parser.exit(1, f"AM243x boot image generation failed: {exc}\n")
