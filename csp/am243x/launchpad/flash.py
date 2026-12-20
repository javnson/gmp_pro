"""Plan or run TI UART UniFlash for an LP-AM243 HS-FS board in UART boot mode.

With an application, plan previews OSPI programming. Without one it previews
restoring SBL_NULL. Only program and restore modify Flash. Verify loads the
writer into RAM and compares the specified image and SBL, or just SBL_NULL.
"""

import argparse
from hashlib import sha256, sha512
from pathlib import Path
import re
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

from bootimage import DEVICE_ID, MULTI, SINGLE, check_rprc


LP = "sbl_prebuilt/am243x-lp"
WRITER = "sbl_uart_uniflash.release.hs_fs.tiimage"
TUNING = "--operation=flash-phy-tuning-data"
APP_OFFSET = 0x80000
# LP and EVM boot files have identical names and no board marker. Pin only
# the published MCU+ SDK 10.01.00.32 LP release binaries used by this port.
LP_FILES = {
    WRITER: "d79a7421b9d4a9069bd376dd0de140057dd38545aef8ef669ecdf6ae8f3fba6c",
    "sbl_null.release.hs_fs.tiimage": "1c0e3ed44e9de73d0f96b62ace20dcd11dd4c7e1e1ace747c9cd04f278b2a2b4",
    "sbl_ospi.release.hs_fs.tiimage": "7c83a0ea8aa8e5927c0027738760afd666fbbfc2a3907a50a469cf491422221e",
}


def check_certificate(sdk: Path, der: bytes, payload: bytes) -> None:
    """Verify the SDK HS-FS development signature and its TI image-integrity extension."""
    from cryptography import x509
    from cryptography.exceptions import InvalidSignature
    from cryptography.hazmat.primitives import serialization
    from cryptography.hazmat.primitives.asymmetric import padding

    signing = sdk / "source/security/security_common/tools/boot/signing"
    key = serialization.load_pem_private_key((signing / "app_degenerateKey.pem").read_bytes(), None).public_key()
    cert = x509.load_der_x509_certificate(der)
    try:
        key.verify(cert.signature, cert.tbs_certificate_bytes, padding.PKCS1v15(), cert.signature_hash_algorithm)
        oid = x509.ObjectIdentifier("1.3.6.1.4.1.294.1.34")
        integrity = cert.extensions.get_extension_for_oid(oid).value.value
    except (InvalidSignature, x509.ExtensionNotFound) as error:
        raise ValueError("Expected a TI SDK HS-FS development certificate") from error
    # TI appimage_x509_cert_gen.py encodes SHA-512 OID, digest and positive image length.
    length = len(payload).to_bytes((len(payload).bit_length() + 8) // 8, "big")
    fields = bytes.fromhex("06096086480165030402030440") + sha512(payload).digest()
    fields += bytes([2, len(length)]) + length
    if integrity != bytes([0x30, len(fields)]) + fields:
        raise ValueError("Application size or digest does not match the signed certificate")


def application(sdk: Path, image: Path) -> bytes:
    """Accept only a signed, non-XIP R5F image with the project's core layout."""
    if not image.name.endswith(".appimage.hs_fs") or not image.is_file() or image.stat().st_size > 2 * 1024**2:
        raise ValueError("Expected the LP-AM243 .appimage.hs_fs produced by bootimage.py")
    data = image.read_bytes()
    if not data.startswith(b"\x30\x82"):
        raise ValueError("Missing HS-FS certificate")
    start = 4 + int.from_bytes(data[2:4], "big")
    body = data[start:]
    magic, count, device, reserved = struct.unpack_from("<4sIII", body)
    if magic != b"MSTR" or device != DEVICE_ID or reserved or count not in (1, 3):
        raise ValueError("Wrong device or invalid AM243x multicore header")
    if b"am243x-evm" in body.lower():
        raise ValueError("AM243x EVM image supplied for a LaunchPad")
    first = 24 + 8 * count
    if body[first - 8:first] != b"\0\0\0\0MEND":
        raise ValueError("Bad multicore trailer")
    entries = [struct.unpack_from("<II", body, 16 + i * 8) for i in range(count)]
    ends = [entry[1] for entry in entries[1:]] + [len(body)]
    for (core, offset), limit, (expected, low, high) in zip(entries, ends, SINGLE if count == 1 else MULTI):
        if core != expected or not first <= offset < limit <= len(body) or entries[0][1] != first:
            raise ValueError("Unexpected R5F order or invalid image offsets")
        check_rprc(body[offset:limit], low, high)
    check_certificate(sdk, data[:start], body)
    return data


def plan(sdk: Path, image: Path | None, action: str) -> tuple[dict[str, bytes], list[str]]:
    """Validate the LP defaults, ignoring the SDK demo payload and its XIP command."""
    if action == "program" and image is None:
        raise ValueError("program requires a signed application")
    if action == "restore" and image is not None:
        raise ValueError("restore accepts no application and only restores SBL_NULL")
    metadata = (sdk / ".metadata/product.json").read_text(encoding="utf-8-sig")
    if not re.search(r'"name"\s*:\s*"MCU_PLUS_SDK_AM243x"', metadata):
        raise ValueError("Expected an AM243x MCU+ SDK")
    boot = sdk / "tools/boot"
    lp = boot / LP
    if lp.resolve() != lp or not (boot / "uart_uniflash.py").is_file():
        raise ValueError("Missing or redirected LP-AM243 SDK boot directory")
    mode = "ospi" if image else "null"
    sbl = f"sbl_{mode}.release.hs_fs.tiimage"
    template = (lp / f"default_sbl_{mode}.cfg").read_text(encoding="utf-8-sig")
    lines = [line.strip() for line in template.splitlines() if line.strip().startswith("--")]
    required = [f"--flash-writer={LP}/{WRITER}", f"--file={LP}/{sbl} --operation=flash --flash-offset=0x0"]
    if image:
        required.insert(1, TUNING)
    if lines[:len(required)] != required or (image and not any(
            ".appimage.hs_fs --operation=flash --flash-offset=0x80000" in line for line in lines)):
        raise ValueError("LP-AM243 boot template or OSPI partition mismatch")

    files = {}
    for name in (WRITER, sbl):
        path = lp / name
        if path.resolve() != path or not 0 < path.stat().st_size <= APP_OFFSET:
            raise ValueError(f"Invalid LP-AM243 boot file: {path}")
        files[name] = path.read_bytes()
        if sha256(files[name]).hexdigest() != LP_FILES[name]:
            raise ValueError(f"Expected the LP-AM243 HS-FS SDK 10.01.00.32 release file: {name}")
    commands = [f"--flash-writer={WRITER}"]

    def add(name: str, offset: int) -> None:
        if action != "verify":
            commands.append(f"--file={name} --operation=flash --flash-offset={offset:#x}")
        commands.append(f"--file={name} --operation=flashverify --flash-offset={offset:#x}")

    if image:
        data = application(sdk, image)
        if action != "verify":
            commands.append(TUNING)
        # Stay below the SDK 1 MiB transport limit. Verify every block before
        # writing the new bootloader, so a failed upload leaves SBL_NULL intact.
        block = 512 * 1024
        for pos in range(0, len(data), block):
            name = f"application_{pos // block}.bin"
            files[name] = data[pos:pos + block]
            add(name, APP_OFFSET + pos)
    add(sbl, 0)
    return files, commands


def execute(sdk: Path, port: str, files: dict[str, bytes], commands: list[str]) -> None:
    """Stop at the first failing UART operation, including a status error with exit code zero."""
    from serial.tools import list_ports

    device = next((d for d in list_ports.comports() if d.device.upper() == port), None)
    if not device or device.vid != 0x0451 or not re.search(r"XDS110.*Application.*UART", device.description, re.I):
        raise ValueError(f"{port} is not a TI XDS110 Application/User UART")
    # The serial descriptor cannot identify the attached PCB or security type.
    # The operator must check LP-AM243 HS-FS and SW4 before running a live action.
    with TemporaryDirectory() as tmp:
        work = Path(tmp)
        for name, data in files.items():
            (work / name).write_bytes(data)
        tool = sdk / "tools/boot/uart_uniflash.py"
        for index, cmd in enumerate(commands[1:]):
            # SDK 10.01 can continue after an error. Give it one operation per
            # invocation and send the RAM writer only with the first operation.
            config = (commands[0] + "\n" if index == 0 else "") + cmd + "\n"
            (work / "operation.cfg").write_text(config, encoding="ascii")
            run = subprocess.run([sys.executable, "-B", "-u", tool, "-p", port, "--cfg=operation.cfg"],
                                 cwd=work, stdout=subprocess.PIPE, text=True, errors="replace")
            print(run.stdout, flush=True)
            if run.returncode or "[ERROR]" in run.stdout or "[STATUS] ERROR" in run.stdout or \
                    run.stdout.count("[STATUS] SUCCESS") != 1:
                raise RuntimeError(f"UART UniFlash failed at {cmd}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("image", type=Path, nargs="?", help="Signed .appimage.hs_fs from bootimage.py")
    parser.add_argument("--sdk", type=Path, required=True, help="MCU+ SDK AM243x root")
    parser.add_argument("--action", choices=("plan", "program", "verify", "restore"), default="plan")
    parser.add_argument("--port", type=str.upper, help="LP-AM243 XDS110 Application UART, e.g. COM20")
    args = parser.parse_args()
    if args.action != "plan" and not (args.port and re.fullmatch(r"COM[1-9]\d*", args.port)):
        parser.error("An explicit XDS110 --port COMn is required for any live operation")
    try:
        sdk = args.sdk.resolve(strict=True)
        files, commands = plan(sdk, args.image, args.action)
        print("LP-AM243 HS-FS only. Confirm the board and UART boot mode before live use.")
        for name, data in files.items():
            print(f"{name}  {len(data)} bytes  SHA256 {sha256(data).hexdigest()}")
        print("\n".join(commands), flush=True)
        if args.action == "plan":
            print("Plan only. No serial connection or Flash operation.")
            return
        execute(sdk, args.port, files, commands)
        print(f"UART UniFlash {args.action} completed. Verify OSPI startup separately.")
    except (ImportError, OSError, ValueError, RuntimeError, struct.error) as error:
        parser.exit(1, f"AM243x Flash: {error}\n")


if __name__ == "__main__":
    main()
