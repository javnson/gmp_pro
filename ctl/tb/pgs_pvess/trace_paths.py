"""Make sure batch validation protects every input before starting any case."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import sys


def check(exe, root):
    prefix = "mode=fixed t=.002 "
    tape = root / "tape.bin"
    tape.write_bytes(b"preserve replay")
    batch = root / "cases.txt"
    for rows in (
        ["out=./cases.txt"],
        ["out=log.csv", "out=./log.csv"],
        ["out=log.csv raw=tape.bin", "out=other.csv replay=./tape.bin"],
        ["out=log.csv replay=tape.bin", "out=tape.bin"],
        ["out=log.csv io=other.csv", "out=other.csv"],
    ):
        payload = "".join(prefix + row + "\n" for row in rows).encode("ascii")
        batch.write_bytes(payload)
        result = subprocess.run([exe, "batch=cases.txt", "jobs=2"], cwd=root, capture_output=True)
        if not result.returncode or b"output" not in result.stderr:
            raise AssertionError((rows, result.stderr))
        if batch.read_bytes() != payload or tape.read_bytes() != b"preserve replay":
            raise AssertionError("Input modified")
        if set(root.iterdir()) != {batch, tape}:
            raise AssertionError("A worker started before path validation")
    batch.write_text(prefix + "out=a.csv\n" + prefix + "out=b.csv\n", encoding="ascii")
    subprocess.run([exe, "batch=cases.txt", "jobs=2"], cwd=root, check=True)
    if (root / "a.csv").read_bytes() != (root / "b.csv").read_bytes():
        raise AssertionError("Non-deterministic batch output")


if __name__ == "__main__":
    for name in sys.argv[1:]:
        with TemporaryDirectory() as tmp:
            check(Path(name).resolve(), Path(tmp))
