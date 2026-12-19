"""Verify an LP-AM243 UART or UDP RAM test. One request in flight, no retries."""
import argparse
import csv
import ipaddress
import json
import math
from pathlib import Path
import re
import secrets
import socket
import statistics
import struct
import sys
import time


def uart(args):
    import serial

    with serial.Serial(args.port, 115200, timeout=args.timeout, write_timeout=args.timeout) as port:
        port.reset_input_buffer()
        port.write(b"\n")  # End an incomplete command left by a previous test.
        last_count = last_tick = None
        for seq in range(args.count):
            token = secrets.token_hex(4).encode()
            request = b"GMP? " + token + b"\n"
            start = time.perf_counter_ns()
            port.write(request)
            line = port.read_until(b"\n", 80)
            elapsed = time.perf_counter_ns() - start
            match = re.fullmatch(rb"GMP! ([a-f0-9]{8}) ([0-9]+) ([0-9]+)\r\n", line)
            if not match or match[1] != token:
                raise ValueError(f"UART response {seq} timed out or mismatched: {line!r}")
            count, tick = int(match[2]), int(match[3])
            if last_count is not None:
                if count != (last_count + 1) % 2**32:
                    raise ValueError(f"Unexpected board reply counter at request {seq}")
                if not 0 < (tick - last_tick) % 2**32 < 2**31:
                    raise ValueError(f"Board clock did not advance at request {seq}")
            last_count, last_tick = count, tick
            yield seq, len(request), elapsed, count, tick


def udp(args):
    host = ipaddress.IPv4Address(args.bind)
    device = ipaddress.IPv4Address("169.254.243.34")
    if not host.is_link_local or host == device or host == ipaddress.IPv4Address("169.254.255.255"):
        raise ValueError("Bind to the PC's distinct link-local IPv4 address on the direct cable")
    run = secrets.token_bytes(8)
    padding = secrets.token_bytes(args.size - 16)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((str(host), 0))
        sock.connect((str(device), 5001))  # Filter packets by peer IP and port.
        sock.settimeout(args.timeout)
        for seq in range(args.count):
            packet = struct.pack("!4s8sI", b"GMP1", run, seq) + padding
            start = time.perf_counter_ns()
            sock.send(packet)
            try:
                reply = sock.recv(65535)
            except TimeoutError as exc:
                raise TimeoutError(f"UDP response {seq} timed out") from exc
            elapsed = time.perf_counter_ns() - start
            if reply != packet:
                raise ValueError(f"UDP response {seq} has wrong bytes or sequence")
            yield seq, len(packet), elapsed, None, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    variants = parser.add_subparsers(dest="test", required=True)
    for name in ("uart", "udp"):
        p = variants.add_parser(name)
        p.add_argument("--count", type=int, default=100)
        p.add_argument("--timeout", type=float, default=1.0, help="seconds per response")
        p.add_argument("--csv", type=Path, help="optional raw timing output")
        if name == "uart":
            p.add_argument("--port", required=True, help="XDS110 application UART, e.g. COM20")
        else:
            p.add_argument("--bind", required=True, help="PC link-local IPv4 address")
            p.add_argument("--size", type=int, default=128, help="UDP payload in bytes")
    args = parser.parse_args()
    if not 1 <= args.count <= 1_000_000 or not 0 < args.timeout <= 60:
        parser.error("Use 1..1000000 requests and a timeout in (0,60] seconds")
    if args.test == "udp" and not 16 <= args.size <= 1472:
        parser.error("UDP size must be 16..1472 bytes")
    stream = uart(args) if args.test == "uart" else udp(args)
    rows = []
    try:
        rows.extend(stream)
    except (ImportError, OSError, ValueError) as exc:
        print(f"FAIL after {len(rows)}/{args.count}: {exc}", file=sys.stderr)
        return 1
    finally:
        if args.csv:
            with args.csv.open("w", encoding="utf-8", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(["sequence", "request_bytes", "rtt_ns", "board_count", "board_ms"])
                writer.writerows(rows)
    times = sorted(row[2] / 1000 for row in rows)
    summary = dict(test=args.test, passed=len(rows), request_bytes=rows[0][1],
                   median_us=statistics.median(times), p95_us=times[math.ceil(.95 * len(times))-1],
                   max_us=times[-1], first_us=rows[0][2] / 1000)
    if args.test == "uart":
        summary.update(first_count=rows[0][3], last_count=rows[-1][3],
                       first_ms=rows[0][4], last_ms=rows[-1][4])
    print(json.dumps(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
