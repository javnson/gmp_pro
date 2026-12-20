"""XDMA user BAR and DDR access. No writes until ABI, geometry and payload pass."""

import argparse
import ctypes as ct
import json
import os
from pathlib import Path
import struct
import time
import uuid

from .check_release import check, digest_bytes

MAGIC = 0x474D5001
TRACE = 0x40000


def interfaces():
    """Return present Windows XDMA interfaces for the 10ee:9028 design."""
    if os.name != "nt":
        return [str(p).removesuffix("_user") for p in Path("/dev").glob("xdma*_user")]
    cfg = ct.WinDLL("cfgmgr32")
    guid = ct.create_string_buffer(uuid.UUID("74c7e4a9-6d5d-4a70-bc0d-20691dff9e9d").bytes_le)
    count = ct.c_uint32()
    code = cfg.CM_Get_Device_Interface_List_SizeW(ct.byref(count), guid, None, 0)
    if code:
        raise OSError(f"XDMA enumeration size failed ({code})")
    records = ct.create_unicode_buffer(max(count.value, 2))
    code = cfg.CM_Get_Device_Interface_ListW(guid, None, records, count.value, 0)
    if code:
        raise OSError(f"XDMA enumeration failed ({code})")
    return [p for p in records[:].split("\0") if "ven_10ee&dev_9028" in p.lower()]


class Channel:
    """Seek explicitly before every synchronous driver transfer."""
    def __init__(self, name, mode):
        self.handle = None
        if os.name == "nt":
            k = ct.WinDLL("kernel32", use_last_error=True)
            k.CreateFileW.restype = ct.c_void_p
            flags = (0x80000000 if "r" in mode else 0) | (0x40000000 if "w" in mode else 0)
            self.handle = ct.c_void_p(k.CreateFileW(ct.c_wchar_p(name), ct.c_uint(flags), 3, None, 3, 0, None))
            if self.handle.value in (None, ct.c_void_p(-1).value):
                raise ct.WinError(ct.get_last_error())
            self.k = k
        else:
            self.handle = os.open(name, {"rw":os.O_RDWR, "r":os.O_RDONLY, "w":os.O_WRONLY}[mode])

    def transfer(self, offset, size, data=None):
        if size <= 0 or offset < 0 or (offset | size) & 3 or (data is not None and len(data) != size):
            raise ValueError("aligned 32-bit transfers required")
        if os.name == "nt":
            if not self.k.SetFilePointerEx(self.handle, ct.c_int64(offset), None, 0):
                raise ct.WinError(ct.get_last_error())
            buf = ct.create_string_buffer(size) if data is None else ct.create_string_buffer(data, size)
            done = ct.c_uint32()
            call = self.k.ReadFile if data is None else self.k.WriteFile
            if not call(self.handle, buf, size, ct.byref(done), None):
                raise ct.WinError(ct.get_last_error())
            length = done.value
            result = buf.raw if data is None else None
        else:
            result = os.pread(self.handle, size, offset) if data is None else None
            length = len(result) if data is None else os.pwrite(self.handle, data, offset)
        if length != size:
            raise OSError(f"short XDMA transfer: {length}/{size}")
        return result

    def close(self):
        if os.name == "nt":
            self.k.CloseHandle(self.handle)
        else:
            os.close(self.handle)


def wait_for(read, mask, timeout):
    end = time.monotonic() + timeout
    while True:
        status = read(4)
        if status & 8 or status & ~31:
            raise RuntimeError(f"accelerator fault or disconnected: {status:#x}")
        if (status & (mask | 1)) == mask:
            return
        if time.monotonic() > end:
            raise TimeoutError(f"status {status:#x}, expected {mask:#x}")
        time.sleep(0.001)


def execute(path, user, tx, rx, repeats, timeout, cpu_ns=None):
    """Report kernel clock time separately from PCIe wall time including trace retrieval."""
    report = check(path)
    g, steps = report["geometry"], report["steps"]
    if not (0 < repeats < 2**32 and 0 < timeout < 86400):
        raise ValueError("rejected data or run settings")
    payload, expected = [(path/f).read_bytes() for f in ("payload.bin", "expected.bin")]
    for data, key in ((payload,"payload_sha256"), (expected,"oracle_sha256")):
        if digest_bytes(data) != report[key]:
            raise ValueError(f"changed file {key}")
    n,m = g["rows"],g["inputs"]
    if len(expected) != steps*n*4 or len(payload) != 4*(g["banks"]*n*(n+m)+n+steps*(m+1)):
        raise ValueError("geometry and transfer length disagree")
    def read(addr):
        return struct.unpack("<I", user.transfer(addr, 4))[0]
    def write(addr, value):
        user.transfer(addr, 4, struct.pack("<I", value))
    if read(0) != MAGIC or any(read(i) != g[k] for i,k in
        ((52,"rows"), (56,"inputs"), (60,"banks"), (64,"frac"), (68,"depth"), (72,"clock"), (76,"lanes"))):
        raise ValueError("unrecognized image or geometry mismatch")
    wait_for(read, 16, timeout)
    start = time.perf_counter_ns()
    tx.transfer(0, len(payload), payload)
    sent = time.perf_counter_ns()
    if rx.transfer(0, len(payload)) != payload:
        raise RuntimeError("DDR upload readback mismatch")
    checked = time.perf_counter_ns()
    write(12,steps)
    write(16,repeats)
    write(20,int(g["clock"]*report["dt"]+1e-8))
    write(8,1)
    wait_for(read, 18, timeout)
    loaded = time.perf_counter_ns()
    write(8,2)
    wait_for(read, 22, timeout)
    ran = time.perf_counter_ns()
    if read(80) != repeats or read(40) != 0:
        raise RuntimeError("iteration count or saturation failure")
    ticks = read(24)+(read(28)<<32)
    sim = report["simulation"]
    if (ticks * sim["replays"] != sim["ticks"] * repeats
            or read(32) != sim["worst_ticks"]):
        raise RuntimeError("cycle count differs from RTL")
    # The BAR is a debug/control path. Return every state for the final replay.
    trace = b"".join(user.transfer(TRACE+i,min(4096,len(expected)-i))
                     for i in range(0,len(expected),4096))
    end = time.perf_counter_ns()
    if trace!=expected:
        bad = next(i for i,(x,y) in enumerate(zip(trace,expected)) if x!=y)//4
        raise RuntimeError(f"trace mismatch at step {bad//n}, row {bad%n}")
    results = dict(repeats=repeats,steps=steps,kernel_ticks=ticks,peak_ticks=read(32),
                   deadline_misses=read(36),saturations=read(40),fetch_ticks=read(44),
                   upload_ns=sent-start,verify_ddr_ns=checked-sent,arm_and_prefetch_ns=loaded-checked,
                   run_wall_ns=ran-loaded,readout_ns=end-ran,wall_ns=end-start,
                   kernel_ns_per_step=ticks*1e9/g["clock"]/repeats/steps,
                   trace_bytes=len(trace), model=report["name"])
    if cpu_ns is not None:
        results.update(speedup_kernel=cpu_ns/results["kernel_ns_per_step"],
                       speedup_end_to_end=cpu_ns*steps*repeats/(end-start))
    return results


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path",nargs="?",type=Path)
    parser.add_argument("--repeats",type=int,default=1)
    parser.add_argument("--timeout",type=float,default=60)
    parser.add_argument("--cpu-ns",type=float)
    parser.add_argument("--log",type=Path)
    args=parser.parse_args()
    devices=interfaces()
    if not args.path:
        print(json.dumps(devices))
        return
    if len(devices)!=1:
        parser.error(f"expected one XDMA interface, found {len(devices)}")
    handles=[]
    try:
        for key,mode in (("user","rw"),("h2c_0","w"),("c2h_0","r")):
            handles.append(Channel(devices[0]+("\\" if os.name=="nt" else "_")+key,mode))
        result=execute(args.path,*handles,args.repeats,args.timeout,args.cpu_ns)
        text=json.dumps(result,indent=2)
        print(text)
        if args.log:
            args.log.write_text(text+"\n",encoding="utf-8")
    finally:
        for handle in handles:
            handle.close()


if __name__=="__main__":
    main()
