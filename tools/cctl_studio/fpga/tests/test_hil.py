"""HIL numerical, release and XDMA contract tests. No PCIe device is opened."""

import shutil
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from fpga import build, check_release, xdma
from fpga.qualify import Geometry, prepare, quantize, replay


SMALL = Geometry(rows=2, inputs=2, banks=3, lanes=2, frac=4, depth=4)


def small_case():
    """Two banks, one state and one input, deliberately smaller than the fabric."""
    return dict(name="switch", dt=1e-6, labels=["x"], input_labels=["u"],
                matrices=np.array([[[0.5, 0.25]], [[-1., 0.5]]]), initial=np.array([1.]),
                inputs=np.array([[2.], [-2.], [0.], [1.]]), bank=np.array([0, 1, 0, 1]),
                states=np.array([[1.], [1.], [-2.], [-1.], [1.5]]))


def input_case(values):
    """x[k+1] = u[k], with x[0] = 0."""
    u = np.asarray(values, dtype=float).reshape(-1, 1)
    return dict(small_case(), matrices=np.array([[[0., 1.]]]), initial=np.zeros(1), inputs=u,
                states=np.vstack(([0.], u)), bank=np.zeros(len(u), dtype=int))


class ArithmeticTests(unittest.TestCase):
    def test_quantization_ties_and_signed_limits(self):
        np.testing.assert_array_equal(quantize([-0.375, -0.125, 0, 0.125, 0.375], 2),
                                      [-2, -1, 0, 1, 2])
        lo, hi = -(2**31), 2**31 - 1
        np.testing.assert_array_equal(quantize([lo / 4, hi / 4], 2), [lo, hi])
        for x in ((lo - 0.5) / 4, (hi + 0.5) / 4, np.nan, np.inf, -np.inf):
            with self.subTest(x=x), self.assertRaises(ValueError):
                quantize(x, 2)

    def test_dot_product_rounds_only_after_accumulation(self):
        a = np.array([[[1, 0, 1], [-1, 0, -1]]], dtype=np.int64)
        result, clips = replay(a, [1, 0], [[1]], [0], 2)
        np.testing.assert_array_equal(result, [[1, -1]])
        self.assertEqual(clips, 0)

    def test_wide_accumulator_saturates_then_feeds_back(self):
        lo, hi = -(2**31), 2**31 - 1
        a = np.zeros((2, 3, 4), dtype=np.int64)
        # Exact sums are 2**64, -2**64 + 2**33 and 2**32, respectively.
        a[0] = [[lo] * 4, [hi] * 4, [lo, lo, hi, hi]]
        np.fill_diagonal(a[1], 1 << 30)
        result, clips = replay(a, [lo] * 3, [[lo], [0]], [0, 1], 30)
        np.testing.assert_array_equal(result, [[hi, lo, 4], [hi, lo, 4]])
        self.assertEqual(clips, 2)


class QualificationTests(unittest.TestCase):
    def test_geometry_bounds(self):
        for change in (dict(rows=True), dict(inputs=0), dict(banks=-1), dict(lanes=15),
                       dict(frac=31), dict(depth=1), dict(depth=24577), dict(clock=1.5),
                       dict(banks=2**30)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                Geometry(**change)
        self.assertEqual(Geometry(depth=24576).rows * 24576 * 4, 0x100000 - 0x40000)

    def test_invalid_model_or_reference(self):
        for change in (dict(bank=[0, 1, 0, 2]), dict(bank=[0., 1., 0., 1.]),
                       dict(initial=[2.]), dict(states=np.zeros((5, 1))),
                       dict(inputs=np.full((4, 1), np.nan)), dict(dt=0), dict(dt=np.inf)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                prepare(dict(small_case(), **change), SMALL, 0.01)
        for g in (Geometry(depth=3), Geometry(banks=1)):
            with self.subTest(geometry=g), self.assertRaises(ValueError):
                prepare(small_case(), g, 0.01)

    def test_error_gate_is_inclusive(self):
        case = input_case([1 / 32, 1.])
        for limit in (0, 1, -1, np.nan, np.inf):
            with self.subTest(limit=limit), self.assertRaises(ValueError):
                prepare(case, SMALL, limit)
        report, *_ = prepare(case, SMALL, 1 / 32)
        self.assertEqual(report["peak_ratio"], 1 / 32)
        self.assertEqual(report["worst_step"], [1])
        self.assertTrue(report["passed"])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            with self.assertRaisesRegex(ValueError, "release gate"):
                build.qualify(path, case, SMALL, np.nextafter(1 / 32, 0))
            self.assertFalse((path / "payload.bin").exists())

    def test_zero_reference_must_stay_zero(self):
        report, _, expected, approx = prepare(input_case([0, 0]), SMALL, 0.001)
        self.assertEqual(report["state_scale"], [1.])
        self.assertEqual(report["input_scale"], [1.])
        self.assertEqual(report["normalized_max"], [0.])
        self.assertTrue(report["passed"])
        self.assertFalse(expected.any() or approx.any())
        # Three cancelling inputs sum to zero in double and to one LSB in Q4.
        case = dict(input_case([0]), input_labels=["a", "b", "c"], inputs=np.ones((1, 3)),
                    matrices=np.array([[[0, 1 / 32, 1 / 32, -1 / 16]]]))
        with self.assertRaisesRegex(ValueError, "zero reference"):
            prepare(case, Geometry(inputs=3, frac=4), 0.9)

    def test_payload_and_trace_little_endian_with_zero_padding(self):
        case = small_case()
        report, payload, expected, approx = prepare(case, SMALL, 0.001)
        self.assertTrue(report["passed"])
        self.assertEqual(report["state_scale"], [2.])
        self.assertEqual(report["input_scale"], [2.])
        # Inputs follow all physical state columns. Empty rows and banks stay zero.
        words = ([8, 0, 4, 0] + [0] * 4 + [-16, 0, 8, 0] + [0] * 12
                 + [8, 0] + [0, 16, 0, 1, -16, 0, 0, 0, 0, 1, 8, 0])
        self.assertEqual(payload.tobytes(), struct.pack("<38i", *words))
        self.assertEqual(expected.tobytes(), struct.pack("<8i", 8, 0, -16, 0, -8, 0, 12, 0))
        np.testing.assert_array_equal(approx, case["states"])


class FakeBar:
    """Model the control protocol and the read-only final replay trace."""

    def __init__(self, report, trace, repeats):
        geometry = report["geometry"]
        self.trace = trace
        self.readouts = []
        self.writes = []
        ticks = 31 * repeats * report["steps"]
        self.registers = {0: 0x474D5001, 4: 16, 24: ticks & 0xFFFFFFFF, 28: ticks >> 32,
                          32: 31, 36: 0, 40: 0, 44: 94, 80: repeats}
        for i, key in enumerate(("rows", "inputs", "banks", "frac", "depth", "clock", "lanes")):
            self.registers[52 + 4 * i] = geometry[key]

    def transfer(self, offset, size, data=None):
        if offset >= 0x40000 and data is None:
            self.readouts.append((offset, size))
            start = offset - 0x40000
            return self.trace[start:start + size]
        if size != 4:
            raise AssertionError("register accesses must be 32 bits")
        if data is None:
            return struct.pack("<I", self.registers[offset])
        value, = struct.unpack("<I", data)
        self.writes.append((offset, value))
        if offset == 8:
            self.registers[4] = {1: 18, 2: 22}[value]


class ReleaseAndTransferTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.out = Path(folder.name)
        self.report = build.qualify(self.out, small_case(), SMALL, 0.001)

    def mock_simulation(self):
        """Supply deterministic cycle counts; no FPGA or RTL tool is required."""
        self.report.update(rtl_passed=True, source_sha256=check_release.files(self.out),
                           simulation=dict(replays=2, ticks=62 * self.report["steps"],
                                           worst_ticks=31, late=0))
        build.write_meta(self.out, self.report)

    def channels(self, repeats=1):
        self.payload = (self.out / "payload.bin").read_bytes()
        self.user = FakeBar(self.report, (self.out / "expected.bin").read_bytes(), repeats)
        self.tx, self.rx = Mock(spec=xdma.Channel), Mock(spec=xdma.Channel)
        self.rx.transfer.return_value = self.payload

    def execute(self, repeats=1, timeout=1, cpu_ns=None):
        return xdma.execute(self.out, self.user, self.tx, self.rx, repeats, timeout, cpu_ns)

    @unittest.skipUnless(shutil.which("iverilog") and shutil.which("vvp"), "requires Icarus Verilog")
    def test_generated_rtl_matches_fixed_trace(self):
        build.simulate(self.out, self.report)
        result = check_release.check(self.out)
        self.assertEqual(result["simulation"]["replays"], 2)
        self.assertGreater(result["simulation"]["ticks"], 0)

    def test_release_requires_rtl_and_rejects_modified_sources_and_vectors(self):
        with self.assertRaises(ValueError):
            check_release.check(self.out)
        self.mock_simulation()
        self.assertEqual(check_release.check(self.out), self.report)
        for name in ("gmp_hil_axi.sv", "tb_hil.sv", "payload.bin", "expected.bin",
                     "payload.hex", "expected.hex"):
            with self.subTest(name=name):
                path = self.out / name
                original = path.read_bytes()
                path.write_bytes(bytes([original[0] ^ 1]) + original[1:])
                try:
                    with self.assertRaises(ValueError):
                        check_release.check(self.out)
                finally:
                    path.write_bytes(original)

    def test_inconsistent_hex_rejected_before_invoking_simulator(self):
        (self.out / "payload.hex").write_text("00000000\n", encoding="ascii")
        with patch.object(build.subprocess, "run") as simulator, self.assertRaises(ValueError):
            build.simulate(self.out, self.report)
        simulator.assert_not_called()

    def test_replacing_vectors_while_simulator_runs_cannot_qualify(self):
        def run(command, **kwargs):
            if command[0] == "vvp":
                (self.out / "expected.hex").write_text("00000000\n", encoding="ascii")
                kwargs["stdout"].write("PERF 248 31 0 94 21\nPASS 8 trace words\n")

        with patch.object(build.subprocess, "run", side_effect=run), self.assertRaises(ValueError):
            build.simulate(self.out, self.report)
        self.assertFalse(self.report["rtl_passed"])

    def test_release_rejects_bad_metadata(self):
        self.mock_simulation()
        for change in (dict(saturation_count=1), dict(passed=False), dict(normalized_max=[0.1]),
                       dict(steps=SMALL.depth + 1), dict(geometry=dict(vars(SMALL), clock=1_000_000))):
            with self.subTest(change=change), self.assertRaises(ValueError):
                build.write_meta(self.out, dict(self.report, **change))
                check_release.check(self.out)

    def test_invalid_simulation_counters_prevent_io(self):
        self.mock_simulation()
        self.channels()
        counters = self.report["simulation"]
        for bad in (None, {}, dict(counters, replays=0), dict(counters, worst_ticks=True),
                    dict(counters, ticks=249)):
            build.write_meta(self.out, dict(self.report, simulation=bad))
            with self.subTest(counters=bad), self.assertRaisesRegex(ValueError, "simulation"):
                self.execute()
        self.tx.transfer.assert_not_called()
        self.rx.transfer.assert_not_called()
        self.assertEqual(self.user.writes, [])

    def test_execute_reports_kernel_and_wall_times_separately(self):
        self.mock_simulation()
        repeats = 1 << 26  # The low tick register alone would undercount.
        self.channels(repeats)
        wall = 4 * repeats * 248 + 15000
        times = [0, 1000, 3000, 6000, wall - 5000, wall]
        with patch.object(xdma.time, "perf_counter_ns", side_effect=times):
            result = self.execute(repeats, cpu_ns=496)
        self.tx.transfer.assert_called_once_with(0, len(self.payload), self.payload)
        self.rx.transfer.assert_called_once_with(0, len(self.payload))
        self.assertEqual(self.user.writes, [(12, 4), (16, repeats), (20, 125), (8, 1), (8, 2)])
        self.assertEqual(self.user.readouts, [(0x40000, 32)])
        self.assertEqual(result["kernel_ticks"], 4 * repeats * 31)
        self.assertEqual(result["kernel_ns_per_step"], 248)
        self.assertEqual(result["speedup_kernel"], 2)
        self.assertEqual(result["speedup_end_to_end"], 496 * 4 * repeats / wall)
        self.assertEqual(result["wall_ns"], wall)
        self.assertEqual(result["readout_ns"], 5000)

    def test_trace_is_read_in_chunks_with_a_short_tail(self):
        self.report = build.qualify(self.out, input_case([1.] * 513), Geometry(
            rows=2, inputs=1, lanes=2, depth=513), 0.001)
        self.mock_simulation()
        self.channels()
        self.assertEqual(self.execute()["trace_bytes"], 4104)
        self.assertEqual(self.user.readouts, [(0x40000, 4096), (0x41000, 8)])

    def test_preflight_errors_prevent_all_writes(self):
        self.mock_simulation()
        for repeats, timeout in ((0, 1), (2**32, 1), (1, 0), (1, np.inf)):
            self.channels()
            with self.subTest(repeats=repeats, timeout=timeout), self.assertRaises(ValueError):
                self.execute(repeats, timeout)
            self.tx.transfer.assert_not_called()
            self.assertEqual(self.user.writes, [])
        for addr in (0, 52, 56, 60, 64, 68, 72, 76):
            self.channels()
            self.user.registers[addr] ^= 1
            with self.subTest(addr=addr), self.assertRaisesRegex(ValueError, "geometry"):
                self.execute()
            self.tx.transfer.assert_not_called()
            self.assertEqual(self.user.writes, [])

    def test_execute_rechecks_data_after_qualification_before_io(self):
        self.mock_simulation()
        self.channels()
        # Model a file replaced between release verification and DMA buffer creation.
        with patch.object(xdma, "check", return_value=self.report):
            (self.out / "payload.bin").write_bytes(self.payload[:-4])
            with self.assertRaisesRegex(ValueError, "changed file"):
                self.execute()
            self.report["payload_sha256"] = check_release.digest(self.out / "payload.bin")
            with self.assertRaisesRegex(ValueError, "length"):
                self.execute()
        self.tx.transfer.assert_not_called()
        self.assertEqual(self.user.writes, [])

    def test_ddr_mismatch_prevents_arm_and_start(self):
        self.mock_simulation()
        self.channels()
        self.rx.transfer.return_value = bytes(len(self.payload))
        with self.assertRaisesRegex(RuntimeError, "DDR upload"):
            self.execute()
        self.assertEqual(self.user.writes, [])

    def test_status_fault_and_timeout_prevent_upload(self):
        self.mock_simulation()
        for status, error in ((24, RuntimeError), (0xFFFFFFFF, RuntimeError), (17, TimeoutError)):
            self.channels()
            self.user.registers[4] = status
            with self.subTest(status=status), patch.object(xdma.time, "monotonic", side_effect=[0, 2]):
                with self.assertRaises(error):
                    self.execute()
            self.tx.transfer.assert_not_called()
            self.assertEqual(self.user.writes, [])

    def test_bad_counters_and_trace_are_rejected(self):
        self.mock_simulation()
        for addr, message in ((80, "iteration"), (40, "saturation"), (24, "cycle"), (32, "cycle")):
            self.channels()
            self.user.registers[addr] ^= 1
            with self.subTest(addr=addr), self.assertRaisesRegex(RuntimeError, message):
                self.execute()
            self.assertEqual(self.user.readouts, [])
        self.channels()
        self.user.trace = bytearray(self.user.trace)
        self.user.trace[4 * (2 * SMALL.rows + 1) + 3] ^= 1
        with self.assertRaisesRegex(RuntimeError, "step 2, row 1"):
            self.execute()


if __name__ == "__main__":
    unittest.main()
