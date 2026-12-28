#!/usr/bin/env python3
"""Comprehensive unit & integration tests for SVVP v5 (`svvpd`, `HardwareBackend`,
`svvp_client`, `svvp-ctl`, `svvp_mcp`, `host/pynq_svvp_driver`, `host/svvp_board_run`).

100% self-contained (zero hardware required, zero skipped tests).
"""

from __future__ import annotations

import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.request

import numpy as np

SERVICE_DIR = Path(__file__).resolve().parent
SVVP_ROOT = SERVICE_DIR.parent
HOST_DIR = SVVP_ROOT / "host"
sys.path.insert(0, str(SERVICE_DIR))
sys.path.insert(0, str(HOST_DIR))

import pynq_svvp_driver  # noqa: E402
import svvp_board_run  # noqa: E402
import svvp_client  # noqa: E402
import svvpd  # noqa: E402

FIXTURE_FIB_Z2 = SVVP_ROOT / "tests" / "fixtures" / "fsm2s_z2"
FIXTURE_FSM2S_DDR = SVVP_ROOT / "tests" / "fixtures" / "fsm2s_ddr"


def _write_foundry_v5_hwh(path: Path, target: str = "rfsoc4x2", clk_hz: int = 250_000_000, n_ch: int = 4) -> Path:
    if target == "pynq_z2":
        arch, board, dev, pkg, spd, design, modtype = (
            "zynq", "tul.com.tw:pynq-z2:part0:1.0", "7z020", "clg400", "-1", "svvp_pynq_z2", "svvp_mesh_z2"
        )
        ps_mod = f'<MODULE INSTANCE="ps" MODTYPE="processing_system7"><PARAMETERS><PARAMETER NAME="PCW_ACT_FPGA0_PERIPHERAL_FREQMHZ" VALUE="{clk_hz / 1e6:.6f}"/></PARAMETERS></MODULE>'
    elif target == "mesh_2x2":
        arch, board, dev, pkg, spd, design, modtype = (
            "zynq", "tul.com.tw:pynq-z2:part0:1.0", "7z020", "clg400", "-1", "svvp_2x2", "svvp_mesh_2x2"
        )
        ps_mod = f'<MODULE INSTANCE="ps" MODTYPE="processing_system7"><PARAMETERS><PARAMETER NAME="PCW_ACT_FPGA0_PERIPHERAL_FREQMHZ" VALUE="{clk_hz / 1e6:.6f}"/></PARAMETERS></MODULE>'
    else:
        arch, board, dev, pkg, spd, design, modtype = (
            "zynquplusRFSOC", "realdigital.org:rfsoc4x2:part0:1.0", "xczu48dr", "ffvg1517", "-2", "svvp_rfsoc4x2", "svvp_mesh_rfsoc"
        )
        ps_mod = f'<MODULE INSTANCE="ps" MODTYPE="zynq_ultra_ps_e"><PARAMETERS><PARAMETER NAME="PSU__CRL_APB__PL0_REF_CTRL__ACT_FREQMHZ" VALUE="{clk_hz / 1e6:.6f}"/></PARAMETERS></MODULE>'

    cmd_mods = "\n".join(
        f'<MODULE INSTANCE="cmd_dma_{i}" MODTYPE="axi_dma"/>' for i in range(n_ch)
    )
    xml = f"""<?xml version="1.0" encoding="UTF-8"?>
<EDKSYSTEM>
  <SYSTEMINFO ARCH="{arch}" BOARD="{board}" DEVICE="{dev}" NAME="{design}" PACKAGE="{pkg}" SPEEDGRADE="{spd}"/>
  <MODULES>
    {ps_mod}
    {cmd_mods}
    <MODULE INSTANCE="dma" MODTYPE="axi_dma"/>
    <MODULE INSTANCE="rsp_fifo" MODTYPE="axi_fifo_mm_s"/>
    <MODULE INSTANCE="ddr_dm" MODTYPE="axi_datamover"/>
    <MODULE INSTANCE="run_gate" MODTYPE="axi_gpio"/>
    <MODULE INSTANCE="run_clock" MODTYPE="axi_timer"/>
    <MODULE INSTANCE="svvp" MODTYPE="{modtype}" VLNV="siderix.io:siderix:{modtype}:1.0">
      <PORTS><PORT CLKFREQUENCY="{clk_hz}" DIR="I" NAME="clk" SIGIS="clk"/></PORTS>
    </MODULE>
  </MODULES>
</EDKSYSTEM>
"""
    path.write_text(xml)
    return path


# ---------------------------------------------------------------------------
# Realistic Foundry v5 Hardware Simulator Overlay (tests real `HardwareBackend`)
# ---------------------------------------------------------------------------
class FakeCmaBuffer(np.ndarray):
    """NumPy-backed CMA buffer stub tracking physical_address, flush, invalidate, free."""

    _next_phys = 0x1800_0000

    def __new__(cls, shape, dtype=np.uint32):
        obj = np.zeros(shape, dtype=dtype).view(cls)
        obj.physical_address = cls._next_phys
        cls._next_phys += max(((obj.nbytes + 4095) // 4096) * 4096, 4096)
        obj.flushed = 0
        obj.invalidated = 0
        obj.freed = False
        return obj

    def flush(self) -> None:
        self.flushed += 1

    def invalidate(self) -> None:
        self.invalidated += 1

    def freebuffer(self) -> None:
        self.freed = True


class FakeMmio:
    def __init__(self) -> None:
        self.regs: dict[int, int] = {}
        self.writes: list[tuple[int, int]] = []

    def write(self, offset: int, value: int) -> None:
        self.regs[offset] = value & 0xFFFFFFFF
        self.writes.append((offset, value & 0xFFFFFFFF))

    def read(self, offset: int) -> int:
        return self.regs.get(offset, 0)


class FakeDmaChannel:
    def __init__(self, mmio: FakeMmio, is_s2mm: bool, overlay: "FakeV5Overlay", name: str) -> None:
        self._mmio = mmio
        self.is_s2mm = is_s2mm
        self.overlay = overlay
        self.name = name
        self.idle = True
        self.error = False
        self.last_buf = None
        self.last_slice: bytes = b""
        self.resets = 0

    def start(self) -> None:
        self.idle = True
        self.error = False

    def transfer(self, buf, start: int = 0, nbytes: int | None = None) -> None:
        raw = buf.tobytes()
        end = len(raw) if nbytes is None else start + nbytes
        self.last_buf = buf
        self.last_slice = raw[start:end]
        self.idle = True
        self.overlay.on_dma_transfer(self.name, buf, start, end)


class FakeDma:
    def __init__(self, overlay: "FakeV5Overlay", name: str) -> None:
        self.mmio = FakeMmio()
        self.sendchannel = FakeDmaChannel(self, False, overlay, f"{name}.mm2s")
        self.recvchannel = FakeDmaChannel(self, True, overlay, f"{name}.s2mm")

    def read(self, off: int) -> int:
        return self.mmio.read(off)

    def write(self, off: int, val: int) -> None:
        self.mmio.write(off, val)
        if off in (svvpd.DMA_MM2S_CR, svvpd.DMA_S2MM_CR) and (val & svvpd.DMA_CR_RESET):
            # Self-clearing reset bit
            self.mmio.regs[off] = 0


class FakeRspFifo:
    def __init__(self) -> None:
        self.words: list[int] = []
        self.isr = 0
        self.ier = 0
        self.resets = 0

    def push_rsp128(self, words4: tuple[int, int, int, int]) -> None:
        self.words.extend(w & 0xFFFFFFFF for w in words4)
        self.isr |= svvpd.FIFO_RC

    def write(self, off: int, val: int) -> None:
        if off == svvpd.FIFO_RDFR and val == 0xA5:
            self.words.clear()
            self.resets += 1
        elif off == svvpd.FIFO_ISR:
            self.isr &= ~(val & 0xFFFFFFFF)
        elif off == svvpd.FIFO_IER:
            self.ier = val & 0xFFFFFFFF

    def read(self, off: int) -> int:
        if off == svvpd.FIFO_ISR:
            return self.isr
        if off == svvpd.FIFO_IER:
            return self.ier
        if off == svvpd.FIFO_RDFO:
            return len(self.words)
        if off == svvpd.FIFO_RLR:
            return 16 if len(self.words) >= 4 else len(self.words) * 4
        if off == svvpd.FIFO_RDFD:
            return self.words.pop(0) if self.words else 0
        return 0


class FakeRunClock:
    def __init__(self) -> None:
        self.regs: dict[int, int] = {}
        self.start_cc = 0
        self.done_cc = 0

    def write(self, off: int, val: int) -> None:
        if off in (svvpd.TIMER_TCSR0, svvpd.TIMER_TCSR1) and (val & svvpd.TIMER_TINT):
            self.regs[off] = (val & ~svvpd.TIMER_TINT) & 0xFFFFFFFF
        else:
            self.regs[off] = val & 0xFFFFFFFF

    def read(self, off: int) -> int:
        if off == svvpd.TIMER_TLR1:
            return self.start_cc
        if off == svvpd.TIMER_TLR0:
            return self.done_cc
        return self.regs.get(off, 0)

    def capture_start(self, cc: int) -> None:
        self.start_cc = cc & 0xFFFFFFFF
        self.regs[svvpd.TIMER_TCSR1] = self.regs.get(svvpd.TIMER_TCSR1, 0) | svvpd.TIMER_TINT

    def capture_done(self, cc: int) -> None:
        self.done_cc = cc & 0xFFFFFFFF
        self.regs[svvpd.TIMER_TCSR0] = self.regs.get(svvpd.TIMER_TCSR0, 0) | svvpd.TIMER_TINT


class FakeRunGate:
    def __init__(self, overlay: "FakeV5Overlay") -> None:
        self.val = 0
        self.edges: list[int] = []
        self.overlay = overlay

    def write(self, off: int, val: int) -> None:
        prev = self.val
        self.val = val & 1
        self.edges.append(self.val)
        if prev == 0 and self.val == 1:
            self.overlay.on_run_gate_rise()

    def read(self, off: int) -> int:
        return self.val


class FakeV5Overlay:
    """In-memory Foundry v5 overlay model exercising every HardwareBackend register/DMA path."""

    def __init__(
        self,
        n_ch: int = 4,
        clock_mhz: float = 100.0,
        trace_payload: bytes = b"",
        sim_hw_clocks: int = 6340,
        mutate_ddr: bool = True,
        force_timeout_once: bool = False,
    ) -> None:
        self.n_ch = n_ch
        self.clock_dict = {"clock0": {"enable": 1, "frequency": clock_mhz}}
        self.trace_payload = trace_payload
        self.sim_hw_clocks = sim_hw_clocks
        self.mutate_ddr = mutate_ddr
        self.force_timeout_once = force_timeout_once
        self.started = False
        self.pending_cmds: list[bytes] = []
        self.trace_buf = None
        self.trace_nbytes = 0
        self.ddr_buffers: dict[int, FakeCmaBuffer] = {}
        self.ddr_base = 0
        self.ddr_wr_cnt = 0
        self.patched_ddr_bases: list[int] = []
        self.rf: dict[int, int] = {}
        self.shmem: dict[int, int] = {}
        self.seen_runs = 0
        self.seen_pings = 0

        self.ip_dict: dict[str, dict] = {
            "dma": {},
            "rsp_fifo": {},
            "ddr_dm": {},
            "run_gate": {},
            "run_clock": {},
        }
        self.dma = FakeDma(self, "dma")
        self.rsp_fifo = FakeRspFifo()
        self.run_gate = FakeRunGate(self)
        self.run_clock = FakeRunClock()
        for i in range(n_ch):
            name = f"cmd_dma_{i}"
            self.ip_dict[name] = {}
            setattr(self, name, FakeDma(self, name))

    def track_cma(self, buf: FakeCmaBuffer) -> FakeCmaBuffer:
        self.ddr_buffers[buf.physical_address] = buf
        return buf

    def on_run_gate_rise(self) -> None:
        self.started = True
        self.run_clock.capture_start(200_000)
        queued = list(self.pending_cmds)
        self.pending_cmds.clear()
        for raw in queued:
            self._process_cmd_stream(raw)

    def on_dma_transfer(self, name: str, buf, start: int, end: int) -> None:
        if name == "dma.s2mm":
            self.trace_buf = buf
            self.trace_nbytes = end - start
        elif name.startswith("cmd_dma_"):
            raw = buf.tobytes()[start:end]
            if not self.started:
                self.pending_cmds.append(raw)
            else:
                self._process_cmd_stream(raw)

    def _process_cmd_stream(self, raw: bytes) -> None:
        saw_run = False
        for off in range(0, len(raw), 16):
            w0_lo, w0_hi, w1_lo, w1_hi = struct.unpack_from("<4I", raw, off)
            op = (w0_hi >> 24) & 0xFF
            addr = w0_lo & 0xFFFF
            if op == svvpd.CMD_PING:
                self.seen_pings += 1
                self.rsp_fifo.push_rsp128((svvpd.RSP_PONG, 0, w1_lo, w1_hi))
            elif op == svvpd.CMD_WRITE_RF:
                self.rf[addr] = w1_lo
            elif op == svvpd.CMD_WRITE_SHMEM:
                self.shmem[addr] = w1_lo
            elif op == svvpd.CMD_READ_RF:
                self.rsp_fifo.push_rsp128((svvpd.RSP_RF | (addr << 8), 0, self.rf.get(addr, 0), 0))
            elif op == svvpd.CMD_READ_SHMEM:
                self.rsp_fifo.push_rsp128((svvpd.RSP_SHMEM | (addr << 8), 0, self.shmem.get(addr, 0), 0))
            elif op == svvpd.CMD_SET_DDR_BASE:
                self.ddr_base = w1_lo
                self.ddr_wr_cnt = (w0_lo >> 8) & 0xFF
                if w1_lo != 0:
                    self.patched_ddr_bases.append(w1_lo)
            elif op in (svvpd.CMD_RUN, svvpd.CMD_RUN_PAGE):
                saw_run = True

        if saw_run:
            self.seen_runs += 1
            # Only emit RSP_DONE once per barrier release across n_ch channels
            if self.seen_runs % self.n_ch != 0:
                return
            if self.force_timeout_once:
                self.force_timeout_once = False
                return
            if self.trace_buf is not None and self.trace_nbytes > 0:
                nwords = self.trace_nbytes // 4
                src = (
                    self.trace_payload
                    if len(self.trace_payload) == self.trace_nbytes
                    else bytes(self.trace_nbytes)
                )
                self.trace_buf[:nwords] = np.frombuffer(src, dtype="<u4")
                self.dma.mmio.regs[svvpd.DMA_S2MM_LENGTH] = self.trace_nbytes
                got_hash = svvpd.trace_hash_bytes(src)
            else:
                nwords = 0
                got_hash = svvpd.trace_hash_bytes(b"")
            if self.mutate_ddr and self.ddr_base in self.ddr_buffers and self.ddr_wr_cnt > 0:
                dbuf = self.ddr_buffers[self.ddr_base]
                if len(dbuf) >= 2:
                    dbuf[0] = (int(dbuf[0]) ^ 0xA5A5_1234) & 0xFFFFFFFF
                    dbuf[1] = (int(dbuf[1]) + 0x11) & 0xFFFFFFFF
            if self.rsp_fifo.ier & svvpd.FIFO_RC:
                self.run_clock.capture_done(200_000 + self.sim_hw_clocks)
            d0 = svvpd.RSP_DONE | ((nwords & 0xFF) << 24)
            d1 = (nwords >> 8) & 0xFFFF
            d2 = got_hash & 0xFFFFFFFF
            d3 = (got_hash >> 32) & 0xFFFFFFFF
            self.rsp_fifo.push_rsp128((d0, d1, d2, d3))


def _start_mock_server(argv: list[str]) -> tuple[svvpd.SvvpHTTPServer, str, threading.Thread]:
    args = svvpd.build_arg_parser().parse_args(
        ["--mock", "--bind", "127.0.0.1", "--port", "0", "--no-disk-cache", *argv]
    )
    srv = svvpd.create_server(args)
    port = srv.server_address[1]
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv, f"http://127.0.0.1:{port}", t


def _tiny_v5_bundle(
    cycles: int = 10,
    batch_cycles: int = 10,
    stim_per_cyc: int = 0,
    trace_per_cyc: int = 1,
    has_ddr: bool = False,
    hop_lat: int | None = None,
    bidir_x: bool | None = None,
    bidir_y: bool | None = None,
    total_sends: int = 0,
    grid_x: int = 8,
    grid_y: int = 8,
    isa_version: int = 5,
    top: str = "tiny_dut",
    extra_meta: dict | None = None,
) -> tuple[dict, bytes]:
    cmds = bytearray()
    cmds.extend(struct.pack("<4I", 0, (svvpd.CMD_WRITE_IMEM << 24) | 0, 0, 0))
    if has_ddr:
        cmds.extend(struct.pack("<4I", (1 << 8) | 1, (svvpd.CMD_SET_DDR_BASE << 24) | 0, 0, 1))
    num_batches = cycles // batch_cycles
    cmds.extend(
        struct.pack(
            "<4I",
            *svvpd.pack_run_cmd(1, batch_cycles * stim_per_cyc, batch_cycles, batch_cycles * trace_per_cyc, num_batches),
        )
    )
    meta: dict = {
        "isa_version": isa_version,
        "mode": "resident",
        "top_module": top,
        "four_state": False,
        "grid_x": grid_x,
        "grid_y": grid_y,
        "num_lanes": grid_x * grid_y,
        "prog_len": 1,
        "total_sends": total_sends,
        "has_ddr_mem": has_ddr,
        "batch_cycles": batch_cycles,
        "num_batches": num_batches,
        "total_cycles": cycles,
        "num_stim": cycles * stim_per_cyc,
        "num_trace": cycles * trace_per_cyc,
    }
    if hop_lat is not None:
        meta["torus_hop_lat"] = hop_lat
    if bidir_x is not None:
        meta["bidir_x"] = bidir_x
    if bidir_y is not None:
        meta["bidir_y"] = bidir_y
    if extra_meta:
        meta.update(extra_meta)
    return meta, bytes(cmds)


class TestSvvpService(unittest.TestCase):
    def test_arx_hash_matches_checked_in_v5_fixtures(self) -> None:
        for fx in (FIXTURE_FIB_Z2, FIXTURE_FSM2S_DDR):
            meta = json.loads((fx / "program.json").read_text())
            exp_trace = (fx / "expected_trace.bin").read_bytes()
            got = f"0x{svvpd.trace_hash_bytes(exp_trace):016x}"
            self.assertEqual(got, meta["expected_hash"], f"ARX hash mismatch on {fx.name}")

    def test_foundry_v5_hwh_and_sidecar_descriptor_discovery(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            z2_hwh = _write_foundry_v5_hwh(tdp / "svvp_pynq_z2.hwh", target="pynq_z2", clk_hz=100_000_000, n_ch=4)
            caps_z2 = svvpd.parse_hwh_capabilities(z2_hwh)
            self.assertEqual(caps_z2["isa_version"], 5)
            self.assertEqual(caps_z2["grid_x"], 2)
            self.assertEqual(caps_z2["grid_y"], 4)
            self.assertEqual(caps_z2["num_lanes"], 8)
            self.assertEqual(caps_z2["imem_depth"], 4096)
            self.assertEqual(caps_z2["bank_offset"], 2048)
            self.assertEqual(caps_z2["hop_lat"], 4)
            self.assertFalse(caps_z2["bidir_x"])
            self.assertTrue(caps_z2["bidir_y"])
            self.assertEqual(caps_z2["num_cmd_channels"], 4)
            self.assertTrue(caps_z2["has_ddr"])
            self.assertTrue(caps_z2["mode1_paging"])
            self.assertTrue(caps_z2["has_run_gate"])
            self.assertTrue(caps_z2["has_run_clock"])
            self.assertAlmostEqual(caps_z2["clock_mhz"], 100.0, delta=0.01)

            rf_hwh = _write_foundry_v5_hwh(tdp / "svvp_rfsoc4x2.hwh", target="rfsoc4x2", clk_hz=249_999_954, n_ch=4)
            caps_rf = svvpd.parse_hwh_capabilities(rf_hwh)
            self.assertEqual(caps_rf["isa_version"], 5)
            self.assertEqual(caps_rf["grid_x"], 8)
            self.assertEqual(caps_rf["grid_y"], 8)
            self.assertEqual(caps_rf["imem_depth"], 4096)
            self.assertEqual(caps_rf["hop_lat"], 5)
            self.assertTrue(caps_rf["bidir_x"])
            self.assertTrue(caps_rf["bidir_y"])
            self.assertAlmostEqual(caps_rf["clock_mhz"], 250.0, delta=0.01)

            # Sidecar descriptor.json overrides .hwh defaults cleanly
            desc_path = tdp / "svvp_rfsoc4x2.descriptor.json"
            desc_path.write_text(
                json.dumps(
                    {
                        "grid_x": 8,
                        "grid_y": 10,
                        "isa_version": 5,
                        "hop_lat": 5,
                        "clock_mhz": 200.0,
                        "num_cmd_channels": 4,
                        "imem_depth": 8192,
                        "has_ddr": True,
                        "mode1_paging": True,
                    }
                )
            )
            caps_ovr = svvpd.parse_hwh_capabilities(rf_hwh)
            self.assertEqual(caps_ovr["grid_y"], 10)
            self.assertEqual(caps_ovr["num_lanes"], 80)
            self.assertEqual(caps_ovr["imem_depth"], 8192)
            self.assertEqual(caps_ovr["bank_offset"], 4096)
            self.assertAlmostEqual(caps_ovr["clock_mhz"], 200.0, delta=0.01)
            self.assertEqual(caps_ovr["descriptor_source"], "svvp_rfsoc4x2.descriptor.json")

    def test_hardware_backend_v5_run_gate_run_clock_active_ddr_and_fault_reset(self) -> None:
        """Exercises REAL `HardwareBackend` end-to-end with FakeV5Overlay + checked-in v5 fixtures."""
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            # 1. Persistent + Fresh-Overlay test on `fib_z2` (2x4, 4ch)
            z2_bit = tdp / "svvp_pynq_z2.bit"
            z2_bit.write_bytes(b"fake-z2-bitstream")
            _write_foundry_v5_hwh(tdp / "svvp_pynq_z2.hwh", target="pynq_z2", clk_hz=100_000_000, n_ch=4)
            fib_trace = (FIXTURE_FIB_Z2 / "expected_trace.bin").read_bytes()

            created_overlays: list[FakeV5Overlay] = []

            def _make_z2_ol(_bit: Path) -> FakeV5Overlay:
                ol = FakeV5Overlay(n_ch=4, clock_mhz=100.0, trace_payload=fib_trace, sim_hw_clocks=6340)
                created_overlays.append(ol)
                return ol

            def _alloc_z2(shape, dtype=np.uint32):
                buf = FakeCmaBuffer(shape, dtype=dtype)
                if created_overlays:
                    created_overlays[-1].track_cma(buf)
                return buf

            drv = pynq_svvp_driver.SvvpBoardDriver(
                z2_bit, overlay_factory=_make_z2_ol, allocator=_alloc_z2, timeout_s=5.0
            )
            try:
                # Boot certification sent 2 CMD_PINGs and raised run_gate
                self.assertEqual(created_overlays[0].seen_pings, 2)
                self.assertEqual(created_overlays[0].run_gate.edges[0], 1)

                # Cold resident run
                r1 = drv.run_program_dir(FIXTURE_FIB_Z2, verify=True, fresh_overlay=False)
                self.assertTrue(r1["verified"])
                self.assertEqual(r1["verification_status"], "verified")
                self.assertFalse(r1["imem_cache_hit"])
                self.assertEqual(r1["hw_clocks"], 6340)
                self.assertTrue(r1["hw_clock_captured"])
                self.assertGreater(r1["hw_eff_khz"], 1000.0)
                self.assertEqual(r1["mismatches"], 0)
                self.assertEqual(r1["trap"], 0)

                # Warm IMEM cache hit reuses resident IMEM & toggles run_gate 0->1 for timer capture
                r2 = drv.run_program_dir(FIXTURE_FIB_Z2, verify=True, fresh_overlay=False)
                self.assertTrue(r2["verified"])
                self.assertTrue(r2["imem_cache_hit"])
                self.assertEqual(r2["hw_clocks"], 6340)

                # Fresh-overlay isolated mode (svvp_board_run.py protocol: run_gate=0 while arming DMAs, then 1)
                r3 = drv.run_program_dir(FIXTURE_FIB_Z2, verify=True, fresh_overlay=True)
                self.assertTrue(r3["verified"])
                self.assertEqual(len(created_overlays), 2)
                self.assertEqual(created_overlays[-1].run_gate.edges, [1])
                self.assertEqual(r3["hw_clocks"], 6340)

                # Timeout on rsp_fifo -> dumps diagnostics, resets all DMAs, recovers via CMD_PING!
                created_overlays[-1].force_timeout_once = True
                with self.assertRaises(TimeoutError):
                    drv.run_program_dir(FIXTURE_FIB_Z2, verify=True, fresh_overlay=False, timeout_s=0.05)
                self.assertFalse(drv.backend.faulted)
                self.assertGreaterEqual(created_overlays[-1].seen_pings, 2)
                # Confirm DMA reset (0x4) was issued to cmd_dma_0..3 & dma
                for i in range(4):
                    writes = getattr(created_overlays[-1], f"cmd_dma_{i}").mmio.writes
                    self.assertTrue(any(off == svvpd.DMA_MM2S_CR and (v & svvpd.DMA_CR_RESET) for off, v in writes))
            finally:
                drv.close()

            # 2. Active DDR DUT Memory Portal test on `fsm2s_ddr` (2x2, 2ch, CMD_SET_DDR_BASE patching + post-fence readback!)
            m22_bit = tdp / "svvp_2x2.bit"
            m22_bit.write_bytes(b"fake-2x2-bitstream")
            _write_foundry_v5_hwh(tdp / "svvp_2x2.hwh", target="mesh_2x2", clk_hz=100_000_000, n_ch=2)
            ddr_trace = (FIXTURE_FSM2S_DDR / "expected_trace.bin").read_bytes()
            ddr_overlays: list[FakeV5Overlay] = []

            def _make_ddr_ol(_bit: Path) -> FakeV5Overlay:
                ol = FakeV5Overlay(n_ch=2, clock_mhz=100.0, trace_payload=ddr_trace, sim_hw_clocks=31044, mutate_ddr=True)
                ddr_overlays.append(ol)
                return ol

            def _alloc_ddr(shape, dtype=np.uint32):
                buf = FakeCmaBuffer(shape, dtype=dtype)
                if ddr_overlays:
                    ddr_overlays[-1].track_cma(buf)
                return buf

            summary = svvp_board_run.run_fixtures(
                m22_bit,
                [FIXTURE_FSM2S_DDR],
                repeats=2,
                fresh_overlay=True,
                overlay_factory=_make_ddr_ol,
                allocator=_alloc_ddr,
            )
            self.assertTrue(summary["ok"])
            fx_res = summary["fixtures"][0]
            self.assertEqual(fx_res["passed_runs"], 2)
            self.assertEqual(fx_res["min_hw_clocks"], 31044)
            run0 = fx_res["runs"][0]
            self.assertTrue(run0["has_ddr_mem"])
            self.assertGreaterEqual(run0["ddr_patched_cmds"], 2)  # Patched across BOTH cmd channels!
            self.assertGreater(run0["ddr_changed_words"], 0)  # Post-fence DDR readback confirmed writes!
            self.assertTrue(run0["ddr_write_ok"])
            self.assertEqual(len(ddr_overlays[-1].patched_ddr_bases), 2)

            # 3. Mode 1 Paged execution (`CMD_RUN_PAGE`) on HardwareBackend (2x4, 4ch)
            paged_dir = tdp / "paged_fx"
            paged_dir.mkdir()
            paged_trace = struct.pack("<4I", 0x11, 0x22, 0x33, 0x44)
            paged_hash = f"0x{svvpd.trace_hash_bytes(paged_trace):016x}"
            paged_cmds = (
                struct.pack("<4I", 0, (svvpd.CMD_WRITE_IMEM << 24) | 0, 0, 0)
                + struct.pack("<4I", 1, (svvpd.CMD_RUN_PAGE << 24) | 0x1F, 4 << 16, 4)
            )
            (paged_dir / "cmds.bin").write_bytes(paged_cmds)
            (paged_dir / "stim.bin").write_bytes(b"")
            (paged_dir / "expected_trace.bin").write_bytes(paged_trace)
            (paged_dir / "program.json").write_text(
                json.dumps(
                    {
                        "isa_version": 5, "mode": "paged", "top_module": "paged_dut", "four_state": False,
                        "grid_x": 2, "grid_y": 4, "num_lanes": 8, "prog_len": 5000, "imem_depth": 4096,
                        "imem_page_len": 2048, "total_sends": 4, "torus_hop_lat": 4, "batch_cycles": 1,
                        "num_batches": 4, "total_cycles": 4, "num_stim": 0, "num_trace": 4,
                        "expected_hash": paged_hash,
                    }
                )
            )
            paged_ols: list[FakeV5Overlay] = []

            def _make_pg_ol(_bit: Path) -> FakeV5Overlay:
                ol = FakeV5Overlay(n_ch=4, clock_mhz=100.0, trace_payload=paged_trace, sim_hw_clocks=42000)
                paged_ols.append(ol)
                return ol

            drv_pg = pynq_svvp_driver.SvvpBoardDriver(
                z2_bit, overlay_factory=_make_pg_ol, allocator=lambda shape, dtype=np.uint32: FakeCmaBuffer(shape, dtype=dtype)
            )
            try:
                rp = drv_pg.run_program_dir(paged_dir, verify=True, fresh_overlay=False)
                self.assertTrue(rp["verified"])
                self.assertEqual(rp["mode"], "paged")
                self.assertEqual(rp["tier"], "tier1-ddr-imem")
                self.assertEqual(rp["hw_clocks"], 42000)
                self.assertTrue(rp["hw_clock_captured"])
            finally:
                drv_pg.close()

    def test_strict_v5_hardware_descriptor_gate_and_post_reload(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            z2_hwh = _write_foundry_v5_hwh(tdp / "svvp_pynq_z2.hwh", target="pynq_z2", clk_hz=100_000_000, n_ch=4)
            rf_hwh = _write_foundry_v5_hwh(tdp / "svvp_rfsoc4x2.hwh", target="rfsoc4x2", clk_hz=250_000_000, n_ch=4)
            rf_hwh.with_suffix(".bit").write_bytes(b"mock-rf-bit")

            srv, url, _ = _start_mock_server(["--hwh", str(z2_hwh)])
            try:
                cli = svvp_client.SvvpClient()
                # 1. ISA v4 program rejected on ISA v5 board
                m_v4, c_v4 = _tiny_v5_bundle(grid_x=2, grid_y=4, isa_version=4, top="old_v4")
                with self.assertRaises(svvp_client.SvvpHttpError) as ctx_v4:
                    cli.upload_program(url, svvpd.compute_program_hash(m_v4, [c_v4]), m_v4, [c_v4])
                self.assertEqual(ctx_v4.exception.status, 400)
                self.assertEqual(ctx_v4.exception.body.get("code"), "incompatible_hardware")

                # 2. bidir_x=True rejected on Z2 (bidir_x=False)
                m_bx, c_bx = _tiny_v5_bundle(grid_x=2, grid_y=4, hop_lat=4, bidir_x=True, total_sends=8, top="bx_dut")
                with self.assertRaises(svvp_client.SvvpHttpError) as ctx_bx:
                    cli.upload_program(url, svvpd.compute_program_hash(m_bx, [c_bx]), m_bx, [c_bx])
                self.assertEqual(ctx_bx.exception.status, 400)

                # 3. hop_lat=5 rejected on Z2 (hop_lat=4)
                m_h5, c_h5 = _tiny_v5_bundle(grid_x=2, grid_y=4, hop_lat=5, total_sends=8, top="h5_dut")
                with self.assertRaises(svvp_client.SvvpHttpError) as ctx_h5:
                    cli.upload_program(url, svvpd.compute_program_hash(m_h5, [c_h5]), m_h5, [c_h5])
                self.assertEqual(ctx_h5.exception.status, 400)

                # 4. Upload valid Z2 v5 program, run it, then /reload to RFSoC 8x8 -> cached run rejected!
                m_ok, c_ok = _tiny_v5_bundle(grid_x=2, grid_y=4, hop_lat=4, bidir_y=True, total_sends=8, top="z2_ok")
                h_ok = svvpd.compute_program_hash(m_ok, [c_ok])
                cli.upload_program(url, h_ok, m_ok, [c_ok])
                self.assertEqual(cli.run(url, h_ok)["status"], "ok")

                cli.reload(url, bitstream=str(rf_hwh.with_suffix(".bit")), hwh=str(rf_hwh))
                st = cli.get_program(url, h_ok)
                assert st is not None
                self.assertFalse(st["compatible_with_active_overlay"])
                with self.assertRaises(svvp_client.SvvpHttpError) as ctx_rel:
                    cli.run(url, h_ok)
                self.assertEqual(ctx_rel.exception.status, 400)
                self.assertEqual(ctx_rel.exception.body.get("code"), "incompatible_hardware")
            finally:
                srv.shutdown()
                srv.server_close()

    def test_ddr_constraints_and_batch_endpoint(self) -> None:
        srv, url, _ = _start_mock_server(
            [
                "--mock-board", "rfsoc4x2", "--mock-grid", "8x8", "--mock-imem-depth", "4096",
                "--mock-num-cmd-dmas", "4", "--mock-has-ddr-imem", "--mock-has-ddr-mem",
                "--mock-fclk-mhz", "250.0", "--mock-hop-latency", "5",
            ]
        )
        try:
            cli = svvp_client.SvvpClient()
            ddr_meta, ddr_cmds = _tiny_v5_bundle(
                cycles=64, batch_cycles=1, stim_per_cyc=1, trace_per_cyc=1, has_ddr=True, top="ddr4k",
                extra_meta={
                    "ddr_rd_cnt": 1, "ddr_wr_cnt": 1, "ddr_phase1_len": 31,
                    "execution_constraints": {
                        "total_cycles": 64, "num_batches": 64, "batch_cycles": 1,
                        "max_cycles_per_batch": 1, "ddr_requires_single_cycle_batch": True,
                        "stim_words_per_cycle": 1, "trace_words_per_cycle": 1, "expected_trace_words": 64,
                    },
                },
            )
            ddr_init = struct.pack("<4I", 1, 2, 3, 4)
            dh = svvpd.compute_program_hash(ddr_meta, [ddr_cmds], ddr_init=ddr_init)
            cli.upload_program(url, dh, ddr_meta, [ddr_cmds], ddr_init_bytes=ddr_init)

            r_ddr = cli.run(url, dh, stim_bytes=bytes(64 * 4))
            self.assertEqual(r_ddr["total_cycles"], 64)
            self.assertEqual(r_ddr["mock_patched_ddr_base"], 0x40000000)
            self.assertEqual(r_ddr["ddr_patched_cmds"], 4)  # Broadcast to all 4 channels!

            with self.assertRaises(svvp_client.SvvpHttpError) as ctx:
                cli.run(url, dh, stim_bytes=bytes(128 * 4), cycles=128)
            self.assertEqual(ctx.exception.status, 400)

            # POST /batch with 2 jobs (cached DDR + non-DDR bundle)
            nd_meta, nd_cmds = _tiny_v5_bundle(
                cycles=10, batch_cycles=10, stim_per_cyc=1, trace_per_cyc=1, has_ddr=False, top="nd_dut",
                extra_meta={
                    "execution_constraints": {
                        "total_cycles": 10, "num_batches": 1, "batch_cycles": 10,
                        "max_cycles_per_batch": 10, "ddr_requires_single_cycle_batch": False,
                        "stim_words_per_cycle": 1, "trace_words_per_cycle": 1, "expected_trace_words": 10,
                    }
                },
            )
            nh = svvpd.compute_program_hash(nd_meta, [nd_cmds])
            cli.upload_program(url, nh, nd_meta, [nd_cmds])
            batch_res = cli.batch(
                url,
                [
                    {"program_hash": dh, "stim_b64": "A" * 0 if False else __import__("base64").b64encode(bytes(64 * 4)).decode()},
                    {"program_hash": nh, "stim_b64": __import__("base64").b64encode(bytes(20 * 4)).decode(), "cycles": 20},
                ],
            )
            self.assertEqual(batch_res["status"], "ok")
            self.assertEqual(batch_res["completed"], 2)
            self.assertEqual(batch_res["failed"], 0)
            self.assertEqual(batch_res["results"][1]["result"]["total_cycles"], 20)
        finally:
            srv.shutdown()
            srv.server_close()

    def test_concurrent_nonblocking_health_status_and_fault_recovery(self) -> None:
        srv, url, _ = _start_mock_server(["--mock-grid", "8x8", "--mock-imem-depth", "4096"])
        try:
            cli = svvp_client.SvvpClient()
            meta, cmds = _tiny_v5_bundle(cycles=10, batch_cycles=10, top="slow_dut")
            ph = svvpd.compute_program_hash(meta, [cmds])
            cli.upload_program(url, ph, meta, [cmds])

            srv.service.backend.simulate_delay_s = 0.35
            run_done = threading.Event()

            def _worker() -> None:
                cli.run(url, ph)
                run_done.set()

            wt = threading.Thread(target=_worker)
            wt.start()
            time.sleep(0.06)
            t0 = time.perf_counter()
            st_busy = cli.status(url)
            dt = time.perf_counter() - t0
            self.assertLess(dt, 0.15)
            self.assertEqual(st_busy["state"], "BUSY")
            self.assertEqual(st_busy["active_job"], ph)
            self.assertIn("capabilities", st_busy)
            wt.join(timeout=5.0)
            self.assertTrue(run_done.is_set())
            srv.service.backend.simulate_delay_s = 0.0

            srv.service.backend.simulate_dma_timeout = True
            srv.service.backend.simulate_recovery_succeeds = True
            with self.assertRaises(svvp_client.SvvpHttpError) as ctx_to:
                cli.run(url, ph)
            self.assertEqual(ctx_to.exception.status, 504)
            self.assertEqual(cli.health(url)["state"], "READY")

            srv.service.backend.simulate_dma_timeout = True
            srv.service.backend.simulate_recovery_succeeds = False
            with self.assertRaises(svvp_client.SvvpHttpError):
                cli.run(url, ph)
            self.assertEqual(cli.health(url)["state"], "FAULTED")
            with self.assertRaises(svvp_client.SvvpHttpError) as ctx_503:
                cli.run(url, ph)
            self.assertEqual(ctx_503.exception.status, 503)

            srv.service.backend.simulate_recovery_succeeds = True
            self.assertEqual(cli.recover(url)["status"], "recovered")
            self.assertEqual(cli.health(url)["state"], "READY")
        finally:
            srv.shutdown()
            srv.server_close()

    def test_atomic_cache_honest_mock_traps_and_security_controls(self) -> None:
        with tempfile.TemporaryDirectory() as cache_td:
            cache = svvpd.ProgramLruCache(max_programs=4, max_bytes=256, disk_dir=Path(cache_td))
            meta_s, cmds_s = _tiny_v5_bundle(cycles=10, batch_cycles=10, top="atomic_dut")
            im, st, rc = svvpd.split_cmds_bytes(cmds_s)
            art = svvpd.ProgramArtifact(
                program_hash="atomic_hash_1", meta=meta_s, mode="resident",
                imem_channels=(im,), state_channels=(st,), run_cmds=(rc,), size_bytes=len(im) + len(st),
            )
            cache.put(art)
            self.assertTrue((Path(cache_td) / "atomic_hash_1" / "manifest.json").is_file())
            cache2 = svvpd.ProgramLruCache(max_programs=4, max_bytes=256, disk_dir=Path(cache_td))
            self.assertIsNotNone(cache2.get("atomic_hash_1"))
            with self.assertRaises(svvpd.PayloadTooLargeError):
                cache.put(
                    svvpd.ProgramArtifact(
                        program_hash="too_big", meta=meta_s, mode="resident",
                        imem_channels=(bytes(512),), state_channels=(b"",), run_cmds=(rc,), size_bytes=512,
                    )
                )

        with tempfile.TemporaryDirectory() as allowed_dir:
            srv, url, _ = _start_mock_server(
                [
                    "--mock-grid", "2x4", "--mock-imem-depth", "4096", "--mock-num-cmd-dmas", "4",
                    "--mock-has-ddr-imem", "--mock-has-ddr-mem", "--mock-hop-latency", "4",
                    "--auth-token", "test-secret-token", "--max-body-mb", "1",
                    "--allowed-bitstream-dir", allowed_dir,
                ]
            )
            try:
                with urllib.request.urlopen(f"{url}/health", timeout=5) as resp:
                    self.assertEqual(resp.headers.get("X-SVVP-Schema"), svvpd.PROTOCOL_SCHEMA_VERSION)
                    self.assertTrue(json.loads(resp.read().decode("utf-8"))["auth_enabled"])

                unauth = svvp_client.SvvpClient(auth_token="")
                auth = svvp_client.SvvpClient(auth_token="test-secret-token")
                m1, c1 = _tiny_v5_bundle(grid_x=2, grid_y=4, top="auth_dut")

                with self.assertRaises(svvp_client.SvvpHttpError) as c401:
                    unauth.run_bundle(url, meta=m1, cmds_channels=[c1])
                self.assertEqual(c401.exception.status, 401)

                # Honest mock reporting on checked-in fib_z2 fixture
                res_fx = svvp_client.run_program_dir(FIXTURE_FIB_Z2, servers=[url], repeat=2, verify=True, client=auth)
                self.assertTrue(res_fx["mock"])
                self.assertFalse(res_fx["verified"])
                self.assertEqual(res_fx["verification_status"], "mock_unverified")
                self.assertFalse(res_fx["runs"][0]["imem_cache_hit"])
                self.assertTrue(res_fx["runs"][1]["imem_cache_hit"])
                with self.assertRaises(RuntimeError) as ctx_hw:
                    svvp_client.run_program_dir(FIXTURE_FIB_Z2, servers=[url], require_real_hw=True, client=auth)
                self.assertIn("mock_board_rejected", str(ctx_hw.exception))

                # Reload confinement (403 outside, 200 inside) + body limit (413)
                with self.assertRaises(svvp_client.SvvpHttpError) as c403:
                    auth.reload(url, bitstream="/tmp/outside_evil.bit")
                self.assertEqual(c403.exception.status, 403)
                ok_bit = Path(allowed_dir) / "ok.bit"
                ok_bit.write_bytes(b"mock")
                self.assertEqual(auth.reload(url, bitstream=str(ok_bit))["status"], "reloaded")
                st_413, _ = auth._request("POST", url, "/run_bundle", payload={"meta": m1, "cmds_b64": "A" * (2 << 20)})
                self.assertEqual(st_413, 413)

                # Trap / bad trace count -> failed
                h1 = svvpd.compute_program_hash(m1, [c1])
                auth.upload_program(url, h1, m1, [c1])
                srv.service.backend.simulate_trap = 7
                self.assertEqual(auth.run(url, h1)["verification_status"], "failed")
                srv.service.backend.simulate_trap = 0
                srv.service.backend.simulate_bad_trace_count = 3
                self.assertEqual(auth.run(url, h1)["verification_status"], "failed")
                srv.service.backend.simulate_bad_trace_count = None
            finally:
                srv.shutdown()
                srv.server_close()

    def test_multi_board_router_cli_standalone_driver_and_mcp(self) -> None:
        s_z2, u_z2, _ = _start_mock_server(
            ["--mock-board", "pynq-z2", "--mock-grid", "2x4", "--mock-imem-depth", "4096",
             "--mock-num-cmd-dmas", "4", "--mock-has-ddr-mem", "--mock-fclk-mhz", "100", "--mock-hop-latency", "4"]
        )
        s_rf, u_rf, _ = _start_mock_server(
            ["--mock-board", "rfsoc4x2", "--mock-grid", "8x8", "--mock-imem-depth", "4096",
             "--mock-num-cmd-dmas", "4", "--mock-has-ddr-imem", "--mock-has-ddr-mem",
             "--mock-fclk-mhz", "250", "--mock-hop-latency", "5"]
        )
        try:
            # Multi-board routing
            c_small = svvp_client.select_worker([u_rf, u_z2], svvp_client.JobRequirements(prog_len=2000, num_lanes=8))
            assert isinstance(c_small, svvp_client.SelectedWorker)
            self.assertEqual(c_small.caps["board"], "pynq-z2")
            c_paged = svvp_client.select_worker(
                [u_rf, u_z2],
                svvp_client.JobRequirements(prog_len=12000, grid_x=8, grid_y=8, num_lanes=64, total_sends=50, hop_latency=5, bank_offset=2048),
            )
            assert isinstance(c_paged, svvp_client.SelectedWorker)
            self.assertEqual(c_paged.caps["board"], "rfsoc4x2")
            self.assertEqual(c_paged.mode, "paged")

            # svvp-ctl CLI: health, status, caps, inspect, batch
            ctl_bin = SERVICE_DIR / "svvp-ctl"
            p_h = subprocess.run([str(ctl_bin), "health", "--server", u_rf], capture_output=True, text=True, check=True)
            self.assertEqual(json.loads(p_h.stdout)["board"], "rfsoc4x2")
            p_st = subprocess.run([str(ctl_bin), "status", "--server", u_rf], capture_output=True, text=True, check=True)
            self.assertIn("capabilities", json.loads(p_st.stdout))
            p_ins = subprocess.run([str(ctl_bin), "inspect", str(FIXTURE_FIB_Z2)], capture_output=True, text=True, check=True)
            ins_obj = json.loads(p_ins.stdout)
            self.assertTrue(ins_obj["expected_trace_hash_check"])
            p_bat = subprocess.run(
                [str(ctl_bin), "batch", "--server", u_z2, str(FIXTURE_FIB_Z2)], capture_output=True, text=True, check=True
            )
            self.assertEqual(json.loads(p_bat.stdout)["completed"], 1)

            # Standalone CLI: `python3 -m host.pynq_svvp_driver --mock` & `host/svvp_board_run.py --mock`
            with tempfile.TemporaryDirectory() as td:
                z2_hwh = _write_foundry_v5_hwh(Path(td) / "svvp_pynq_z2.hwh", target="pynq_z2", clk_hz=100_000_000, n_ch=4)
                p_mod = subprocess.run(
                    [sys.executable, "-m", "host.pynq_svvp_driver", "--mock", "--hwh", str(z2_hwh), "--program", str(FIXTURE_FIB_Z2)],
                    cwd=str(SVVP_ROOT), capture_output=True, text=True, check=True,
                )
                self.assertEqual(json.loads(p_mod.stdout)["isa_version"], 5)
                p_br = subprocess.run(
                    [sys.executable, str(HOST_DIR / "svvp_board_run.py"), str(z2_hwh.with_suffix(".bit")), "1", str(FIXTURE_FIB_Z2), "--hwh", str(z2_hwh), "--mock"],
                    capture_output=True, text=True, check=True,
                )
                self.assertIn("[OVERALL] ALL PASS", p_br.stdout)

            # MCP stdio JSON-RPC 2.0 (newline + Content-Length framing)
            mcp_bin = SERVICE_DIR / "svvp_mcp.py"
            reqs = [
                {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
                {"jsonrpc": "2.0", "method": "notifications/initialized"},
                {"jsonrpc": "2.0", "id": 2, "method": "tools/list"},
                {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "svvp_health", "arguments": {"server": u_rf}}},
                {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "svvp_status", "arguments": {"server": u_rf}}},
                {"jsonrpc": "2.0", "id": 5, "method": "tools/call", "params": {"name": "svvp_inspect", "arguments": {"target": str(FIXTURE_FIB_Z2)}}},
                {"jsonrpc": "2.0", "id": 6, "method": "tools/call", "params": {"name": "svvp_recover", "arguments": {"server": u_rf}}},
            ]
            p_nl = subprocess.run(
                [str(mcp_bin)], input="\n".join(json.dumps(r) for r in reqs) + "\n", capture_output=True, text=True, check=True
            )
            resps = [json.loads(line) for line in p_nl.stdout.strip().splitlines()]
            self.assertEqual([r["id"] for r in resps], [1, 2, 3, 4, 5, 6])
            tool_names = {t["name"] for t in resps[1]["result"]["tools"]}
            self.assertTrue(
                {"svvp_health", "svvp_status", "svvp_caps", "svvp_compile", "svvp_inspect", "svvp_batch", "svvp_recover", "svvp_verify", "svvp_bench"}.issubset(tool_names)
            )
            self.assertFalse(resps[4]["result"]["isError"])
            self.assertTrue(json.loads(resps[4]["result"]["content"][0]["text"])["expected_trace_hash_check"])

            framed_in = bytearray()
            for r in (reqs[0], reqs[3]):
                body = json.dumps(r).encode("utf-8")
                framed_in.extend(f"Content-Length: {len(body)}\r\n\r\n".encode("ascii") + body)
            p_cl = subprocess.run([str(mcp_bin)], input=bytes(framed_in), capture_output=True, check=True)
            self.assertIn(b"Content-Length:", p_cl.stdout)
            self.assertIn(b"rfsoc4x2", p_cl.stdout)
        finally:
            for s in (s_z2, s_rf):
                s.shutdown()
                s.server_close()

    def test_resident_multibatch_run_page_and_arbitrary_cycles_override(self) -> None:
        # 1. split_cmds_bytes must NEVER leak CMD_RUN_PAGE into state_cmds
        imem_cmd = struct.pack("<4I", 0, (svvpd.CMD_WRITE_IMEM << 24) | 0, 0x11, 0x22)
        rf_cmd = struct.pack("<4I", 1, (svvpd.CMD_WRITE_RF << 24) | 0, 0x33, 0)
        seq_b, n_b = svvpd.pack_resident_page_seq(
            prog_len=146, stim_per_cyc=14, trace_per_cyc=14, cycles=1024, max_batch_cycles=146, warmup_steps=32
        )
        self.assertEqual(n_b, 8)
        self.assertEqual(len(seq_b), 8 * 16)
        im_b, st_b, rc = svvpd.split_cmds_bytes(imem_cmd + rf_cmd + seq_b)
        self.assertEqual(im_b, imem_cmd)
        self.assertEqual(st_b, rf_cmd)
        self.assertIsNone(rc)
        self.assertEqual(svvpd.extract_run_cmds_bytes(imem_cmd + rf_cmd + seq_b), seq_b)

        # 2. resolve_execution_plan synthesizes resident CMD_RUN_PAGE sequence for non-multiple cycles_override
        meta_48, _ = _tiny_v5_bundle(
            grid_x=2, grid_y=4, cycles=48, batch_cycles=48, stim_per_cyc=19, trace_per_cyc=19, top="sha_override",
            extra_meta={
                "prog_len": 450,
                "execution_constraints": {
                    "total_cycles": 48, "num_batches": 1, "batch_cycles": 48, "max_cycles_per_batch": 107,
                    "ddr_requires_single_cycle_batch": False, "paged_requires_single_cycle_batch": False,
                    "stim_words_per_cycle": 19, "trace_words_per_cycle": 19,
                    "expected_stim_words": 48 * 19, "expected_trace_words": 48 * 19,
                },
            },
        )
        plan_rc, tot_cyc, num_b, exp_s, exp_t, is_ovr = svvpd.resolve_execution_plan(
            meta_48, None, 1024, 2048, "resident", has_run_seq=False
        )
        self.assertTrue(is_ovr)
        self.assertEqual((tot_cyc, num_b, exp_s, exp_t), (1024, 10, 1024 * 19, 1024 * 19))
        self.assertIsInstance(plan_rc, bytes)
        self.assertEqual(len(plan_rc), 10 * 16)

        # 3. Sidecar has_ddr_imem=False must NOT suppress Z2 preset mode1_paging=True
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            z2_hwh = _write_foundry_v5_hwh(tdp / "svvp_pynq_z2.hwh", target="pynq_z2", clk_hz=100_000_000, n_ch=4)
            (tdp / "descriptor.json").write_text(json.dumps({"board": "pynq_z2", "has_ddr_imem": False}))
            caps = svvpd.parse_hwh_capabilities(z2_hwh)
            self.assertTrue(caps["mode1_paging"])

    def test_audit_regressions_partial_batch_batch_fail_mcp_and_guards(self) -> None:
        import base64
        import os

        # 1. H1: HardwareBackend.execute with fresh_overlay=False and compiler-emitted run_seq_channels (n_ch=4)
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            bit = tdp / "svvp_rfsoc4x2.bit"
            bit.write_bytes(b"fake-rfsoc-bit")
            _write_foundry_v5_hwh(tdp / "svvp_rfsoc4x2.hwh", target="rfsoc4x2", clk_hz=250_000_000, n_ch=4)
            imem_cmd = struct.pack("<4I", 0, (svvpd.CMD_WRITE_IMEM << 24) | 0, 0x11, 0x22)
            seq_b, _ = svvpd.pack_resident_page_seq(
                prog_len=660, stim_per_cyc=10, trace_per_cyc=5, cycles=1024, max_batch_cycles=204, warmup_steps=80
            )
            fake_trace = struct.pack("<5120I", *([0x12345678] * 5120))
            ovr = FakeV5Overlay(n_ch=4, clock_mhz=250.0, trace_payload=fake_trace, sim_hw_clocks=708_000)
            be = svvpd.HardwareBackend(
                bit,
                overlay_factory=lambda _p: ovr,
                allocator=lambda shape, dtype: ovr.track_cma(FakeCmaBuffer(shape, dtype)),
            )
            try:
                meta = {
                    "top_module": "partial_batch_aes",
                    "four_state": False,
                    "grid_x": 8,
                    "grid_y": 8,
                    "num_lanes": 64,
                    "prog_len": 660,
                    "total_cycles": 1024,
                    "num_batches": 6,
                    "batch_cycles": 204,
                    "stim_words_per_cycle": 10,
                    "trace_words_per_cycle": 5,
                    "num_stim": 10240,
                    "num_trace": 5120,
                    "mode": "resident",
                    "num_cmd_channels": 4,
                    "hardware_descriptor": {
                        "isa_version": 5, "grid_x": 8, "grid_y": 8, "num_lanes": 64,
                        "imem_depth": 4096, "hop_latency": 5, "cmd_channels": 4,
                        "bidir_x": True, "bidir_y": True, "has_ddr": False, "mode1_paging": True,
                    },
                }
                art = svvpd.ProgramArtifact(
                    program_hash=svvpd.compute_program_hash(meta, [imem_cmd + seq_b] * 4),
                    meta=meta,
                    mode="resident",
                    imem_channels=(imem_cmd,) * 4,
                    state_channels=(b"",) * 4,
                    run_cmds=(None,) * 4,
                    run_seq_channels=(seq_b,) * 4,
                    size_bytes=len(imem_cmd + seq_b) * 4,
                )
                res = be.execute(
                    entry=art,
                    stim_bytes=bytes(10240 * 4),
                    run_cmd=None,
                    total_cycles=1024,
                    num_batches=6,
                    expected_stim_words=10240,
                    expected_trace_words=5120,
                    clear_mem=True,
                    force_reload_imem=False,
                    return_trace=False,
                    fresh_overlay=False,
                )
                self.assertEqual(res["trap"], 0)
                self.assertEqual(res["total_cycles"], 1024)
                self.assertTrue(res["hw_clock_captured"])
            finally:
                be.close()

        # 2. H2 / M7 / M9: Batch verification failure stops on error, NaN timeout rejected, hash mismatch rejected
        mock_be = svvpd.MockBackend(grid="2x4", imem_depth=4096, num_cmd_dmas=4)
        mock_be.is_mock = False
        mock_be.caps["mock"] = False
        svc = svvpd.SvvpService(mock_be, svvpd.ProgramLruCache(disk_dir=None))
        srv = svvpd.SvvpHTTPServer(("127.0.0.1", 0), svc)
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        try:
            url = f"http://127.0.0.1:{srv.server_port}"
            cli = svvp_client.SvvpClient()
            m1, c1 = _tiny_v5_bundle(grid_x=2, grid_y=4, top="batch_fail_t", cycles=4, batch_cycles=4)
            h1 = svvpd.compute_program_hash(m1, [c1])
            with self.assertRaises(svvp_client.SvvpHttpError) as ctx_bad_h:
                cli.upload_program(url, "deadbeef00000000", m1, [c1])
            self.assertEqual(ctx_bad_h.exception.status, 400)
            cli.upload_program(url, h1, m1, [c1])

            st_nan, _ = cli._request("POST", url, "/run", payload={"program_hash": h1, "stim_b64": base64.b64encode(bytes(16)).decode(), "timeout_s": float("nan")})
            self.assertEqual(st_nan, 400)

            b_res = cli.batch(
                url,
                jobs=[
                    {"program_hash": h1, "stim_b64": base64.b64encode(bytes(16)).decode(), "verify_expected_hash": "0x1111111111111111"},
                    {"program_hash": h1, "stim_b64": base64.b64encode(bytes(16)).decode(), "verify_expected_hash": "0x2222222222222222"},
                ],
                stop_on_error=True,
            )
            self.assertEqual(b_res["status"], "partial_failure")
            self.assertEqual(b_res["failed"], 1)
            self.assertEqual(b_res["completed"], 0)
            self.assertEqual(len(b_res["results"]), 1)
            self.assertFalse(b_res["results"][0]["ok"])

            # 3. MCP isError propagation + token confinement
            import svvp_mcp

            self.assertTrue(svvp_mcp._result_is_error({"status": "error", "returncode": 1}))
            self.assertTrue(svvp_mcp._result_is_error({"status": "partial_failure", "failed": 1}))
            self.assertTrue(svvp_mcp._result_is_error({"verification_status": "failed"}))
            self.assertFalse(svvp_mcp._result_is_error({"status": "ok", "verified": True}))
            old_tok = os.environ.get("SVVP_AUTH_TOKEN")
            os.environ["SVVP_AUTH_TOKEN"] = "secret-test-tok"
            try:
                c_untrusted = svvp_mcp._client_for_server("http://198.51.100.42:8787")
                self.assertEqual(c_untrusted.auth_token, "")
                c_local = svvp_mcp._client_for_server("http://127.0.0.1:8787")
                self.assertEqual(c_local.auth_token, "secret-test-tok")
            finally:
                if old_tok is None:
                    os.environ.pop("SVVP_AUTH_TOKEN", None)
                else:
                    os.environ["SVVP_AUTH_TOKEN"] = old_tok
        finally:
            srv.shutdown()
            srv.server_close()

        # 4. H5: svvp_board_run rejects repeats=0
        with self.assertRaises(ValueError):
            svvp_board_run.run_fixtures(Path("/nonexistent.bit"), [FIXTURE_FIB_Z2], repeats=0, mock=True)


if __name__ == "__main__":
    unittest.main()
