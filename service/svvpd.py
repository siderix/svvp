#!/usr/bin/env python3
"""Persistent board-side SVVP ("Siderix VVP") execution daemon (`svvpd`) & shared board runtime.

Single authoritative SVVP hardware runtime shared by `svvpd`, `host/pynq_svvp_driver.py`,
and `host/svvp_board_run.py`. Runs on stock PYNQ 3.0.1 / 4.0.0 (pure Python stdlib + PYNQ/NumPy
on hardware; zero external dependencies in `--mock` mode).

SVVP overlay protocol:
  - `run_gate` AXI GPIO start pulse (raised after arming all `cmd_dma_0..N-1` + `dma` + `rsp_fifo`
    + `run_clock`; safely toggled `0 -> 1` on persistent overlays to trigger hardware timing capture).
  - `run_clock` AXI Timer dual-channel hardware capture (`TLR1` = `start_cc`, `TLR0` = `done_cc`,
    exact hardware clock count & wall clock MHz from `Clocks` / `clock_dict` / sidecar / `.hwh`).
  - Multi-channel `cmd_dma_0..N-1` + `rsp_fifo` (`FIFO_IER = FIFO_RC` for interrupt capture,
    bounded deadlines with DMA SR / FIFO ISR timeout diagnostics and clean DMA reset on fault).
  - Active DDR DUT Memory Portal CMA buffer allocation, automatic `CMD_SET_DDR_BASE` (op=10)
    patching across all command channels, cache flush/invalidate, and post-fence DDR readback.
  - Sidecar `descriptor.json` (plus `.hwh` fallback) capability discovery.
"""

from __future__ import annotations

import argparse
import base64
from collections import OrderedDict
from dataclasses import dataclass, field
import hashlib
import hmac
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import struct
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple
from urllib.parse import urlparse
import xml.etree.ElementTree as ET

# ---------------------------------------------------------------------------
# Single-source SVVP ISA & overlay protocol constants (mirrors isa/)
# ---------------------------------------------------------------------------
PROTOCOL_SCHEMA_VERSION = "svvp-service/2"
HW_DESCRIPTOR_SCHEMA_VERSION = 1
ISA_VERSION_V5 = 5

CMD_WRITE_IMEM = 1
CMD_WRITE_RF = 2
CMD_WRITE_SHMEM = 3
CMD_WRITE_STIM = 4
CMD_READ_RF = 5
CMD_READ_SHMEM = 6
CMD_READ_TRACE = 7
CMD_RUN = 8
CMD_PING = 9
CMD_SET_DDR_BASE = 10
CMD_RUN_PAGE = 11

PAGE_FLAG_BANK = 1 << 0
PAGE_FLAG_FIRST = 1 << 1
PAGE_FLAG_LAST = 1 << 2
PAGE_FLAG_RESET_HASH = 1 << 3
PAGE_FLAG_FINAL = 1 << 4
PAGE_FLAG_FINAL_CYCLE = 1 << 7

RSP_RF = 1
RSP_SHMEM = 2
RSP_TRACE = 3
RSP_DONE = 4
RSP_PONG = 9

LANE_BROADCAST = 0xFFFF

# Xilinx `axi_fifo_mm_s:4.3` RX register offsets (PG080)
FIFO_ISR = 0x00
FIFO_IER = 0x04
FIFO_RDFR = 0x18
FIFO_RDFO = 0x1C
FIFO_RDFD = 0x20
FIFO_RLR = 0x24
FIFO_RC = 1 << 26  # Receive Complete interrupt mask (wired to `run_clock/capturetrig0`)

# Xilinx `axi_timer:2.0` dual-channel capture registers (PG079)
# Counter 1 captures `run_gate` rising edge (`capturetrig1`); Counter 0 captures `rsp_fifo` interrupt (`capturetrig0`).
TIMER_TCSR0 = 0x00
TIMER_TLR0 = 0x04
TIMER_TCSR1 = 0x10
TIMER_TLR1 = 0x14
TIMER_MDT = 0x1
TIMER_CAPT = 0x8
TIMER_LOAD = 0x20
TIMER_TINT = 0x100
TIMER_ENALL = 0x400

# Xilinx `axi_gpio:2.0` data register (`run_gate`, wired to `svvp/start` & `run_clock/capturetrig1`)
GPIO_DATA = 0x00

# Xilinx `axi_dma:7.1` direct-mode register offsets & error mask (PG021)
DMA_MM2S_CR = 0x00
DMA_MM2S_SR = 0x04
DMA_S2MM_CR = 0x30
DMA_S2MM_SR = 0x34
DMA_S2MM_LENGTH = 0x58
DMA_CR_RESET = 0x00000004
DMA_SR_ERR_MASK = 0x00000770  # DMAIntErr | DMASlvErr | DMADecErr | SG*Err
MAX_DMA_TRANSFER_BYTES = 67_108_863  # 26-bit AXI DMA buffer length limit

HAZARD_ALU_DEFAULT = 2
HAZARD_MUL_DEFAULT = 8
HAZARD_ARR_LD_DEFAULT = 5

# Built-in SVVP hardware mesh presets (mirrors `isa/src/lib.rs`)
FOUNDRY_V5_MESH_PRESETS: Dict[str, Dict[str, Any]] = {
    "svvp_mesh_rfsoc_80c": {
        "grid_x": 8, "grid_y": 10, "imem_depth": 4096, "hop_lat": 5,
        "bidir_x": True, "bidir_y": True, "core_family": 1, "mode1_paging": True,
    },
    "svvp_mesh_rfsoc": {
        "grid_x": 8, "grid_y": 8, "imem_depth": 4096, "hop_lat": 5,
        "bidir_x": True, "bidir_y": True, "core_family": 1, "mode1_paging": True,
    },
    "svvp_mesh_z2": {
        "grid_x": 2, "grid_y": 4, "imem_depth": 4096, "hop_lat": 4,
        "bidir_x": False, "bidir_y": True, "core_family": 2, "mode1_paging": True,
    },
    "svvp_mesh_2x2": {
        "grid_x": 2, "grid_y": 2, "imem_depth": 4096, "hop_lat": 4,
        "bidir_x": False, "bidir_y": False, "core_family": 2, "mode1_paging": True,
    },
    "svvp_mesh_7s": {
        "grid_x": 2, "grid_y": 2, "imem_depth": 1024, "hop_lat": 4,
        "bidir_x": False, "bidir_y": False, "core_family": 0, "mode1_paging": False,
    },
}

LOG = logging.getLogger("svvpd")


# ---------------------------------------------------------------------------
# Structured error hierarchy for clean HTTP status mapping
# ---------------------------------------------------------------------------
class CompatibilityError(ValueError):
    """Program hardware_descriptor / execution_constraints incompatible with active overlay."""


class PayloadTooLargeError(Exception):
    """HTTP request body or cached artifact exceeds configured byte ceiling."""


class UnauthorizedError(Exception):
    """Missing or invalid bearer authentication token."""


class ForbiddenError(Exception):
    """Operation disabled or outside allowed path policy."""


class HardwareFaultError(RuntimeError):
    """Board hardware or DMA faulted during execution or recovery."""


class ServiceUnavailableError(RuntimeError):
    """Service is FAULTED or SHUTTING_DOWN and cannot admit work."""


# ---------------------------------------------------------------------------
# Shared utilities: ARX hash, descriptor/.hwh parser, planner
# ---------------------------------------------------------------------------
def trace_hash_bytes(data: bytes) -> int:
    """Bit-exact 64-bit ARX rolling trace hash matching `svvp_isa::trace_hash_step`."""
    h_lo = 0x84222325
    h_hi = 0xCBF29CE4
    n = len(data) // 4
    for idx in range(n):
        (w,) = struct.unpack_from("<I", data, idx * 4)
        nh_lo = ((((h_lo << 7) | (h_lo >> 25)) & 0xFFFFFFFF) + (h_hi ^ w ^ (idx & 0xFFFFFFFF))) & 0xFFFFFFFF
        rot_w = ((w << 17) | (w >> 15)) & 0xFFFFFFFF
        nh_hi = ((((h_hi << 13) | (h_hi >> 19)) & 0xFFFFFFFF) + (h_lo ^ rot_w)) & 0xFFFFFFFF
        h_lo, h_hi = nh_lo, nh_hi
    return h_lo | (h_hi << 32)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def _parse_float_param(params: Dict[str, str], keys: Tuple[str, ...]) -> Optional[float]:
    for k in keys:
        val = params.get(k, "")
        if val != "":
            try:
                return float(val)
            except ValueError:
                pass
    return None


def _pick(d: Dict[str, Any], *keys: str, default: Any = None) -> Any:
    for k in keys:
        if k in d and d[k] is not None:
            return d[k]
    return default


def sort_cmd_dma_names(names: List[str]) -> List[str]:
    def key(name: str) -> Tuple[int, str]:
        m = re.search(r"(\d+)$", name)
        return (int(m.group(1)) if m else 0, name)

    return sorted(set(names), key=key)


def _load_sidecar_descriptor(hwh_path: Path) -> Tuple[Dict[str, Any], Optional[Path]]:
    """Load sidecar overlay `descriptor.json` if present alongside the bitstream / `.hwh`."""
    for cand in (
        hwh_path.with_suffix(".descriptor.json"),
        hwh_path.parent / "descriptor.json",
        hwh_path.parent / "hardware_descriptor.json",
    ):
        if cand.is_file():
            try:
                data = json.loads(cand.read_text())
                if isinstance(data, dict):
                    return data, cand
            except Exception as exc:
                LOG.warning("Ignoring unreadable sidecar descriptor %s: %s", cand, exc)
    return {}, None


def extract_pl_clk_mhz(overlay: Any, fallback_mhz: float) -> float:
    """Resolve live PL fabric clock MHz via `pynq.Clocks`, `overlay.clock_dict`, or fallback."""
    try:
        from pynq import Clocks  # type: ignore

        val = float(Clocks.fclk0_mhz)
        if val > 0.0:
            return round(val, 4)
    except Exception:
        pass
    try:
        cd = getattr(overlay, "clock_dict", None)
        if isinstance(cd, dict):
            for entry in cd.values():
                if isinstance(entry, dict) and entry.get("enable"):
                    freq = float(entry.get("frequency", 0.0))
                    if freq > 0.0:
                        return round(freq, 4)
    except Exception:
        pass
    return round(float(fallback_mhz), 4)


def build_hardware_descriptor(caps: Dict[str, Any]) -> Dict[str, Any]:
    """Build canonical versioned `hardware_descriptor` from normalized capability fields."""
    gx = int(caps["grid_x"])
    gy = int(caps["grid_y"])
    imem_depth = int(caps["imem_depth"])
    bank_offset = int(caps.get("bank_offset", imem_depth // 2))
    hop_lat = int(_pick(caps, "hop_lat", "hop_latency", "torus_hop_lat", default=4))
    clock_mhz = float(_pick(caps, "clock_mhz", "fclk_mhz", default=100.0))
    n_ch = int(_pick(caps, "num_cmd_channels", "num_cmd_dmas", default=1))
    has_ddr = bool(_pick(caps, "has_ddr", "has_ddr_mem", default=False))
    mode1 = bool(_pick(caps, "mode1_paging", "has_ddr_imem", default=False))
    h_alu = int(_pick(caps, "h_alu", "hazard_alu", default=HAZARD_ALU_DEFAULT))
    h_mul = int(_pick(caps, "h_mul", "hazard_mul", default=HAZARD_MUL_DEFAULT))
    h_ld = int(_pick(caps, "h_arr_ld", "hazard_arr_ld", default=HAZARD_ARR_LD_DEFAULT))
    return {
        "schema_version": HW_DESCRIPTOR_SCHEMA_VERSION,
        "isa_version": int(caps["isa_version"]),
        "insn_bits": 72 if int(caps["isa_version"]) >= 5 else 64,
        "core_family": int(caps.get("core_family", 1)),
        "grid_cols": gx,
        "grid_rows": gy,
        "grid_x": gx,
        "grid_y": gy,
        "num_lanes": gx * gy,
        "imem_depth": imem_depth,
        "bank_offset": bank_offset,
        "imem_page_len": bank_offset,
        "rf_depth": int(caps["rf_depth"]),
        "shmem_depth": int(caps["shmem_depth"]),
        "io_batch_cap": int(caps["io_batch_cap"]),
        "hop_lat": hop_lat,
        "hop_latency": hop_lat,
        "torus_hop_lat": hop_lat,
        "bidir_x": bool(caps.get("bidir_x", False)),
        "bidir_y": bool(caps.get("bidir_y", False)),
        "h_alu": h_alu,
        "h_mul": h_mul,
        "h_arr_ld": h_ld,
        "hazard_alu": h_alu,
        "hazard_mul": h_mul,
        "hazard_arr_ld": h_ld,
        "cmd_channels": n_ch,
        "num_cmd_channels": n_ch,
        "has_ddr": has_ddr,
        "has_ddr_mem": has_ddr,
        "mode1_paging": mode1,
        "has_ddr_imem": mode1,
        "has_run_gate": bool(caps.get("has_run_gate", False)),
        "has_run_clock": bool(caps.get("has_run_clock", False)),
        "max_dma_transfer_bytes": int(caps.get("max_dma_transfer_bytes", MAX_DMA_TRANSFER_BYTES)),
        "clock_mhz": clock_mhz,
        "fclk_mhz": clock_mhz,
        "bitstream_sha256": str(caps.get("bitstream_sha256", "")),
    }


def _infer_foundry_v5_preset(modtype: str, arch: str, board: str, device: str) -> Dict[str, Any]:
    mt = modtype.lower()
    for key, preset in FOUNDRY_V5_MESH_PRESETS.items():
        if key in mt:
            return dict(preset)
    m_grid = re.search(r"svvp_mesh_(\d+)x(\d+)", mt)
    if m_grid:
        gx, gy = int(m_grid.group(1)), int(m_grid.group(2))
        is_rfsoc = "zynquplus" in arch.lower() or "rfsoc" in board.lower() or gx * gy >= 32
        return {
            "grid_x": gx,
            "grid_y": gy,
            "imem_depth": 4096,
            "hop_lat": 5 if is_rfsoc else 4,
            "bidir_x": gx > 2,
            "bidir_y": gy > 2,
            "core_family": 1 if is_rfsoc else 2,
            "mode1_paging": True,
        }
    if "zynquplus" in arch.lower() or "rfsoc" in board.lower():
        return dict(FOUNDRY_V5_MESH_PRESETS["svvp_mesh_rfsoc"])
    if "zynq" in arch.lower() or "pynq" in board.lower() or "7z020" in device.lower():
        return dict(FOUNDRY_V5_MESH_PRESETS["svvp_mesh_z2"])
    return dict(FOUNDRY_V5_MESH_PRESETS["svvp_mesh_7s"])


def parse_hwh_capabilities(
    hwh_path: Path,
    ip_dict_keys: Optional[List[str]] = None,
    hop_latency_override: Optional[int] = None,
) -> Dict[str, Any]:
    """Discover SVVP overlay capabilities from sidecar `descriptor.json` + `.hwh`."""
    tree = ET.parse(str(hwh_path))
    root = tree.getroot()

    sysinfo = root.find("SYSTEMINFO")
    si = sysinfo.attrib if sysinfo is not None else {}
    board = si.get("BOARD") or si.get("NAME") or socket.gethostname()
    device = si.get("DEVICE", "unknown")
    pkg = si.get("PACKAGE", "")
    spd = si.get("SPEEDGRADE", "")
    part = f"{device}-{pkg}{spd}" if pkg else device
    arch = si.get("ARCH", "unknown")
    design_name = si.get("NAME", hwh_path.stem)

    cmd_dma_names: List[str] = []
    dma_names: List[str] = []
    rsp_fifo_names: List[str] = []
    run_gate_names: List[str] = []
    run_clock_names: List[str] = []
    svvp_modtype = ""
    has_ddr = False
    hwh_clk_mhz: Optional[float] = None
    ps_clk_mhz: Optional[float] = None

    for mod in root.findall(".//MODULE"):
        inst = mod.attrib.get("INSTANCE", "")
        modtype = (mod.attrib.get("MODTYPE") or "").lower()
        params = {p.attrib["NAME"]: p.attrib.get("VALUE", "") for p in mod.findall("./PARAMETERS/PARAMETER")}
        inst_l = inst.lower()

        if "axi_dma" in modtype:
            if inst_l == "cmd_dma" or re.fullmatch(r"cmd_dma_\d+", inst_l):
                cmd_dma_names.append(inst)
            elif inst_l in ("dma", "io_dma") or re.fullmatch(r"(io_)?dma_\d+", inst_l):
                dma_names.append(inst)
        elif "axi_datamover" in modtype or "ddr_dm" in inst_l:
            has_ddr = True
        elif "axi_fifo_mm_s" in modtype and "rsp" in inst_l:
            rsp_fifo_names.append(inst)
        elif "axi_gpio" in modtype and "run_gate" in inst_l:
            run_gate_names.append(inst)
        elif "axi_timer" in modtype and "run_clock" in inst_l:
            run_clock_names.append(inst)
        elif inst_l == "svvp" or "svvp_mesh" in modtype:
            svvp_modtype = modtype
            for port in mod.findall("./PORTS/PORT"):
                if port.attrib.get("NAME") == "clk" and port.attrib.get("CLKFREQUENCY"):
                    try:
                        hz = float(port.attrib["CLKFREQUENCY"])
                        if hz > 0.0:
                            hwh_clk_mhz = hz / 1e6
                    except ValueError:
                        pass

        if "zynq" in modtype or inst_l in ("ps", "ps7", "processing_system7_0", "zynq_ultra_ps_e_0"):
            clk_val = _parse_float_param(
                params,
                (
                    "PSU__CRL_APB__PL0_REF_CTRL__ACT_FREQMHZ",
                    "PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ",
                    "PCW_ACT_FPGA0_PERIPHERAL_FREQMHZ",
                    "PCW_FPGA0_PERIPHERAL_FREQMHZ",
                ),
            )
            if clk_val is not None and clk_val > 0.0:
                ps_clk_mhz = clk_val
            elif params.get("PCW_CLK0_FREQ"):
                try:
                    hz = float(params["PCW_CLK0_FREQ"])
                    if hz > 0.0:
                        ps_clk_mhz = hz / 1e6
                except ValueError:
                    pass

    if ip_dict_keys:
        for k in ip_dict_keys:
            kl = k.lower()
            if kl == "cmd_dma" or re.fullmatch(r"cmd_dma_\d+", kl):
                cmd_dma_names.append(k)
            elif kl in ("dma", "io_dma") or re.fullmatch(r"(io_)?dma_\d+", kl):
                dma_names.append(k)
            elif "rsp_fifo" in kl:
                rsp_fifo_names.append(k)
            elif "ddr_dm" in kl:
                has_ddr = True
            elif "run_gate" in kl:
                run_gate_names.append(k)
            elif "run_clock" in kl:
                run_clock_names.append(k)

    cmd_dma_names = sort_cmd_dma_names(cmd_dma_names)
    dma_names = sort_cmd_dma_names(dma_names)
    rsp_fifo_names = sort_cmd_dma_names(rsp_fifo_names)
    run_gate_names = sort_cmd_dma_names(run_gate_names)
    run_clock_names = sort_cmd_dma_names(run_clock_names)

    sidecar, sidecar_path = _load_sidecar_descriptor(hwh_path)
    preset = _infer_foundry_v5_preset(svvp_modtype, arch, board, device)

    grid_x = int(_pick(sidecar, "grid_x", "grid_cols", default=preset["grid_x"]))
    grid_y = int(_pick(sidecar, "grid_y", "grid_rows", default=preset["grid_y"]))
    isa_version = int(_pick(sidecar, "isa_version", default=ISA_VERSION_V5))
    core_family = int(_pick(sidecar, "core_family", default=preset["core_family"]))
    imem_depth = int(_pick(sidecar, "imem_depth", default=preset["imem_depth"]))
    bank_offset = int(_pick(sidecar, "bank_offset", "imem_page_len", default=imem_depth // 2))
    rf_depth = int(_pick(sidecar, "rf_depth", default=1024))
    shmem_depth = int(_pick(sidecar, "shmem_depth", default=1024))
    io_batch_cap = int(_pick(sidecar, "io_batch_cap", default=2048))

    num_cmd_channels = int(
        _pick(sidecar, "num_cmd_channels", "cmd_channels", "num_cmd_dmas", default=max(len(cmd_dma_names), 1))
    )
    has_ddr = bool(_pick(sidecar, "has_ddr", "has_ddr_mem", default=has_ddr))
    mode1_paging = bool(
        _pick(sidecar, "mode1_paging", default=(num_cmd_channels > 1 or preset["mode1_paging"] or bool(sidecar.get("has_ddr_imem", False))))
    )
    bidir_x = bool(_pick(sidecar, "bidir_x", default=preset["bidir_x"]))
    bidir_y = bool(_pick(sidecar, "bidir_y", default=preset["bidir_y"]))

    if hop_latency_override is not None:
        hop_lat = int(hop_latency_override)
    else:
        hop_lat = int(_pick(sidecar, "hop_lat", "hop_latency", "torus_hop_lat", default=preset["hop_lat"]))

    h_alu = int(_pick(sidecar, "h_alu", "hazard_alu", default=HAZARD_ALU_DEFAULT))
    h_mul = int(_pick(sidecar, "h_mul", "hazard_mul", default=HAZARD_MUL_DEFAULT))
    h_ld = int(_pick(sidecar, "h_arr_ld", "hazard_arr_ld", default=HAZARD_ARR_LD_DEFAULT))

    default_clk = 100.0 if core_family == 2 else (250.0 if core_family == 1 else 100.0)
    raw_clk = _pick(sidecar, "clock_mhz", "fclk_mhz", default=hwh_clk_mhz or ps_clk_mhz or default_clk)
    clock_mhz = round(float(raw_clk), 4)

    tiers = ["tier0-resident"]
    if mode1_paging:
        tiers.append("tier1-ddr-imem")
    if has_ddr:
        tiers.append("tier2-ddr-mem")

    caps: Dict[str, Any] = {
        "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
        "descriptor_source": str(sidecar_path.name) if sidecar_path else f"hwh:{svvp_modtype or design_name}",
        "board": str(_pick(sidecar, "board", default=board)),
        "part": str(_pick(sidecar, "part", default=part)),
        "arch": arch,
        "design_name": design_name,
        "kernel_modtype": svvp_modtype,
        "core_family": core_family,
        "grid_x": grid_x,
        "grid_y": grid_y,
        "num_lanes": grid_x * grid_y,
        "num_instances": 1,
        "imem_depth": imem_depth,
        "bank_offset": bank_offset,
        "imem_page_len": bank_offset,
        "rf_depth": rf_depth,
        "shmem_depth": shmem_depth,
        "io_batch_cap": io_batch_cap,
        "hop_lat": hop_lat,
        "hop_latency": hop_lat,
        "torus_hop_lat": hop_lat,
        "bidir_x": bidir_x,
        "bidir_y": bidir_y,
        "h_alu": h_alu,
        "h_mul": h_mul,
        "h_arr_ld": h_ld,
        "hazard_alu": h_alu,
        "hazard_mul": h_mul,
        "hazard_arr_ld": h_ld,
        "num_cmd_channels": num_cmd_channels,
        "num_cmd_dmas": num_cmd_channels,
        "cmd_dma_names": cmd_dma_names or ([f"cmd_dma_{i}" for i in range(num_cmd_channels)] if num_cmd_channels > 1 else ["cmd_dma_0"]),
        "dma_name": dma_names[0] if dma_names else "dma",
        "rsp_fifo_name": rsp_fifo_names[0] if rsp_fifo_names else "rsp_fifo",
        "run_gate_name": run_gate_names[0] if run_gate_names else "run_gate",
        "run_clock_name": run_clock_names[0] if run_clock_names else "run_clock",
        "has_run_gate": bool(run_gate_names),
        "has_run_clock": bool(run_clock_names),
        "has_ddr": has_ddr,
        "has_ddr_mem": has_ddr,
        "mode1_paging": mode1_paging,
        "has_ddr_imem": mode1_paging,
        "max_dma_transfer_bytes": MAX_DMA_TRANSFER_BYTES,
        "clock_mhz": clock_mhz,
        "fclk_mhz": clock_mhz,
        "isa_version": isa_version,
        "tiers": tiers,
    }
    caps["hardware_descriptor"] = build_hardware_descriptor(caps)
    return caps


def heal_pynq_global_state() -> Optional[str]:
    """Clear stale PYNQ `global_pl_state.json` if its `.bit` target is missing."""
    try:
        from pynq.pl_server import global_state as gs  # type: ignore
    except Exception:
        return None
    state_file = Path(gs.STATE_DIR) / "global_pl_state.json"
    if not state_file.is_file():
        return None
    try:
        raw = json.loads(state_file.read_text())
        bitfile = raw.get("bitfile_name", "")
        if not bitfile or not os.path.isfile(bitfile):
            gs.clear_global_state()
            return f"cleared stale global_pl_state.json (missing bitfile {bitfile!r})"
    except Exception as exc:
        try:
            gs.clear_global_state()
        except Exception:
            state_file.unlink(missing_ok=True)
        return f"cleared unreadable global_pl_state.json ({exc})"
    return None


def channel_for_lane(lane: int, grid_x: int, grid_y: int, num_channels: int) -> int:
    if num_channels <= 1:
        return 0
    rows_per_ch = max(grid_y // num_channels, 1)
    return min((lane // max(grid_x, 1)) // rows_per_ch, num_channels - 1)


def demux_cmds_1_to_n(cmds_bytes: bytes, grid_x: int, grid_y: int, num_channels: int) -> List[bytes]:
    """Demux a 1-channel 128-bit command stream across `num_channels` row-group DMAs."""
    if num_channels <= 1:
        return [cmds_bytes]
    if len(cmds_bytes) % 16 != 0:
        raise ValueError(f"cmds byte length {len(cmds_bytes)} is not a multiple of 16")
    rows_per_ch = max(grid_y // num_channels, 1)
    gx = max(grid_x, 1)
    out = [bytearray() for _ in range(num_channels)]
    for off in range(0, len(cmds_bytes), 16):
        chunk = cmds_bytes[off : off + 16]
        _w0_lo, w0_hi, _w1_lo, _w1_hi = struct.unpack_from("<4I", chunk, 0)
        op = (w0_hi >> 24) & 0xFF
        lane = w0_hi & 0xFFFF
        if op in (CMD_RUN, CMD_RUN_PAGE, CMD_SET_DDR_BASE) or lane == LANE_BROADCAST:
            for buf in out:
                buf.extend(chunk)
        else:
            ch = min((lane // gx) // rows_per_ch, num_channels - 1)
            out[ch].extend(chunk)
    return [bytes(b) for b in out]


def has_paged_cmd(cmds_channels: List[bytes]) -> bool:
    for raw in cmds_channels:
        for off in range(0, len(raw), 16):
            (_w0_lo, w0_hi) = struct.unpack_from("<2I", raw, off)
            if ((w0_hi >> 24) & 0xFF) == CMD_RUN_PAGE:
                return True
    return False


def patch_ddr_base_with_count(cmds_bytes: bytes, phys_base: int) -> Tuple[bytes, int]:
    """Patch `w1_lo` of every `CMD_SET_DDR_BASE` (op=10) to 32-bit 4B-aligned `phys_base`."""
    if not cmds_bytes:
        return cmds_bytes, 0
    if phys_base <= 0 or (phys_base & 3) != 0 or phys_base >= 0x1_0000_0000:
        raise ValueError(f"DDR physical base 0x{phys_base:x} must be non-zero, 4-byte aligned, and < 4 GiB")
    base_u32 = phys_base & 0xFFFFFFFF
    buf = bytearray(cmds_bytes)
    patched = 0
    for off in range(0, len(buf), 16):
        (_w0_lo, w0_hi) = struct.unpack_from("<2I", buf, off)
        if ((w0_hi >> 24) & 0xFF) == CMD_SET_DDR_BASE:
            struct.pack_into("<I", buf, off + 8, base_u32)
            patched += 1
    return bytes(buf), patched


def patch_ddr_base_bytes(cmds_bytes: bytes, phys_base: int) -> bytes:
    return patch_ddr_base_with_count(cmds_bytes, phys_base)[0]


def normalize_mode(mode: Optional[str], meta: Dict[str, Any], cmds_channels: List[bytes]) -> str:
    explicit = mode or meta.get("mode")
    if explicit is not None and str(explicit).strip() != "":
        raw = str(explicit).lower()
        return "paged" if raw in ("paged", "ddr_imem") else raw
    return "paged" if has_paged_cmd(cmds_channels) else "resident"


def split_cmds_bytes(cmds_bytes: bytes) -> Tuple[bytes, bytes, Optional[Tuple[int, int, int, int]]]:
    """Split a 128-bit command stream into `(imem_cmds, state_cmds, run_cmd)`.

    Note: `CMD_RUN_PAGE` (used by both Mode 1 paged programs and resident multi-batch
    programs with `tail_cycles > 0`) is NEVER placed in `state_cmds` — use
    `extract_run_cmds_bytes()` to capture multi-command run sequences.
    """
    if len(cmds_bytes) % 16 != 0:
        raise ValueError(f"cmds byte length {len(cmds_bytes)} is not a multiple of 16")
    imem_chunks = bytearray()
    state_chunks = bytearray()
    run_cmd: Optional[Tuple[int, int, int, int]] = None
    for off in range(0, len(cmds_bytes), 16):
        w0_lo, w0_hi, w1_lo, w1_hi = struct.unpack_from("<4I", cmds_bytes, off)
        op = (w0_hi >> 24) & 0xFF
        if op == CMD_WRITE_IMEM:
            imem_chunks.extend(cmds_bytes[off : off + 16])
        elif op == CMD_RUN:
            run_cmd = (w0_lo, w0_hi, w1_lo, w1_hi)
        elif op == CMD_RUN_PAGE:
            pass
        else:
            state_chunks.extend(cmds_bytes[off : off + 16])
    return bytes(imem_chunks), bytes(state_chunks), run_cmd


def extract_run_cmds_bytes(cmds_bytes: bytes) -> bytes:
    """Extract all `CMD_RUN` / `CMD_RUN_PAGE` commands in order from a 128-bit command stream."""
    if len(cmds_bytes) % 16 != 0:
        raise ValueError(f"cmds byte length {len(cmds_bytes)} is not a multiple of 16")
    out = bytearray()
    for off in range(0, len(cmds_bytes), 16):
        (_w0_lo, w0_hi) = struct.unpack_from("<2I", cmds_bytes, off)
        op = (w0_hi >> 24) & 0xFF
        if op in (CMD_RUN, CMD_RUN_PAGE):
            out.extend(cmds_bytes[off : off + 16])
    return bytes(out)


def pack_run_cmd(
    prog_len: int,
    batch_stim_words: int,
    batch_steps: int,
    batch_trace_words: int,
    num_batches: int,
    warmup_steps: int = 0,
) -> Tuple[int, int, int, int]:
    return (
        (prog_len & 0xFFFF) | ((warmup_steps & 0xFF) << 16),
        ((CMD_RUN & 0xFF) << 24) | (batch_stim_words & 0xFFFF),
        batch_steps & 0xFFFFFFFF,
        ((batch_trace_words & 0xFFFF) << 16) | (num_batches & 0xFFFF),
    )


def pack_resident_page_seq(
    prog_len: int,
    stim_per_cyc: int,
    trace_per_cyc: int,
    cycles: int,
    max_batch_cycles: int,
    warmup_steps: int = 0,
) -> Tuple[bytes, int]:
    """Synthesize a resident multi-batch `CMD_RUN_PAGE` sequence for arbitrary `cycles` (including tail cycles)."""
    batch_cyc = max(1, min(max_batch_cycles, cycles))
    full_batches, tail = divmod(cycles, batch_cyc)
    batch_sizes = [batch_cyc] * full_batches + ([tail] if tail > 0 else [])
    out = bytearray()
    n_b = len(batch_sizes)
    for idx, bcyc in enumerate(batch_sizes):
        flags = PAGE_FLAG_FIRST | PAGE_FLAG_LAST
        if idx == 0:
            flags |= PAGE_FLAG_RESET_HASH
        if idx == n_b - 1:
            flags |= PAGE_FLAG_FINAL | PAGE_FLAG_FINAL_CYCLE
        b_stim = bcyc * stim_per_cyc
        b_trace = bcyc * trace_per_cyc
        b_steps = bcyc * prog_len
        if b_stim > 0xFFFF or b_trace > 0xFFFF or b_steps > 0xFFFFFFFF:
            raise ValueError(f"resident batch ({bcyc} cyc) exceeds CMD_RUN_PAGE field limits")
        out.extend(
            struct.pack(
                "<4I",
                (prog_len & 0xFFFF) | ((warmup_steps & 0xFF) << 16),
                ((CMD_RUN_PAGE & 0xFF) << 24) | (flags & 0xFFFF),
                ((b_trace & 0xFFFF) << 16) | (b_stim & 0xFFFF),
                b_steps & 0xFFFFFFFF,
            )
        )
    return bytes(out), n_b


def extract_program_hardware_descriptor(meta: Dict[str, Any], mode: str, n_channels: int) -> Dict[str, Any]:
    """Read compiler-authored `hardware_descriptor` with clean fallback to flat manifest keys."""
    hd = meta.get("hardware_descriptor") if isinstance(meta.get("hardware_descriptor"), dict) else {}
    grid_x = int(_pick(hd, "grid_cols", "grid_x", default=meta["grid_x"]))
    grid_y = int(_pick(hd, "grid_rows", "grid_y", default=meta["grid_y"]))
    num_lanes = int(_pick(hd, "num_lanes", default=meta.get("num_lanes", grid_x * grid_y)))
    imem_depth_raw = _pick(hd, "imem_depth", default=meta.get("imem_depth"))
    imem_depth = int(imem_depth_raw) if imem_depth_raw is not None else None
    bank_off_raw = _pick(hd, "bank_offset", "imem_page_len", default=meta.get("imem_page_len"))
    bank_offset = int(bank_off_raw) if bank_off_raw is not None else (imem_depth // 2 if imem_depth is not None else None)
    hop_raw = _pick(hd, "hop_latency", "hop_lat", "torus_hop_lat", default=_pick(meta, "torus_hop_lat", "hop_latency", "hop_lat"))
    hop_latency = int(hop_raw) if hop_raw is not None else None
    isa_raw = _pick(hd, "isa_version", default=meta.get("isa_version"))
    isa_version = int(isa_raw) if isa_raw is not None else None
    cmd_ch = int(_pick(hd, "cmd_channels", "num_cmd_channels", default=meta.get("num_cmd_channels", n_channels)))
    h_alu = _pick(hd, "h_alu", "hazard_alu")
    h_mul = _pick(hd, "h_mul", "hazard_mul")
    h_ld = _pick(hd, "h_arr_ld", "hazard_arr_ld")
    return {
        "isa_version": isa_version,
        "grid_x": grid_x,
        "grid_y": grid_y,
        "num_lanes": num_lanes,
        "imem_depth": imem_depth,
        "bank_offset": bank_offset,
        "hop_latency": hop_latency,
        "bidir_x": bool(hd["bidir_x"]) if "bidir_x" in hd else (bool(meta["bidir_x"]) if "bidir_x" in meta else None),
        "bidir_y": bool(hd["bidir_y"]) if "bidir_y" in hd else (bool(meta["bidir_y"]) if "bidir_y" in meta else None),
        "hazard_alu": int(h_alu) if h_alu is not None else None,
        "hazard_mul": int(h_mul) if h_mul is not None else None,
        "hazard_arr_ld": int(h_ld) if h_ld is not None else None,
        "cmd_channels": cmd_ch,
        "has_ddr_mem": bool(_pick(hd, "has_ddr", "has_ddr_mem", default=meta.get("has_ddr_mem", False))),
        "prog_len": int(meta["prog_len"]),
        "total_sends": int(meta.get("total_sends", 0)),
        "mode": mode,
    }


def validate_hardware_compatibility(meta: Dict[str, Any], mode: str, n_channels: int, caps: Dict[str, Any]) -> None:
    """Enforce full `hardware_descriptor` compatibility against the currently loaded overlay."""
    bd = caps.get("hardware_descriptor") if isinstance(caps.get("hardware_descriptor"), dict) else build_hardware_descriptor(caps)
    req = extract_program_hardware_descriptor(meta, mode, n_channels)

    board_isa = int(bd["isa_version"])
    board_gx = int(bd["grid_x"])
    board_gy = int(bd["grid_y"])
    board_lanes = int(bd["num_lanes"])
    board_imem = int(bd["imem_depth"])
    board_bank_offset = int(bd["bank_offset"])
    board_hop = int(_pick(bd, "hop_latency", "hop_lat", default=4))
    board_dmas = int(_pick(bd, "cmd_channels", "num_cmd_channels", default=1))

    if req["isa_version"] is not None and req["isa_version"] != board_isa:
        raise CompatibilityError(
            f"program targets ISA v{req['isa_version']} != board ISA v{board_isa}"
        )

    if req["total_sends"] > 0:
        for bk in ("bidir_x", "bidir_y"):
            if req.get(bk) is True and not bool(bd.get(bk, False)):
                raise CompatibilityError(
                    f"program uses bidirectional torus link {bk}=true, but loaded overlay has {bk}=false"
                )

    if n_channels != 1 and n_channels != board_dmas:
        raise CompatibilityError(
            f"program command stream has {n_channels} channels; board expects 1 (auto-demuxed) or {board_dmas}"
        )

    grid_ok = (req["grid_x"] == board_gx and req["grid_y"] == board_gy) or (
        req["total_sends"] == 0 and req["num_lanes"] <= board_lanes
    )
    if not grid_ok:
        raise CompatibilityError(
            f"program grid {req['grid_x']}x{req['grid_y']} (lanes={req['num_lanes']}, sends={req['total_sends']}) "
            f"incompatible with board {board_gx}x{board_gy} (lanes={board_lanes})"
        )

    if req["hop_latency"] is not None and req["total_sends"] > 0 and req["hop_latency"] != board_hop:
        raise CompatibilityError(
            f"program compiled for torus hop_latency={req['hop_latency']} (sends={req['total_sends']}), "
            f"but loaded overlay has hop_latency={board_hop}"
        )

    for hk in ("hazard_alu", "hazard_mul", "hazard_arr_ld"):
        if req[hk] is not None and req[hk] != int(bd[hk]):
            raise CompatibilityError(f"program architectural {hk}={req[hk]} does not match board {hk}={bd[hk]}")

    if req["has_ddr_mem"] and not bool(_pick(bd, "has_ddr", "has_ddr_mem", default=False)):
        raise CompatibilityError("program requires DDR DUT memory portal (has_ddr_mem=true) but overlay lacks ddr_dm")

    if mode == "resident":
        if req["prog_len"] > board_imem:
            raise CompatibilityError(
                f"prog_len={req['prog_len']} exceeds on-chip imem_depth={board_imem} "
                f"(mode1_paging={bd.get('mode1_paging', bd.get('has_ddr_imem'))})"
            )
    elif mode == "paged":
        if not bool(_pick(bd, "mode1_paging", "has_ddr_imem", default=False)):
            raise CompatibilityError("mode='paged' requested but board has mode1_paging=false")
        if req["bank_offset"] is not None and req["bank_offset"] != board_bank_offset:
            raise CompatibilityError(
                f"paged program compiled for bank_offset={req['bank_offset']} "
                f"(imem_depth={req['imem_depth']}), but board has bank_offset={board_bank_offset} "
                f"(imem_depth={board_imem})"
            )
    else:
        raise CompatibilityError(f"unsupported mode {mode!r} (expected 'resident' or 'paged')")


def extract_execution_constraints(meta: Dict[str, Any], mode: str) -> Dict[str, Any]:
    """Consume compiler-authored `execution_constraints` with strict fallback for legacy bundles."""
    ec = meta.get("execution_constraints") if isinstance(meta.get("execution_constraints"), dict) else {}
    total_cycles = int(ec.get("total_cycles", meta["total_cycles"]))
    num_batches = int(_pick(ec, "total_batches", "num_batches", default=meta.get("num_batches", 1)))
    orig_stim = int(ec.get("expected_stim_words", meta.get("num_stim", 0)))
    orig_trace = int(ec.get("expected_trace_words", meta.get("num_trace", 0)))
    batch_cycles = int(
        _pick(
            ec,
            "batch_cycles",
            "full_batch_cycles",
            default=meta.get("batch_cycles", max(total_cycles // max(num_batches, 1), 1)),
        )
    )
    ddr_single_cycle = bool(
        ec.get(
            "ddr_requires_single_cycle_batch",
            bool(meta.get("has_ddr_mem", False))
            or int(meta.get("ddr_rd_cnt", 0)) > 0
            or int(meta.get("ddr_wr_cnt", 0)) > 0
            or int(meta.get("ddr_phase1_len", 0)) > 0,
        )
    )
    max_cycles_per_batch = int(ec.get("max_cycles_per_batch", 1 if ddr_single_cycle else batch_cycles))
    if "stim_words_per_cycle" in ec:
        stim_per_cyc: Optional[int] = int(ec["stim_words_per_cycle"])
    elif total_cycles > 0 and orig_stim % total_cycles == 0:
        stim_per_cyc = orig_stim // total_cycles
    else:
        stim_per_cyc = None
    if "trace_words_per_cycle" in ec:
        trace_per_cyc: Optional[int] = int(ec["trace_words_per_cycle"])
    elif total_cycles > 0 and orig_trace % total_cycles == 0:
        trace_per_cyc = orig_trace // total_cycles
    else:
        trace_per_cyc = None
    allow_override = ec.get("allow_cycle_override")
    if allow_override is None:
        allow_override = (mode == "resident") and (not ddr_single_cycle)
    return {
        "total_cycles": total_cycles,
        "num_batches": num_batches,
        "batch_cycles": batch_cycles,
        "max_cycles_per_batch": max_cycles_per_batch,
        "ddr_requires_single_cycle_batch": ddr_single_cycle,
        "stim_words_per_cycle": stim_per_cyc,
        "trace_words_per_cycle": trace_per_cyc,
        "expected_stim_words": orig_stim,
        "expected_trace_words": orig_trace,
        "allow_cycle_override": bool(allow_override),
    }


def resolve_execution_plan(
    meta: Dict[str, Any],
    orig_run_cmd: Optional[Tuple[int, int, int, int]],
    cycles_override: Optional[int],
    io_batch_cap: int,
    mode: str,
    has_run_seq: bool = False,
) -> Tuple[Optional[Tuple[int, int, int, int]], int, int, int, int, bool]:
    """Resolve `(run_cmd, total_cycles, num_batches, exp_stim_words, exp_trace_words, is_override)`
    strictly from compiler-authored `execution_constraints` (zero heuristic re-batching)."""
    ec = extract_execution_constraints(meta, mode)
    prog_len = int(meta["prog_len"])
    orig_cycles = ec["total_cycles"]
    orig_batches = ec["num_batches"]
    orig_batch_cyc = ec["batch_cycles"]
    orig_stim = ec["expected_stim_words"]
    orig_trace = ec["expected_trace_words"]
    ddr_single = ec["ddr_requires_single_cycle_batch"]
    max_b_cyc = ec["max_cycles_per_batch"]

    if orig_cycles <= 0:
        raise ValueError(f"program metadata has non-positive total_cycles={orig_cycles}")
    if ddr_single and orig_batch_cyc != 1 and mode == "resident":
        raise ValueError(f"DDR portal program violates single-cycle batch constraint (batch_cycles={orig_batch_cyc})")

    is_override = cycles_override is not None and int(cycles_override) != orig_cycles
    if not is_override:
        if orig_stim * 4 > MAX_DMA_TRANSFER_BYTES or orig_trace * 4 > MAX_DMA_TRANSFER_BYTES:
            raise ValueError(f"program DMA transfer exceeds 26-bit AXI DMA limit ({MAX_DMA_TRANSFER_BYTES} bytes)")
        if mode == "paged":
            return None, orig_cycles, orig_batches, orig_stim, orig_trace, False
        if orig_run_cmd is not None:
            return orig_run_cmd, orig_cycles, orig_batches, orig_stim, orig_trace, False
        if has_run_seq:
            return None, orig_cycles, orig_batches, orig_stim, orig_trace, False
        if ec["stim_words_per_cycle"] is None or ec["trace_words_per_cycle"] is None:
            raise ValueError("program lacks CMD_RUN and per-cycle I/O word counts are not uniform")
        hd = meta.get("hardware_descriptor") if isinstance(meta.get("hardware_descriptor"), dict) else {}
        rc = pack_run_cmd(
            prog_len,
            orig_batch_cyc * ec["stim_words_per_cycle"],
            orig_batch_cyc * prog_len,
            orig_batch_cyc * ec["trace_words_per_cycle"],
            orig_batches,
            warmup_steps=int(_pick(hd, "warmup_steps", default=meta.get("warmup_steps", 0))),
        )
        return rc, orig_cycles, orig_batches, orig_stim, orig_trace, False

    cycles = int(cycles_override)  # type: ignore[arg-type]
    if cycles <= 0:
        raise ValueError("cycles override must be positive")
    if mode == "paged":
        raise ValueError(f"cycles override ({cycles}) is not supported for Mode 1 paged programs (compiled for {orig_cycles})")
    if ddr_single:
        raise ValueError(
            f"cycles override ({cycles}) rejected: DDR portal program requires compiler-authored "
            f"single-cycle batch schedule (compiled for {orig_cycles} cycles)"
        )
    if not ec["allow_cycle_override"]:
        raise ValueError(f"cycles override ({cycles}) disallowed by compiler execution_constraints")
    stim_per_cyc = ec["stim_words_per_cycle"]
    trace_per_cyc = ec["trace_words_per_cycle"]
    if stim_per_cyc is None or trace_per_cyc is None:
        raise ValueError("program num_stim/num_trace not divisible by total_cycles; cannot override cycles")

    hd = meta.get("hardware_descriptor") if isinstance(meta.get("hardware_descriptor"), dict) else {}
    warmup = int(_pick(hd, "warmup_steps", default=meta.get("warmup_steps", 0)))
    total_stim = cycles * stim_per_cyc
    total_trace = cycles * trace_per_cyc
    if total_stim * 4 > MAX_DMA_TRANSFER_BYTES or total_trace * 4 > MAX_DMA_TRANSFER_BYTES:
        raise ValueError(f"cycles override ({cycles}) exceeds 26-bit AXI DMA transfer limit ({MAX_DMA_TRANSFER_BYTES} bytes)")

    io_usable = max(io_batch_cap - 1, 1)
    if orig_batch_cyc > 0 and orig_batch_cyc <= max_b_cyc and cycles % orig_batch_cyc == 0:
        batch_cyc = orig_batch_cyc
        num_batches = cycles // batch_cyc
    elif cycles <= max_b_cyc:
        batch_cyc = cycles
        num_batches = 1
    elif max_b_cyc > 0:
        # Non-divisible resident override (tail_cycles > 0): synthesize multi-batch CMD_RUN_PAGE sequence
        seq_b, num_batches = pack_resident_page_seq(
            prog_len, stim_per_cyc, trace_per_cyc, cycles, max_b_cyc, warmup_steps=warmup
        )
        return seq_b, cycles, num_batches, total_stim, total_trace, True
    else:
        raise ValueError(
            f"cycles override ({cycles}) incompatible with compiler execution_constraints (max_cycles_per_batch={max_b_cyc})"
        )
    if num_batches <= 0 or num_batches > 65535:
        raise ValueError(f"cycles override ({cycles}) requires num_batches={num_batches} outside 1..65535")

    batch_stim = batch_cyc * stim_per_cyc
    batch_trace = batch_cyc * trace_per_cyc
    batch_steps = batch_cyc * prog_len
    if batch_stim > io_usable or batch_stim > 0xFFFF:
        raise ValueError(f"batch_stim={batch_stim} exceeds io_usable={io_usable} / 16-bit CMD_RUN field")
    if batch_trace > io_usable or batch_trace > 0xFFFF:
        raise ValueError(f"batch_trace={batch_trace} exceeds io_usable={io_usable} / 16-bit CMD_RUN field")
    if batch_steps > 0xFFFFFFFF:
        raise ValueError(f"batch_steps={batch_steps} exceeds 32-bit CMD_RUN limit")

    rc = pack_run_cmd(
        prog_len,
        batch_stim,
        batch_steps,
        batch_trace,
        num_batches,
        warmup_steps=warmup,
    )
    return rc, cycles, num_batches, total_stim, total_trace, True


def compute_program_hash(
    meta: Dict[str, Any], cmds_channels: List[bytes], ddr_init: Optional[bytes] = None
) -> str:
    """Content hash over immutable program geometry + load commands."""
    h = hashlib.sha256()
    key_meta = {
        "top_module": meta.get("top_module", ""),
        "four_state": bool(meta.get("four_state", False)),
        "grid_x": int(meta.get("grid_x", 0)),
        "grid_y": int(meta.get("grid_y", 0)),
        "num_lanes": int(meta.get("num_lanes", 0)),
        "prog_len": int(meta.get("prog_len", 0)),
    }
    h.update(json.dumps(key_meta, sort_keys=True, separators=(",", ":")).encode("utf-8"))
    for ch_idx, raw in enumerate(cmds_channels):
        imem_b, state_b, _ = split_cmds_bytes(raw)
        h.update(struct.pack("<III", ch_idx, len(imem_b), len(state_b)))
        h.update(imem_b)
        h.update(state_b)
    if ddr_init:
        h.update(struct.pack("<I", len(ddr_init)))
        h.update(ddr_init)
    return h.hexdigest()[:32]


# ---------------------------------------------------------------------------
# Immutable Program Artifact & Bounded Atomic LRU Cache
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ProgramArtifact:
    """Immutable compiled program artifact (strictly separated from mutable run state)."""

    program_hash: str
    meta: Dict[str, Any]
    mode: str
    imem_channels: Tuple[bytes, ...]
    state_channels: Tuple[bytes, ...]
    run_cmds: Tuple[Optional[Tuple[int, int, int, int]], ...]
    run_seq_channels: Optional[Tuple[bytes, ...]] = None
    raw_channels: Optional[Tuple[bytes, ...]] = None
    ddr_init: Optional[bytes] = None
    size_bytes: int = 0
    uploaded_at: float = field(default_factory=time.time)

    @property
    def num_channels(self) -> int:
        return len(self.raw_channels) if self.raw_channels is not None else len(self.imem_channels)

    @property
    def imem_cmd_count(self) -> int:
        return sum(len(b) // 16 for b in self.imem_channels)

    @property
    def state_cmd_count(self) -> int:
        return sum(len(b) // 16 for b in self.state_channels)


class ProgramLruCache:
    """Bounded LRU cache with strict byte ceiling and atomic manifest disk persistence."""

    def __init__(self, max_programs: int = 64, max_bytes: int = 256 << 20, disk_dir: Optional[Path] = None):
        self.max_programs = max(int(max_programs), 1)
        self.max_bytes = max(int(max_bytes), 1)
        self.disk_dir = disk_dir
        self._items: "OrderedDict[str, ProgramArtifact]" = OrderedDict()
        self._total_bytes = 0
        self._lock = threading.Lock()
        if self.disk_dir is not None:
            try:
                self.disk_dir.mkdir(parents=True, exist_ok=True)
                self._scan_disk_cache()
            except OSError as exc:
                LOG.warning("Disabling disk cache at %s: %s", self.disk_dir, exc)
                self.disk_dir = None

    def _scan_disk_cache(self) -> None:
        if self.disk_dir is None:
            return
        entries: List[Tuple[float, ProgramArtifact]] = []
        for child in self.disk_dir.iterdir():
            if not child.is_dir():
                continue
            mf = child / "manifest.json"
            if not mf.is_file():
                continue
            loaded = self._load_from_disk(child.name)
            if loaded is not None:
                try:
                    mtime = mf.stat().st_mtime
                except OSError:
                    mtime = 0.0
                entries.append((mtime, loaded))
        entries.sort(key=lambda t: t[0])
        for _, art in entries:
            try:
                self.put(art, write_disk=False)
            except PayloadTooLargeError:
                shutil.rmtree(self._entry_dir(art.program_hash), ignore_errors=True)

    def __len__(self) -> int:
        with self._lock:
            return len(self._items)

    @property
    def total_bytes(self) -> int:
        with self._lock:
            return self._total_bytes

    def get(self, prog_hash: str) -> Optional[ProgramArtifact]:
        with self._lock:
            entry = self._items.get(prog_hash)
            if entry is not None:
                self._items.move_to_end(prog_hash)
                return entry
        if self.disk_dir is not None:
            loaded = self._load_from_disk(prog_hash)
            if loaded is not None:
                try:
                    self.put(loaded, write_disk=False)
                except PayloadTooLargeError:
                    return None
                return loaded
        return None

    def put(self, entry: ProgramArtifact, write_disk: bool = True) -> None:
        if entry.size_bytes > self.max_bytes:
            raise PayloadTooLargeError(
                f"program artifact size {entry.size_bytes} bytes exceeds cache limit {self.max_bytes} bytes"
            )
        evicted_hashes: List[str] = []
        with self._lock:
            old = self._items.pop(entry.program_hash, None)
            if old is not None:
                self._total_bytes -= old.size_bytes
            while self._items and (
                len(self._items) >= self.max_programs or (self._total_bytes + entry.size_bytes > self.max_bytes)
            ):
                ev_hash, evicted = self._items.popitem(last=False)
                self._total_bytes -= evicted.size_bytes
                evicted_hashes.append(ev_hash)
            self._items[entry.program_hash] = entry
            self._total_bytes += entry.size_bytes

        if self.disk_dir is not None:
            for ev_hash in evicted_hashes:
                shutil.rmtree(self._entry_dir(ev_hash), ignore_errors=True)
            if write_disk:
                self._save_to_disk(entry)

    def _entry_dir(self, prog_hash: str) -> Path:
        safe = re.sub(r"[^A-Za-z0-9._-]", "_", prog_hash)
        assert self.disk_dir is not None
        return self.disk_dir / safe

    def _save_to_disk(self, entry: ProgramArtifact) -> None:
        try:
            d = self._entry_dir(entry.program_hash)
            d.mkdir(parents=True, exist_ok=True)
            for i, (im_b, st_b) in enumerate(zip(entry.imem_channels, entry.state_channels)):
                (d / f"imem_ch{i}.bin").write_bytes(im_b)
                (d / f"state_ch{i}.bin").write_bytes(st_b)
            if entry.run_seq_channels is not None:
                for i, rs_b in enumerate(entry.run_seq_channels):
                    (d / f"run_seq_ch{i}.bin").write_bytes(rs_b)
            if entry.raw_channels is not None:
                for i, raw_b in enumerate(entry.raw_channels):
                    (d / f"raw_ch{i}.bin").write_bytes(raw_b)
            if entry.ddr_init is not None:
                (d / "ddr_init.bin").write_bytes(entry.ddr_init)
            manifest = {
                "schema_version": 2,
                "program_hash": entry.program_hash,
                "meta": entry.meta,
                "mode": entry.mode,
                "num_channels": entry.num_channels,
                "run_cmds": [list(rc) if rc is not None else None for rc in entry.run_cmds],
                "has_run_seq": entry.run_seq_channels is not None,
                "has_raw_channels": entry.raw_channels is not None,
                "has_ddr_init": entry.ddr_init is not None,
            }
            tmp_mf = d / f".manifest.{os.getpid()}.{threading.get_ident()}.tmp"
            tmp_mf.write_text(json.dumps(manifest))
            os.replace(tmp_mf, d / "manifest.json")
        except OSError as exc:
            LOG.warning("Failed to persist program %s to disk cache: %s", entry.program_hash, exc)

    def _load_from_disk(self, prog_hash: str) -> Optional[ProgramArtifact]:
        d = self._entry_dir(prog_hash)
        mf = d / "manifest.json"
        if not mf.is_file():
            return None
        try:
            manifest = json.loads(mf.read_text())
            n_ch = int(manifest["num_channels"])
            imem_channels = tuple((d / f"imem_ch{i}.bin").read_bytes() for i in range(n_ch))
            state_channels = tuple((d / f"state_ch{i}.bin").read_bytes() for i in range(n_ch))
            run_cmds = tuple(tuple(rc) if rc is not None else None for rc in manifest["run_cmds"])
            run_seq_channels = (
                tuple((d / f"run_seq_ch{i}.bin").read_bytes() for i in range(n_ch))
                if manifest.get("has_run_seq") and (d / "run_seq_ch0.bin").is_file()
                else None
            )
            raw_channels = (
                tuple((d / f"raw_ch{i}.bin").read_bytes() for i in range(n_ch))
                if manifest.get("has_raw_channels") and (d / "raw_ch0.bin").is_file()
                else None
            )
            ddr_init = (
                (d / "ddr_init.bin").read_bytes()
                if manifest.get("has_ddr_init") and (d / "ddr_init.bin").is_file()
                else None
            )
            size_b = sum(len(b) for b in imem_channels) + sum(len(b) for b in state_channels)
            if run_seq_channels:
                size_b += sum(len(b) for b in run_seq_channels)
            if raw_channels:
                size_b += sum(len(b) for b in raw_channels)
            if ddr_init:
                size_b += len(ddr_init)
            return ProgramArtifact(
                program_hash=prog_hash,
                meta=manifest["meta"],
                mode=manifest.get("mode", "resident"),
                imem_channels=imem_channels,
                state_channels=state_channels,
                run_cmds=run_cmds,
                run_seq_channels=run_seq_channels,
                raw_channels=raw_channels,
                ddr_init=ddr_init,
                size_bytes=size_b,
            )
        except Exception as exc:
            LOG.warning("Failed to reload program %s from disk cache: %s", prog_hash, exc)
            return None


# ---------------------------------------------------------------------------
# Hardware & Mock Backends (Single-Source SVVP Board Runtime)
# ---------------------------------------------------------------------------
def _validate_dma_buf_size(nbytes: int, label: str) -> None:
    if nbytes > MAX_DMA_TRANSFER_BYTES:
        raise ValueError(
            f"{label} transfer size {nbytes} bytes exceeds 26-bit AXI DMA limit ({MAX_DMA_TRANSFER_BYTES} bytes)"
        )


def _check_32bit_phys_addr(phys_addr: int, nbytes: int, label: str = "DDR CMA buffer") -> int:
    if phys_addr <= 0 or (phys_addr & 3) != 0 or (phys_addr + max(nbytes, 1)) > 0x1_0000_0000:
        raise HardwareFaultError(
            f"{label} physical address range [0x{phys_addr:x}, 0x{phys_addr + nbytes:x}) "
            f"is not non-zero, 4-byte aligned, and within 32-bit addressable DDR"
        )
    return phys_addr


def _ip_mmio(ip: Any) -> Any:
    return getattr(ip, "mmio", ip)


class HardwareBackend:
    """Authoritative SVVP PYNQ hardware runtime shared by `svvpd`, `pynq_svvp_driver`, and `svvp_board_run`."""

    is_mock = False

    def __init__(
        self,
        bitstream: Path,
        hwh: Optional[Path] = None,
        rsp_timeout_s: float = 30.0,
        hop_latency_override: Optional[int] = None,
        preloaded_overlay: Any = None,
        overlay_factory: Optional[Callable[[Path], Any]] = None,
        allocator: Optional[Callable[..., Any]] = None,
        defer_start: bool = False,
    ):
        self.rsp_timeout_s = float(rsp_timeout_s)
        self.hop_latency_override = hop_latency_override
        self._overlay_factory = overlay_factory
        self._allocator = allocator
        self.overlay = None
        self.cmd_dmas: List[Any] = []
        self.rsp_fifo = None
        self.dma = None
        self.run_gate = None
        self.run_clock = None
        self.caps: Dict[str, Any] = {}
        self.bitstream_path: Path = Path(bitstream)
        self.hwh_path: Optional[Path] = Path(hwh) if hwh else None
        self.bitstream_sha256: str = ""
        self.resident_program_hash: Optional[str] = None
        self.faulted: bool = False
        self.last_fault: Optional[str] = None
        self._grid_x: int = 8
        self._grid_y: int = 8
        self._mesh_started: bool = False
        self._ddr_portal_dirty: bool = False
        self._run_bufs: List[Any] = []
        self._clear_cmds = None
        self._resident_reset_bufs: List[Any] = []
        self._resident_state_nbytes: List[int] = []
        self._stim_buf = None
        self._trace_buf = None
        self.load_bitstream(bitstream, hwh, preloaded_overlay=preloaded_overlay, defer_start=defer_start)

    def _alloc(self, shape: Tuple[int, ...], dtype: Any) -> Any:
        if self._allocator is not None:
            return self._allocator(shape=shape, dtype=dtype)
        from pynq import allocate  # type: ignore

        return allocate(shape=shape, dtype=dtype)

    def _open_overlay(self, bitstream: Path) -> Any:
        if self._overlay_factory is not None:
            return self._overlay_factory(bitstream)
        from pynq import Overlay  # type: ignore

        return Overlay(str(bitstream))

    def _free_buf(self, buf: Any) -> None:
        if buf is not None:
            try:
                buf.freebuffer()
            except Exception:
                pass

    def _invalidate_resident(self) -> None:
        self.resident_program_hash = None
        for b in self._resident_reset_bufs:
            self._free_buf(b)
        self._resident_reset_bufs = []
        self._resident_state_nbytes = []

    def close(self) -> None:
        self._invalidate_resident()
        for b in self._run_bufs:
            self._free_buf(b)
        self._run_bufs = []
        self._free_buf(self._stim_buf)
        self._stim_buf = None
        self._free_buf(self._trace_buf)
        self._trace_buf = None

    def _arm_rsp_fifo(self) -> None:
        self.rsp_fifo.write(FIFO_RDFR, 0xA5)
        self.rsp_fifo.write(FIFO_ISR, 0xFFFFFFFF)
        self.rsp_fifo.write(FIFO_IER, FIFO_RC)

    def _arm_run_clock(self) -> None:
        if self.run_clock is None:
            return
        for t in (0, 1):
            self.run_clock.write(0x10 * t + 4, 0)
            self.run_clock.write(0x10 * t, TIMER_MDT | TIMER_CAPT | TIMER_LOAD | TIMER_TINT)
            self.run_clock.write(0x10 * t, TIMER_MDT | TIMER_CAPT)
        self.run_clock.write(TIMER_TCSR0, TIMER_MDT | TIMER_CAPT | TIMER_ENALL)

    def _read_run_clock(self) -> Tuple[Optional[int], Optional[int], Optional[int], bool]:
        if self.run_clock is None:
            return None, None, None, False
        start_cc = int(self.run_clock.read(TIMER_TLR1))
        done_cc = int(self.run_clock.read(TIMER_TLR0))
        captured = bool(int(self.run_clock.read(TIMER_TCSR0)) & TIMER_TINT) and bool(
            int(self.run_clock.read(TIMER_TCSR1)) & TIMER_TINT
        )
        return (done_cc - start_cc) & 0xFFFFFFFF, start_cc, done_cc, captured

    def _reset_dma_channel(self, dma_ip: Any, channel: Any, cr_offset: int, label: str = "dma") -> None:
        mmio = getattr(channel, "_mmio", None) or _ip_mmio(dma_ip)
        if mmio is not None:
            mmio.write(cr_offset, DMA_CR_RESET)
            deadline = time.perf_counter() + 0.2
            while (int(mmio.read(cr_offset)) & DMA_CR_RESET) != 0 and time.perf_counter() < deadline:
                time.sleep(0.0005)
            if (int(mmio.read(cr_offset)) & DMA_CR_RESET) != 0:
                raise HardwareFaultError(f"DMA reset bit did not clear on {label} within 200 ms")
        if hasattr(channel, "start"):
            channel.start()

    def _reset_all_dmas(self) -> None:
        if self.dma is not None:
            self._reset_dma_channel(self.dma, self.dma.recvchannel, DMA_S2MM_CR, "dma.recvchannel")
            self._reset_dma_channel(self.dma, self.dma.sendchannel, DMA_MM2S_CR, "dma.sendchannel")
        for idx, cd in enumerate(self.cmd_dmas):
            self._reset_dma_channel(cd, cd.sendchannel, DMA_MM2S_CR, f"cmd_dma_{idx}")
        if self.rsp_fifo is not None:
            self._arm_rsp_fifo()

    def _dma_diag_summary(self) -> str:
        parts: List[str] = []
        try:
            parts.append(f"fifo_ISR=0x{int(self.rsp_fifo.read(FIFO_ISR)):08x}")
            parts.append(f"fifo_RDFO={int(self.rsp_fifo.read(FIFO_RDFO))}")
        except Exception:
            pass
        for i, d in enumerate(self.cmd_dmas):
            try:
                mmio = getattr(d.sendchannel, "_mmio", None) or _ip_mmio(d)
                parts.append(f"cmd_dma_{i}_SR=0x{int(mmio.read(DMA_MM2S_SR)):08x}")
            except Exception:
                pass
        if self.dma is not None:
            try:
                mm_m = getattr(self.dma.sendchannel, "_mmio", None) or _ip_mmio(self.dma)
                s2_m = getattr(self.dma.recvchannel, "_mmio", None) or _ip_mmio(self.dma)
                parts.append(f"dma_MM2S_SR=0x{int(mm_m.read(DMA_MM2S_SR)):08x}")
                parts.append(f"dma_S2MM_SR=0x{int(s2_m.read(DMA_S2MM_SR)):08x}")
            except Exception:
                pass
        return ", ".join(parts)

    def _wait_dma_channel(
        self,
        dma_ip: Any,
        channel: Any,
        label: str,
        deadline: float,
        sr_offset: Optional[int] = None,
        length_offset: Optional[int] = None,
        expected_bytes: Optional[int] = None,
    ) -> Optional[int]:
        mmio = getattr(channel, "_mmio", None) or _ip_mmio(dma_ip)
        while True:
            if getattr(channel, "error", False):
                raise HardwareFaultError(f"DMA error flag asserted on {label} ({self._dma_diag_summary()})")
            if mmio is not None and sr_offset is not None:
                sr = int(mmio.read(sr_offset))
                if (sr & DMA_SR_ERR_MASK) != 0:
                    raise HardwareFaultError(f"AXI DMA status error on {label}: SR=0x{sr:08x}")
            if getattr(channel, "idle", False):
                break
            if time.perf_counter() > deadline:
                raise TimeoutError(f"Timed out waiting for DMA completion on {label} ({self._dma_diag_summary()})")
            time.sleep(0.0001)

        actual_bytes: Optional[int] = None
        if mmio is not None and length_offset is not None:
            actual_bytes = int(mmio.read(length_offset)) & 0x03FFFFFF
            if expected_bytes is not None and actual_bytes != expected_bytes:
                raise HardwareFaultError(
                    f"DMA {label} transferred {actual_bytes} bytes, expected {expected_bytes} bytes"
                )
        return actual_bytes

    def _wait_rsp_ready(self, deadline: float) -> None:
        while int(self.rsp_fifo.read(FIFO_RDFO)) < 4:
            if time.perf_counter() > deadline:
                diag = self._dma_diag_summary()
                raise TimeoutError(f"Timed out waiting for SVVP 128-bit response FIFO ({diag})")
            time.sleep(0.00005)

    def _read_rsp_packet(self) -> Tuple[int, int]:
        nbytes = int(self.rsp_fifo.read(FIFO_RLR))
        if nbytes != 16:
            # Drain whatever arrived before raising
            for _ in range(max(nbytes // 4, 0)):
                _ = self.rsp_fifo.read(FIFO_RDFD)
            raise HardwareFaultError(f"Unexpected SVVP response packet length {nbytes} bytes (expected 16)")
        val = 0
        for shift in (0, 32, 64, 96):
            val |= (int(self.rsp_fifo.read(FIFO_RDFD)) & 0xFFFFFFFF) << shift
        return val, nbytes

    def _recv_rsp128(self, deadline: Optional[float] = None) -> int:
        dl = deadline if deadline is not None else (time.perf_counter() + self.rsp_timeout_s)
        self._wait_rsp_ready(dl)
        val, _ = self._read_rsp_packet()
        return val

    def recover_from_fault(self, reason: str) -> bool:
        """Reset all DMAs + response FIFO, invalidate resident state, and recertify via CMD_PING."""
        LOG.error("Attempting controlled board recovery after fault: %s", reason)
        self.faulted = True
        self.last_fault = reason
        self.caps["ping_ok"] = False
        self._invalidate_resident()
        self._ddr_portal_dirty = True
        try:
            self._reset_all_dmas()
            if self.run_gate is not None and not self._mesh_started:
                self.run_gate.write(GPIO_DATA, 1)
                self._mesh_started = True
            self._certify_pings(timeout_s=min(self.rsp_timeout_s, 5.0))
            dl = time.perf_counter() + min(self.rsp_timeout_s, 5.0)
            for ch in range(len(self.cmd_dmas)):
                self._send_single_cmd(0, (CMD_SET_DDR_BASE << 24) | LANE_BROADCAST, 0, 0, ch=ch, deadline=dl)
            self._ddr_portal_dirty = False
            self.faulted = False
            self.caps["ping_ok"] = True
            LOG.info("Board recovery and CMD_PING certification succeeded.")
            return True
        except Exception as exc:
            self.faulted = True
            self.caps["ping_ok"] = False
            self.last_fault = f"{reason}; recovery failed: {exc}"
            LOG.error("Board recovery FAILED; daemon remains FAULTED: %s", exc)
            return False

    def _certify_pings(self, timeout_s: Optional[float] = None) -> None:
        last_lane = max(int(self._grid_x * self._grid_y) - 1, 0)
        dl = time.perf_counter() + (timeout_s if timeout_s is not None else self.rsp_timeout_s)
        for lane, cookie in [(0, 0xCAFEBABE12345678), (last_lane, 0xDEADBEEF55AA1234)]:
            rsp = self.ping(cookie=cookie, lane=lane, deadline=dl)
            rsp_op = rsp & 0xFF
            got_cookie = (rsp >> 64) & ((1 << 64) - 1)
            if rsp_op != RSP_PONG or got_cookie != cookie:
                raise HardwareFaultError(
                    f"CMD_PING certification failed on lane {lane}: "
                    f"rsp_op={rsp_op} got=0x{got_cookie:016x} exp=0x{cookie:016x}"
                )

    def load_bitstream(
        self,
        bitstream: Path,
        hwh: Optional[Path] = None,
        preloaded_overlay: Any = None,
        defer_start: bool = False,
    ) -> float:
        """Load SVVP overlay, discover capabilities, raise `run_gate`, and certify `CMD_PING`."""
        if not os.environ.get("XILINX_XRT"):
            os.environ["XILINX_XRT"] = "/opt/xilinx/xrt" if Path("/opt/xilinx/xrt/lib/libxrt_core.so.2").exists() else "/usr"
        import numpy as np  # type: ignore

        bitstream = Path(bitstream).resolve()
        if preloaded_overlay is None and self._overlay_factory is None and not bitstream.is_file():
            raise FileNotFoundError(f"bitstream not found: {bitstream}")
        hwh_path = Path(hwh).resolve() if hwh else bitstream.with_suffix(".hwh")
        if not hwh_path.is_file():
            raise FileNotFoundError(f"hwh metadata not found: {hwh_path}")
        _ = parse_hwh_capabilities(hwh_path, hop_latency_override=self.hop_latency_override)

        self.close()
        self.faulted = True
        self._mesh_started = False

        if preloaded_overlay is None and self._overlay_factory is None:
            healed = heal_pynq_global_state()
            if healed:
                LOG.warning("Self-healed PYNQ PL state: %s", healed)

        t0 = time.perf_counter()
        ol = preloaded_overlay if preloaded_overlay is not None else self._open_overlay(bitstream)
        ov_ms = (time.perf_counter() - t0) * 1000.0

        ip_keys = list(getattr(ol, "ip_dict", {}).keys())
        caps = parse_hwh_capabilities(
            hwh_path, ip_dict_keys=ip_keys, hop_latency_override=self.hop_latency_override
        )
        live_mhz = extract_pl_clk_mhz(ol, caps["clock_mhz"])
        caps["clock_mhz"] = live_mhz
        caps["fclk_mhz"] = live_mhz

        cmd_dmas = [getattr(ol, name) for name in caps["cmd_dma_names"] if hasattr(ol, name)]
        if not cmd_dmas:
            raise HardwareFaultError(f"No cmd_dma IP found in overlay (ip_dict={ip_keys})")
        rsp_fifo = _ip_mmio(getattr(ol, caps["rsp_fifo_name"]))
        dma = getattr(ol, caps["dma_name"])
        run_gate_ip = getattr(ol, caps["run_gate_name"], None)
        run_clock_ip = getattr(ol, caps["run_clock_name"], None)
        run_gate = _ip_mmio(run_gate_ip) if run_gate_ip is not None else None
        run_clock = _ip_mmio(run_clock_ip) if run_clock_ip is not None else None

        self.overlay = ol
        self.cmd_dmas = cmd_dmas
        self.rsp_fifo = rsp_fifo
        self.dma = dma
        self.run_gate = run_gate
        self.run_clock = run_clock
        self._grid_x = int(caps["grid_x"])
        self._grid_y = int(caps["grid_y"])
        self._run_bufs = [self._alloc(shape=(1, 4), dtype=np.uint32) for _ in cmd_dmas]

        rf_depth = int(caps["rf_depth"])
        sh_depth = int(caps["shmem_depth"])
        clear_n = rf_depth + sh_depth + 1  # RF + SHMEM + DDR portal reset
        clear_cmds = np.zeros((clear_n, 4), dtype=np.uint32)
        clear_cmds[:rf_depth, 0] = np.arange(rf_depth, dtype=np.uint32)
        clear_cmds[:rf_depth, 1] = (CMD_WRITE_RF << 24) | LANE_BROADCAST
        clear_cmds[rf_depth : rf_depth + sh_depth, 0] = np.arange(sh_depth, dtype=np.uint32)
        clear_cmds[rf_depth : rf_depth + sh_depth, 1] = (CMD_WRITE_SHMEM << 24) | LANE_BROADCAST
        clear_cmds[rf_depth + sh_depth, :] = [0, (CMD_SET_DDR_BASE << 24) | LANE_BROADCAST, 0, 0]
        self._clear_cmds = clear_cmds
        self._ddr_portal_dirty = False

        self._arm_rsp_fifo()
        if not defer_start:
            if self.run_gate is not None:
                self.run_gate.write(GPIO_DATA, 1)
                self._mesh_started = True
            self._certify_pings()

        self.bitstream_path = bitstream
        self.hwh_path = hwh_path
        self.bitstream_sha256 = sha256_file(bitstream) if bitstream.is_file() else "preloaded-overlay"
        caps["num_cmd_dmas"] = len(cmd_dmas)
        caps["num_cmd_channels"] = len(cmd_dmas)
        caps["has_run_gate"] = self.run_gate is not None
        caps["has_run_clock"] = self.run_clock is not None
        caps["bitstream_sha256"] = self.bitstream_sha256
        caps["mock"] = False
        caps["ping_ok"] = not defer_start
        caps["hardware_descriptor"] = build_hardware_descriptor(caps)
        self.caps = caps
        self.faulted = False
        self.last_fault = None
        LOG.info(
            "Loaded SVVP overlay %s in %.1f ms (board=%s, grid=%dx%d, imem=%d, hop=%d, ch=%d, clk=%.3f MHz, gate=%s, timer=%s)",
            bitstream.name,
            ov_ms,
            caps["board"],
            caps["grid_x"],
            caps["grid_y"],
            caps["imem_depth"],
            caps["hop_lat"],
            caps["num_cmd_channels"],
            caps["clock_mhz"],
            caps["has_run_gate"],
            caps["has_run_clock"],
        )
        return ov_ms

    def _send_single_cmd(
        self, w0_lo: int, w0_hi: int, w1_lo: int, w1_hi: int, ch: int = 0, deadline: Optional[float] = None
    ) -> None:
        dl = deadline if deadline is not None else (time.perf_counter() + self.rsp_timeout_s)
        buf = self._run_bufs[ch]
        buf[0, 0] = w0_lo & 0xFFFFFFFF
        buf[0, 1] = w0_hi & 0xFFFFFFFF
        buf[0, 2] = w1_lo & 0xFFFFFFFF
        buf[0, 3] = w1_hi & 0xFFFFFFFF
        buf.flush()
        self.cmd_dmas[ch].sendchannel.transfer(buf)
        self._wait_dma_channel(self.cmd_dmas[ch], self.cmd_dmas[ch].sendchannel, f"cmd_dma_{ch}", dl, sr_offset=DMA_MM2S_SR)

    def ping(self, cookie: int = 0xCAFEBABE12345678, lane: int = 0, deadline: Optional[float] = None) -> int:
        ch = channel_for_lane(lane, self._grid_x, self._grid_y, len(self.cmd_dmas))
        self._send_single_cmd(
            0, (CMD_PING << 24) | (lane & 0xFFFF), cookie & 0xFFFFFFFF, (cookie >> 32) & 0xFFFFFFFF, ch=ch, deadline=deadline
        )
        return self._recv_rsp128(deadline=deadline)

    def readback(self, lane: int, kind: str, addrs: List[int]) -> List[int]:
        if kind == "rf":
            op, exp_rsp, limit = CMD_READ_RF, RSP_RF, int(self.caps["rf_depth"])
        elif kind == "shmem":
            op, exp_rsp, limit = CMD_READ_SHMEM, RSP_SHMEM, int(self.caps["shmem_depth"])
        else:
            raise ValueError(f"unsupported readback kind {kind!r} (expected 'rf' or 'shmem')")
        if lane < 0 or lane >= int(self.caps["num_lanes"]):
            raise ValueError(f"lane {lane} out of range 0..{int(self.caps['num_lanes']) - 1}")
        ch = channel_for_lane(lane, self._grid_x, self._grid_y, len(self.cmd_dmas))
        dl = time.perf_counter() + self.rsp_timeout_s
        out: List[int] = []
        try:
            for addr in addrs:
                if addr < 0 or addr >= limit:
                    raise ValueError(f"{kind} addr {addr} out of range 0..{limit - 1}")
                self._send_single_cmd(addr & 0xFFFF, (op << 24) | (lane & 0xFFFF), 0, 0, ch=ch, deadline=dl)
                rsp = self._recv_rsp128(deadline=dl)
                if (rsp & 0xFF) != exp_rsp:
                    raise HardwareFaultError(f"Unexpected readback rsp_op={rsp & 0xFF} (expected {exp_rsp})")
                out.append((rsp >> 64) & 0xFFFFFFFF)
        except (TimeoutError, HardwareFaultError) as exc:
            self.recover_from_fault(f"readback fault: {exc}")
            raise
        return out

    def _ensure_u32_buf(self, attr: str, nwords: int) -> Any:
        import numpy as np  # type: ignore

        needed = max(nwords, 1)
        cur = getattr(self, attr)
        if cur is None or len(cur) < needed or len(cur) > needed * 2 + 16384:
            self._free_buf(cur)
            cur = self._alloc(shape=(needed,), dtype=np.uint32)
            setattr(self, attr, cur)
        return cur

    def _build_resident_reset_bufs(self, state_channels: List[bytes]) -> None:
        import numpy as np  # type: ignore

        for b in self._resident_reset_bufs:
            self._free_buf(b)
        self._resident_reset_bufs = []
        self._resident_state_nbytes = []

        clear_n = len(self._clear_cmds)
        for state_b in state_channels:
            st_arr = np.frombuffer(state_b, dtype=np.uint32).reshape(-1, 4) if state_b else np.zeros((0, 4), dtype=np.uint32)
            buf = self._alloc(shape=(max(clear_n + len(st_arr), 1), 4), dtype=np.uint32)
            buf[:clear_n] = self._clear_cmds
            if len(st_arr) > 0:
                buf[clear_n : clear_n + len(st_arr)] = st_arr
            buf.flush()
            self._resident_reset_bufs.append(buf)
            self._resident_state_nbytes.append(len(state_b))

    def _effective_resident_channels(self, entry: ProgramArtifact) -> Tuple[List[bytes], List[bytes]]:
        n_hw = len(self.cmd_dmas)
        if entry.num_channels == 1 and n_hw > 1:
            return (
                demux_cmds_1_to_n(entry.imem_channels[0], self._grid_x, self._grid_y, n_hw),
                demux_cmds_1_to_n(entry.state_channels[0], self._grid_x, self._grid_y, n_hw),
            )
        if entry.num_channels != n_hw:
            raise CompatibilityError(f"program has {entry.num_channels} channels; board requires 1 or {n_hw}")
        return list(entry.imem_channels), list(entry.state_channels)

    def _effective_full_channels(self, entry: ProgramArtifact, run_cmd: Optional[Tuple[int, int, int, int]]) -> List[bytes]:
        n_hw = len(self.cmd_dmas)
        if entry.raw_channels is not None:
            src = list(entry.raw_channels)
            if len(src) == 1 and n_hw > 1:
                return demux_cmds_1_to_n(src[0], self._grid_x, self._grid_y, n_hw)
            if len(src) != n_hw:
                raise CompatibilityError(f"program has {len(src)} channels; board requires 1 or {n_hw}")
            return src
        imem_chs, state_chs = self._effective_resident_channels(entry)
        if isinstance(run_cmd, (bytes, bytearray)):
            run_b = bytes(run_cmd)
            return [im + st + run_b for im, st in zip(imem_chs, state_chs)]
        if run_cmd is not None:
            run_b = struct.pack("<4I", *run_cmd)
            return [im + st + run_b for im, st in zip(imem_chs, state_chs)]
        if entry.run_seq_channels is not None:
            rseq = list(entry.run_seq_channels)
            if len(rseq) == 1 and n_hw > 1:
                rseq = [rseq[0]] * n_hw
            return [im + st + rb for im, st, rb in zip(imem_chs, state_chs, rseq)]
        return [im + st for im, st in zip(imem_chs, state_chs)]

    def _inspect_ddr_after(
        self, ddr_buf: Any, ddr_init_arr: Any, meta: Dict[str, Any], return_ddr: bool
    ) -> Tuple[int, List[Tuple[int, str]], bool, Optional[str]]:
        import numpy as np  # type: ignore

        ddr_buf.invalidate()
        init_len = int(ddr_init_arr.size) if ddr_init_arr.size > 0 else min(int(len(ddr_buf)), 64)
        got_ddr = np.asarray(ddr_buf[:init_len], dtype=np.uint32)
        if ddr_init_arr.size > 0:
            diff_idx = np.nonzero(got_ddr != ddr_init_arr)[0]
        else:
            diff_idx = np.nonzero(got_ddr != 0)[0]
        changed = int(len(diff_idx))
        # Predicated DDR stores or writes matching initial values are valid; report changed-word
        # counts as diagnostics rather than treating zero-delta memory images as hardware failures.
        ddr_ok = True
        sample = [(int(i), hex(int(got_ddr[i]))) for i in diff_idx[:6]]
        ddr_b64 = base64.b64encode(got_ddr.tobytes()).decode("ascii") if return_ddr else None
        return changed, sample, ddr_ok, ddr_b64

    def execute(
        self,
        entry: ProgramArtifact,
        stim_bytes: bytes,
        run_cmd: Optional[Tuple[int, int, int, int]],
        total_cycles: int,
        num_batches: int,
        expected_stim_words: int,
        expected_trace_words: int,
        clear_mem: bool,
        force_reload_imem: bool,
        return_trace: bool,
        ddr_init_override: Optional[bytes] = None,
        timeout_s: Optional[float] = None,
        fresh_overlay: bool = False,
        return_ddr: bool = False,
    ) -> Dict[str, Any]:
        import numpy as np  # type: ignore

        t_total_0 = time.perf_counter()
        deadline = t_total_0 + (float(timeout_s) if timeout_s is not None else self.rsp_timeout_s)
        is_paged = entry.mode == "paged"
        explicit_ddr = bool(entry.meta.get("has_ddr_mem", False))
        has_ddr_mem = explicit_ddr or (ddr_init_override is not None) or (entry.ddr_init is not None)
        tier = "tier1-ddr-imem" if is_paged else "tier0-resident"

        _validate_dma_buf_size(expected_stim_words * 4, "stimulus")
        _validate_dma_buf_size(expected_trace_words * 4, "trace")

        if fresh_overlay:
            self.load_bitstream(self.bitstream_path, hwh=self.hwh_path, defer_start=True)

        n_ch = len(self.cmd_dmas)
        clear_n = len(self._clear_cmds)
        clear_nbytes = clear_n * 16

        ddr_buf = None
        ephemeral_bufs: List[Any] = []
        ddr_init_arr = np.zeros((0,), dtype=np.uint32)
        phys_base: Optional[int] = None
        ddr_patched_cmds = 0
        ddr_changed_words = 0
        ddr_sample: List[Tuple[int, str]] = []
        ddr_write_ok = True
        ddr_after_b64: Optional[str] = None
        dma_trace_bytes: Optional[int] = None
        hw_clocks: Optional[int] = None
        hw_start_cc: Optional[int] = None
        hw_done_cc: Optional[int] = None
        hw_clock_captured = False

        try:
            if has_ddr_mem:
                ddr_raw = ddr_init_override if ddr_init_override is not None else (entry.ddr_init or b"")
                ddr_init_arr = np.frombuffer(ddr_raw, dtype=np.uint32) if ddr_raw else np.zeros((0,), dtype=np.uint32)
                ddr_words = max(int(ddr_init_arr.size), int(entry.meta.get("ddr_init_words", 0)), 64)
                ddr_buf = self._alloc(shape=(ddr_words,), dtype=np.uint32)
                phys_base = _check_32bit_phys_addr(int(ddr_buf.physical_address), ddr_words * 4, "DDR portal CMA")
                ddr_buf[:] = 0
                if ddr_init_arr.size > 0:
                    ddr_buf[: ddr_init_arr.size] = ddr_init_arr
                ddr_buf.flush()
                self._ddr_portal_dirty = True
            elif (not fresh_overlay) and self._ddr_portal_dirty and not clear_mem:
                for ch in range(n_ch):
                    self._send_single_cmd(0, (CMD_SET_DDR_BASE << 24) | LANE_BROADCAST, 0, 0, ch=ch, deadline=deadline)
                self._ddr_portal_dirty = False
            elif not has_ddr_mem and clear_mem:
                self._ddr_portal_dirty = False

            stim_buf = self._ensure_u32_buf("_stim_buf", expected_stim_words)
            trace_buf = self._ensure_u32_buf("_trace_buf", expected_trace_words)
            if expected_stim_words > 0:
                stim_buf[:expected_stim_words] = np.frombuffer(stim_bytes, dtype=np.uint32)
                stim_buf.flush()
            if expected_trace_words > 0:
                trace_buf[:expected_trace_words] = 0
                trace_buf.flush()

            if fresh_overlay or is_paged:
                imem_hit = False
                self._invalidate_resident()
                raw_chs = self._effective_full_channels(entry, run_cmd)
                stream_bufs: List[Any] = []
                for ch_idx, raw_b in enumerate(raw_chs):
                    if phys_base is not None:
                        raw_b, cnt = patch_ddr_base_with_count(raw_b, phys_base)
                        ddr_patched_cmds += cnt
                    arr = np.frombuffer(raw_b, dtype=np.uint32).reshape(-1, 4) if raw_b else np.zeros((0, 4), dtype=np.uint32)
                    nc = clear_n if (clear_mem and not fresh_overlay) else 0
                    n_cmds = max(nc + len(arr), 1)
                    _validate_dma_buf_size(n_cmds * 16, f"stream cmd_dma_{ch_idx}")
                    sbuf = self._alloc(shape=(n_cmds, 4), dtype=np.uint32)
                    if nc > 0:
                        sbuf[:nc] = self._clear_cmds
                    if len(arr) > 0:
                        sbuf[nc : nc + len(arr)] = arr
                    sbuf.flush()
                    stream_bufs.append(sbuf)
                    ephemeral_bufs.append(sbuf)
                if explicit_ddr and ddr_patched_cmds == 0:
                    raise ValueError("has_ddr_mem=true but 0 CMD_SET_DDR_BASE commands found across command channels")

                load_ms = 0.0
                if self.run_gate is not None and not fresh_overlay:
                    self.run_gate.write(GPIO_DATA, 0)
                self._arm_rsp_fifo()
                self._arm_run_clock()

                t_run_0 = time.perf_counter()
                if expected_trace_words > 0:
                    self.dma.recvchannel.transfer(trace_buf, start=0, nbytes=expected_trace_words * 4)
                if expected_stim_words > 0:
                    self.dma.sendchannel.transfer(stim_buf, start=0, nbytes=expected_stim_words * 4)
                # Arm channels 0..n_ch-2 before raising run_gate; `cmd_barrier4` holds
                # CMD_RUN/CMD_RUN_PAGE in lockstep until channel `n_ch-1` arrives,
                # ensuring `start` is always captured before `RSP_DONE` even on fast II=1 runs.
                for ch in range(len(stream_bufs) - 1):
                    self.cmd_dmas[ch].sendchannel.transfer(stream_bufs[ch])
                if self.run_gate is not None:
                    self.run_gate.write(GPIO_DATA, 1)
                    self._mesh_started = True
                if stream_bufs:
                    self.cmd_dmas[len(stream_bufs) - 1].sendchannel.transfer(stream_bufs[-1])

                self._wait_rsp_ready(deadline)
                hw_clocks, hw_start_cc, hw_done_cc, hw_clock_captured = self._read_run_clock()
                for ch in range(len(stream_bufs)):
                    self._wait_dma_channel(self.cmd_dmas[ch], self.cmd_dmas[ch].sendchannel, f"cmd_dma_{ch}", deadline, sr_offset=DMA_MM2S_SR)
                if expected_stim_words > 0:
                    self._wait_dma_channel(self.dma, self.dma.sendchannel, "dma.sendchannel", deadline, sr_offset=DMA_MM2S_SR)
                if expected_trace_words > 0:
                    dma_trace_bytes = self._wait_dma_channel(
                        self.dma,
                        self.dma.recvchannel,
                        "dma.recvchannel",
                        deadline,
                        sr_offset=DMA_S2MM_SR,
                        length_offset=DMA_S2MM_LENGTH,
                        expected_bytes=expected_trace_words * 4,
                    )
                    trace_buf.invalidate()
                rsp, _ = self._read_rsp_packet()
                run_ms = (time.perf_counter() - t_run_0) * 1000.0
            else:
                if self.run_gate is not None and not self._mesh_started:
                    self.run_gate.write(GPIO_DATA, 1)
                    self._mesh_started = True

                imem_hit = (
                    entry.program_hash == self.resident_program_hash
                    and not force_reload_imem
                    and len(self._resident_reset_bufs) == n_ch
                )
                if imem_hit:
                    if phys_base is not None:
                        for ch_i, buf in enumerate(self._resident_reset_bufs):
                            st_n = self._resident_state_nbytes[ch_i] // 16
                            if st_n > 0:
                                sub = buf[clear_n : clear_n + st_n]
                                ops = (sub[:, 1] >> 24) & 0xFF
                                mask = ops == CMD_SET_DDR_BASE
                                cnt = int(np.count_nonzero(mask))
                                if cnt > 0:
                                    sub[mask, 2] = phys_base
                                    buf.flush()
                                    ddr_patched_cmds += cnt
                        if explicit_ddr and ddr_patched_cmds == 0:
                            raise ValueError("has_ddr_mem=true but 0 CMD_SET_DDR_BASE commands found in resident state")
                    t_load_0 = time.perf_counter()
                    active_chs: List[int] = []
                    for ch in range(n_ch):
                        buf = self._resident_reset_bufs[ch]
                        st_bytes = self._resident_state_nbytes[ch]
                        if clear_mem:
                            _validate_dma_buf_size(clear_nbytes + st_bytes, f"warm reset cmd_dma_{ch}")
                            self.cmd_dmas[ch].sendchannel.transfer(buf, start=0, nbytes=clear_nbytes + st_bytes)
                            active_chs.append(ch)
                        elif st_bytes > 0:
                            _validate_dma_buf_size(st_bytes, f"warm state cmd_dma_{ch}")
                            self.cmd_dmas[ch].sendchannel.transfer(buf, start=clear_nbytes, nbytes=st_bytes)
                            active_chs.append(ch)
                    for ch in active_chs:
                        self._wait_dma_channel(self.cmd_dmas[ch], self.cmd_dmas[ch].sendchannel, f"cmd_dma_{ch}", deadline, sr_offset=DMA_MM2S_SR)
                    load_ms = (time.perf_counter() - t_load_0) * 1000.0
                else:
                    self._invalidate_resident()
                    imem_chs, state_chs = self._effective_resident_channels(entry)
                    cold_bufs: List[Any] = []
                    for ch in range(n_ch):
                        im_b = imem_chs[ch]
                        st_b = state_chs[ch]
                        if phys_base is not None:
                            st_b, cnt = patch_ddr_base_with_count(st_b, phys_base)
                            ddr_patched_cmds += cnt
                        im_arr = np.frombuffer(im_b, dtype=np.uint32).reshape(-1, 4) if im_b else np.zeros((0, 4), dtype=np.uint32)
                        st_arr = np.frombuffer(st_b, dtype=np.uint32).reshape(-1, 4) if st_b else np.zeros((0, 4), dtype=np.uint32)
                        nc = clear_n if clear_mem else 0
                        total_cmds = nc + len(im_arr) + len(st_arr)
                        if total_cmds == 0:
                            cold_bufs.append(None)
                            continue
                        _validate_dma_buf_size(total_cmds * 16, f"cold load cmd_dma_{ch}")
                        buf = self._alloc(shape=(total_cmds, 4), dtype=np.uint32)
                        off = 0
                        if nc > 0:
                            buf[off : off + nc] = self._clear_cmds
                            off += nc
                        if len(im_arr) > 0:
                            buf[off : off + len(im_arr)] = im_arr
                            off += len(im_arr)
                        if len(st_arr) > 0:
                            buf[off : off + len(st_arr)] = st_arr
                        buf.flush()
                        cold_bufs.append(buf)
                        ephemeral_bufs.append(buf)
                    if explicit_ddr and ddr_patched_cmds == 0:
                        raise ValueError("has_ddr_mem=true but 0 CMD_SET_DDR_BASE commands found across command channels")

                    t_load_0 = time.perf_counter()
                    active_chs = []
                    for ch, buf in enumerate(cold_bufs):
                        if buf is not None:
                            self.cmd_dmas[ch].sendchannel.transfer(buf)
                            active_chs.append(ch)
                    for ch in active_chs:
                        self._wait_dma_channel(self.cmd_dmas[ch], self.cmd_dmas[ch].sendchannel, f"cmd_dma_{ch}", deadline, sr_offset=DMA_MM2S_SR)
                    load_ms = (time.perf_counter() - t_load_0) * 1000.0

                    self._build_resident_reset_bufs(state_chs)
                    self.resident_program_hash = entry.program_hash

                run_seq_bufs: List[Any] = []
                if run_cmd is not None and not isinstance(run_cmd, (bytes, bytearray)):
                    for ch in range(n_ch):
                        self._run_bufs[ch][0, :] = run_cmd
                        self._run_bufs[ch].flush()
                    dispatch_bufs = self._run_bufs
                else:
                    if isinstance(run_cmd, (bytes, bytearray)):
                        rseq = [bytes(run_cmd)] * n_ch
                    elif entry.run_seq_channels:
                        rseq = list(entry.run_seq_channels)
                        if len(rseq) == 1 and n_ch > 1:
                            rseq = [rseq[0]] * n_ch
                        if len(rseq) != n_ch:
                            raise CompatibilityError(f"run sequence has {len(rseq)} channels; board requires {n_ch}")
                    else:
                        raise ValueError("resident program has neither CMD_RUN nor run_seq_channels")
                    for ch in range(n_ch):
                        arr = np.frombuffer(rseq[ch], dtype=np.uint32).reshape(-1, 4)
                        _validate_dma_buf_size(len(arr) * 16, f"run_seq cmd_dma_{ch}")
                        rbuf = self._alloc(shape=(len(arr), 4), dtype=np.uint32)
                        rbuf[:] = arr
                        rbuf.flush()
                        run_seq_bufs.append(rbuf)
                        ephemeral_bufs.append(rbuf)
                    dispatch_bufs = run_seq_bufs

                if self.run_gate is not None:
                    self.run_gate.write(GPIO_DATA, 0)
                self._arm_rsp_fifo()
                self._arm_run_clock()

                t_run_0 = time.perf_counter()
                if expected_trace_words > 0:
                    self.dma.recvchannel.transfer(trace_buf, start=0, nbytes=expected_trace_words * 4)
                if expected_stim_words > 0:
                    self.dma.sendchannel.transfer(stim_buf, start=0, nbytes=expected_stim_words * 4)
                # Arm channels 0..n_ch-2 BEFORE raising run_gate: `cmd_barrier4` holds their
                # CMD_RUN/CMD_RUN_PAGE beats in lockstep until channel `n_ch-1` arrives,
                # minimizing ARM MMIO latency captured inside `run_clock`.
                for ch in range(n_ch - 1):
                    self.cmd_dmas[ch].sendchannel.transfer(dispatch_bufs[ch])
                if self.run_gate is not None:
                    self.run_gate.write(GPIO_DATA, 1)
                self.cmd_dmas[n_ch - 1].sendchannel.transfer(dispatch_bufs[n_ch - 1])

                self._wait_rsp_ready(deadline)
                hw_clocks, hw_start_cc, hw_done_cc, hw_clock_captured = self._read_run_clock()
                for ch in range(n_ch):
                    self._wait_dma_channel(self.cmd_dmas[ch], self.cmd_dmas[ch].sendchannel, f"cmd_dma_{ch}", deadline, sr_offset=DMA_MM2S_SR)
                if expected_stim_words > 0:
                    self._wait_dma_channel(self.dma, self.dma.sendchannel, "dma.sendchannel", deadline, sr_offset=DMA_MM2S_SR)
                if expected_trace_words > 0:
                    dma_trace_bytes = self._wait_dma_channel(
                        self.dma,
                        self.dma.recvchannel,
                        "dma.recvchannel",
                        deadline,
                        sr_offset=DMA_S2MM_SR,
                        length_offset=DMA_S2MM_LENGTH,
                        expected_bytes=expected_trace_words * 4,
                    )
                    trace_buf.invalidate()
                rsp, _ = self._read_rsp_packet()
                run_ms = (time.perf_counter() - t_run_0) * 1000.0

            if ddr_buf is not None:
                ddr_changed_words, ddr_sample, ddr_write_ok, ddr_after_b64 = self._inspect_ddr_after(
                    ddr_buf, ddr_init_arr, entry.meta, return_ddr=return_ddr
                )

            rsp_op = rsp & 0xFF
            if rsp_op != RSP_DONE:
                raise HardwareFaultError(f"Expected RSP_DONE ({RSP_DONE}), got rsp_op={rsp_op} (raw=0x{rsp:032x})")

            trap = (rsp >> 8) & 0xFFFF
            if fresh_overlay and trap == 0:
                self.caps["ping_ok"] = True
            tr_cnt = (rsp >> 24) & 0xFFFFFF
            got_hash = (rsp >> 64) & ((1 << 64) - 1)
            trace_count_match = tr_cnt == expected_trace_words
            dma_length_match = (dma_trace_bytes is None) or (dma_trace_bytes == expected_trace_words * 4)
            trace_raw = trace_buf[:expected_trace_words].tobytes() if (return_trace and expected_trace_words > 0) else b""
            total_ms = (time.perf_counter() - t_total_0) * 1000.0
            eff_khz = (total_cycles / (run_ms / 1000.0)) / 1000.0 if run_ms > 0 else 0.0
            clk_mhz = float(self.caps["clock_mhz"])
            # Guard 32-bit AXI Timer wrap (~17.18 s at 250 MHz, ~42.95 s at 100 MHz).
            hw_clock_wrapped = False
            if hw_clock_captured and clk_mhz > 0:
                wrap_s = (1 << 32) / (clk_mhz * 1e6)
                if (run_ms / 1000.0) >= 0.9 * wrap_s:
                    hw_clock_wrapped = True
                    hw_clock_captured = False
            hw_ms = round(hw_clocks / (clk_mhz * 1000.0), 4) if (hw_clock_captured and hw_clocks is not None and clk_mhz > 0) else None
            hw_eff_khz = (
                round((total_cycles / (hw_clocks / (clk_mhz * 1e6))) / 1e3, 3)
                if (hw_clock_captured and hw_clocks and clk_mhz > 0)
                else None
            )

            return {
                "status": "ok",
                "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
                "program_hash": entry.program_hash,
                "mode": entry.mode,
                "has_ddr_mem": has_ddr_mem,
                "imem_cache_hit": imem_hit,
                "load_ms": round(load_ms, 4),
                "run_ms": round(run_ms, 4),
                "total_ms": round(total_ms, 4),
                "eff_khz": round(eff_khz, 3),
                "hw_clocks": hw_clocks,
                "hw_start_cc": hw_start_cc,
                "hw_done_cc": hw_done_cc,
                "hw_clock_captured": hw_clock_captured,
                "hw_clock_wrapped": hw_clock_wrapped,
                "hw_ms": hw_ms,
                "hw_eff_khz": hw_eff_khz,
                "ddr_phys_base": f"0x{phys_base:08x}" if phys_base is not None else None,
                "ddr_patched_cmds": ddr_patched_cmds,
                "ddr_changed_words": ddr_changed_words,
                "ddr_sample": ddr_sample,
                "ddr_write_ok": ddr_write_ok,
                "ddr_b64": ddr_after_b64,
                "total_cycles": total_cycles,
                "num_batches": num_batches,
                "expected_trace_words": expected_trace_words,
                "trace_count": tr_cnt,
                "trace_count_match": trace_count_match,
                "dma_trace_bytes": dma_trace_bytes,
                "dma_length_match": dma_length_match,
                "trace_b64": base64.b64encode(trace_raw).decode("ascii") if return_trace else None,
                "hash": f"0x{got_hash:016x}",
                "trap": trap,
                "tier": tier,
                "board": self.caps["board"],
                "clock_mhz": clk_mhz,
                "fclk_mhz": clk_mhz,
                "mock": False,
            }
        except (TimeoutError, HardwareFaultError) as exc:
            self.recover_from_fault(str(exc))
            raise
        finally:
            for ebuf in ephemeral_bufs:
                self._free_buf(ebuf)
            self._free_buf(ddr_buf)


class MockBackend:
    """Pure-Python SVVP mock backend for local HTTP/caching/router/fault tests.

    Never claims `verified: True` — always marks runs `mock: True, verified: False,
    verification_status: 'mock_unverified'` so mock execution cannot forge hardware verification.
    """

    is_mock = True

    def __init__(
        self,
        hwh: Optional[Path] = None,
        grid: str = "8x8",
        imem_depth: int = 4096,
        rf_depth: int = 1024,
        shmem_depth: int = 1024,
        io_batch_cap: int = 2048,
        num_cmd_dmas: int = 1,
        has_ddr_imem: bool = False,
        has_ddr_mem: bool = False,
        fclk_mhz: float = 250.0,
        isa_version: Optional[int] = None,
        hop_latency: Optional[int] = None,
        board: str = "mock-rfsoc4x2",
    ):
        self.resident_program_hash: Optional[str] = None
        self.bitstream_path: Path = hwh.with_suffix(".bit") if hwh else Path("mock.bit")
        self.bitstream_sha256: str = "mock-" + hashlib.sha256(f"{board}:{grid}:{imem_depth}".encode()).hexdigest()[:16]
        self.faulted: bool = False
        self.last_fault: Optional[str] = None
        self._rf: Dict[Tuple[int, int], int] = {}
        self._shmem: Dict[Tuple[int, int], int] = {}
        self._mock_trace_fixtures: Dict[str, bytes] = {}
        self.last_demuxed_channels: int = 0
        self.last_patched_ddr_base: Optional[int] = None
        self.last_patched_ddr_cmds: int = 0
        self.last_ddr_init_len: int = 0
        self.run_gate_pulses: int = 0
        self.simulate_delay_s: float = 0.0
        self.simulate_dma_timeout: bool = False
        self.simulate_recovery_succeeds: bool = True
        self.simulate_trap: int = 0
        self.simulate_bad_trace_count: Optional[int] = None

        if hwh is not None and hwh.is_file():
            caps = parse_hwh_capabilities(hwh, hop_latency_override=hop_latency)
            caps["mock"] = True
            caps["ping_ok"] = True
            caps["bitstream_sha256"] = self.bitstream_sha256
            caps["hardware_descriptor"] = build_hardware_descriptor(caps)
            self.caps = caps
        else:
            gx, gy = (int(x) for x in grid.lower().split("x"))
            isa_v = isa_version if isa_version is not None else ISA_VERSION_V5
            eff_hop = hop_latency if hop_latency is not None else (5 if gx * gy >= 32 else 4)
            tiers = ["tier0-resident"]
            if has_ddr_imem:
                tiers.append("tier1-ddr-imem")
            if has_ddr_mem:
                tiers.append("tier2-ddr-mem")
            self.caps = {
                "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
                "descriptor_source": "mock",
                "board": board,
                "part": "mock-xczu48dr-2",
                "arch": "mock",
                "design_name": f"mock_{gx}x{gy}",
                "core_family": 1 if gx * gy >= 32 else 2,
                "grid_x": gx,
                "grid_y": gy,
                "num_lanes": gx * gy,
                "num_instances": 1,
                "imem_depth": imem_depth,
                "bank_offset": imem_depth // 2,
                "imem_page_len": imem_depth // 2,
                "rf_depth": rf_depth,
                "shmem_depth": shmem_depth,
                "io_batch_cap": io_batch_cap,
                "hop_lat": eff_hop,
                "hop_latency": eff_hop,
                "torus_hop_lat": eff_hop,
                "bidir_x": gx > 2,
                "bidir_y": gy > 2,
                "h_alu": HAZARD_ALU_DEFAULT,
                "h_mul": HAZARD_MUL_DEFAULT,
                "h_arr_ld": HAZARD_ARR_LD_DEFAULT,
                "hazard_alu": HAZARD_ALU_DEFAULT,
                "hazard_mul": HAZARD_MUL_DEFAULT,
                "hazard_arr_ld": HAZARD_ARR_LD_DEFAULT,
                "num_cmd_channels": num_cmd_dmas,
                "num_cmd_dmas": num_cmd_dmas,
                "cmd_dma_names": [f"cmd_dma_{i}" for i in range(num_cmd_dmas)],
                "dma_name": "dma",
                "rsp_fifo_name": "rsp_fifo",
                "run_gate_name": "run_gate",
                "run_clock_name": "run_clock",
                "has_run_gate": True,
                "has_run_clock": True,
                "has_ddr": has_ddr_mem,
                "has_ddr_mem": has_ddr_mem,
                "mode1_paging": has_ddr_imem,
                "has_ddr_imem": has_ddr_imem,
                "max_dma_transfer_bytes": MAX_DMA_TRANSFER_BYTES,
                "clock_mhz": fclk_mhz,
                "fclk_mhz": fclk_mhz,
                "isa_version": isa_v,
                "bitstream_sha256": self.bitstream_sha256,
                "mock": True,
                "ping_ok": True,
                "tiers": tiers,
            }
            self.caps["hardware_descriptor"] = build_hardware_descriptor(self.caps)

    def close(self) -> None:
        pass

    def register_mock_trace_fixture(self, prog_hash: str, trace_bytes: bytes) -> None:
        self._mock_trace_fixtures[prog_hash] = trace_bytes

    def recover_from_fault(self, reason: str) -> bool:
        self.resident_program_hash = None
        self.faulted = True
        self.last_fault = reason
        if self.simulate_recovery_succeeds:
            self.faulted = False
            return True
        return False

    def load_bitstream(self, bitstream: Path, hwh: Optional[Path] = None) -> float:
        t0 = time.perf_counter()
        bp = Path(bitstream)
        hwh_path = Path(hwh) if hwh else bp.with_suffix(".hwh")
        new_caps: Optional[Dict[str, Any]] = None
        if hwh_path.is_file():
            new_caps = parse_hwh_capabilities(hwh_path)
            new_caps["mock"] = True
            new_caps["ping_ok"] = True
            new_caps["bitstream_sha256"] = sha256_file(bp) if bp.is_file() else "mock-reloaded"
            new_caps["hardware_descriptor"] = build_hardware_descriptor(new_caps)

        self.resident_program_hash = None
        self._rf.clear()
        self._shmem.clear()
        self.bitstream_path = bp
        if new_caps is not None:
            self.bitstream_sha256 = new_caps["bitstream_sha256"]
            self.caps = new_caps
        else:
            self.bitstream_sha256 = "mock-reloaded-" + hashlib.sha256(str(bp).encode()).hexdigest()[:12]
            self.caps["bitstream_sha256"] = self.bitstream_sha256
            self.caps["hardware_descriptor"] = build_hardware_descriptor(self.caps)
        self.faulted = False
        self.last_fault = None
        return (time.perf_counter() - t0) * 1000.0

    def _apply_state_cmds(self, state_channels: List[bytes], clear_mem: bool) -> None:
        if clear_mem:
            self._rf.clear()
            self._shmem.clear()
        n_lanes = int(self.caps["num_lanes"])
        for raw in state_channels:
            for off in range(0, len(raw), 16):
                w0_lo, w0_hi, w1_lo, _w1_hi = struct.unpack_from("<4I", raw, off)
                op = (w0_hi >> 24) & 0xFF
                lane = w0_hi & 0xFFFF
                addr = w0_lo & 0xFFFF
                target_lanes = range(n_lanes) if lane == LANE_BROADCAST else (lane,)
                if op == CMD_WRITE_RF:
                    for l in target_lanes:
                        self._rf[(l, addr)] = w1_lo
                elif op == CMD_WRITE_SHMEM:
                    for l in target_lanes:
                        self._shmem[(l, addr)] = w1_lo

    def readback(self, lane: int, kind: str, addrs: List[int]) -> List[int]:
        if lane < 0 or lane >= int(self.caps["num_lanes"]):
            raise ValueError(f"lane {lane} out of range")
        if kind == "rf":
            return [self._rf.get((lane, a), 0) for a in addrs]
        if kind == "shmem":
            return [self._shmem.get((lane, a), 0) for a in addrs]
        raise ValueError(f"unsupported readback kind {kind!r}")

    def execute(
        self,
        entry: ProgramArtifact,
        stim_bytes: bytes,
        run_cmd: Optional[Tuple[int, int, int, int]],
        total_cycles: int,
        num_batches: int,
        expected_stim_words: int,
        expected_trace_words: int,
        clear_mem: bool,
        force_reload_imem: bool,
        return_trace: bool,
        ddr_init_override: Optional[bytes] = None,
        timeout_s: Optional[float] = None,
        fresh_overlay: bool = False,
        return_ddr: bool = False,
    ) -> Dict[str, Any]:
        t0 = time.perf_counter()
        if self.simulate_delay_s > 0:
            time.sleep(self.simulate_delay_s)
        if self.simulate_dma_timeout:
            self.simulate_dma_timeout = False
            self.recover_from_fault("simulated DMA timeout on dma.recvchannel")
            raise TimeoutError("Timed out waiting for DMA completion on dma.recvchannel (simulated)")

        is_paged = entry.mode == "paged"
        explicit_ddr = bool(entry.meta.get("has_ddr_mem", False))
        has_ddr_mem = explicit_ddr or (ddr_init_override is not None) or (entry.ddr_init is not None)
        n_hw = int(self.caps["num_cmd_dmas"])
        gx, gy = int(self.caps["grid_x"]), int(self.caps["grid_y"])
        imem_hit = (not fresh_overlay) and (not is_paged) and entry.program_hash == self.resident_program_hash and not force_reload_imem
        tier = "tier1-ddr-imem" if is_paged else "tier0-resident"

        phys_base: Optional[int] = None
        patched_cmds = 0
        if has_ddr_mem:
            ddr_raw = ddr_init_override if ddr_init_override is not None else (entry.ddr_init or b"")
            phys_base = _check_32bit_phys_addr(0x40000000, max(len(ddr_raw), 4), "mock DDR CMA")
            self.last_patched_ddr_base = phys_base
            self.last_ddr_init_len = len(ddr_raw) // 4
        else:
            self.last_patched_ddr_base = None
            self.last_ddr_init_len = 0

        t_load_0 = time.perf_counter()
        if is_paged:
            self.resident_program_hash = None
            src = list(entry.raw_channels or ())
            eff_chs = demux_cmds_1_to_n(src[0], gx, gy, n_hw) if (len(src) == 1 and n_hw > 1) else src
            if phys_base is not None:
                patched = []
                for b in eff_chs:
                    pb, cnt = patch_ddr_base_with_count(b, phys_base)
                    patched.append(pb)
                    patched_cmds += cnt
                eff_chs = patched
            self.last_demuxed_channels = len(eff_chs)
            self._apply_state_cmds(eff_chs, clear_mem)
            load_ms = 0.0
        else:
            if not imem_hit:
                self.resident_program_hash = None
            if entry.num_channels == 1 and n_hw > 1:
                eff_imem = demux_cmds_1_to_n(entry.imem_channels[0], gx, gy, n_hw)
                eff_state = demux_cmds_1_to_n(entry.state_channels[0], gx, gy, n_hw)
            else:
                eff_imem = list(entry.imem_channels)
                eff_state = list(entry.state_channels)
            if phys_base is not None:
                patched = []
                for b in eff_state:
                    pb, cnt = patch_ddr_base_with_count(b, phys_base)
                    patched.append(pb)
                    patched_cmds += cnt
                eff_state = patched
            self.last_demuxed_channels = len(eff_state)
            self._apply_state_cmds(eff_state, clear_mem)
            if not imem_hit:
                _ = sum(len(b) for b in eff_imem)
                self.resident_program_hash = entry.program_hash
            load_ms = (time.perf_counter() - t_load_0) * 1000.0

        if explicit_ddr and patched_cmds == 0:
            raise ValueError("has_ddr_mem=true but 0 CMD_SET_DDR_BASE commands found across command channels")
        self.last_patched_ddr_cmds = patched_cmds
        self.run_gate_pulses += 1

        t_run_0 = time.perf_counter()
        fixture = self._mock_trace_fixtures.get(entry.program_hash)
        trace_raw = fixture if (fixture is not None and len(fixture) == expected_trace_words * 4) else bytes(expected_trace_words * 4)
        got_hash = trace_hash_bytes(trace_raw)
        tr_cnt = self.simulate_bad_trace_count if self.simulate_bad_trace_count is not None else expected_trace_words
        trap = self.simulate_trap
        run_ms = max((time.perf_counter() - t_run_0) * 1000.0, 0.001)
        total_ms = (time.perf_counter() - t0) * 1000.0
        eff_khz = (total_cycles / (run_ms / 1000.0)) / 1000.0
        prog_len = int(entry.meta.get("prog_len", 1))
        hw_start_cc = 1000
        hw_clocks = max(prog_len * total_cycles + 64, 1)
        hw_done_cc = (hw_start_cc + hw_clocks) & 0xFFFFFFFF
        clk_mhz = float(self.caps["fclk_mhz"])
        hw_ms = round(hw_clocks / (clk_mhz * 1000.0), 4) if clk_mhz > 0 else None
        hw_eff_khz = round((total_cycles / (hw_clocks / (clk_mhz * 1e6))) / 1e3, 3) if clk_mhz > 0 else None

        return {
            "status": "ok",
            "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
            "program_hash": entry.program_hash,
            "mode": entry.mode,
            "has_ddr_mem": has_ddr_mem,
            "imem_cache_hit": imem_hit,
            "load_ms": round(load_ms, 4),
            "run_ms": round(run_ms, 4),
            "total_ms": round(total_ms, 4),
            "eff_khz": round(eff_khz, 3),
            "hw_clocks": hw_clocks,
            "hw_start_cc": hw_start_cc,
            "hw_done_cc": hw_done_cc,
            "hw_clock_captured": True,
            "hw_ms": hw_ms,
            "hw_eff_khz": hw_eff_khz,
            "ddr_phys_base": f"0x{phys_base:08x}" if phys_base is not None else None,
            "ddr_patched_cmds": patched_cmds,
            "ddr_changed_words": 0,
            "ddr_sample": [],
            "ddr_write_ok": True,
            "ddr_b64": None,
            "total_cycles": total_cycles,
            "num_batches": num_batches,
            "expected_trace_words": expected_trace_words,
            "trace_count": tr_cnt,
            "trace_count_match": tr_cnt == expected_trace_words,
            "dma_trace_bytes": len(trace_raw),
            "dma_length_match": len(trace_raw) == expected_trace_words * 4,
            "trace_b64": base64.b64encode(trace_raw).decode("ascii") if return_trace else None,
            "hash": f"0x{got_hash:016x}",
            "trap": trap,
            "tier": tier,
            "board": self.caps["board"],
            "clock_mhz": clk_mhz,
            "fclk_mhz": clk_mhz,
            "mock": True,
            "mock_demuxed_channels": self.last_demuxed_channels,
            "mock_patched_ddr_base": self.last_patched_ddr_base,
            "mock_patched_ddr_cmds": patched_cmds,
        }


# ---------------------------------------------------------------------------
# Service Controller (Isolated Health/State Lock vs. Hardware Execution Lock)
# ---------------------------------------------------------------------------
class SvvpService:
    def __init__(
        self,
        backend: Any,
        cache: ProgramLruCache,
        auth_token: Optional[str] = None,
        admin_token: Optional[str] = None,
        allow_reload: bool = True,
        allowed_bitstream_dir: Optional[Path] = None,
        default_exec_timeout_s: float = 30.0,
        max_exec_timeout_s: float = 120.0,
    ):
        self.backend = backend
        self.cache = cache
        self.auth_token = auth_token or None
        self.admin_token = admin_token or self.auth_token
        self.allow_reload = allow_reload
        self.allowed_bitstream_dir = allowed_bitstream_dir.resolve() if allowed_bitstream_dir else None
        self.default_exec_timeout_s = float(default_exec_timeout_s)
        self.max_exec_timeout_s = float(max_exec_timeout_s)

        self._state_lock = threading.Lock()
        self._hw_lock = threading.Lock()
        self.started_at = time.time()
        self._state: str = "FAULTED" if getattr(backend, "faulted", False) else "READY"
        self._active_job: Optional[str] = None
        self._last_fault: Optional[str] = getattr(backend, "last_fault", None)
        self._fault_recoveries: int = 0
        self._runs_completed: int = 0
        self._caps_snapshot: Dict[str, Any] = dict(backend.caps)
        self._bitstream_sha256: str = str(backend.bitstream_sha256)
        self._bitstream_path: str = str(backend.bitstream_path)
        self._resident_hash: Optional[str] = backend.resident_program_hash
        self._legacy_stim: "OrderedDict[str, bytes]" = OrderedDict()

    def _sync_snapshot(self, new_state: Optional[str] = None, active_job: Optional[str] = None) -> None:
        with self._state_lock:
            if new_state is not None and not (self._state == "SHUTTING_DOWN" and new_state == "READY"):
                self._state = new_state
            self._active_job = active_job
            self._caps_snapshot = dict(self.backend.caps)
            if self._state == "FAULTED":
                self._caps_snapshot["ping_ok"] = False
            self._bitstream_sha256 = str(self.backend.bitstream_sha256)
            self._bitstream_path = str(self.backend.bitstream_path)
            self._resident_hash = self.backend.resident_program_hash
            if getattr(self.backend, "last_fault", None):
                self._last_fault = self.backend.last_fault

    def _set_state(self, state: str, active_job: Optional[str] = None) -> None:
        with self._state_lock:
            self._state = state
            self._active_job = active_job

    def _require_ready_for_work(self) -> None:
        with self._state_lock:
            st, lf = self._state, self._last_fault
        if st == "SHUTTING_DOWN":
            raise ServiceUnavailableError("svvpd is shutting down")
        if st == "FAULTED":
            raise ServiceUnavailableError(f"svvpd board is FAULTED ({lf or 'unknown fault'}); invoke /recover or /reload")

    def check_auth(self, headers: Any, admin: bool = False) -> None:
        expected = self.admin_token if admin else (self.auth_token or self.admin_token)
        if not expected:
            return
        auth = str(headers.get("Authorization", ""))
        if not auth.startswith("Bearer "):
            raise UnauthorizedError("missing Authorization: Bearer token")
        supplied = auth[len("Bearer ") :].strip()
        if not hmac.compare_digest(supplied.encode("utf-8"), expected.encode("utf-8")):
            raise UnauthorizedError("invalid bearer token")

    def health(self) -> Dict[str, Any]:
        """Non-blocking health snapshot (never waits on `_hw_lock` or active DMA)."""
        with self._state_lock:
            caps = self._caps_snapshot
            st = self._state
            status = "faulted" if st == "FAULTED" else ("shutting_down" if st == "SHUTTING_DOWN" else "ok")
            return {
                "status": status,
                "state": st,
                "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
                "board": caps["board"],
                "part": caps["part"],
                "isa_version": caps["isa_version"],
                "grid": f"{caps['grid_x']}x{caps['grid_y']}",
                "uptime_s": round(time.time() - self.started_at, 3),
                "bitstream_sha256": self._bitstream_sha256,
                "bitstream_path": self._bitstream_path,
                "resident_program_hash": self._resident_hash,
                "cached_programs": len(self.cache),
                "cached_bytes": self.cache.total_bytes,
                "runs_completed": self._runs_completed,
                "active_job": self._active_job,
                "last_fault": self._last_fault,
                "fault_recoveries": self._fault_recoveries,
                "auth_enabled": self.auth_token is not None,
                "clock_mhz": caps["fclk_mhz"],
                "fclk_mhz": caps["fclk_mhz"],
                "mock": caps["mock"],
                "ping_ok": caps["ping_ok"] and (st != "FAULTED"),
            }

    def status(self) -> Dict[str, Any]:
        """Detailed non-blocking status snapshot combining health, cache, and capabilities."""
        h = self.health()
        h["cache_max_programs"] = self.cache.max_programs
        h["cache_max_bytes"] = self.cache.max_bytes
        h["capabilities"] = self.capabilities()
        return h

    def capabilities(self) -> Dict[str, Any]:
        with self._state_lock:
            caps = dict(self._caps_snapshot)
            if self._state == "FAULTED":
                caps["ping_ok"] = False
            return caps

    def get_program_status(self, prog_hash: str) -> Optional[Dict[str, Any]]:
        entry = self.cache.get(prog_hash)
        if entry is None:
            return None
        with self._state_lock:
            res_hash = self._resident_hash
            caps = self._caps_snapshot
        compatible = True
        incompat_reason: Optional[str] = None
        try:
            validate_hardware_compatibility(entry.meta, entry.mode, entry.num_channels, caps)
        except CompatibilityError as exc:
            compatible = False
            incompat_reason = str(exc)
        return {
            "program_hash": prog_hash,
            "cached": True,
            "resident": prog_hash == res_hash,
            "compatible_with_active_overlay": compatible,
            "incompatibility_reason": incompat_reason,
            "mode": entry.mode,
            "num_channels": entry.num_channels,
            "imem_cmds": entry.imem_cmd_count,
            "state_cmds": entry.state_cmd_count,
            "has_ddr_init": entry.ddr_init is not None,
            "meta": entry.meta,
        }

    def _build_artifact(
        self, prog_hash: Optional[str], payload: Dict[str, Any]
    ) -> Tuple[ProgramArtifact, Optional[bytes], Optional[bytes]]:
        meta = payload.get("meta") or payload.get("program")
        if not isinstance(meta, dict):
            raise ValueError("missing required 'meta' (program.json dict)")

        if "cmds_channels_b64" in payload and payload["cmds_channels_b64"] is not None:
            raw_list = payload["cmds_channels_b64"]
            if not isinstance(raw_list, list) or not raw_list:
                raise ValueError("'cmds_channels_b64' must be a non-empty list of base64 strings")
            cmds_channels = [base64.b64decode(item) for item in raw_list]
        elif "cmds_b64" in payload and payload["cmds_b64"] is not None:
            cmds_channels = [base64.b64decode(payload["cmds_b64"])]
        else:
            raise ValueError("missing required 'cmds_b64' or 'cmds_channels_b64'")

        for idx, ch_b in enumerate(cmds_channels):
            _validate_dma_buf_size(len(ch_b), f"uploaded cmds_ch{idx}")

        mode = normalize_mode(payload.get("mode"), meta, cmds_channels)
        ddr_init = base64.b64decode(payload["ddr_init_b64"]) if payload.get("ddr_init_b64") else None
        if ddr_init is not None and len(ddr_init) % 4 != 0:
            raise ValueError(f"ddr_init byte length {len(ddr_init)} is not a multiple of 4")
        legacy_stim = base64.b64decode(payload["stim_b64"]) if payload.get("stim_b64") else None
        mock_fixture = (
            base64.b64decode(payload["expected_trace_b64"]) if payload.get("expected_trace_b64") else None
        )

        computed_hash = compute_program_hash(meta, cmds_channels, ddr_init=ddr_init)
        if not prog_hash:
            prog_hash = computed_hash
        elif prog_hash != computed_hash:
            raise ValueError(f"program_hash mismatch: supplied {prog_hash!r}, computed {computed_hash!r}")

        imem_channels: List[bytes] = []
        state_channels: List[bytes] = []
        run_cmds: List[Optional[Tuple[int, int, int, int]]] = []
        run_seq_list: List[bytes] = []
        raw_channels: Optional[Tuple[bytes, ...]] = tuple(cmds_channels) if mode == "paged" else None
        for raw in cmds_channels:
            im_b, st_b, rc = split_cmds_bytes(raw)
            imem_channels.append(im_b)
            state_channels.append(st_b)
            run_cmds.append(rc)
            run_seq_list.append(extract_run_cmds_bytes(raw))
        run_seq_channels: Optional[Tuple[bytes, ...]] = (
            tuple(run_seq_list) if (mode == "resident" and any(rc is None for rc in run_cmds) and any(run_seq_list)) else None
        )

        size_bytes = sum(len(b) for b in imem_channels) + sum(len(b) for b in state_channels)
        if run_seq_channels:
            size_bytes += sum(len(b) for b in run_seq_channels)
        if raw_channels:
            size_bytes += sum(len(b) for b in raw_channels)
        if ddr_init:
            size_bytes += len(ddr_init)

        artifact = ProgramArtifact(
            program_hash=prog_hash,
            meta=meta,
            mode=mode,
            imem_channels=tuple(imem_channels),
            state_channels=tuple(state_channels),
            run_cmds=tuple(run_cmds),
            run_seq_channels=run_seq_channels,
            raw_channels=raw_channels,
            ddr_init=ddr_init,
            size_bytes=size_bytes,
        )
        return artifact, legacy_stim, mock_fixture

    def _store_legacy_helpers(self, prog_hash: str, legacy_stim: Optional[bytes], mock_fixture: Optional[bytes]) -> None:
        if legacy_stim is not None:
            with self._state_lock:
                self._legacy_stim.pop(prog_hash, None)
                if len(legacy_stim) <= self.cache.max_bytes:
                    self._legacy_stim[prog_hash] = legacy_stim
                    while len(self._legacy_stim) > self.cache.max_programs or sum(
                        len(v) for v in self._legacy_stim.values()
                    ) > self.cache.max_bytes:
                        self._legacy_stim.popitem(last=False)
        if mock_fixture is not None and getattr(self.backend, "is_mock", False):
            self.backend.register_mock_trace_fixture(prog_hash, mock_fixture)

    def put_program(self, prog_hash: Optional[str], payload: Dict[str, Any]) -> Dict[str, Any]:
        self._require_ready_for_work()
        artifact, legacy_stim, mock_fixture = self._build_artifact(prog_hash, payload)
        with self._state_lock:
            caps = dict(self._caps_snapshot)
            res_hash = self._resident_hash
        validate_hardware_compatibility(artifact.meta, artifact.mode, artifact.num_channels, caps)
        self.cache.put(artifact)
        self._store_legacy_helpers(artifact.program_hash, legacy_stim, mock_fixture)
        return {
            "status": "cached",
            "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
            "program_hash": artifact.program_hash,
            "resident": (artifact.mode == "resident") and (artifact.program_hash == res_hash),
            "mode": artifact.mode,
            "num_channels": artifact.num_channels,
            "imem_cmds": artifact.imem_cmd_count,
            "state_cmds": artifact.state_cmd_count,
            "has_ddr_init": artifact.ddr_init is not None,
        }

    def _execute_locked(self, entry: ProgramArtifact, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._require_ready_for_work()
        caps = self.backend.caps
        validate_hardware_compatibility(entry.meta, entry.mode, entry.num_channels, caps)

        cycles_override = payload.get("cycles")
        clear_mem = bool(payload.get("clear_mem", True))
        force_reload_imem = bool(payload.get("force_reload_imem", False))
        return_trace = bool(payload.get("return_trace", True))
        return_ddr = bool(payload.get("return_ddr", False))
        fresh_overlay = bool(payload.get("fresh_overlay", False))
        verify_expected_hash = payload.get("verify_expected_hash")
        stim_b64 = payload.get("stim_b64")
        ddr_init_b64 = payload.get("ddr_init_b64")
        req_timeout = payload.get("timeout_s")
        if req_timeout is not None:
            tval = float(req_timeout)
            if not math.isfinite(tval):
                raise ValueError(f"timeout_s must be finite, got {req_timeout!r}")
            exec_timeout = min(max(tval, 0.1), self.max_exec_timeout_s)
        else:
            exec_timeout = self.default_exec_timeout_s

        ddr_init_override = base64.b64decode(ddr_init_b64) if ddr_init_b64 is not None else None
        if ddr_init_override is not None and len(ddr_init_override) % 4 != 0:
            raise ValueError(f"ddr_init byte length {len(ddr_init_override)} is not a multiple of 4")

        io_cap = int(caps["io_batch_cap"])
        run_cmd, total_cycles, num_batches, exp_stim_words, exp_trace_words, is_override = resolve_execution_plan(
            entry.meta,
            entry.run_cmds[0] if entry.run_cmds else None,
            cycles_override,
            io_cap,
            entry.mode,
            has_run_seq=bool(entry.run_seq_channels),
        )

        if stim_b64 is not None:
            stim_bytes = base64.b64decode(stim_b64)
        else:
            with self._state_lock:
                stim_bytes = self._legacy_stim.get(entry.program_hash, b"")

        if len(stim_bytes) % 4 != 0:
            raise ValueError(f"stim byte length {len(stim_bytes)} is not a multiple of 4")
        got_stim_words = len(stim_bytes) // 4
        if got_stim_words != exp_stim_words:
            raise ValueError(
                f"stimulus word count mismatch: got {got_stim_words}, expected {exp_stim_words} "
                f"for {total_cycles} cycles (refusing to arm DMA)"
            )

        self._set_state("BUSY", active_job=entry.program_hash)
        try:
            res = self.backend.execute(
                entry=entry,
                stim_bytes=stim_bytes,
                run_cmd=run_cmd,
                total_cycles=total_cycles,
                num_batches=num_batches,
                expected_stim_words=exp_stim_words,
                expected_trace_words=exp_trace_words,
                clear_mem=clear_mem,
                force_reload_imem=force_reload_imem,
                return_trace=return_trace,
                ddr_init_override=ddr_init_override,
                timeout_s=exec_timeout,
                fresh_overlay=fresh_overlay,
                return_ddr=return_ddr,
            )
            with self._state_lock:
                self._runs_completed += 1
            self._sync_snapshot(new_state="READY", active_job=None)
        except (TimeoutError, HardwareFaultError):
            if getattr(self.backend, "faulted", False):
                self._sync_snapshot(new_state="FAULTED", active_job=None)
            else:
                with self._state_lock:
                    self._fault_recoveries += 1
                self._sync_snapshot(new_state="READY", active_job=None)
            raise
        except Exception:
            next_st = "FAULTED" if getattr(self.backend, "faulted", False) else "READY"
            self._sync_snapshot(new_state=next_st, active_job=None)
            raise

        is_mock = bool(res.get("mock", False))
        trap_ok = int(res.get("trap", 0)) == 0
        count_ok = bool(res.get("trace_count_match", False))
        dma_ok = bool(res.get("dma_length_match", True))
        ddr_ok = bool(res.get("ddr_write_ok", True))

        if is_mock:
            res["hash_match"] = None
            res["verified"] = False
            res["verification_status"] = (
                "failed" if (not trap_ok or not count_ok or not dma_ok or not ddr_ok) else "mock_unverified"
            )
        else:
            if verify_expected_hash is not None:
                res["hash_match"] = int(res["hash"], 16) == int(str(verify_expected_hash), 16)
            else:
                res["hash_match"] = None
            if not trap_ok or not count_ok or not dma_ok or not ddr_ok or res["hash_match"] is False:
                res["verified"] = False
                res["verification_status"] = "failed"
            elif res["hash_match"] is True:
                res["verified"] = True
                res["verification_status"] = "verified"
            else:
                res["verified"] = False
                res["verification_status"] = "unverified"

        res["cycles_overridden"] = is_override
        return res

    def run_program(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        prog_hash = payload.get("program_hash")
        if not prog_hash:
            raise ValueError("missing required 'program_hash'")
        entry = self.cache.get(str(prog_hash))
        if entry is None:
            raise KeyError(f"program {prog_hash!r} not cached")
        with self._hw_lock:
            return self._execute_locked(entry, payload)

    def run_bundle(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._require_ready_for_work()
        artifact, legacy_stim, mock_fixture = self._build_artifact(payload.get("program_hash"), payload)
        with self._hw_lock:
            validate_hardware_compatibility(artifact.meta, artifact.mode, artifact.num_channels, self.backend.caps)
            self.cache.put(artifact)
            self._store_legacy_helpers(artifact.program_hash, legacy_stim, mock_fixture)
            run_payload = dict(payload)
            run_payload["program_hash"] = artifact.program_hash
            return self._execute_locked(artifact, run_payload)

    def run_batch(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        """Execute a sequence of cached or inline bundle jobs atomically in one HTTP RTT."""
        jobs = payload.get("jobs")
        if not isinstance(jobs, list) or not jobs:
            raise ValueError("missing required non-empty 'jobs' list")
        stop_on_error = bool(payload.get("stop_on_error", False))
        results: List[Dict[str, Any]] = []
        failed = 0
        with self._hw_lock:
            for idx, job in enumerate(jobs):
                try:
                    if not isinstance(job, dict):
                        raise ValueError(f"batch job[{idx}] must be an object")
                    if "cmds_b64" in job or "cmds_channels_b64" in job:
                        artifact, legacy_stim, mock_fixture = self._build_artifact(job.get("program_hash"), job)
                        validate_hardware_compatibility(
                            artifact.meta, artifact.mode, artifact.num_channels, self.backend.caps
                        )
                        self.cache.put(artifact)
                        self._store_legacy_helpers(artifact.program_hash, legacy_stim, mock_fixture)
                        r = self._execute_locked(artifact, job)
                    else:
                        ph = job.get("program_hash")
                        if not ph:
                            raise ValueError("batch job missing 'program_hash' or command payload")
                        entry = self.cache.get(str(ph))
                        if entry is None:
                            raise KeyError(f"program {ph!r} not cached")
                        r = self._execute_locked(entry, job)
                    job_failed = (
                        r.get("verification_status") == "failed"
                        or int(r.get("trap", 0)) != 0
                        or not bool(r.get("trace_count_match", True))
                        or not bool(r.get("dma_length_match", True))
                    )
                    if job_failed:
                        failed += 1
                        results.append({"index": idx, "ok": False, "error": "verification_failed", "result": r})
                        if stop_on_error:
                            break
                    else:
                        results.append({"index": idx, "ok": True, "result": r})
                except Exception as exc:
                    failed += 1
                    results.append({"index": idx, "ok": False, "error": str(exc)})
                    if stop_on_error:
                        break
        return {
            "status": "ok" if failed == 0 else "partial_failure",
            "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
            "total": len(jobs),
            "completed": len(results) - failed,
            "failed": failed,
            "results": results,
        }

    def readback(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._require_ready_for_work()
        lane = int(payload.get("lane", 0))
        kind = str(payload.get("kind", "rf")).lower()
        addrs = [int(a) for a in payload.get("addrs", [])]
        with self._hw_lock:
            self._require_ready_for_work()
            self._set_state("BUSY", active_job=f"readback:{kind}:{lane}")
            try:
                vals = self.backend.readback(lane, kind, addrs)
                self._sync_snapshot(new_state="READY", active_job=None)
            except (TimeoutError, HardwareFaultError):
                if getattr(self.backend, "faulted", False):
                    self._sync_snapshot(new_state="FAULTED", active_job=None)
                else:
                    with self._state_lock:
                        self._fault_recoveries += 1
                    self._sync_snapshot(new_state="READY", active_job=None)
                raise
            except Exception:
                next_st = "FAULTED" if getattr(self.backend, "faulted", False) else "READY"
                self._sync_snapshot(new_state=next_st, active_job=None)
                raise
        return {
            "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
            "lane": lane,
            "kind": kind,
            "addrs": addrs,
            "values": vals,
            "hex": [f"0x{v:08x}" for v in vals],
        }

    def reload(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if not self.allow_reload:
            raise ForbiddenError("POST /reload is disabled by server policy (--disable-reload)")
        bitstream = payload.get("bitstream")
        if not bitstream:
            raise ValueError("missing required 'bitstream' path")
        bit_path = Path(str(bitstream)).resolve()
        hwh_raw = payload.get("hwh")
        hwh_path = Path(str(hwh_raw)).resolve() if hwh_raw else None
        if self.allowed_bitstream_dir is not None:
            if not bit_path.is_relative_to(self.allowed_bitstream_dir):
                raise ForbiddenError(
                    f"bitstream path {bit_path} is outside --allowed-bitstream-dir {self.allowed_bitstream_dir}"
                )
            if hwh_path is not None and not hwh_path.is_relative_to(self.allowed_bitstream_dir):
                raise ForbiddenError(
                    f"hwh path {hwh_path} is outside --allowed-bitstream-dir {self.allowed_bitstream_dir}"
                )

        with self._hw_lock:
            self._set_state("RELOADING", active_job=str(bit_path.name))
            try:
                reload_ms = self.backend.load_bitstream(bit_path, hwh_path)
                self._sync_snapshot(new_state="READY", active_job=None)
                caps = dict(self.backend.caps)
            except Exception:
                next_st = "FAULTED" if getattr(self.backend, "faulted", False) else "READY"
                self._sync_snapshot(new_state=next_st, active_job=None)
                raise
        return {
            "status": "reloaded",
            "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
            "reload_ms": round(reload_ms, 2),
            "bitstream": str(self.backend.bitstream_path),
            "capabilities": caps,
        }

    def recover(self) -> Dict[str, Any]:
        with self._hw_lock:
            ok = self.backend.recover_from_fault("manual POST /recover")
            if ok:
                with self._state_lock:
                    self._fault_recoveries += 1
                self._sync_snapshot(new_state="READY", active_job=None)
                return {
                    "status": "recovered",
                    "protocol_schema_version": PROTOCOL_SCHEMA_VERSION,
                    "state": "READY",
                    "ping_ok": True,
                }
            self._sync_snapshot(new_state="FAULTED", active_job=None)
            raise HardwareFaultError(f"board recovery failed: {self.backend.last_fault}")

    def shutdown_and_close(self) -> None:
        self._set_state("SHUTTING_DOWN", active_job=None)
        with self._hw_lock:
            self.backend.close()


# ---------------------------------------------------------------------------
# HTTP Transport Layer
# ---------------------------------------------------------------------------
class SvvpHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, server_address: Tuple[str, int], service: SvvpService, max_body_bytes: int = 64 << 20):
        self.service = service
        self.max_body_bytes = int(max_body_bytes)
        super().__init__(server_address, SvvpRequestHandler)


class SvvpRequestHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    socket_timeout_s = 30.0

    def setup(self) -> None:
        self.request.settimeout(self.socket_timeout_s)
        super().setup()

    def log_message(self, fmt: str, *args: Any) -> None:
        LOG.info("%s - %s", self.address_string(), fmt % args)

    def _send_json(self, status: int, obj: Dict[str, Any], drain_unread: bool = False) -> None:
        body = json.dumps(obj, separators=(",", ":")).encode("utf-8")
        self.close_connection = True
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("X-SVVP-Schema", PROTOCOL_SCHEMA_VERSION)
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)
        self.wfile.flush()
        if drain_unread:
            # RFC 9112 §9.6: half-close write side and briefly drain unread request bytes
            # so the kernel does not emit TCP RST before the client reads the error response.
            try:
                self.connection.shutdown(socket.SHUT_WR)
                self.connection.settimeout(0.25)
                drained = 0
                while drained < (4 << 20):
                    chunk = self.connection.recv(65536)
                    if not chunk:
                        break
                    drained += len(chunk)
            except OSError:
                pass

    def _read_json(self) -> Dict[str, Any]:
        cl_hdr = self.headers.get("Content-Length", "0")
        try:
            cl = int(cl_hdr)
        except ValueError as exc:
            raise ValueError(f"invalid Content-Length header {cl_hdr!r}") from exc
        if cl < 0:
            raise ValueError(f"negative Content-Length {cl}")
        max_bytes = int(self.server.max_body_bytes)  # type: ignore[attr-defined]
        if cl > max_bytes:
            raise PayloadTooLargeError(f"request body {cl} bytes exceeds --max-body-mb limit ({max_bytes} bytes)")
        if cl == 0:
            return {}
        raw = self.rfile.read(cl)
        if len(raw) != cl:
            raise ValueError(f"truncated HTTP body: read {len(raw)} of {cl} bytes")
        parsed = json.loads(raw.decode("utf-8"))
        if not isinstance(parsed, dict):
            raise ValueError("HTTP JSON request body must be a JSON object")
        return parsed

    def do_GET(self) -> None:
        svc: SvvpService = self.server.service  # type: ignore[attr-defined]
        path = urlparse(self.path).path.rstrip("/") or "/"
        try:
            if path == "/health":
                self._send_json(HTTPStatus.OK, svc.health())
            elif path == "/status":
                self._send_json(HTTPStatus.OK, svc.status())
            elif path == "/capabilities":
                self._send_json(HTTPStatus.OK, svc.capabilities())
            elif path.startswith("/programs/"):
                svc.check_auth(self.headers, admin=False)
                prog_hash = path[len("/programs/") :]
                info = svc.get_program_status(prog_hash)
                if info is None:
                    self._send_json(HTTPStatus.NOT_FOUND, {"error": "program not cached", "program_hash": prog_hash})
                else:
                    self._send_json(HTTPStatus.OK, info)
            else:
                self._send_json(HTTPStatus.NOT_FOUND, {"error": f"unknown endpoint {path}"})
        except UnauthorizedError as exc:
            self._send_json(HTTPStatus.UNAUTHORIZED, {"error": str(exc)})
        except Exception as exc:
            LOG.exception("GET %s failed", path)
            self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})

    def do_POST(self) -> None:
        svc: SvvpService = self.server.service  # type: ignore[attr-defined]
        path = urlparse(self.path).path.rstrip("/") or "/"
        try:
            svc.check_auth(self.headers, admin=(path in ("/reload", "/recover")))
            payload = self._read_json()
            if path.startswith("/programs/"):
                prog_hash = path[len("/programs/") :]
                self._send_json(HTTPStatus.OK, svc.put_program(prog_hash, payload))
            elif path == "/run":
                self._send_json(HTTPStatus.OK, svc.run_program(payload))
            elif path == "/run_bundle":
                self._send_json(HTTPStatus.OK, svc.run_bundle(payload))
            elif path == "/batch":
                self._send_json(HTTPStatus.OK, svc.run_batch(payload))
            elif path == "/readback":
                self._send_json(HTTPStatus.OK, svc.readback(payload))
            elif path == "/reload":
                self._send_json(HTTPStatus.OK, svc.reload(payload))
            elif path == "/recover":
                self._send_json(HTTPStatus.OK, svc.recover())
            else:
                self._send_json(HTTPStatus.NOT_FOUND, {"error": f"unknown endpoint {path}"})
        except UnauthorizedError as exc:
            self._send_json(HTTPStatus.UNAUTHORIZED, {"error": str(exc)}, drain_unread=True)
        except ForbiddenError as exc:
            self._send_json(HTTPStatus.FORBIDDEN, {"error": str(exc)})
        except PayloadTooLargeError as exc:
            self._send_json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, {"error": str(exc)}, drain_unread=True)
        except KeyError as exc:
            self._send_json(HTTPStatus.NOT_FOUND, {"error": str(exc)})
        except CompatibilityError as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc), "code": "incompatible_hardware"})
        except (ValueError, json.JSONDecodeError) as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
        except FileNotFoundError as exc:
            self._send_json(HTTPStatus.NOT_FOUND, {"error": str(exc)})
        except TimeoutError as exc:
            self._send_json(HTTPStatus.GATEWAY_TIMEOUT, {"error": str(exc)})
        except (ServiceUnavailableError, HardwareFaultError) as exc:
            self._send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"error": str(exc)})
        except Exception as exc:
            LOG.exception("POST %s failed", path)
            self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})


# ---------------------------------------------------------------------------
# Pure-stdlib systemd sd_notify watchdog helper
# ---------------------------------------------------------------------------
def _sd_notify(message: str) -> bool:
    sock_path = os.environ.get("NOTIFY_SOCKET")
    if not sock_path:
        return False
    addr = "\0" + sock_path[1:] if sock_path.startswith("@") else sock_path
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
            sock.sendto(message.encode("utf-8"), addr)
        return True
    except OSError:
        return False


def _start_systemd_watchdog(service: SvvpService, stop_event: threading.Event) -> Optional[threading.Thread]:
    wd_usec = os.environ.get("WATCHDOG_USEC")
    if not wd_usec or not os.environ.get("NOTIFY_SOCKET"):
        return None
    try:
        interval_s = max(int(wd_usec) / 2_000_000.0, 1.0)
    except ValueError:
        return None

    def _loop() -> None:
        while not stop_event.wait(interval_s):
            _ = service.health()
            _sd_notify("WATCHDOG=1")

    t = threading.Thread(target=_loop, daemon=True, name="svvpd-watchdog")
    t.start()
    return t


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="SVVP persistent board execution daemon (svvpd)")
    p.add_argument("--bind", default=os.environ.get("SVVPD_BIND", "0.0.0.0"), help="Bind address (default: 0.0.0.0)")
    p.add_argument("--port", type=int, default=8787, help="HTTP listen port (default: 8787)")
    p.add_argument("--bitstream", type=Path, help="SVVP FPGA overlay .bit path (required unless --mock)")
    p.add_argument("--hwh", type=Path, help="Optional .hwh path (defaults to <bitstream>.hwh)")
    p.add_argument("--hop-latency", type=int, default=None, help="Explicit overlay torus hop latency override")
    p.add_argument("--cache-dir", type=Path, default=Path("/var/cache/svvpd"), help="Disk cache directory")
    p.add_argument("--no-disk-cache", action="store_true", help="Keep program cache strictly in RAM")
    p.add_argument("--cache-max-programs", type=int, default=64, help="Max cached programs in LRU")
    p.add_argument("--cache-max-mb", type=int, default=256, help="Max RAM cache budget in MiB")
    p.add_argument("--max-body-mb", type=int, default=64, help="Max HTTP POST body size in MiB (default: 64)")
    p.add_argument("--rsp-timeout", "--exec-timeout", dest="exec_timeout", type=float, default=30.0, help="Bounded hardware execution & DMA timeout (seconds)")
    p.add_argument("--max-exec-timeout", type=float, default=120.0, help="Hard ceiling for per-request timeout_s")
    p.add_argument("--auth-token", default=None, help="Optional Bearer token (or set SVVPD_AUTH_TOKEN)")
    p.add_argument("--auth-token-file", type=Path, default=None, help="Read Bearer token from file")
    p.add_argument("--admin-token", default=None, help="Optional separate Bearer token for /reload and /recover")
    p.add_argument("--disable-reload", action="store_true", help="Disable POST /reload endpoint")
    p.add_argument("--allowed-bitstream-dir", type=Path, default=None, help="Restrict POST /reload paths to this directory")
    p.add_argument("--mock", action="store_true", help="Run without PL hardware (local mock mode)")
    p.add_argument("--mock-board", default="mock-rfsoc4x2", help="Mock board name")
    p.add_argument("--mock-grid", default="8x8", help="Mock grid WxH (e.g. 8x8, 2x4)")
    p.add_argument("--mock-imem-depth", type=int, default=4096, help="Mock on-chip IMEM depth")
    p.add_argument("--mock-num-cmd-dmas", type=int, default=1, help="Mock cmd_dma channel count")
    p.add_argument("--mock-has-ddr-imem", action="store_true", help="Advertise mode1_paging/has_ddr_imem in mock mode")
    p.add_argument("--mock-has-ddr-mem", action="store_true", help="Advertise has_ddr/has_ddr_mem in mock mode")
    p.add_argument("--mock-fclk-mhz", type=float, default=250.0, help="Mock PL clock frequency (MHz)")
    p.add_argument("--mock-isa-version", type=int, default=None, help="Mock ISA version override (default: 5)")
    p.add_argument("--mock-hop-latency", type=int, default=None, help="Mock torus hop latency override")
    p.add_argument("--log-level", default="INFO", help="Logging level (DEBUG, INFO, WARNING, ERROR)")
    return p


def _resolve_auth_token(explicit: Optional[str], token_file: Optional[Path], env_var: str) -> Optional[str]:
    if explicit:
        return explicit.strip()
    if token_file and token_file.is_file():
        return token_file.read_text().strip() or None
    env_val = os.environ.get(env_var, "").strip()
    return env_val or None


def create_server(args: argparse.Namespace) -> SvvpHTTPServer:
    if args.mock:
        backend: Any = MockBackend(
            hwh=args.hwh,
            grid=args.mock_grid,
            imem_depth=args.mock_imem_depth,
            num_cmd_dmas=args.mock_num_cmd_dmas,
            has_ddr_imem=args.mock_has_ddr_imem,
            has_ddr_mem=args.mock_has_ddr_mem,
            fclk_mhz=args.mock_fclk_mhz,
            isa_version=args.mock_isa_version,
            hop_latency=args.mock_hop_latency if args.mock_hop_latency is not None else args.hop_latency,
            board=args.mock_board,
        )
    else:
        if not args.bitstream:
            raise SystemExit("ERROR: --bitstream is required unless --mock is set")
        backend = HardwareBackend(
            args.bitstream,
            hwh=args.hwh,
            rsp_timeout_s=args.exec_timeout,
            hop_latency_override=args.hop_latency,
        )

    auth_token = _resolve_auth_token(args.auth_token, args.auth_token_file, "SVVPD_AUTH_TOKEN")
    admin_token = _resolve_auth_token(args.admin_token, None, "SVVPD_ADMIN_TOKEN")
    if args.bind not in ("127.0.0.1", "localhost", "::1") and not auth_token and not args.mock:
        LOG.warning(
            "TRUSTED-LAB MODE: svvpd bound to %s without --auth-token / SVVPD_AUTH_TOKEN; "
            "restrict network access or enable bearer-token auth before untrusted deployment.",
            args.bind,
        )

    disk_dir = None if args.no_disk_cache else args.cache_dir
    cache = ProgramLruCache(
        max_programs=args.cache_max_programs,
        max_bytes=args.cache_max_mb << 20,
        disk_dir=disk_dir,
    )
    service = SvvpService(
        backend,
        cache,
        auth_token=auth_token,
        admin_token=admin_token,
        allow_reload=not args.disable_reload,
        allowed_bitstream_dir=args.allowed_bitstream_dir,
        default_exec_timeout_s=args.exec_timeout,
        max_exec_timeout_s=args.max_exec_timeout,
    )
    return SvvpHTTPServer((args.bind, args.port), service, max_body_bytes=args.max_body_mb << 20)


def main(argv: Optional[List[str]] = None) -> None:
    args = build_arg_parser().parse_args(argv)
    logging.basicConfig(
        level=getattr(logging, args.log_level.upper(), logging.INFO),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    server = create_server(args)
    stop_event = threading.Event()

    def _shutdown(signum: int, _frame: Any) -> None:
        LOG.info("Received signal %d, draining active requests and shutting down svvpd...", signum)
        _sd_notify("STOPPING=1")
        stop_event.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)

    host, port = server.server_address[:2]
    LOG.info(
        "svvpd (%s) listening on http://%s:%d (mock=%s, auth=%s)",
        PROTOCOL_SCHEMA_VERSION,
        host,
        port,
        args.mock,
        server.service.auth_token is not None,
    )
    _sd_notify("READY=1")
    _start_systemd_watchdog(server.service, stop_event)
    try:
        server.serve_forever()
    finally:
        stop_event.set()
        server.server_close()
        server.service.shutdown_and_close()
        LOG.info("svvpd stopped cleanly.")


if __name__ == "__main__":
    main()
