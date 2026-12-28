#!/usr/bin/env python3
"""Host-side SVVP client, CLI, and multi-board capability router (`svvp_client.py`).

Pure Python stdlib (zero external dependencies).

Supports:
  - Single board via `SVVP_URL=http://127.0.0.1:8787` or `SVVP_SERVER=...`
  - Multi-board pool via `SVVP_SERVERS=http://board1:8787,http://board2:8787`
  - Optional bearer-token auth via `SVVP_AUTH_TOKEN`
  - Explicit `hardware_descriptor`-aware routing (`select_worker`)
  - Honest verification reporting (`verified` vs `unverified` vs `mock_unverified` vs `failed`)
  - CLI subcommands: `health`, `status`, `caps`, `compile`, `run-dir`, `sim`,
    `inspect`, `batch`, `readback`, `reload`, `recover`.
"""

from __future__ import annotations

import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, field
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union
import urllib.error
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parent))
from svvpd import (  # noqa: E402
    ISA_VERSION_V5,
    PROTOCOL_SCHEMA_VERSION,
    build_hardware_descriptor,
    compute_program_hash,
    extract_program_hardware_descriptor,
    trace_hash_bytes,
)


def normalize_url(url: str) -> str:
    u = url.strip().rstrip("/")
    if not u.startswith(("http://", "https://")):
        u = "http://" + u
    return u


def resolve_servers(server: Optional[str] = None, servers: Optional[Sequence[str]] = None) -> List[str]:
    raw: List[str] = []
    if server:
        raw.extend(s for s in server.split(",") if s.strip())
    if servers:
        for item in servers:
            raw.extend(s for s in item.split(",") if s.strip())
    if not raw:
        for env_key in ("SVVP_SERVERS", "SVVP_URL", "SVVP_SERVER"):
            val = os.environ.get(env_key, "").strip()
            if val:
                raw.extend(s for s in val.split(",") if s.strip())
                break
    seen: set[str] = set()
    out: List[str] = []
    for item in raw:
        u = normalize_url(item)
        if u not in seen:
            seen.add(u)
            out.append(u)
    return out


# ---------------------------------------------------------------------------
# HTTP Client
# ---------------------------------------------------------------------------
class SvvpHttpError(RuntimeError):
    def __init__(self, status: int, message: str, body: Any = None):
        super().__init__(f"HTTP {status}: {message}")
        self.status = status
        self.body = body


class SvvpClient:
    def __init__(
        self,
        timeout_s: float = 120.0,
        probe_timeout_s: float = 5.0,
        auth_token: Optional[str] = None,
    ):
        self.timeout_s = timeout_s
        self.probe_timeout_s = probe_timeout_s
        self.auth_token = (
            auth_token.strip()
            if auth_token is not None
            else (os.environ.get("SVVP_AUTH_TOKEN", "").strip() or None)
        )

    def _request(
        self,
        method: str,
        server: str,
        path: str,
        payload: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
    ) -> Tuple[int, Dict[str, Any]]:
        url = normalize_url(server) + path
        data = None
        headers = {"Accept": "application/json", "X-SVVP-Client-Schema": PROTOCOL_SCHEMA_VERSION}
        if self.auth_token:
            headers["Authorization"] = f"Bearer {self.auth_token}"
        if payload is not None:
            data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=timeout or self.timeout_s) as resp:
                raw = resp.read()
                return resp.status, json.loads(raw.decode("utf-8")) if raw else {}
        except urllib.error.HTTPError as exc:
            raw = exc.read()
            try:
                body = json.loads(raw.decode("utf-8")) if raw else {}
            except Exception:
                body = {"error": raw.decode("utf-8", errors="replace")}
            return exc.code, body

    def health(self, server: str) -> Dict[str, Any]:
        status, body = self._request("GET", server, "/health", timeout=self.probe_timeout_s)
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "health failed"), body)
        return body

    def status(self, server: str) -> Dict[str, Any]:
        status, body = self._request("GET", server, "/status", timeout=self.probe_timeout_s)
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "status failed"), body)
        return body

    def capabilities(self, server: str) -> Dict[str, Any]:
        status, body = self._request("GET", server, "/capabilities", timeout=self.probe_timeout_s)
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "capabilities failed"), body)
        return body

    def get_program(self, server: str, prog_hash: str) -> Optional[Dict[str, Any]]:
        status, body = self._request("GET", server, f"/programs/{prog_hash}", timeout=self.probe_timeout_s)
        if status == 404:
            return None
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "get_program failed"), body)
        return body

    def upload_program(
        self,
        server: str,
        prog_hash: str,
        meta: Dict[str, Any],
        cmds_channels: Sequence[bytes],
        ddr_init_bytes: Optional[bytes] = None,
        mode: str = "resident",
    ) -> Dict[str, Any]:
        payload: Dict[str, Any] = {"meta": meta, "mode": mode}
        if len(cmds_channels) == 1:
            payload["cmds_b64"] = base64.b64encode(cmds_channels[0]).decode("ascii")
        else:
            payload["cmds_channels_b64"] = [base64.b64encode(b).decode("ascii") for b in cmds_channels]
        if ddr_init_bytes is not None:
            payload["ddr_init_b64"] = base64.b64encode(ddr_init_bytes).decode("ascii")
        status, body = self._request("POST", server, f"/programs/{prog_hash}", payload=payload)
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "upload_program failed"), body)
        return body

    def run(
        self,
        server: str,
        prog_hash: str,
        stim_bytes: Optional[bytes] = None,
        cycles: Optional[int] = None,
        verify_expected_hash: Optional[str] = None,
        clear_mem: bool = True,
        force_reload_imem: bool = False,
        return_trace: bool = True,
        fresh_overlay: bool = False,
        return_ddr: bool = False,
        timeout_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            "program_hash": prog_hash,
            "clear_mem": clear_mem,
            "force_reload_imem": force_reload_imem,
            "return_trace": return_trace,
            "fresh_overlay": fresh_overlay,
            "return_ddr": return_ddr,
        }
        if stim_bytes is not None:
            payload["stim_b64"] = base64.b64encode(stim_bytes).decode("ascii")
        if cycles is not None:
            payload["cycles"] = cycles
        if verify_expected_hash is not None:
            payload["verify_expected_hash"] = verify_expected_hash
        if timeout_s is not None:
            payload["timeout_s"] = timeout_s
        status, body = self._request("POST", server, "/run", payload=payload)
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "run failed"), body)
        return body

    def run_bundle(
        self,
        server: str,
        meta: Dict[str, Any],
        cmds_channels: Sequence[bytes],
        prog_hash: Optional[str] = None,
        stim_bytes: Optional[bytes] = None,
        ddr_init_bytes: Optional[bytes] = None,
        cycles: Optional[int] = None,
        verify_expected_hash: Optional[str] = None,
        clear_mem: bool = True,
        force_reload_imem: bool = False,
        return_trace: bool = True,
        fresh_overlay: bool = False,
        return_ddr: bool = False,
        mode: str = "resident",
        timeout_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            "meta": meta,
            "mode": mode,
            "clear_mem": clear_mem,
            "force_reload_imem": force_reload_imem,
            "return_trace": return_trace,
            "fresh_overlay": fresh_overlay,
            "return_ddr": return_ddr,
        }
        if prog_hash:
            payload["program_hash"] = prog_hash
        if len(cmds_channels) == 1:
            payload["cmds_b64"] = base64.b64encode(cmds_channels[0]).decode("ascii")
        else:
            payload["cmds_channels_b64"] = [base64.b64encode(b).decode("ascii") for b in cmds_channels]
        if stim_bytes is not None:
            payload["stim_b64"] = base64.b64encode(stim_bytes).decode("ascii")
        if ddr_init_bytes is not None:
            payload["ddr_init_b64"] = base64.b64encode(ddr_init_bytes).decode("ascii")
        if cycles is not None:
            payload["cycles"] = cycles
        if verify_expected_hash is not None:
            payload["verify_expected_hash"] = verify_expected_hash
        if timeout_s is not None:
            payload["timeout_s"] = timeout_s
        status, body = self._request("POST", server, "/run_bundle", payload=payload)
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "run_bundle failed"), body)
        return body

    def batch(self, server: str, jobs: Sequence[Dict[str, Any]], stop_on_error: bool = False) -> Dict[str, Any]:
        status, body = self._request(
            "POST", server, "/batch", payload={"jobs": list(jobs), "stop_on_error": stop_on_error}
        )
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "batch failed"), body)
        return body

    def readback(self, server: str, lane: int, kind: str, addrs: Sequence[int]) -> Dict[str, Any]:
        status, body = self._request(
            "POST", server, "/readback", payload={"lane": lane, "kind": kind, "addrs": list(addrs)}
        )
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "readback failed"), body)
        return body

    def reload(self, server: str, bitstream: str, hwh: Optional[str] = None) -> Dict[str, Any]:
        payload: Dict[str, Any] = {"bitstream": bitstream}
        if hwh:
            payload["hwh"] = hwh
        status, body = self._request("POST", server, "/reload", payload=payload)
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "reload failed"), body)
        return body

    def recover(self, server: str) -> Dict[str, Any]:
        status, body = self._request("POST", server, "/recover", payload={})
        if status != 200:
            raise SvvpHttpError(status, body.get("error", "recover failed"), body)
        return body


# ---------------------------------------------------------------------------
# Multi-Board Capability Router
# ---------------------------------------------------------------------------
@dataclass
class JobRequirements:
    prog_len: int = 1
    grid_x: Optional[int] = None
    grid_y: Optional[int] = None
    num_lanes: int = 1
    total_sends: int = 0
    needs_ddr_mem: bool = False
    min_isa_version: int = ISA_VERSION_V5
    num_cmd_channels: int = 1
    hop_latency: Optional[int] = None
    bidir_x: Optional[bool] = None
    bidir_y: Optional[bool] = None
    bank_offset: Optional[int] = None
    require_real_hw: bool = False


@dataclass
class SelectedWorker:
    server: str
    caps: Dict[str, Any]
    tier: str
    mode: str


@dataclass
class IneligibleReason:
    code: str
    message: str
    rejections: List[Dict[str, Any]] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def select_worker(
    servers: Sequence[str],
    req: Union[JobRequirements, Dict[str, Any]],
    client: Optional[SvvpClient] = None,
) -> Union[SelectedWorker, IneligibleReason]:
    """Query `/capabilities` across `servers` and pick the smallest compatible board."""
    if isinstance(req, dict):
        req = JobRequirements(**req)
    server_list = [normalize_url(s) for s in servers if s.strip()]
    if not server_list:
        return IneligibleReason(
            code="no_servers_configured",
            message="No SVVP servers configured (set SVVP_URL, SVVP_SERVER, or SVVP_SERVERS)",
            rejections=[],
        )

    cli = client or SvvpClient()

    def _probe(url: str) -> Tuple[str, Optional[Dict[str, Any]], Optional[str]]:
        try:
            return url, cli.capabilities(url), None
        except Exception as exc:
            return url, None, str(exc)

    if len(server_list) == 1:
        probed = [_probe(server_list[0])]
    else:
        with ThreadPoolExecutor(max_workers=min(len(server_list), 8)) as pool:
            probed = list(pool.map(_probe, server_list))

    tier0: List[Tuple[Tuple[int, int, float], SelectedWorker]] = []
    tier1: List[Tuple[Tuple[int, float], SelectedWorker]] = []
    rejections: List[Dict[str, Any]] = []

    for url, caps, err in probed:
        if err is not None or caps is None:
            rejections.append({"server": url, "code": "unreachable", "detail": err or "no response"})
            continue

        bd = caps.get("hardware_descriptor") if isinstance(caps.get("hardware_descriptor"), dict) else build_hardware_descriptor(caps)

        if not bool(caps.get("ping_ok", True)):
            rejections.append({"server": url, "board": caps.get("board"), "code": "board_not_certified", "detail": "ping_ok=false"})
            continue

        if req.require_real_hw and bool(caps.get("mock", False)):
            rejections.append({"server": url, "board": caps.get("board"), "code": "mock_board_rejected", "detail": "mock=true while require_real_hw=true"})
            continue

        isa_v = int(bd.get("isa_version", caps.get("isa_version", ISA_VERSION_V5)))
        if isa_v < req.min_isa_version:
            rejections.append(
                {"server": url, "board": caps.get("board"), "code": "isa_too_old", "detail": f"isa_version={isa_v} < required {req.min_isa_version}"}
            )
            continue

        n_dmas = int(bd.get("cmd_channels", caps.get("num_cmd_channels", caps.get("num_cmd_dmas", 1))))
        if n_dmas < req.num_cmd_channels:
            rejections.append(
                {"server": url, "board": caps.get("board"), "code": "insufficient_cmd_dmas", "detail": f"num_cmd_channels={n_dmas} < required {req.num_cmd_channels}"}
            )
            continue

        b_gx = int(bd.get("grid_x", caps.get("grid_x", 0)))
        b_gy = int(bd.get("grid_y", caps.get("grid_y", 0)))
        b_lanes = int(bd.get("num_lanes", b_gx * b_gy))
        if req.grid_x is not None and req.grid_y is not None:
            grid_ok = (b_gx == req.grid_x and b_gy == req.grid_y) or (
                req.total_sends == 0 and req.num_lanes <= b_lanes
            )
            if not grid_ok:
                rejections.append(
                    {
                        "server": url,
                        "board": caps.get("board"),
                        "code": "grid_mismatch",
                        "detail": f"job requires {req.grid_x}x{req.grid_y} (lanes={req.num_lanes}, sends={req.total_sends}) but board is {b_gx}x{b_gy}",
                    }
                )
                continue
        elif req.num_lanes > b_lanes:
            rejections.append(
                {"server": url, "board": caps.get("board"), "code": "insufficient_lanes", "detail": f"job requires {req.num_lanes} lanes > board {b_lanes}"}
            )
            continue

        board_hop = int(bd.get("hop_latency", bd.get("hop_lat", caps.get("hop_lat", 4))))
        if req.hop_latency is not None and req.total_sends > 0 and req.hop_latency != board_hop:
            rejections.append(
                {
                    "server": url,
                    "board": caps.get("board"),
                    "code": "hop_latency_mismatch",
                    "detail": f"job compiled for hop_latency={req.hop_latency}, board has hop_latency={board_hop}",
                }
            )
            continue

        if req.total_sends > 0:
            if req.bidir_x is True and not bool(bd.get("bidir_x", False)):
                rejections.append({"server": url, "board": caps.get("board"), "code": "bidir_mismatch", "detail": "job requires bidir_x=true"})
                continue
            if req.bidir_y is True and not bool(bd.get("bidir_y", False)):
                rejections.append({"server": url, "board": caps.get("board"), "code": "bidir_mismatch", "detail": "job requires bidir_y=true"})
                continue

        if req.needs_ddr_mem and not bool(bd.get("has_ddr", bd.get("has_ddr_mem", caps.get("has_ddr_mem", False)))):
            rejections.append(
                {"server": url, "board": caps.get("board"), "code": "missing_ddr_mem", "detail": "job requires DDR DUT memory portal (has_ddr=false)"}
            )
            continue

        imem_depth = int(bd.get("imem_depth", caps.get("imem_depth", 0)))
        board_bank_offset = int(bd.get("bank_offset", imem_depth // 2))
        fclk_mhz = float(bd.get("clock_mhz", bd.get("fclk_mhz", caps.get("fclk_mhz", 0.0))))
        if req.prog_len <= imem_depth:
            tier0.append(
                (
                    (b_lanes, imem_depth, -fclk_mhz),
                    SelectedWorker(server=url, caps=caps, tier="tier0-resident", mode="resident"),
                )
            )
        elif bool(bd.get("mode1_paging", bd.get("has_ddr_imem", caps.get("has_ddr_imem", False)))):
            if req.bank_offset is not None and req.bank_offset != board_bank_offset:
                rejections.append(
                    {
                        "server": url,
                        "board": caps.get("board"),
                        "code": "bank_offset_mismatch",
                        "detail": f"paged job bank_offset={req.bank_offset} != board bank_offset={board_bank_offset}",
                    }
                )
                continue
            tier1.append(
                (
                    (b_lanes, -fclk_mhz),
                    SelectedWorker(server=url, caps=caps, tier="tier1-ddr-imem", mode="paged"),
                )
            )
        else:
            rejections.append(
                {
                    "server": url,
                    "board": caps.get("board"),
                    "code": "imem_overflow",
                    "detail": f"prog_len={req.prog_len} > imem_depth={imem_depth} and mode1_paging=false",
                }
            )

    if tier0:
        tier0.sort(key=lambda item: item[0])
        return tier0[0][1]
    if tier1:
        tier1.sort(key=lambda item: item[0])
        return tier1[0][1]

    all_unreachable = bool(rejections) and all(r["code"] == "unreachable" for r in rejections)
    code = "all_servers_unreachable" if all_unreachable else "no_eligible_worker"
    summary = "; ".join(f"{r['server']}: {r['code']} ({r['detail']})" for r in rejections)
    return IneligibleReason(
        code=code,
        message=f"No SVVP board eligible for job (prog_len={req.prog_len}, lanes={req.num_lanes}): {summary}",
        rejections=rejections,
    )


# ---------------------------------------------------------------------------
# Program Directory Loader & High-Level Workflows
# ---------------------------------------------------------------------------
def _load_single_cmds(prog_dir: Path) -> Optional[bytes]:
    bin_path = prog_dir / "cmds.bin"
    if bin_path.is_file():
        return bin_path.read_bytes()
    hex_path = prog_dir / "cmds.hex"
    if hex_path.is_file():
        out = bytearray()
        for line in hex_path.read_text().splitlines():
            s = line.strip()
            if not s:
                continue
            val = int(s, 16)
            out.extend(
                struct.pack(
                    "<4I",
                    val & 0xFFFFFFFF,
                    (val >> 32) & 0xFFFFFFFF,
                    (val >> 64) & 0xFFFFFFFF,
                    (val >> 96) & 0xFFFFFFFF,
                )
            )
        return bytes(out)
    return None


def _load_multi_cmds(prog_dir: Path, expected_channels: Optional[int] = None) -> Optional[List[bytes]]:
    if expected_channels is not None and expected_channels > 1:
        paths = [prog_dir / f"cmds_ch{i}.bin" for i in range(expected_channels)]
        if all(p.is_file() for p in paths):
            return [p.read_bytes() for p in paths]
        return None
    ch_bins = sorted(
        (p for p in prog_dir.glob("cmds_ch*.bin") if re.fullmatch(r"cmds_ch\d+\.bin", p.name)),
        key=lambda p: int(re.search(r"(\d+)", p.stem).group(1)),  # type: ignore[union-attr]
    )
    if ch_bins:
        return [p.read_bytes() for p in ch_bins]
    return None


def _load_u32_bytes(prog_dir: Path, stem: str) -> Optional[bytes]:
    bin_path = prog_dir / f"{stem}.bin"
    if bin_path.is_file():
        return bin_path.read_bytes()
    hex_path = prog_dir / f"{stem}.hex"
    if hex_path.is_file():
        out = bytearray()
        for line in hex_path.read_text().splitlines():
            s = line.strip()
            if s:
                out.extend(struct.pack("<I", int(s, 16) & 0xFFFFFFFF))
        return bytes(out)
    return None


def verify_trace_bytes(
    got_bytes: bytes,
    exp_bytes: Optional[bytes],
    got_hash: str,
    exp_hash: Optional[str],
    expected_words: Optional[int] = None,
) -> int:
    mismatches = 0
    n_got = len(got_bytes) // 4
    if expected_words is not None and n_got != expected_words:
        mismatches += abs(n_got - expected_words)
    if exp_bytes is not None:
        n_exp = len(exp_bytes) // 4
        if n_got != n_exp:
            mismatches += abs(n_got - n_exp)
        n_cmp = min(n_got, n_exp)
        for i in range(n_cmp):
            if got_bytes[i * 4 : (i + 1) * 4] != exp_bytes[i * 4 : (i + 1) * 4]:
                mismatches += 1
    if exp_hash is not None and int(got_hash, 16) != int(exp_hash, 16):
        mismatches += 1
    return mismatches


def inspect_program_dir(prog_dir: Path) -> Dict[str, Any]:
    """Inspect a compiled `svvp-cc` fixture directory without contacting any board."""
    prog_dir = Path(prog_dir)
    meta = json.loads((prog_dir / "program.json").read_text())
    single = _load_single_cmds(prog_dir)
    meta_ch = int(meta.get("num_cmd_channels", 1))
    multi = _load_multi_cmds(prog_dir, expected_channels=meta_ch if meta_ch > 1 else None)
    cmds_channels = multi if multi is not None else ([single] if single is not None else [])
    stim = _load_u32_bytes(prog_dir, "stim") or b""
    exp_trace = _load_u32_bytes(prog_dir, "expected_trace")
    ddr_init = _load_u32_bytes(prog_dir, "ddr_init")
    prog_hash = compute_program_hash(meta, cmds_channels, ddr_init=ddr_init) if cmds_channels else None
    return {
        "program_dir": str(prog_dir),
        "program_hash": prog_hash,
        "isa_version": meta.get("isa_version"),
        "top_module": meta.get("top_module"),
        "mode": meta.get("mode", "resident"),
        "grid": f"{meta.get('grid_x')}x{meta.get('grid_y')}",
        "prog_len": meta.get("prog_len"),
        "total_cycles": meta.get("total_cycles"),
        "num_cmd_channels": len(cmds_channels),
        "cmd_counts_per_ch": [len(c) // 16 for c in cmds_channels],
        "stim_words": len(stim) // 4,
        "expected_trace_words": (len(exp_trace) // 4) if exp_trace is not None else 0,
        "ddr_init_words": (len(ddr_init) // 4) if ddr_init is not None else 0,
        "has_ddr_mem": bool(meta.get("has_ddr_mem", False)),
        "expected_hash": meta.get("expected_hash"),
        "expected_trace_hash_check": (
            f"0x{trace_hash_bytes(exp_trace):016x}" == str(meta.get("expected_hash", "")).lower()
            if exp_trace is not None and meta.get("expected_hash")
            else None
        ),
        "hardware_descriptor": meta.get("hardware_descriptor"),
        "execution_constraints": meta.get("execution_constraints"),
    }


def _build_bundle_job(prog_dir: Path, caps: Dict[str, Any], verify: bool = True, fresh_overlay: bool = False) -> Tuple[Dict[str, Any], Dict[str, Any], Optional[bytes]]:
    meta = json.loads((prog_dir / "program.json").read_text())
    single_cmds = _load_single_cmds(prog_dir)
    meta_ch = int(meta.get("num_cmd_channels", 1))
    multi_cmds = _load_multi_cmds(prog_dir, expected_channels=meta_ch if meta_ch > 1 else None)
    if single_cmds is None and multi_cmds is None:
        raise FileNotFoundError(f"No cmds.bin / cmds_ch*.bin / cmds.hex found in {prog_dir}")
    if multi_cmds is not None and int(caps.get("num_cmd_dmas", 1)) == len(multi_cmds):
        cmds_channels: List[bytes] = multi_cmds
    elif single_cmds is not None:
        cmds_channels = [single_cmds]
    else:
        assert multi_cmds is not None
        cmds_channels = multi_cmds
    stim_bytes = _load_u32_bytes(prog_dir, "stim") or b""
    exp_trace = _load_u32_bytes(prog_dir, "expected_trace")
    ddr_init_bytes = _load_u32_bytes(prog_dir, "ddr_init")
    mode = str(meta.get("mode", "resident")).lower()
    prog_hash = compute_program_hash(meta, cmds_channels, ddr_init=ddr_init_bytes)
    job: Dict[str, Any] = {
        "program_hash": prog_hash,
        "meta": meta,
        "mode": mode,
        "stim_b64": base64.b64encode(stim_bytes).decode("ascii"),
        "return_trace": verify,
        "fresh_overlay": fresh_overlay,
    }
    if len(cmds_channels) == 1:
        job["cmds_b64"] = base64.b64encode(cmds_channels[0]).decode("ascii")
    else:
        job["cmds_channels_b64"] = [base64.b64encode(b).decode("ascii") for b in cmds_channels]
    if ddr_init_bytes is not None:
        job["ddr_init_b64"] = base64.b64encode(ddr_init_bytes).decode("ascii")
    if verify and meta.get("expected_hash"):
        job["verify_expected_hash"] = meta["expected_hash"]
    return job, meta, exp_trace


def run_program_dir(
    prog_dir: Path,
    servers: Sequence[str],
    repeat: int = 1,
    verify: bool = True,
    clear_mem: bool = True,
    force_reload_imem: bool = False,
    one_shot: bool = False,
    fresh_overlay: bool = False,
    cycles: Optional[int] = None,
    require_real_hw: bool = False,
    client: Optional[SvvpClient] = None,
) -> Dict[str, Any]:
    cli = client or SvvpClient()
    prog_dir = Path(prog_dir)
    meta = json.loads((prog_dir / "program.json").read_text())
    single_cmds = _load_single_cmds(prog_dir)
    meta_ch = int(meta.get("num_cmd_channels", 1))
    multi_cmds = _load_multi_cmds(prog_dir, expected_channels=meta_ch if meta_ch > 1 else None)
    if single_cmds is None and multi_cmds is None:
        raise FileNotFoundError(f"No cmds.bin / cmds_ch*.bin / cmds.hex found in {prog_dir}")
    stim_bytes = _load_u32_bytes(prog_dir, "stim") or b""
    exp_trace = _load_u32_bytes(prog_dir, "expected_trace")
    ddr_init_bytes = _load_u32_bytes(prog_dir, "ddr_init")

    meta_mode = str(meta.get("mode", "resident")).lower()
    desc = extract_program_hardware_descriptor(meta, meta_mode, len(multi_cmds) if multi_cmds else 1)
    needs_ddr_mem = desc["has_ddr_mem"] or (ddr_init_bytes is not None)
    min_channels = 1 if single_cmds is not None else len(multi_cmds or [])
    req = JobRequirements(
        prog_len=desc["prog_len"],
        grid_x=desc["grid_x"],
        grid_y=desc["grid_y"],
        num_lanes=desc["num_lanes"],
        total_sends=desc["total_sends"],
        needs_ddr_mem=needs_ddr_mem,
        min_isa_version=desc["isa_version"] or ISA_VERSION_V5,
        num_cmd_channels=min_channels,
        hop_latency=desc["hop_latency"],
        bidir_x=desc.get("bidir_x"),
        bidir_y=desc.get("bidir_y"),
        bank_offset=desc["bank_offset"] if meta_mode == "paged" else None,
        require_real_hw=require_real_hw,
    )
    chosen = select_worker(servers, req, client=cli)
    if isinstance(chosen, IneligibleReason):
        raise RuntimeError(f"Ineligible ({chosen.code}): {chosen.message}")

    if multi_cmds is not None and int(chosen.caps.get("num_cmd_dmas", 1)) == len(multi_cmds):
        cmds_channels: List[bytes] = multi_cmds
    elif single_cmds is not None:
        cmds_channels = [single_cmds]
    else:
        assert multi_cmds is not None
        cmds_channels = multi_cmds
    eff_mode = "paged" if (meta_mode == "paged" or chosen.mode in ("paged", "ddr_imem")) else "resident"
    prog_hash = compute_program_hash(meta, cmds_channels, ddr_init=ddr_init_bytes)

    orig_cycles = int(meta["total_cycles"])
    is_cycle_override = cycles is not None and int(cycles) != orig_cycles
    eff_stim_bytes = stim_bytes
    if is_cycle_override:
        swpc = int(meta.get("stim_words_per_cycle", 0))
        req_stim_words = int(cycles) * swpc
        have_words = len(stim_bytes) // 4
        if req_stim_words == 0:
            eff_stim_bytes = b""
        elif have_words >= req_stim_words:
            eff_stim_bytes = stim_bytes[: req_stim_words * 4]
        else:
            raise ValueError(
                f"cycles override ({cycles}) requires {req_stim_words} stimulus words, "
                f"but fixture stim.bin only provides {have_words} words (for {orig_cycles} cycles)"
            )
    can_verify_ref = verify and (not is_cycle_override) and (exp_trace is not None or meta.get("expected_hash") is not None)
    exp_hash = meta.get("expected_hash") if can_verify_ref else None
    is_mock = bool(chosen.caps.get("mock", False))

    runs: List[Dict[str, Any]] = []
    uploaded = False

    for run_idx in range(repeat):
        if one_shot and run_idx == 0 and repeat == 1:
            res = cli.run_bundle(
                chosen.server,
                meta=meta,
                cmds_channels=cmds_channels,
                prog_hash=prog_hash,
                stim_bytes=eff_stim_bytes,
                ddr_init_bytes=ddr_init_bytes,
                cycles=cycles,
                verify_expected_hash=exp_hash,
                clear_mem=clear_mem,
                force_reload_imem=force_reload_imem,
                return_trace=verify,
                fresh_overlay=fresh_overlay,
                mode=eff_mode,
            )
            uploaded = True
        else:
            if run_idx == 0:
                existing = cli.get_program(chosen.server, prog_hash)
                cached_cycles = int((existing or {}).get("meta", {}).get("total_cycles", -1))
                if (
                    existing is None
                    or not existing.get("compatible_with_active_overlay", True)
                    or (needs_ddr_mem and cached_cycles != orig_cycles)
                ):
                    cli.upload_program(
                        chosen.server,
                        prog_hash=prog_hash,
                        meta=meta,
                        cmds_channels=cmds_channels,
                        ddr_init_bytes=ddr_init_bytes,
                        mode=eff_mode,
                    )
                    uploaded = True
            eff_cycles = (
                cycles
                if cycles is not None
                else (orig_cycles if (not uploaded and eff_mode == "resident" and not needs_ddr_mem) else None)
            )
            res = cli.run(
                chosen.server,
                prog_hash=prog_hash,
                stim_bytes=eff_stim_bytes,
                cycles=eff_cycles,
                verify_expected_hash=exp_hash,
                clear_mem=clear_mem,
                force_reload_imem=force_reload_imem if run_idx == 0 else False,
                return_trace=verify,
                fresh_overlay=fresh_overlay,
            )

        trap = int(res.get("trap", 0))
        count_ok = bool(res.get("trace_count_match", True))
        dma_ok = bool(res.get("dma_length_match", True))
        ddr_ok = bool(res.get("ddr_write_ok", True))
        exp_words = int(res.get("expected_trace_words", meta.get("num_trace", 0)))

        mismatches = int(not count_ok) + int(not dma_ok) + int(not ddr_ok) + int(trap != 0)
        if is_mock:
            run_verified = False
            run_vstatus = "failed" if mismatches > 0 else "mock_unverified"
        elif can_verify_ref:
            got_trace = base64.b64decode(res["trace_b64"]) if res.get("trace_b64") else b""
            mismatches += verify_trace_bytes(got_trace, exp_trace, res["hash"], exp_hash, expected_words=exp_words)
            run_verified = mismatches == 0
            run_vstatus = "verified" if run_verified else "failed"
        else:
            run_verified = False
            run_vstatus = "failed" if mismatches > 0 else "unverified"

        rec = dict(res)
        rec.pop("trace_b64", None)
        rec["mismatches"] = mismatches
        rec["verified"] = run_verified
        rec["verification_status"] = run_vstatus
        rec["run_index"] = run_idx
        runs.append(rec)

    total_mismatches = sum(r["mismatches"] for r in runs)
    total_traps = sum(int(r.get("trap", 0)) for r in runs)
    if any(r["verification_status"] == "failed" for r in runs):
        agg_vstatus, agg_verified = "failed", False
    elif all(r["verification_status"] == "verified" for r in runs) and runs:
        agg_vstatus, agg_verified = "verified", True
    elif is_mock:
        agg_vstatus, agg_verified = "mock_unverified", False
    else:
        agg_vstatus, agg_verified = "unverified", False

    return {
        "program_dir": str(prog_dir),
        "program_hash": prog_hash,
        "server": chosen.server,
        "board": chosen.caps.get("board"),
        "grid": f"{chosen.caps.get('grid_x')}x{chosen.caps.get('grid_y')}",
        "tier": chosen.tier,
        "mock": is_mock,
        "uploaded": uploaded,
        "expected_hash": exp_hash,
        "reference_source": "compiler_execsim" if can_verify_ref else None,
        "verified": agg_verified,
        "verification_status": agg_vstatus,
        "runs": runs,
        "total_mismatches": total_mismatches,
        "total_traps": total_traps,
    }


def locate_svvp_cc(explicit: Optional[Path] = None) -> Path:
    if explicit and explicit.is_file():
        return explicit
    for env_key in ("SVVP_CC_BIN", "SIDERIX_SVVP_CC_BIN"):
        env = os.environ.get(env_key, "").strip()
        if env and Path(env).is_file():
            return Path(env)
    cargo_td = os.environ.get("CARGO_TARGET_DIR", "").strip()
    if cargo_td:
        for profile in ("release", "debug"):
            cand = Path(cargo_td) / profile / "svvp-cc"
            if cand.is_file():
                return cand
    svvp_root = Path(__file__).resolve().parent.parent
    for cand in (svvp_root / "target" / "release" / "svvp-cc", svvp_root / "target" / "debug" / "svvp-cc"):
        if cand.is_file():
            return cand
    found = shutil.which("svvp-cc")
    if found:
        return Path(found)
    raise FileNotFoundError("svvp-cc binary not found (set SVVP_CC_BIN / CARGO_TARGET_DIR or run `cargo build --release`)")


def compile_verilog(
    verilog_files: Sequence[Path],
    top: str,
    out_dir: Path,
    cycles: int = 64,
    target: Optional[str] = None,
    lanes: Optional[int] = None,
    imem_depth: Optional[int] = None,
    hop_lat: Optional[int] = None,
    cmd_channels: Optional[int] = None,
    bidir_x: Optional[bool] = None,
    bidir_y: Optional[bool] = None,
    four_state: bool = False,
    stim_mode: str = "default",
    instances: int = 1,
    clk: Optional[str] = None,
    verify: bool = False,
    vcd_out: Optional[Path] = None,
    svvp_cc: Optional[Path] = None,
) -> Dict[str, Any]:
    cc_bin = locate_svvp_cc(svvp_cc)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    eff_stim_mode = "fourstate" if (four_state and stim_mode == "default") else stim_mode
    subcmd = "verify" if (verify or vcd_out is not None) else "compile"
    cmd = [
        str(cc_bin),
        subcmd,
        *[str(f) for f in verilog_files],
        "--top",
        top,
        "--cycles",
        str(cycles),
        "--stim-mode",
        eff_stim_mode,
        "--out-dir",
        str(out_dir),
    ]
    if target:
        cmd.extend(["--target", target])
    if lanes is not None:
        cmd.extend(["-p", str(lanes)])
    if imem_depth is not None:
        cmd.extend(["--imem-depth", str(imem_depth)])
    if hop_lat is not None:
        cmd.extend(["--hop-lat", str(hop_lat)])
    if cmd_channels is not None:
        cmd.extend(["--cmd-channels", str(cmd_channels)])
    if bidir_x is not None:
        cmd.extend(["--bidir-x", "1" if bidir_x else "0"])
    if bidir_y is not None:
        cmd.extend(["--bidir-y", "1" if bidir_y else "0"])
    if instances > 1:
        cmd.extend(["--instances", str(instances)])
    if four_state:
        cmd.append("--four-state")
    if clk:
        cmd.extend(["--clk", clk])
    if vcd_out is not None:
        cmd.extend(["--vcd", str(vcd_out)])

    t0 = time.perf_counter()
    proc = subprocess.run(cmd, capture_output=True, text=True)
    compile_ms = (time.perf_counter() - t0) * 1000.0
    if proc.returncode != 0:
        raise RuntimeError(f"svvp-cc failed (rc={proc.returncode}):\n{proc.stdout}\n{proc.stderr}")

    info = inspect_program_dir(out_dir)
    info["compile_ms"] = round(compile_ms, 2)
    info["svvp_cc_stdout"] = proc.stdout.strip()
    return info


def sim_verilog(
    verilog_files: Sequence[Path],
    top: str,
    cycles: int,
    servers: Sequence[str],
    four_state: bool = False,
    vcd_out: Optional[Path] = None,
    clk: Optional[str] = None,
    stim_mode: str = "default",
    instances: int = 1,
    repeat: int = 1,
    svvp_cc: Optional[Path] = None,
    require_real_hw: bool = False,
    client: Optional[SvvpClient] = None,
) -> Dict[str, Any]:
    cli = client or SvvpClient()
    pre_choice = select_worker(
        servers,
        JobRequirements(prog_len=1, num_lanes=1, min_isa_version=ISA_VERSION_V5, require_real_hw=require_real_hw),
        client=cli,
    )
    if isinstance(pre_choice, IneligibleReason):
        raise RuntimeError(f"No reachable SVVP worker ({pre_choice.code}): {pre_choice.message}")
    bd = pre_choice.caps.get("hardware_descriptor") or build_hardware_descriptor(pre_choice.caps)

    with tempfile.TemporaryDirectory(prefix="svvp_sim_") as tmp:
        out_dir = Path(tmp)
        c_info = compile_verilog(
            verilog_files,
            top=top,
            out_dir=out_dir,
            cycles=cycles,
            lanes=int(bd["num_lanes"]),
            imem_depth=int(bd["imem_depth"]),
            hop_lat=int(bd.get("hop_latency", bd.get("hop_lat", 4))),
            cmd_channels=int(bd.get("cmd_channels", bd.get("num_cmd_channels", 1))),
            bidir_x=bool(bd.get("bidir_x", False)),
            bidir_y=bool(bd.get("bidir_y", False)),
            four_state=four_state,
            stim_mode=stim_mode,
            instances=instances,
            clk=clk,
            verify=(vcd_out is not None),
            vcd_out=vcd_out,
            svvp_cc=svvp_cc,
        )
        result = run_program_dir(
            out_dir,
            servers=servers,
            repeat=repeat,
            verify=True,
            require_real_hw=require_real_hw,
            client=cli,
        )
        result["compile_ms"] = c_info["compile_ms"]
        result["svvp_cc_stdout"] = c_info["svvp_cc_stdout"]
        if vcd_out is not None:
            result["vcd"] = str(vcd_out)
        return result


def run_batch_dirs(
    prog_dirs: Sequence[Path],
    servers: Sequence[str],
    verify: bool = True,
    fresh_overlay: bool = False,
    stop_on_error: bool = False,
    client: Optional[SvvpClient] = None,
) -> Dict[str, Any]:
    cli = client or SvvpClient()
    server = normalize_url(servers[0])
    caps = cli.capabilities(server)
    jobs: List[Dict[str, Any]] = []
    refs: List[Tuple[Path, Dict[str, Any], Optional[bytes]]] = []
    for d in prog_dirs:
        job, meta, exp_trace = _build_bundle_job(Path(d), caps, verify=verify, fresh_overlay=fresh_overlay)
        jobs.append(job)
        refs.append((Path(d), meta, exp_trace))
    resp = cli.batch(server, jobs, stop_on_error=stop_on_error)
    failed_count = 0
    for item, (d, meta, exp_trace) in zip(resp.get("results", []), refs):
        item["program_dir"] = str(d)
        if isinstance(item.get("result"), dict):
            r = item["result"]
            if verify and not r.get("mock") and (exp_trace is not None or meta.get("expected_hash")):
                got_tr = base64.b64decode(r["trace_b64"]) if r.get("trace_b64") else b""
                mism = verify_trace_bytes(
                    got_tr, exp_trace, r["hash"], meta.get("expected_hash"), expected_words=r.get("expected_trace_words")
                )
                r["mismatches"] = mism
                if mism > 0:
                    r["verified"] = False
                    r["verification_status"] = "failed"
                    item["ok"] = False
                    item.setdefault("error", f"trace verification failed ({mism} mismatches)")
            if r.get("verification_status") == "failed" or int(r.get("trap", 0)) != 0:
                item["ok"] = False
                item.setdefault("error", "verification_failed")
            r.pop("trace_b64", None)
        if not item.get("ok"):
            failed_count += 1
    resp["failed"] = failed_count
    resp["completed"] = len(resp.get("results", [])) - failed_count
    resp["status"] = "ok" if failed_count == 0 else "partial_failure"
    return resp


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_cli() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="SVVP Host Client & Multi-Board Capability Router")
    p.add_argument("--server", default=None, help="Single SVVP server URL (overrides SVVP_URL / SVVP_SERVER)")
    p.add_argument("--servers", default=None, help="Comma-separated SVVP server URLs (overrides SVVP_SERVERS)")
    p.add_argument("--auth-token", default=None, help="Bearer token (overrides SVVP_AUTH_TOKEN)")
    sub = p.add_subparsers(dest="cmd", required=True)

    for name, help_text in (
        ("health", "Query GET /health on configured SVVP server(s)"),
        ("status", "Query GET /status (health + cache + capabilities)"),
        ("caps", "Query GET /capabilities on configured SVVP server(s)"),
        ("recover", "Run controlled DMA recovery + CMD_PING recertification via POST /recover"),
    ):
        sp = sub.add_parser(name, help=help_text)
        sp.add_argument("--server", default=argparse.SUPPRESS)

    sp_cmp = sub.add_parser("compile", help="Compile Verilog into an SVVP fixture directory via svvp-cc")
    sp_cmp.add_argument("verilog", nargs="+", type=Path)
    sp_cmp.add_argument("--top", required=True)
    sp_cmp.add_argument("--out-dir", type=Path, required=True)
    sp_cmp.add_argument("--target", default="rfsoc4x2", help="Target preset (rfsoc4x2, pynq_z2, artix7)")
    sp_cmp.add_argument("--cycles", type=int, default=64)
    sp_cmp.add_argument("--4state", "--four-state", dest="four_state", action="store_true")
    sp_cmp.add_argument("--verify", action="store_true", help="Cross-verify against golden iverilog/vvp")
    sp_cmp.add_argument("--instances", type=int, default=1)
    sp_cmp.add_argument("--clk", default=None)
    sp_cmp.add_argument("--svvp-cc", type=Path, default=None)

    sp_ins = sub.add_parser("inspect", help="Inspect a local fixture directory or cached board program")
    sp_ins.add_argument("target", help="Local fixture directory path or cached program hash")
    sp_ins.add_argument("--server", default=argparse.SUPPRESS)

    sp_r = sub.add_parser("run-dir", help="Upload (if uncached) and execute a compiled svvp-cc fixture directory")
    sp_r.add_argument("prog_dir", type=Path)
    sp_r.add_argument("--server", default=argparse.SUPPRESS)
    sp_r.add_argument("--servers", default=argparse.SUPPRESS)
    sp_r.add_argument("--repeat", type=int, default=1)
    sp_r.add_argument("--cycles", type=int, default=None)
    sp_r.add_argument("--no-verify", action="store_true")
    sp_r.add_argument("--no-clear-mem", action="store_true")
    sp_r.add_argument("--force-reload", action="store_true")
    sp_r.add_argument("--one-shot", action="store_true", help="Use single-RTT POST /run_bundle")
    sp_r.add_argument("--fresh-overlay", action="store_true", help="Reload overlay for cold run_gate timing")
    sp_r.add_argument("--require-hw", action="store_true", help="Reject --mock daemons")

    sp_b = sub.add_parser("batch", help="Execute multiple fixture directories in one POST /batch call")
    sp_b.add_argument("prog_dirs", nargs="+", type=Path)
    sp_b.add_argument("--server", default=argparse.SUPPRESS)
    sp_b.add_argument("--no-verify", action="store_true")
    sp_b.add_argument("--fresh-overlay", action="store_true")
    sp_b.add_argument("--stop-on-error", action="store_true")

    sp_s = sub.add_parser("sim", help="Compile Verilog with svvp-cc and execute/verify on live SVVP board")
    sp_s.add_argument("verilog", nargs="+", type=Path)
    sp_s.add_argument("--top", required=True)
    sp_s.add_argument("--cycles", type=int, required=True)
    sp_s.add_argument("--4state", "--four-state", dest="four_state", action="store_true")
    sp_s.add_argument("--vcd", type=Path, default=None)
    sp_s.add_argument("--clk", default=None)
    sp_s.add_argument("--stim-mode", default="default")
    sp_s.add_argument("--instances", type=int, default=1)
    sp_s.add_argument("--repeat", type=int, default=1)
    sp_s.add_argument("--svvp-cc", type=Path, default=None)
    sp_s.add_argument("--require-hw", action="store_true")
    sp_s.add_argument("--server", default=argparse.SUPPRESS)
    sp_s.add_argument("--servers", default=argparse.SUPPRESS)

    sp_rb = sub.add_parser("readback", help="Read RF or SHMEM words from a lane via POST /readback")
    sp_rb.add_argument("--lane", type=int, default=0)
    sp_rb.add_argument("--kind", choices=["rf", "shmem"], default="rf")
    sp_rb.add_argument("--addrs", required=True, help="Comma-separated addresses (e.g. 0,1,2)")
    sp_rb.add_argument("--server", default=argparse.SUPPRESS)

    sp_rl = sub.add_parser("reload", help="Hot-swap board bitstream via POST /reload")
    sp_rl.add_argument("--bitstream", required=True, help="Board-local .bit path")
    sp_rl.add_argument("--hwh", default=None, help="Optional board-local .hwh path")
    sp_rl.add_argument("--server", default=argparse.SUPPRESS)

    return p


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_cli()
    args = parser.parse_args(argv)

    if args.cmd == "compile":
        info = compile_verilog(
            args.verilog,
            top=args.top,
            out_dir=args.out_dir,
            cycles=args.cycles,
            target=args.target,
            four_state=args.four_state,
            instances=args.instances,
            clk=args.clk,
            verify=args.verify,
            svvp_cc=args.svvp_cc,
        )
        print(json.dumps(info, indent=2))
        return 0

    if args.cmd == "inspect":
        p = Path(args.target)
        if p.is_dir():
            print(json.dumps(inspect_program_dir(p), indent=2))
            return 0
        servers = resolve_servers(server=getattr(args, "server", None))
        if not servers:
            print("ERROR: target is not a directory and no SVVP server specified", file=sys.stderr)
            return 2
        cli = SvvpClient(auth_token=getattr(args, "auth_token", None))
        info = cli.get_program(servers[0], args.target)
        if info is None:
            print(json.dumps({"cached": False, "program_hash": args.target}, indent=2))
            return 1
        print(json.dumps(info, indent=2))
        return 0

    servers = resolve_servers(
        server=getattr(args, "server", None),
        servers=[args.servers] if getattr(args, "servers", None) else None,
    )
    if not servers:
        print("ERROR: no SVVP server specified (pass --server or set SVVP_URL / SVVP_SERVER / SVVP_SERVERS)", file=sys.stderr)
        return 2

    cli = SvvpClient(auth_token=getattr(args, "auth_token", None))
    if args.cmd == "health":
        out = {s: cli.health(s) for s in servers} if len(servers) > 1 else cli.health(servers[0])
        print(json.dumps(out, indent=2))
        return 0
    if args.cmd == "status":
        out = {s: cli.status(s) for s in servers} if len(servers) > 1 else cli.status(servers[0])
        print(json.dumps(out, indent=2))
        return 0
    if args.cmd == "caps":
        out = {s: cli.capabilities(s) for s in servers} if len(servers) > 1 else cli.capabilities(servers[0])
        print(json.dumps(out, indent=2))
        return 0
    if args.cmd == "run-dir":
        res = run_program_dir(
            args.prog_dir,
            servers=servers,
            repeat=args.repeat,
            verify=not args.no_verify,
            clear_mem=not args.no_clear_mem,
            force_reload_imem=args.force_reload,
            one_shot=args.one_shot,
            fresh_overlay=args.fresh_overlay,
            cycles=args.cycles,
            require_real_hw=args.require_hw,
            client=cli,
        )
        print(json.dumps(res, indent=2))
        ok = res["total_mismatches"] == 0 and res["total_traps"] == 0 and res["verification_status"] != "failed"
        return 0 if ok else 1
    if args.cmd == "batch":
        res = run_batch_dirs(
            args.prog_dirs,
            servers=servers,
            verify=not args.no_verify,
            fresh_overlay=args.fresh_overlay,
            stop_on_error=args.stop_on_error,
            client=cli,
        )
        print(json.dumps(res, indent=2))
        return 0 if res.get("failed", 0) == 0 else 1
    if args.cmd == "sim":
        res = sim_verilog(
            args.verilog,
            top=args.top,
            cycles=args.cycles,
            servers=servers,
            four_state=args.four_state,
            vcd_out=args.vcd,
            clk=args.clk,
            stim_mode=args.stim_mode,
            instances=args.instances,
            repeat=args.repeat,
            svvp_cc=args.svvp_cc,
            require_real_hw=args.require_hw,
            client=cli,
        )
        print(json.dumps(res, indent=2))
        ok = res["total_mismatches"] == 0 and res["total_traps"] == 0 and res["verification_status"] != "failed"
        return 0 if ok else 1
    if args.cmd == "readback":
        addrs = [int(x, 0) for x in args.addrs.split(",") if x.strip()]
        res = cli.readback(servers[0], lane=args.lane, kind=args.kind, addrs=addrs)
        print(json.dumps(res, indent=2))
        return 0
    if args.cmd == "reload":
        res = cli.reload(servers[0], bitstream=args.bitstream, hwh=args.hwh)
        print(json.dumps(res, indent=2))
        return 0
    if args.cmd == "recover":
        res = cli.recover(servers[0])
        print(json.dumps(res, indent=2))
        return 0
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
