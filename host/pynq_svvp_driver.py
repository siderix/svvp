#!/usr/bin/env python3
"""Standalone SVVP PYNQ board driver & CLI (`SvvpBoardDriver`).

Thin adapter over the single authoritative `HardwareBackend` runtime in
`service/svvpd.py` (works directly on PYNQ-Z2 `2x4` and RFSoC 4x2 `8x8`
without running the HTTP daemon, or via `python3 -m host.pynq_svvp_driver`).
"""

from __future__ import annotations

import argparse
import base64
import json
from pathlib import Path
import sys
from typing import Any, Callable, Dict, List, Optional

_SERVICE_DIR = Path(__file__).resolve().parent.parent / "service"
if str(_SERVICE_DIR) not in sys.path:
    sys.path.insert(0, str(_SERVICE_DIR))

from svvpd import (  # noqa: E402
    HardwareBackend,
    MockBackend,
    ProgramArtifact,
    compute_program_hash,
    extract_run_cmds_bytes,
    normalize_mode,
    resolve_execution_plan,
    split_cmds_bytes,
    validate_hardware_compatibility,
)
from svvp_client import (  # noqa: E402
    _load_multi_cmds,
    _load_single_cmds,
    _load_u32_bytes,
    verify_trace_bytes,
)


class SvvpBoardDriver:
    """Direct local-board driver delegating all SVVP PL/DMA ops to `HardwareBackend`."""

    def __init__(
        self,
        bitstream_or_overlay: Any,
        hwh: Optional[Path] = None,
        timeout_s: float = 30.0,
        hop_latency_override: Optional[int] = None,
        overlay_factory: Optional[Callable[[Path], Any]] = None,
        allocator: Optional[Callable[..., Any]] = None,
        defer_start: bool = False,
        mock: bool = False,
        mock_kwargs: Optional[Dict[str, Any]] = None,
    ):
        if mock:
            kw = dict(mock_kwargs or {})
            if hwh is not None:
                kw["hwh"] = hwh
            if hop_latency_override is not None:
                kw["hop_latency"] = hop_latency_override
            self.backend: Any = MockBackend(**kw)
        else:
            if isinstance(bitstream_or_overlay, (str, Path)):
                bit_path = Path(bitstream_or_overlay)
                preloaded = None
            else:
                preloaded = bitstream_or_overlay
                bit_path = Path(getattr(preloaded, "bitfile_name", "overlay.bit"))
            self.backend = HardwareBackend(
                bit_path,
                hwh=hwh,
                rsp_timeout_s=timeout_s,
                hop_latency_override=hop_latency_override,
                preloaded_overlay=preloaded,
                overlay_factory=overlay_factory,
                allocator=allocator,
                defer_start=defer_start,
            )
        self.hw_version = int(self.backend.caps["isa_version"])
        self.num_cmd_channels = int(self.backend.caps["num_cmd_channels"])

    @property
    def capabilities(self) -> Dict[str, Any]:
        return dict(self.backend.caps)

    def close(self) -> None:
        self.backend.close()

    def ping(self, cookie: int = 0xCAFE_BABE_1234_5678, lane: int = 0) -> int:
        return self.backend.ping(cookie=cookie, lane=lane)

    def run_program_dir(
        self,
        prog_dir: Path,
        verify: bool = True,
        clear_mem: bool = True,
        force_reload_imem: bool = False,
        fresh_overlay: bool = False,
        return_ddr: bool = False,
        timeout_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        prog_dir = Path(prog_dir)
        meta = json.loads((prog_dir / "program.json").read_text())
        single_cmds = _load_single_cmds(prog_dir)
        meta_ch = int(meta.get("num_cmd_channels", 1))
        multi_cmds = _load_multi_cmds(prog_dir, expected_channels=meta_ch if meta_ch > 1 else None)
        if single_cmds is None and multi_cmds is None:
            raise FileNotFoundError(f"No cmds.bin / cmds_ch*.bin / cmds.hex found in {prog_dir}")

        if multi_cmds is not None and len(multi_cmds) == self.num_cmd_channels:
            cmds_channels: List[bytes] = multi_cmds
        elif single_cmds is not None:
            cmds_channels = [single_cmds]
        else:
            assert multi_cmds is not None
            cmds_channels = multi_cmds

        mode = normalize_mode(None, meta, cmds_channels)
        validate_hardware_compatibility(meta, mode, len(cmds_channels), self.backend.caps)

        stim_bytes = _load_u32_bytes(prog_dir, "stim") or b""
        ddr_init = _load_u32_bytes(prog_dir, "ddr_init")
        exp_trace = _load_u32_bytes(prog_dir, "expected_trace")
        prog_hash = compute_program_hash(meta, cmds_channels, ddr_init=ddr_init)

        imem_chs, state_chs, run_cmds, run_seq_list = [], [], [], []
        for raw in cmds_channels:
            im_b, st_b, rc = split_cmds_bytes(raw)
            imem_chs.append(im_b)
            state_chs.append(st_b)
            run_cmds.append(rc)
            run_seq_list.append(extract_run_cmds_bytes(raw))
        run_seq_channels = (
            tuple(run_seq_list) if (mode == "resident" and any(rc is None for rc in run_cmds) and any(run_seq_list)) else None
        )

        artifact = ProgramArtifact(
            program_hash=prog_hash,
            meta=meta,
            mode=mode,
            imem_channels=tuple(imem_chs),
            state_channels=tuple(state_chs),
            run_cmds=tuple(run_cmds),
            run_seq_channels=run_seq_channels,
            raw_channels=tuple(cmds_channels) if (mode == "paged" or fresh_overlay) else None,
            ddr_init=ddr_init,
            size_bytes=sum(len(b) for b in cmds_channels) + (len(ddr_init) if ddr_init else 0),
        )

        io_cap = int(self.backend.caps["io_batch_cap"])
        run_cmd, total_cycles, num_batches, exp_stim_words, exp_trace_words, _ = resolve_execution_plan(
            meta,
            run_cmds[0] if run_cmds else None,
            None,
            io_cap,
            mode,
            has_run_seq=bool(run_seq_channels),
        )
        if len(stim_bytes) // 4 != exp_stim_words:
            raise ValueError(
                f"stimulus word count mismatch: got {len(stim_bytes) // 4}, expected {exp_stim_words}"
            )

        res = self.backend.execute(
            entry=artifact,
            stim_bytes=stim_bytes,
            run_cmd=run_cmd,
            total_cycles=total_cycles,
            num_batches=num_batches,
            expected_stim_words=exp_stim_words,
            expected_trace_words=exp_trace_words,
            clear_mem=clear_mem,
            force_reload_imem=force_reload_imem,
            return_trace=verify,
            timeout_s=timeout_s,
            fresh_overlay=fresh_overlay,
            return_ddr=return_ddr,
        )

        is_mock = bool(res.get("mock", False))
        trap = int(res["trap"])
        mismatches = 0
        if trap != 0:
            mismatches += 1
        if not res["trace_count_match"]:
            mismatches += 1
        if not res["dma_length_match"]:
            mismatches += 1
        if not res.get("ddr_write_ok", True):
            mismatches += 1

        exp_hash = meta.get("expected_hash") if verify else None
        if is_mock:
            verified = False
            vstatus = "failed" if mismatches > 0 else "mock_unverified"
        elif verify and (exp_trace is not None or exp_hash is not None):
            got_trace = base64.b64decode(res["trace_b64"]) if res.get("trace_b64") else b""
            mismatches += verify_trace_bytes(
                got_trace, exp_trace, res["hash"], exp_hash, expected_words=exp_trace_words
            )
            verified = mismatches == 0
            vstatus = "verified" if verified else "failed"
        else:
            verified = False
            vstatus = "failed" if mismatches > 0 else "unverified"

        res.pop("trace_b64", None)
        res.update(
            {
                "hw_version": self.hw_version,
                "isa_version": int(meta.get("isa_version", self.hw_version)),
                "top_module": meta["top_module"],
                "grid": f"{meta['grid_x']}x{meta['grid_y']}",
                "num_lanes": meta["num_lanes"],
                "instances": int(meta.get("instances", 1)),
                "num_cmd_channels": self.num_cmd_channels,
                "prog_len": meta["prog_len"],
                "expected_hash": exp_hash,
                "mismatches": mismatches,
                "verified": verified,
                "verification_status": vstatus,
            }
        )
        return res


# Backwards-compatible alias
SvvpTorusBoardDriver = SvvpBoardDriver


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bitstream", type=Path, required=False, help="SVVP FPGA overlay .bit path")
    parser.add_argument("--hwh", type=Path, default=None, help="Optional .hwh path")
    parser.add_argument("--program", type=Path, required=True, help="svvp-cc fixture directory")
    parser.add_argument("--repeats", type=int, default=1, help="Number of executions")
    parser.add_argument("--fresh-overlay", action="store_true", help="Reload overlay per repeat for cold run_gate timing")
    parser.add_argument("--timeout", type=float, default=30.0, help="Execution timeout in seconds")
    parser.add_argument("--no-verify", action="store_true", help="Skip trace/hash comparison")
    parser.add_argument("--mock", action="store_true", help="Use pure-Python MockBackend instead of PYNQ hardware")
    parser.add_argument("--json-out", type=Path, default=None, help="Optional path to write JSON results")
    args = parser.parse_args(argv)

    if not args.mock and args.bitstream is None:
        parser.error("--bitstream is required unless --mock is set")

    drv = SvvpBoardDriver(
        args.bitstream or Path("mock.bit"),
        hwh=args.hwh,
        timeout_s=args.timeout,
        defer_start=args.fresh_overlay,
        mock=args.mock,
    )
    try:
        runs = [
            drv.run_program_dir(
                args.program,
                verify=not args.no_verify,
                fresh_overlay=args.fresh_overlay,
                timeout_s=args.timeout,
            )
            for _ in range(max(args.repeats, 1))
        ]
        out: Any = runs[0] if len(runs) == 1 else {"program": str(args.program), "repeats": len(runs), "runs": runs}
        text = json.dumps(out, indent=2)
        print(text)
        if args.json_out is not None:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(text + "\n")
        ok = all(
            r["mismatches"] == 0
            and r["trap"] == 0
            and r["trace_count_match"]
            and r["dma_length_match"]
            and r.get("ddr_write_ok", True)
            and (args.no_verify or args.mock or r["verified"])
            for r in runs
        )
        return 0 if ok else 1
    finally:
        drv.close()


if __name__ == "__main__":
    raise SystemExit(main())
