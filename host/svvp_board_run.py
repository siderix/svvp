#!/usr/bin/env python3
"""Standalone SVVP silicon fixture verifier for PYNQ-Z2 and RFSoC 4x2.

Usage:
    svvp_board_run.py <bitstream> <repeats> <fixture_dir> [<fixture_dir> ...]
                      [--persistent] [--timeout SEC] [--json-out FILE] [--mock]

Delegates all overlay loading, `run_gate` start gating, `run_clock` dual-channel capture,
multi-channel `cmd_dma_0..N-1`, `rsp_fifo`, and active DDR CMA `CMD_SET_DDR_BASE` patching
directly to `SvvpBoardDriver` / `HardwareBackend` (single source of truth).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional

_HOST_DIR = Path(__file__).resolve().parent
if str(_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(_HOST_DIR))

from pynq_svvp_driver import SvvpBoardDriver  # noqa: E402


def run_fixtures(
    bitstream: Path,
    fixtures: List[Path],
    repeats: int = 1,
    fresh_overlay: bool = True,
    timeout_s: float = 30.0,
    hwh: Optional[Path] = None,
    mock: bool = False,
    overlay_factory: Any = None,
    allocator: Any = None,
) -> Dict[str, Any]:
    if repeats < 1:
        raise ValueError(f"repeats must be >= 1, got {repeats}")
    if not fixtures:
        raise ValueError("at least one fixture directory is required")
    drv = SvvpBoardDriver(
        bitstream,
        hwh=hwh,
        timeout_s=timeout_s,
        overlay_factory=overlay_factory,
        allocator=allocator,
        defer_start=fresh_overlay,
        mock=mock,
    )
    all_ok = True
    fixture_summaries: List[Dict[str, Any]] = []
    try:
        caps = drv.capabilities
        for fx in fixtures:
            fx = Path(fx)
            ok_runs = 0
            clocks_list: List[int] = []
            runs: List[Dict[str, Any]] = []
            for r in range(repeats):
                res = drv.run_program_dir(
                    fx,
                    verify=True,
                    fresh_overlay=fresh_overlay,
                    timeout_s=timeout_s,
                )
                runs.append(res)
                if r == 0:
                    print(
                        f"[BOARD] {fx.name}: clk={res['clock_mhz']:.3f} MHz grid={res['grid']} "
                        f"prog_len={res['prog_len']} cycles={res['total_cycles']} "
                        f"trace={res['expected_trace_words']} ddr={res['has_ddr_mem']}",
                        flush=True,
                    )
                    if res["has_ddr_mem"] and res.get("ddr_phys_base"):
                        print(
                            f"[BOARD] {fx.name}: active DDR CMA phys={res['ddr_phys_base']} "
                            f"(patched={res['ddr_patched_cmds']} cmds)",
                            flush=True,
                        )
                passed = (
                    res["mismatches"] == 0
                    and res["trap"] == 0
                    and res["trace_count_match"]
                    and res["dma_length_match"]
                    and res.get("ddr_write_ok", True)
                    and (mock or res["verified"])
                    and (not caps.get("has_run_clock") or res.get("hw_clock_captured", False))
                )
                ok_runs += int(passed)
                if res.get("hw_clocks") is not None:
                    clocks_list.append(int(res["hw_clocks"]))
                ddr_note = ""
                if res["has_ddr_mem"]:
                    ddr_note = f" ddr_changed={res['ddr_changed_words']} sample={res.get('ddr_sample', [])}"
                print(
                    f"[BOARD] {fx.name} run {r}: {'PASS' if passed else 'FAIL'} "
                    f"clocks={res.get('hw_clocks')} (start={res.get('hw_start_cc')}, "
                    f"rsp={res.get('hw_done_cc')}, cap={res.get('hw_clock_captured')}) "
                    f"trap={res['trap']:#x} trace={res['trace_count']}/{res['expected_trace_words']} "
                    f"hash={res['hash']} ({res['verification_status']}){ddr_note}",
                    flush=True,
                )

            min_cc = min(clocks_list) if clocks_list else 0
            max_cc = max(clocks_list) if clocks_list else 0
            prog_len = int(runs[0]["prog_len"]) if runs else 0
            total_cycles = int(runs[0]["total_cycles"]) if runs else 0
            steps = prog_len * total_cycles
            cc_per_step = (min_cc / steps) if steps > 0 else 0.0
            fx_ok = ok_runs == repeats
            all_ok = all_ok and fx_ok
            print(
                f"[SUMMARY] {fx.name}: {ok_runs}/{repeats} PASS | clocks min={min_cc} max={max_cc} "
                f"| cc/step={cc_per_step:.3f}",
                flush=True,
            )
            fixture_summaries.append(
                {
                    "fixture": fx.name,
                    "path": str(fx),
                    "ok": fx_ok,
                    "passed_runs": ok_runs,
                    "repeats": repeats,
                    "min_hw_clocks": min_cc,
                    "max_hw_clocks": max_cc,
                    "cc_per_step": round(cc_per_step, 4),
                    "clock_mhz": caps["clock_mhz"],
                    "runs": runs,
                }
            )
    finally:
        drv.close()

    print(
        f"[OVERALL] {'ALL PASS' if all_ok else 'FAIL'} ({len(fixtures)} fixtures x {repeats} runs)",
        flush=True,
    )
    return {
        "ok": all_ok,
        "bitstream": str(bitstream),
        "fresh_overlay": fresh_overlay,
        "capabilities": caps,
        "fixtures": fixture_summaries,
    }


def main(argv: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bitstream", type=Path, help="SVVP FPGA overlay .bit path")
    p.add_argument("repeats", type=int, help="Number of runs per fixture")
    p.add_argument("fixtures", nargs="+", type=Path, help="One or more svvp-cc fixture directories")
    p.add_argument("--hwh", type=Path, default=None, help="Optional .hwh path")
    p.add_argument("--persistent", action="store_true", help="Reuse loaded overlay across repeats instead of reloading")
    p.add_argument("--timeout", type=float, default=30.0, help="Bounded DMA/FIFO timeout in seconds")
    p.add_argument("--json-out", type=Path, default=None, help="Optional path to write JSON report")
    p.add_argument("--mock", action="store_true", help="Dry-run against MockBackend")
    args = p.parse_args(argv)

    if args.repeats < 1:
        p.error(f"repeats must be >= 1, got {args.repeats}")
    summary = run_fixtures(
        bitstream=args.bitstream,
        fixtures=args.fixtures,
        repeats=args.repeats,
        fresh_overlay=not args.persistent,
        timeout_s=args.timeout,
        hwh=args.hwh,
        mock=args.mock,
    )
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(summary, indent=2) + "\n")
    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
