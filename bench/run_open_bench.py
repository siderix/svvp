#!/usr/bin/env python3
"""
Unified Reproducible Cross-Engine Open-Source Verilog Benchmark Harness (SVVP).

Supports:
  1. SVVP (`svvp-cc` compile/verify, `--export-fixtures`, and live `--silicon` execution
     via `svvp_client.py` HTTP daemon or direct `host/pynq_svvp_driver.py` on PYNQ-Z2 / RFSoC 4x2)
  2. Verilator (`1T`, `4T`, `8T`, `16T`, `32T` + `Kx1T` spatial; via `VERILATOR_BIN` or `PATH`)
  3. Vivado Xsim (`xvlog` + `xelab` + `xsim`; via `VIVADO_BIN` or `PATH`)
  4. Icarus Verilog (`iverilog` + `vvp`; via `IVERILOG_BIN` / `VVP_BIN` or `PATH`)

All engines run the exact same open-source Verilog (`bench/open_duts/`), exact same
XorShift64 stimulus stream, and exact same pre-posedge 64-bit `trace_hash_step` check.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional

BENCH_DIR = Path(__file__).resolve().parent
SVVP_ROOT = BENCH_DIR.parent
OPEN_DIR = BENCH_DIR / "open_duts"
TP_ETH = OPEN_DIR / "third_party" / "verilog_ethernet"
SERVICE_DIR = SVVP_ROOT / "service"
HOST_DIR = SVVP_ROOT / "host"

for _p in (str(SERVICE_DIR), str(HOST_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

DUTS = [
    # (name, top, files, four_state, stim_mode, verify_cycles, ver_sim_cycles, xsim_cycles, vvp_cycles)
    ("open_4state_bus", "open_4state_bus", [str(OPEN_DIR / "open_4state_bus.v")], True, "fourstate", 64, 100000, 10000, 10000),
    ("eth_axis_rx", "eth_axis_rx", [str(TP_ETH / "eth_axis_rx.v")], False, "default", 64, 1000000, 10000, 10000),
    ("axis_xgmii_rx_64", "axis_xgmii_rx_64", [str(TP_ETH / "lfsr.v"), str(TP_ETH / "axis_xgmii_rx_64.v")], False, "default", 64, 1000000, 10000, 10000),
    ("axis_eth_fcs_check_64", "axis_eth_fcs_check_64", [str(TP_ETH / "lfsr.v"), str(TP_ETH / "axis_eth_fcs_check_64.v")], False, "default", 64, 1000000, 10000, 10000),
    ("open_fir32", "open_fir32", [str(OPEN_DIR / "open_dsp.v")], False, "default", 64, 1000000, 10000, 10000),
    ("open_cordic16", "open_cordic16", [str(OPEN_DIR / "open_dsp.v")], False, "default", 64, 1000000, 10000, 10000),
    ("open_rv32im_soc", "open_rv32im_soc", [str(OPEN_DIR / "open_rv32im_soc.v")], False, "default", 64, 1000000, 10000, 10000),
    ("open_sha256", "open_sha256", [str(OPEN_DIR / "open_sha256.v")], False, "default", 48, 200000, 5000, 5000),
    ("open_rv32im_4x", "open_rv32im_4x", [str(OPEN_DIR / "open_rv32im_soc.v")], False, "default", 48, 500000, 5000, 5000),
    ("open_rv32im_8x", "open_rv32im_8x", [str(OPEN_DIR / "open_rv32im_soc.v")], False, "default", 48, 200000, 2000, 2000),
    ("open_eth_10g_rx_4x", "open_eth_10g_rx_4x", [str(TP_ETH / "lfsr.v"), str(TP_ETH / "axis_eth_fcs_check_64.v"), str(OPEN_DIR / "open_soc.v")], False, "default", 32, 200000, 2000, 2000),
    ("open_sha256_4x", "open_sha256_4x", [str(OPEN_DIR / "open_sha256.v")], False, "default", 32, 100000, 2000, 1000),
    ("open_aes128", "open_aes128", [str(OPEN_DIR / "open_aes128.v")], False, "default", 32, 100000, 1000, 64),
    ("open_soc_1x", "open_soc_1x", [str(TP_ETH / "lfsr.v"), str(TP_ETH / "axis_eth_fcs_check_64.v"), str(OPEN_DIR / "open_rv32im_soc.v"), str(OPEN_DIR / "open_sha256.v"), str(OPEN_DIR / "open_aes128.v"), str(OPEN_DIR / "open_dsp.v"), str(OPEN_DIR / "open_soc.v")], False, "default", 32, 100000, 1000, 64),
    ("open_aes128_4x", "open_aes128_4x", [str(OPEN_DIR / "open_aes128.v")], False, "default", 16, 50000, 200, 16),
    ("open_soc_2x", "open_soc_2x", [str(TP_ETH / "lfsr.v"), str(TP_ETH / "axis_eth_fcs_check_64.v"), str(OPEN_DIR / "open_rv32im_soc.v"), str(OPEN_DIR / "open_sha256.v"), str(OPEN_DIR / "open_aes128.v"), str(OPEN_DIR / "open_dsp.v"), str(OPEN_DIR / "open_soc.v")], False, "default", 16, 50000, 200, 16),
]


def _sanitize_text(text: str) -> str:
    """Strip local absolute repo prefixes so benchmark artifacts remain portable."""
    return text.replace(str(SVVP_ROOT) + os.sep, "").replace(str(SVVP_ROOT), ".")


def resolve_svvp_cc(explicit: Optional[str] = None) -> str:
    if explicit and Path(explicit).is_file():
        return explicit
    for env_key in ("SVVP_CC_BIN", "SIDERIX_SVVP_CC_BIN"):
        val = os.environ.get(env_key, "").strip()
        if val and Path(val).is_file():
            return val
    cargo_td = os.environ.get("CARGO_TARGET_DIR", "").strip()
    if cargo_td:
        for prof in ("release", "debug"):
            cand = Path(cargo_td) / prof / "svvp-cc"
            if cand.is_file():
                return str(cand)
    for cand in (SVVP_ROOT / "target" / "release" / "svvp-cc", SVVP_ROOT / "target" / "debug" / "svvp-cc"):
        if cand.is_file():
            return str(cand)
    found = shutil.which("svvp-cc")
    if found:
        return found
    return str(SVVP_ROOT / "target" / "release" / "svvp-cc")


def resolve_binary(explicit: Optional[str], env_var: str, default_cmd: str) -> Optional[str]:
    if explicit:
        return explicit
    env_val = os.environ.get(env_var, "").strip()
    if env_val:
        return env_val
    return shutil.which(default_cmd)


def resolve_vivado_tool(name: str, vivado_bin: Optional[str] = None) -> Optional[str]:
    vdir = vivado_bin or os.environ.get("VIVADO_BIN", "").strip()
    if vdir:
        cand = Path(vdir) / name
        if cand.is_file():
            return str(cand)
    return shutil.which(name)


def sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def group_ports(io_map: List[Any]) -> List[Dict[str, Any]]:
    ports: List[Dict[str, Any]] = []
    idx_map: Dict[str, int] = {}
    for wi, entry in enumerate(io_map):
        name, limb, is_xz, width = entry[0], entry[1], entry[2], entry[3]
        if name not in idx_map:
            idx_map[name] = len(ports)
            ports.append({"name": name, "val": [], "xz": [], "total_w": 0})
        p = ports[idx_map[name]]
        if is_xz:
            p["xz"].append((limb, wi, width))
        else:
            p["val"].append((limb, wi, width))
            p["total_w"] += width
    for p in ports:
        p["val"].sort(key=lambda x: x[0])
        p["xz"].sort(key=lambda x: x[0])
    return ports


def run_svvp_target(
    svvp_bin: str,
    top: str,
    files: List[str],
    four_state: bool,
    stim_mode: str,
    verify_cycles: int,
    target_cfg: Dict[str, Any],
    out_dir: str,
    golden_verify: bool = True,
) -> Dict[str, Any]:
    os.makedirs(out_dir, exist_ok=True)
    common_args = [
        *files,
        "--top", top,
        "-p", str(target_cfg["lanes"]),
        "--imem-depth", str(target_cfg["imem_depth"]),
        "--hop-lat", str(target_cfg["hop_lat"]),
        "--cmd-channels", str(target_cfg["cmd_channels"]),
        "--cycles", str(verify_cycles),
        "--stim-mode", stim_mode,
        "--out-dir", out_dir,
    ]
    if "bidir_x" in target_cfg:
        common_args.extend(["--bidir-x", "1" if target_cfg["bidir_x"] else "0"])
    if "bidir_y" in target_cfg:
        common_args.extend(["--bidir-y", "1" if target_cfg["bidir_y"] else "0"])
    if four_state:
        common_args.append("--four-state")
    for extra in target_cfg.get("extra_flags", []):
        common_args.append(extra)

    t0 = time.perf_counter()
    res = subprocess.run([svvp_bin, "compile", *common_args], capture_output=True, text=True)
    compile_wall_s = time.perf_counter() - t0
    if res.returncode != 0:
        return {
            "ok": False,
            "error": _sanitize_text((res.stdout + "\n" + res.stderr).strip()),
            "compile_wall_s": round(compile_wall_s, 4),
        }

    stdout = res.stdout.strip()
    m_ops = re.search(r"ops32=(\d+)->(\d+)", stdout)
    m_dep = re.search(r"depth=(\d+)->(\d+)", stdout)
    m_pl = re.search(r"prog_len=(\d+)", stdout)
    m_snd = re.search(r"sends=(\d+)\s+hops=(\d+)\s+spills=(\d+)", stdout)
    m_rf = re.search(r"peak_rf=(\d+)/(\d+)", stdout)
    m_iv = re.search(r"iverilog_ms=([\d.]+)\s+cc_ms=([\d.]+)", stdout)
    m_mode = re.search(r"mode=(\S+)", stdout)

    prog_len = int(m_pl.group(1)) if m_pl else 0
    mode = m_mode.group(1) if m_mode else "resident"
    prog_json_path = os.path.join(out_dir, "program.json")

    svvp_hash = ""
    if golden_verify:
        vres = subprocess.run([svvp_bin, "verify", *common_args], capture_output=True, text=True)
        if vres.returncode != 0:
            return {
                "ok": False,
                "error": _sanitize_text(f"VERIFY FAILED: {(vres.stdout + vres.stderr).strip()}"),
                "compile_wall_s": round(compile_wall_s, 4),
            }
        m_vh = re.search(r"mismatches=(\d+)\s+trap=(\d+)\s+hash=(0x[0-9a-fA-F]+)", vres.stdout)
        mismatches = int(m_vh.group(1)) if m_vh else -1
        trap = int(m_vh.group(2)) if m_vh else -1
        svvp_hash = m_vh.group(3).lower() if m_vh else ""
        if mismatches != 0 or trap != 0:
            return {
                "ok": False,
                "error": f"SVVP verify failed on {top}: mismatches={mismatches} trap={trap}",
                "compile_wall_s": round(compile_wall_s, 4),
            }

    manifest = json.load(open(prog_json_path)) if os.path.exists(prog_json_path) else {}
    if not svvp_hash:
        svvp_hash = str(manifest.get("expected_hash", "")).lower()

    in_words = len(manifest.get("io_in_map", []))
    out_words = len(manifest.get("io_out_map", []))
    f_clk_hz = target_cfg["f_clk_mhz"] * 1e6
    batch_cyc = max(1, min(2047, 2047 // max(1, max(in_words, out_words))))
    drain_cc = target_cfg.get("drain_cc", 24)
    dma_bw = target_cfg["dma_bw_gbps"] * 1e9
    if mode == "resident":
        eff_ii = prog_len + (drain_cc / batch_cyc)
        io_sec_per_cyc = (max(in_words, out_words) * 4.0) / dma_bw
        exec_sec_per_cyc = max(eff_ii / f_clk_hz, io_sec_per_cyc)
    else:
        cmd_bytes_per_cyc = manifest.get("num_cmds", 0) * 16.0 / max(1, manifest.get("total_cycles", 1))
        exec_sec_per_cyc = max((prog_len + drain_cc) / f_clk_hz, cmd_bytes_per_cyc / dma_bw)
        eff_ii = exec_sec_per_cyc * f_clk_hz

    khz = (1.0 / exec_sec_per_cyc) / 1e3
    cmd_bytes_cold = manifest.get("num_cmds", 0) * 16.0 if mode == "resident" else 0.0
    cold_load_s = cmd_bytes_cold / dma_bw + 0.0005
    turnaround = {
        str(n): round(compile_wall_s + cold_load_s + n * exec_sec_per_cyc, 4)
        for n in (1000, 10000, 100000, 1000000)
    }

    return {
        "ok": True,
        "mode": mode,
        "isa_version": int(manifest.get("isa_version", 5)),
        "grid": f"{manifest.get('grid_x')}x{manifest.get('grid_y')}",
        "num_cmd_channels": int(manifest.get("num_cmd_channels", target_cfg["cmd_channels"])),
        "total_cycles": int(manifest.get("total_cycles", verify_cycles)),
        "num_stim": int(manifest.get("num_stim", 0)),
        "num_trace": int(manifest.get("num_trace", 0)),
        "has_ddr_mem": bool(manifest.get("has_ddr_mem", False)),
        "ops32_raw": int(m_ops.group(1)) if m_ops else 0,
        "ops32_opt": int(m_ops.group(2)) if m_ops else 0,
        "depth_raw": int(m_dep.group(1)) if m_dep else 0,
        "depth_opt": int(m_dep.group(2)) if m_dep else 0,
        "prog_len": prog_len,
        "sends": int(m_snd.group(1)) if m_snd else 0,
        "hops": int(m_snd.group(2)) if m_snd else 0,
        "spills": int(m_snd.group(3)) if m_snd else 0,
        "peak_rf": int(m_rf.group(1)) if m_rf else 0,
        "iverilog_ms": float(m_iv.group(1)) if m_iv else 0.0,
        "cc_ms": float(m_iv.group(2)) if m_iv else 0.0,
        "compile_wall_s": round(compile_wall_s, 4),
        "cold_load_ms": round(cold_load_s * 1000.0, 3),
        "eff_ii": round(eff_ii, 2),
        "khz_model": round(khz, 2),
        "turnaround_s": turnaround,
        "verify_hash": svvp_hash,
        "golden_verified": golden_verify,
        "io_in_map": manifest.get("io_in_map", []),
        "io_out_map": manifest.get("io_out_map", []),
        "clk_name": manifest.get("clk_name", "clk"),
    }


def gen_verilator_cpp(top: str, clk_name: str, in_map: List[Any], out_map: List[Any], stim_mode: str) -> str:
    in_ports = group_ports(in_map)
    out_ports = group_ports(out_map)
    lines = [
        f'#include "V{top}.h"',
        '#include "verilated.h"',
        "#include <chrono>",
        "#include <cstdint>",
        "#include <cstdio>",
        "#include <cstdlib>",
        "#include <cstring>",
        "",
        "static inline uint32_t rotl32(uint32_t v, unsigned s) { return (v << s) | (v >> (32 - s)); }",
        "static inline void trace_hash_step(uint32_t &hlo, uint32_t &hhi, uint32_t w, uint32_t idx) {",
        "    uint32_t nlo = rotl32(hlo, 7) + (hhi ^ w ^ idx);",
        "    uint32_t nhi = rotl32(hhi, 13) + (hlo ^ rotl32(w, 17));",
        "    hlo = nlo; hhi = nhi;",
        "}",
        "static inline uint32_t next_rng(uint64_t &rng) {",
        "    rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;",
        "    return (uint32_t)rng;",
        "}",
        "int main(int argc, char **argv) {",
        "    Verilated::commandArgs(argc, argv);",
        "    uint64_t cycles = (argc > 1) ? std::strtoull(argv[1], nullptr, 10) : 64;",
        "    bool do_hash = (argc > 2 && std::atoi(argv[2]) != 0);",
        f"    auto *dut = new V{top};",
        f"    dut->{clk_name} = 0;",
        "    uint64_t rng = 0x9e3779b97f4a7c15ULL;",
        "    uint32_t hlo = 0x84222325U, hhi = 0xcbf29ce4U, tcnt = 0;",
        f"    uint32_t stim_words[{max(1, len(in_map))}];",
        f"    uint32_t out_words[{max(1, len(out_map))}];",
        "    auto t0 = std::chrono::steady_clock::now();",
        "    for (uint64_t c = 0; c < cycles; c++) {",
    ]
    for wi, entry in enumerate(in_map):
        name, _limb, is_xz, width = entry[0], entry[1], entry[2], entry[3]
        mask = (1 << width) - 1 if width < 32 else 0xFFFFFFFF
        lname = name.lower()
        if is_xz:
            if stim_mode == "fourstate" and lname not in ("rst", "rst_n", "reset"):
                lines.append(
                    f"        stim_words[{wi}] = (c % 3 == 1) ? (next_rng(rng) & 0x{mask:x}U) : ((c % 3 == 2) ? (0x55555555U & 0x{mask:x}U) : 0U);"
                )
            else:
                lines.append(f"        stim_words[{wi}] = 0U;")
        elif lname in ("rst_n", "reset_n", "aresetn"):
            lines.append(f"        stim_words[{wi}] = (c < 3) ? 0U : 1U;")
        elif lname in ("rst", "reset", "initialize"):
            lines.append(f"        stim_words[{wi}] = (c < 3) ? 1U : 0U;")
        elif lname in ("start", "ap_start"):
            lines.append(f"        stim_words[{wi}] = (c == 4) ? 1U : 0U;")
        elif lname.endswith("tready"):
            lines.append(f"        stim_words[{wi}] = (c < 3) ? 0U : 1U;")
        elif lname.endswith("tvalid"):
            lines.append(f"        stim_words[{wi}] = (c < 5) ? 0U : 1U;")
        elif lname.endswith("tlast"):
            lines.append(f"        stim_words[{wi}] = (c >= 5 && ((c - 5) % 30 == 29)) ? 1U : 0U;")
        elif (lname == "n" and width <= 8) or lname == "in_param_0":
            lines.append(f"        stim_words[{wi}] = {12 & mask}U;")
        else:
            lines.append(f"        stim_words[{wi}] = (c < 3) ? 0U : (next_rng(rng) & 0x{mask:x}U);")

    for p in in_ports:
        pname, tw = p["name"], p["total_w"]
        if tw <= 32:
            lines.append(f"        dut->{pname} = stim_words[{p['val'][0][1]}];")
        elif tw <= 64:
            lines.append(
                f"        dut->{pname} = ((uint64_t)stim_words[{p['val'][1][1]}] << 32) | (uint64_t)stim_words[{p['val'][0][1]}];"
            )
        else:
            for limb, wi, _ in p["val"]:
                lines.append(f"        dut->{pname}[{limb}] = stim_words[{wi}];")

    lines.append("        dut->eval();")
    lines.append("        if (do_hash) {")
    for p in out_ports:
        pname, tw = p["name"], p["total_w"]
        if tw <= 32:
            wi, w = p["val"][0][1], p["val"][0][2]
            mask = (1 << w) - 1 if w < 32 else 0xFFFFFFFF
            lines.append(f"            out_words[{wi}] = ((uint32_t)dut->{pname}) & 0x{mask:x}U;")
        elif tw <= 64:
            w0, m0 = p["val"][0][1], (1 << p["val"][0][2]) - 1 if p["val"][0][2] < 32 else 0xFFFFFFFF
            w1, m1 = p["val"][1][1], (1 << p["val"][1][2]) - 1 if p["val"][1][2] < 32 else 0xFFFFFFFF
            lines.append(f"            out_words[{w0}] = ((uint32_t)(dut->{pname} & 0xFFFFFFFFULL)) & 0x{m0:x}U;")
            lines.append(f"            out_words[{w1}] = ((uint32_t)(dut->{pname} >> 32)) & 0x{m1:x}U;")
        else:
            for limb, wi, w in p["val"]:
                mask = (1 << w) - 1 if w < 32 else 0xFFFFFFFF
                lines.append(f"            out_words[{wi}] = ((uint32_t)dut->{pname}[{limb}]) & 0x{mask:x}U;")
        for _, xi, _ in p["xz"]:
            lines.append(f"            out_words[{xi}] = 0U;")
    for oi in range(len(out_map)):
        lines.append(f"            trace_hash_step(hlo, hhi, out_words[{oi}], tcnt++);")
    lines.append("        }")
    lines.append(f"        dut->{clk_name} = 1; dut->eval();")
    lines.append(f"        dut->{clk_name} = 0; dut->eval();")
    lines.append("    }")
    lines.append("    auto t1 = std::chrono::steady_clock::now();")
    lines.append("    double sec = std::chrono::duration<double>(t1 - t0).count();")
    lines.append("    uint64_t hash = (uint64_t)hlo | ((uint64_t)hhi << 32);")
    lines.append('    std::printf("RESULT cycles=%llu sec=%.6f khz=%.2f hash=0x%016llx\\n", (unsigned long long)cycles, sec, (cycles / sec) / 1000.0, (unsigned long long)hash);')
    lines.append("    delete dut; return 0;")
    lines.append("}")
    return "\n".join(lines) + "\n"


def run_verilator(
    verilator_bin: Optional[str],
    top: str,
    files: List[str],
    clk_name: str,
    in_map: List[Any],
    out_map: List[Any],
    stim_mode: str,
    verify_cycles: int,
    sim_cycles: int,
    threads: int,
    exp_hash: str,
    four_state: bool,
) -> Dict[str, Any]:
    if not verilator_bin or not Path(verilator_bin).exists():
        return {"ok": False, "skipped": True, "error": "verilator not found (set VERILATOR_BIN or PATH)"}
    with tempfile.TemporaryDirectory(prefix=f"svvp_ver_{top}_t{threads}_") as td:
        cpp = os.path.join(td, "sim_main.cpp")
        open(cpp, "w").write(gen_verilator_cpp(top, clk_name, in_map, out_map, stim_mode))
        obj_dir = os.path.join(td, "obj")
        cmd = [
            verilator_bin, "--cc", "--exe", "--build",
            "--Mdir", obj_dir,
            "--top-module", top,
            "-O3", "--x-assign", "0", "--x-initial", "0",
            "-Wno-WIDTHEXPAND", "-Wno-WIDTHTRUNC", "-Wno-UNUSEDSIGNAL", "-Wno-UNUSEDPARAM",
            "-Wno-SYNCASYNCNET", "-Wno-CASEINCOMPLETE", "-Wno-BLKSEQ", "-Wno-PINCONNECTEMPTY",
            "-Wno-SELRANGE",
            "-CFLAGS", "-O3 -march=native",
            "-j", "8",
            "--threads", str(threads),
            *files, cpp,
        ]
        t0 = time.perf_counter()
        res = subprocess.run(cmd, capture_output=True, text=True)
        compile_s = time.perf_counter() - t0
        if res.returncode != 0:
            return {"ok": False, "error": _sanitize_text((res.stdout + "\n" + res.stderr)[-1200:]), "compile_s": round(compile_s, 3)}

        exe = os.path.join(obj_dir, f"V{top}")
        text_bytes = 0
        try:
            sz = subprocess.check_output(["size", exe], text=True).splitlines()[1].split()
            text_bytes = int(sz[0])
        except Exception:
            pass

        vout = subprocess.check_output([exe, str(verify_cycles), "1"], text=True).strip()
        m_h = re.search(r"hash=(0x[0-9a-fA-F]+)", vout)
        got_hash = m_h.group(1).lower() if m_h else ""
        hash_match = got_hash == exp_hash
        if not four_state and not hash_match:
            return {"ok": False, "error": f"HASH MISMATCH Verilator {threads}T: got={got_hash} exp={exp_hash}", "compile_s": round(compile_s, 3)}

        subprocess.check_call([exe, str(min(1000, sim_cycles)), "1"], stdout=subprocess.DEVNULL)
        secs = []
        for _ in range(3):
            out = subprocess.check_output([exe, str(sim_cycles), "1"], text=True).strip()
            m_s = re.search(r"sec=([\d.]+)", out)
            secs.append(float(m_s.group(1)))  # type: ignore[union-attr]
        med_s = statistics.median(secs)
        khz = (sim_cycles / med_s) / 1e3
        sec_per_cyc = med_s / sim_cycles
        return {
            "ok": True,
            "threads": threads,
            "compile_s": round(compile_s, 3),
            "sim_cycles": sim_cycles,
            "med_sim_s": round(med_s, 4),
            "khz": round(khz, 2),
            "text_bytes": text_bytes,
            "verify_hash": got_hash,
            "hash_match": hash_match,
            "turnaround_s": {str(n): round(compile_s + n * sec_per_cyc, 4) for n in (1000, 10000, 100000, 1000000)},
        }


def run_verilator_spatial(
    verilator_bin: Optional[str],
    top: str,
    files: List[str],
    clk_name: str,
    in_map: List[Any],
    out_map: List[Any],
    stim_mode: str,
    verify_cycles: int,
    sim_cycles: int,
    k_list: List[int],
    exp_hash: str,
    four_state: bool,
) -> Dict[str, Any]:
    if not verilator_bin or not Path(verilator_bin).exists():
        return {"ok": False, "skipped": True, "error": "verilator not found (set VERILATOR_BIN or PATH)"}
    with tempfile.TemporaryDirectory(prefix=f"svvp_verspat_{top}_") as td:
        cpp = os.path.join(td, "sim_main.cpp")
        open(cpp, "w").write(gen_verilator_cpp(top, clk_name, in_map, out_map, stim_mode))
        obj_dir = os.path.join(td, "obj")
        cmd = [
            verilator_bin, "--cc", "--exe", "--build",
            "--Mdir", obj_dir,
            "--top-module", top,
            "-O3", "--x-assign", "0", "--x-initial", "0",
            "-Wno-WIDTHEXPAND", "-Wno-WIDTHTRUNC", "-Wno-UNUSEDSIGNAL", "-Wno-UNUSEDPARAM",
            "-Wno-SYNCASYNCNET", "-Wno-CASEINCOMPLETE", "-Wno-BLKSEQ", "-Wno-PINCONNECTEMPTY",
            "-Wno-SELRANGE",
            "-CFLAGS", "-O3 -march=native",
            "-j", "8",
            "--threads", "1",
            *files, cpp,
        ]
        t0 = time.perf_counter()
        res = subprocess.run(cmd, capture_output=True, text=True)
        compile_s = time.perf_counter() - t0
        if res.returncode != 0:
            return {"ok": False, "error": _sanitize_text((res.stdout + "\n" + res.stderr)[-1200:]), "compile_s": round(compile_s, 3)}
        exe = os.path.join(obj_dir, f"V{top}")
        vout = subprocess.check_output([exe, str(verify_cycles), "1"], text=True).strip()
        m_h = re.search(r"hash=(0x[0-9a-fA-F]+)", vout)
        got_hash = m_h.group(1).lower() if m_h else ""
        hash_match = got_hash == exp_hash
        if not four_state and not hash_match:
            return {"ok": False, "error": f"HASH MISMATCH Verilator spatial: got={got_hash} exp={exp_hash}"}
        subprocess.check_call([exe, str(min(1000, sim_cycles)), "1"], stdout=subprocess.DEVNULL)
        out_map_k = {}
        for k in k_list:
            wall_trials = []
            all_ok = True
            for _ in range(3):
                t_s = time.perf_counter()
                procs = [subprocess.Popen([exe, str(sim_cycles), "1"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) for _ in range(k)]
                for p in procs:
                    p.communicate()
                    if p.returncode != 0:
                        all_ok = False
                wall_trials.append(time.perf_counter() - t_s)
            med_wall = statistics.median(wall_trials)
            out_map_k[f"{k}x1t"] = {
                "ok": all_ok,
                "k_procs": k,
                "sim_cycles_each": sim_cycles,
                "med_wall_s": round(med_wall, 4),
                "per_inst_khz": round((sim_cycles / med_wall) / 1e3, 2),
                "agg_khz": round((k * sim_cycles / med_wall) / 1e3, 2),
                "verify_hash": got_hash,
                "hash_match": hash_match,
            }
        return {"ok": True, "compile_s": round(compile_s, 3), "spatial": out_map_k}


def gen_sv_tb(top: str, clk_name: str, in_map: List[Any], out_map: List[Any], stim_mode: str, cycles: int, four_state: bool) -> str:
    in_ports = group_ports(in_map)
    out_ports = group_ports(out_map)
    lines = ["`timescale 1ns/1ps", "module open_bench_tb;", f"  reg {clk_name} = 1'b0;"]
    for p in in_ports:
        lines.append(f"  reg [{p['total_w']-1}:0] in_{p['name']} = 0;")
    for p in out_ports:
        lines.append(f"  wire [{p['total_w']-1}:0] out_{p['name']};")
    conns = [f"    .{clk_name}({clk_name})"]
    for p in in_ports:
        conns.append(f"    .{p['name']}(in_{p['name']})")
    for p in out_ports:
        conns.append(f"    .{p['name']}(out_{p['name']})")
    lines.extend([
        f"  {top} dut (",
        ",\n".join(conns),
        "  );",
        "  reg [63:0] rng;",
        "  reg [31:0] hlo, hhi, tcnt, nhlo, nhhi;",
        "  integer c, bi;",
        f"  reg [31:0] sw [0:{max(0, len(in_map)-1)}];",
        f"  reg [31:0] ow [0:{max(0, len(out_map)-1)}];",
        "  function [31:0] next_rng;",
        "    input dummy;",
        "    begin",
        "      rng = rng ^ (rng << 13);",
        "      rng = rng ^ (rng >> 7);",
        "      rng = rng ^ (rng << 17);",
        "      next_rng = rng[31:0];",
        "    end",
        "  endfunction",
        "  task hash_w;",
        "    input [31:0] w;",
        "    begin",
        "      nhlo = {hlo[24:0], hlo[31:25]} + (hhi ^ w ^ tcnt);",
        "      nhhi = {hhi[18:0], hhi[31:19]} + (hlo ^ {w[14:0], w[31:15]});",
        "      hlo = nhlo; hhi = nhhi; tcnt = tcnt + 32'd1;",
        "    end",
        "  endtask",
        "  initial begin",
        "    rng = 64'h9e3779b97f4a7c15;",
        "    hlo = 32'h84222325; hhi = 32'hcbf29ce4; tcnt = 32'd0;",
        f"    for (c = 0; c < {cycles}; c = c + 1) begin",
    ])
    for wi, entry in enumerate(in_map):
        name, _limb, is_xz, width = entry[0], entry[1], entry[2], entry[3]
        mask = (1 << width) - 1 if width < 32 else 0xFFFFFFFF
        lname = name.lower()
        if is_xz:
            if stim_mode == "fourstate" and lname not in ("rst", "rst_n", "reset"):
                lines.append(
                    f"      sw[{wi}] = (c % 3 == 1) ? (next_rng(1'b0) & 32'h{mask:x}) : ((c % 3 == 2) ? (32'h55555555 & 32'h{mask:x}) : 32'd0);"
                )
            else:
                lines.append(f"      sw[{wi}] = 32'd0;")
        elif lname in ("rst_n", "reset_n", "aresetn"):
            lines.append(f"      sw[{wi}] = (c < 3) ? 32'd0 : 32'd1;")
        elif lname in ("rst", "reset", "initialize"):
            lines.append(f"      sw[{wi}] = (c < 3) ? 32'd1 : 32'd0;")
        elif lname in ("start", "ap_start"):
            lines.append(f"      sw[{wi}] = (c == 4) ? 32'd1 : 32'd0;")
        elif lname.endswith("tready"):
            lines.append(f"      sw[{wi}] = (c < 3) ? 32'd0 : 32'd1;")
        elif lname.endswith("tvalid"):
            lines.append(f"      sw[{wi}] = (c < 5) ? 32'd0 : 32'd1;")
        elif lname.endswith("tlast"):
            lines.append(f"      sw[{wi}] = (c >= 5 && ((c - 5) % 30 == 29)) ? 32'd1 : 32'd0;")
        elif (lname == "n" and width <= 8) or lname == "in_param_0":
            lines.append(f"      sw[{wi}] = 32'd{12 & mask};")
        else:
            lines.append(f"      sw[{wi}] = (c < 3) ? 32'd0 : (next_rng(1'b0) & 32'h{mask:x});")

    for p in in_ports:
        pname = p["name"]
        if not four_state or not p["xz"]:
            parts = [f"sw[{wi}][{w-1}:0]" for _limb, wi, w in reversed(p["val"])]
            lines.append(f"      in_{pname} = {{{', '.join(parts)}}};")
        else:
            for (limb, vi, w), (_, xi, _) in zip(p["val"], p["xz"]):
                for b in range(w):
                    bit_pos = limb * 32 + b
                    lines.append(f"      in_{pname}[{bit_pos}] = sw[{xi}][{b}] ? (sw[{vi}][{b}] ? 1'bz : 1'bx) : sw[{vi}][{b}];")

    lines.append("      #1;")
    for p in out_ports:
        pname = p["name"]
        if not four_state or not p["xz"]:
            for limb, vi, w in p["val"]:
                lo = limb * 32
                lines.append(f"      ow[{vi}] = 32'd0; ow[{vi}][{w-1}:0] = out_{pname}[{lo+w-1}:{lo}];")
                lines.append(f"      if (^ow[{vi}] === 1'bx) begin for (bi = 0; bi < {w}; bi = bi + 1) ow[{vi}][bi] = (ow[{vi}][bi] === 1'b1); end")
        else:
            for (limb, vi, w), (_, xi, _) in zip(p["val"], p["xz"]):
                lines.append(f"      ow[{vi}] = 32'd0; ow[{xi}] = 32'd0;")
                for b in range(w):
                    bp = limb * 32 + b
                    lines.append(f"      ow[{vi}][{b}] = (out_{pname}[{bp}] === 1'b1) || (out_{pname}[{bp}] === 1'bz);")
                    lines.append(f"      ow[{xi}][{b}] = (out_{pname}[{bp}] === 1'bx) || (out_{pname}[{bp}] === 1'bz);")

    for oi in range(len(out_map)):
        lines.append(f"      hash_w(ow[{oi}]);")
    lines.extend([
        f"      #4 {clk_name} = 1'b1; #5 {clk_name} = 1'b0;",
        "    end",
        '    $display("HASH=0x%08x%08x", hhi, hlo);',
        "    $finish;",
        "  end",
        "endmodule",
    ])
    return "\n".join(lines) + "\n"


def run_iverilog_bench(
    iverilog_bin: Optional[str],
    vvp_bin: Optional[str],
    top: str,
    files: List[str],
    clk_name: str,
    in_map: List[Any],
    out_map: List[Any],
    stim_mode: str,
    verify_cycles: int,
    sim_cycles: int,
    exp_hash: str,
    four_state: bool,
) -> Dict[str, Any]:
    if not iverilog_bin or not vvp_bin:
        return {"ok": False, "skipped": True, "error": "iverilog/vvp not found (set IVERILOG_BIN / PATH)"}
    with tempfile.TemporaryDirectory(prefix=f"svvp_iv_{top}_") as td:
        vtb = os.path.join(td, "tb_v.v")
        vvp_v = os.path.join(td, "v.vvp")
        open(vtb, "w").write(gen_sv_tb(top, clk_name, in_map, out_map, stim_mode, verify_cycles, four_state))
        subprocess.check_call([iverilog_bin, "-g2012", "-s", "open_bench_tb", "-o", vvp_v, *files, vtb])
        vout = subprocess.check_output([vvp_bin, vvp_v], text=True)
        m = re.search(r"HASH=(0x[0-9a-fA-F]+)", vout)
        got_hash = m.group(1).lower() if m else ""
        if got_hash != exp_hash:
            return {"ok": False, "error": f"IV HASH MISMATCH: got={got_hash} exp={exp_hash}"}

        btb = os.path.join(td, "tb_b.v")
        vvp_b = os.path.join(td, "b.vvp")
        open(btb, "w").write(gen_sv_tb(top, clk_name, in_map, out_map, stim_mode, sim_cycles, four_state))
        t0 = time.perf_counter()
        subprocess.check_call([iverilog_bin, "-g2012", "-s", "open_bench_tb", "-o", vvp_b, *files, btb])
        compile_s = time.perf_counter() - t0
        t1 = time.perf_counter()
        subprocess.check_call([vvp_bin, vvp_b], stdout=subprocess.DEVNULL)
        sim_s = time.perf_counter() - t1
        khz = (sim_cycles / sim_s) / 1e3
        sec_per_cyc = sim_s / sim_cycles
        return {
            "ok": True,
            "compile_s": round(compile_s, 3),
            "sim_cycles": sim_cycles,
            "sim_s": round(sim_s, 6),
            "khz": round(khz, 6),
            "verify_hash": got_hash,
            "hash_match": True,
            "turnaround_s": {str(n): round(compile_s + n * sec_per_cyc, 4) for n in (1000, 10000, 100000, 1000000)},
        }


def run_xsim_bench(
    vivado_bin: Optional[str],
    top: str,
    files: List[str],
    clk_name: str,
    in_map: List[Any],
    out_map: List[Any],
    stim_mode: str,
    verify_cycles: int,
    sim_cycles: int,
    exp_hash: str,
    four_state: bool,
) -> Dict[str, Any]:
    xvlog = resolve_vivado_tool("xvlog", vivado_bin)
    xelab = resolve_vivado_tool("xelab", vivado_bin)
    xsim = resolve_vivado_tool("xsim", vivado_bin)
    if not xvlog or not xelab or not xsim:
        return {"ok": False, "skipped": True, "error": "Vivado xsim not found (set VIVADO_BIN or PATH)"}
    with tempfile.TemporaryDirectory(prefix=f"svvp_xsim_{top}_") as td:
        vtb = os.path.join(td, "tb_v.v")
        open(vtb, "w").write(gen_sv_tb(top, clk_name, in_map, out_map, stim_mode, verify_cycles, four_state))
        r1 = subprocess.run([xvlog, "--sv", *files, vtb], cwd=td, capture_output=True, text=True)
        if r1.returncode != 0:
            return {"ok": False, "error": _sanitize_text(f"xvlog failed: {(r1.stdout + r1.stderr)[-600:]}")}
        r2 = subprocess.run([xelab, "-debug", "off", "-mt", "4", "open_bench_tb", "-s", "v_sim"], cwd=td, capture_output=True, text=True)
        if r2.returncode != 0:
            return {"ok": False, "error": _sanitize_text(f"xelab failed: {(r2.stdout + r2.stderr)[-600:]}")}
        r3 = subprocess.run([xsim, "v_sim", "-runall"], cwd=td, capture_output=True, text=True)
        m = re.search(r"HASH=(0x[0-9a-fA-F]+)", r3.stdout)
        got_hash = m.group(1).lower() if m else ""
        if got_hash != exp_hash:
            return {"ok": False, "error": f"XSIM HASH MISMATCH: got={got_hash} exp={exp_hash}"}

        td2 = os.path.join(td, "bench")
        os.makedirs(td2)
        btb = os.path.join(td2, "tb_b.v")
        open(btb, "w").write(gen_sv_tb(top, clk_name, in_map, out_map, stim_mode, sim_cycles, four_state))
        t0 = time.perf_counter()
        subprocess.check_call([xvlog, "--sv", *files, btb], cwd=td2, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.check_call([xelab, "-debug", "off", "-mt", "4", "open_bench_tb", "-s", "b_sim"], cwd=td2, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        compile_s = time.perf_counter() - t0
        t1 = time.perf_counter()
        subprocess.check_call([xsim, "b_sim", "-runall"], cwd=td2, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        sim_s = time.perf_counter() - t1
        khz = (sim_cycles / sim_s) / 1e3
        sec_per_cyc = sim_s / sim_cycles
        return {
            "ok": True,
            "compile_s": round(compile_s, 3),
            "sim_cycles": sim_cycles,
            "sim_s": round(sim_s, 6),
            "khz": round(khz, 6),
            "verify_hash": got_hash,
            "hash_match": True,
            "turnaround_s": {str(n): round(compile_s + n * sec_per_cyc, 4) for n in (1000, 10000, 100000, 1000000)},
        }


def _target_cfg_map(args: argparse.Namespace) -> Dict[str, Dict[str, Any]]:
    return {
        "rfsoc4x2": {
            "lanes": args.rfsoc_lanes,
            "imem_depth": args.rfsoc_imem,
            "hop_lat": args.rfsoc_hop,
            "cmd_channels": 4,
            "bidir_x": True,
            "bidir_y": True,
            "f_clk_mhz": args.rfsoc_mhz,
            "dma_bw_gbps": 6.4,
            "drain_cc": 28,
            "extra_flags": args.rfsoc_extra,
        },
        "pynq_z2": {
            "lanes": args.z2_lanes,
            "imem_depth": args.z2_imem,
            "hop_lat": args.z2_hop,
            "cmd_channels": 4,
            "bidir_x": False,
            "bidir_y": True,
            "f_clk_mhz": args.z2_mhz,
            "dma_bw_gbps": 1.2,
            "drain_cc": 20,
            "extra_flags": args.z2_extra,
        },
    }


def export_fixtures_mode(args: argparse.Namespace, svvp_bin: str) -> int:
    export_root = Path(args.export_fixtures).resolve()
    export_root.mkdir(parents=True, exist_ok=True)
    cfg_map = _target_cfg_map(args)
    targets = args.export_targets or ["rfsoc4x2", "pynq_z2"]
    selected_duts = [d for d in DUTS if (not args.only or d[0] in args.only)]
    if not selected_duts:
        raise SystemExit(f"ERROR: --only {args.only} matched 0 benchmark DUTs")

    tasks = []
    for tname in targets:
        if tname not in cfg_map:
            raise SystemExit(f"Unknown export target {tname!r} (expected rfsoc4x2 or pynq_z2)")
        for dut in selected_duts:
            tasks.append((tname, dut))

    def _compile_one(tname: str, dut: Any) -> Tuple[str, str, Dict[str, Any]]:
        name, top, files, four_state, stim_mode, v_cyc, *_ = dut
        cyc = args.silicon_cycles if args.silicon_cycles is not None else v_cyc
        fx_dir = export_root / tname / name
        res = run_svvp_target(
            svvp_bin,
            top,
            files,
            four_state,
            stim_mode,
            cyc,
            cfg_map[tname],
            str(fx_dir),
            golden_verify=not args.no_golden_verify,
        )
        res.pop("io_in_map", None)
        res.pop("io_out_map", None)
        res["fixture_dir"] = os.path.relpath(fx_dir, export_root)
        res["name"] = name
        res["target"] = tname
        return tname, name, res

    by_target: Dict[str, Dict[str, Dict[str, Any]]] = {t: {} for t in targets}
    max_workers = max(1, min(args.jobs, len(tasks)))
    with ThreadPoolExecutor(max_workers=max_workers) as pool:
        futs = [pool.submit(_compile_one, tname, dut) for tname, dut in tasks]
        for fut in as_completed(futs):
            tname, name, res = fut.result()
            by_target[tname][name] = res
            if res["ok"]:
                print(
                    f"[EXPORT] {tname:8s} | {name:22s} | PASS | mode={res['mode']:8s} | "
                    f"pl={res['prog_len']:4d} | cyc={res['total_cycles']:4d} | "
                    f"cc={res['compile_wall_s']:5.2f}s | hash={res['verify_hash']}",
                    flush=True,
                )
            else:
                print(
                    f"[EXPORT] {tname:8s} | {name:22s} | FAIL | {res.get('error', '')[:140]}",
                    flush=True,
                )

    manifest: Dict[str, Any] = {
        "schema": "svvp-open-fixtures/1",
        "export_root": export_root.name,
        "targets": {},
    }
    all_targets_ok = True
    for tname in targets:
        ordered = [by_target[tname][d[0]] for d in selected_duts if d[0] in by_target[tname]]
        n_ok = sum(1 for r in ordered if r["ok"])
        manifest["targets"][tname] = {
            "config": cfg_map[tname],
            "passed": n_ok,
            "total": len(ordered),
            "fixtures": ordered,
        }
        print(f"[EXPORT SUMMARY] {tname}: {n_ok}/{len(ordered)} fixtures ready in {export_root / tname}", flush=True)
        for r in ordered:
            if not r["ok"]:
                err_txt = str(r.get("error", "")).lower()
                is_expected_z2_cap = (
                    tname == "pynq_z2"
                    and r.get("name") in ("open_soc_2x", "open_aes128_4x")
                    and any(k in err_txt for k in ("shmem", "spill", "capacity", "exceed"))
                )
                if not is_expected_z2_cap:
                    all_targets_ok = False

    mf_path = export_root / "fixtures_manifest.json"
    mf_path.write_text(json.dumps(manifest, indent=2) + "\n")
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(manifest, indent=2) + "\n")
    return 0 if all_targets_ok else 1


def run_silicon_mode(args: argparse.Namespace, svvp_bin: str) -> int:
    """Compile/load SVVP fixtures, execute on live silicon (HTTP daemon or local board), and verify bit-exact parity."""
    import svvp_client  # noqa: E402
    from pynq_svvp_driver import SvvpBoardDriver  # noqa: E402

    baseline = json.load(open(args.baseline_json)) if args.baseline_json and os.path.exists(args.baseline_json) else {}
    base_map = {r["name"]: r for r in baseline.get("results", [])}
    selected_duts = [d for d in DUTS if (not args.only or d[0] in args.only)]
    if not selected_duts:
        raise SystemExit(f"ERROR: --only {args.only} matched 0 benchmark DUTs")
    if args.repeats < 1:
        raise SystemExit(f"ERROR: --repeats must be >= 1, got {args.repeats}")

    use_local_board = args.bitstream is not None
    drv: Optional[SvvpBoardDriver] = None
    cli = svvp_client.SvvpClient(timeout_s=180.0)
    svvp_url = args.svvp_url or os.environ.get("SVVP_URL") or os.environ.get("SVVP_SERVER") or "http://127.0.0.1:8787"

    if use_local_board:
        drv = SvvpBoardDriver(
            Path(args.bitstream),
            hwh=Path(args.hwh) if args.hwh else None,
            defer_start=args.fresh_overlay,
            mock=args.allow_mock and not Path(args.bitstream).is_file(),
        )
        caps = drv.capabilities
    else:
        caps = cli.capabilities(svvp_url)
        if bool(caps.get("mock", False)) and not args.allow_mock:
            raise SystemExit(f"ERROR: {svvp_url} is running --mock; pass --allow-mock for dry-run only")

    bd = caps.get("hardware_descriptor") or {}
    board_cfg = {
        "lanes": int(bd.get("num_lanes", caps["num_lanes"])),
        "imem_depth": int(bd.get("imem_depth", caps["imem_depth"])),
        "hop_lat": int(bd.get("hop_latency", bd.get("hop_lat", caps.get("hop_lat", 4)))),
        "cmd_channels": int(bd.get("cmd_channels", caps.get("num_cmd_channels", caps.get("num_cmd_dmas", 4)))),
        "bidir_x": bool(bd.get("bidir_x", caps.get("bidir_x", False))),
        "bidir_y": bool(bd.get("bidir_y", caps.get("bidir_y", False))),
        "f_clk_mhz": float(caps.get("clock_mhz", caps.get("fclk_mhz", 100.0))),
        "dma_bw_gbps": 6.4 if int(caps["num_lanes"]) >= 32 else 1.2,
        "drain_cc": 28 if int(caps["num_lanes"]) >= 32 else 20,
        "extra_flags": [],
    }
    target_label = args.silicon_target or ("rfsoc4x2" if board_cfg["lanes"] >= 32 else "pynq_z2")
    print(
        f"[SILICON] target={target_label} board={caps['board']} grid={caps['grid_x']}x{caps['grid_y']} "
        f"clk={board_cfg['f_clk_mhz']:.3f} MHz imem={board_cfg['imem_depth']} hop={board_cfg['hop_lat']} "
        f"ch={board_cfg['cmd_channels']} repeats={args.repeats}",
        flush=True,
    )

    results: List[Dict[str, Any]] = []
    all_ok = True
    tmp_ctx = tempfile.TemporaryDirectory(prefix="svvp_silicon_bench_") if not args.fixtures_dir else None
    try:
        fx_base = Path(args.fixtures_dir) if args.fixtures_dir else Path(tmp_ctx.name)  # type: ignore[union-attr]
        for name, top, files, four_state, stim_mode, v_cyc, *_ in selected_duts:
            cyc = args.silicon_cycles if args.silicon_cycles is not None else v_cyc
            fx_dir = fx_base / target_label / name
            reuse_ok = False
            if (fx_dir / "program.json").is_file():
                meta = json.loads((fx_dir / "program.json").read_text())
                hd = meta.get("hardware_descriptor") or {}
                reuse_ok = (
                    int(meta.get("total_cycles", -1)) == int(cyc)
                    and int(meta.get("num_lanes", hd.get("num_lanes", -1))) == int(board_cfg["lanes"])
                    and int(hd.get("imem_depth", board_cfg["imem_depth"])) == int(board_cfg["imem_depth"])
                    and int(meta.get("num_cmd_channels", hd.get("cmd_channels", -1))) == int(board_cfg["cmd_channels"])
                )
            if not reuse_ok:
                comp = run_svvp_target(
                    svvp_bin,
                    top,
                    files,
                    four_state,
                    stim_mode,
                    cyc,
                    board_cfg,
                    str(fx_dir),
                    golden_verify=not args.no_golden_verify,
                )
            else:
                comp = {
                    "ok": True,
                    "mode": meta.get("mode", "resident"),
                    "prog_len": int(meta["prog_len"]),
                    "total_cycles": int(meta["total_cycles"]),
                    "verify_hash": str(meta.get("expected_hash", "")).lower(),
                    "compile_wall_s": 0.0,
                }
            if not comp["ok"]:
                print(f"[SILICON] {name:22s} | COMPILE_SKIP/FAIL: {comp.get('error', '')[:120]}", flush=True)
                results.append({"name": name, "top": top, "ok": False, "compile": comp})
                all_ok = False
                continue

            if use_local_board:
                assert drv is not None
                runs = [
                    drv.run_program_dir(fx_dir, verify=True, fresh_overlay=args.fresh_overlay)
                    for _ in range(args.repeats)
                ]
                verified = all(bool(r["verified"]) for r in runs)
                total_mism = sum(int(r["mismatches"]) for r in runs)
                total_traps = sum(int(r["trap"]) for r in runs)
            else:
                res = svvp_client.run_program_dir(
                    fx_dir,
                    servers=[svvp_url],
                    repeat=args.repeats,
                    verify=True,
                    fresh_overlay=args.fresh_overlay,
                    require_real_hw=not args.allow_mock,
                    client=cli,
                )
                runs = res["runs"]
                verified = bool(res["verified"])
                total_mism = int(res["total_mismatches"])
                total_traps = int(res["total_traps"])

            clocks = [int(r["hw_clocks"]) for r in runs if r.get("hw_clocks") is not None]
            wall_ms_list = [float(r["run_ms"]) for r in runs]
            hw_khz_list = [float(r["hw_eff_khz"]) for r in runs if r.get("hw_eff_khz") is not None]
            wall_khz_list = [float(r["eff_khz"]) for r in runs]
            hw_captured = all(bool(r.get("hw_clock_captured", False)) for r in runs)
            is_mock = bool(runs[-1].get("mock", False))

            med_hw_cc = int(statistics.median(clocks)) if clocks else None
            med_wall_ms = round(statistics.median(wall_ms_list), 4)
            med_hw_khz = round(statistics.median(hw_khz_list), 3) if hw_khz_list else None
            med_wall_khz = round(statistics.median(wall_khz_list), 3)
            eff_khz = med_hw_khz if (hw_captured and med_hw_khz is not None) else med_wall_khz
            clock_gate_ok = True if (is_mock or not caps.get("has_run_clock")) else hw_captured
            dut_ok = (verified or (is_mock and args.allow_mock)) and clock_gate_ok and total_mism == 0 and total_traps == 0
            all_ok = all_ok and dut_ok

            rec: Dict[str, Any] = {
                "name": name,
                "top": top,
                "four_state": four_state,
                "ok": dut_ok,
                "verified": verified,
                "mode": runs[-1].get("mode", comp["mode"]),
                "prog_len": comp["prog_len"],
                "total_cycles": int(runs[-1]["total_cycles"]),
                "compile_wall_s": comp.get("compile_wall_s", 0.0),
                "cold_load_ms": runs[0].get("load_ms", 0.0),
                "warm_load_ms": runs[-1].get("load_ms", 0.0),
                "wall_run_ms": med_wall_ms,
                "hw_clocks_min": min(clocks) if clocks else None,
                "hw_clocks_med": med_hw_cc,
                "hw_clocks_max": max(clocks) if clocks else None,
                "hw_clock_captured": hw_captured,
                "clock_mhz": board_cfg["f_clk_mhz"],
                "hw_eff_khz": med_hw_khz,
                "wall_eff_khz": med_wall_khz,
                "hash": runs[-1]["hash"],
                "expected_hash": comp["verify_hash"],
                "mismatches": total_mism,
                "traps": total_traps,
                "mock": is_mock,
            }

            if name in base_map:
                b = base_map[name]
                speedups: Dict[str, float] = {}
                for key, label in (
                    ("verilator_1t", "vs_verilator_1t"),
                    ("verilator_16t", "vs_verilator_16t"),
                    ("xsim", "vs_xsim"),
                    ("iverilog", "vs_iverilog"),
                ):
                    bk = b.get(key, {})
                    if bk.get("ok"):
                        if bk.get("sim_cycles") and bk.get("sim_s", 0) > 0:
                            denom_khz = (float(bk["sim_cycles"]) / float(bk["sim_s"])) / 1e3
                        else:
                            denom_khz = float(bk.get("khz", 0))
                        if denom_khz > 0:
                            speedups[label] = round(eff_khz / denom_khz, 3)
                rec["speedups"] = speedups

            results.append(rec)
            print(
                f"[SILICON] {name:22s} | {'PASS' if dut_ok else 'FAIL'} | pl={rec['prog_len']:4d} | "
                f"cyc={rec['total_cycles']:4d} | hw_cc={str(med_hw_cc):>8s} | "
                f"hw_khz={str(med_hw_khz):>9s} | wall_khz={med_wall_khz:9.2f} | "
                f"hash={rec['hash']} | mism={total_mism} trap={total_traps}",
                flush=True,
            )
    finally:
        if drv is not None:
            drv.close()
        if tmp_ctx is not None:
            tmp_ctx.cleanup()

    payload = {
        "mode": "silicon",
        "target": target_label,
        "capabilities": caps,
        "repeats": args.repeats,
        "fresh_overlay": args.fresh_overlay,
        "all_passed": all_ok,
        "results": results,
    }
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(payload, indent=2) + "\n")
        print(f"\nSaved {len(results)} silicon benchmark results to {args.out}", flush=True)
    return 0 if all_ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default=None, help="Output JSON path (required unless --export-fixtures is used)")
    ap.add_argument("--tag", default="svvp", help="SVVP architecture tag (default: svvp)")
    ap.add_argument("--rfsoc-mhz", type=float, default=250.0)
    ap.add_argument("--rfsoc-imem", type=int, default=4096)
    ap.add_argument("--rfsoc-hop", type=int, default=5)
    ap.add_argument("--rfsoc-lanes", type=int, default=64)
    ap.add_argument("--rfsoc-extra", nargs="*", default=[])
    ap.add_argument("--z2-mhz", type=float, default=125.0)
    ap.add_argument("--z2-imem", type=int, default=4096)
    ap.add_argument("--z2-hop", type=int, default=4)
    ap.add_argument("--z2-lanes", type=int, default=8)
    ap.add_argument("--z2-extra", nargs="*", default=[])
    ap.add_argument("--skip-xsim", action="store_true")
    ap.add_argument("--svvp-only", action="store_true")
    ap.add_argument("--verilator-threads", nargs="*", type=int, default=[1, 4, 8, 16, 32])
    ap.add_argument("--verilator-spatial", nargs="*", type=int, default=[4, 8, 16])
    ap.add_argument("--add-verilator-only", action="store_true")
    ap.add_argument("--baseline-json", default=None, help="Reuse Verilator/Xsim/Icarus numbers from baseline JSON")
    ap.add_argument("--svvp-bin", default=None, help="Path to svvp-cc (or set SVVP_CC_BIN / CARGO_TARGET_DIR)")
    ap.add_argument("--verilator-bin", default=None, help="Path to verilator (or set VERILATOR_BIN / PATH)")
    ap.add_argument("--vivado-bin", default=None, help="Directory containing xvlog/xelab/xsim (or set VIVADO_BIN / PATH)")
    ap.add_argument("--iverilog-bin", default=None, help="Path to iverilog (or set IVERILOG_BIN / PATH)")
    ap.add_argument("--vvp-bin", default=None, help="Path to vvp (or set VVP_BIN / PATH)")
    ap.add_argument("--only", nargs="*", default=None, help="Subset of DUT names")
    ap.add_argument("--jobs", type=int, default=min(os.cpu_count() or 4, 8), help="Parallel compile workers for --export-fixtures")
    # Fixture export & live silicon modes
    ap.add_argument("--export-fixtures", default=None, help="Compile & export SVVP fixtures for all DUTs into <dir>")
    ap.add_argument("--export-targets", nargs="*", default=None, help="Targets for --export-fixtures (default: rfsoc4x2 pynq_z2)")
    ap.add_argument("--no-golden-verify", action="store_true", help="Skip golden iverilog/vvp verification during compile/export")
    ap.add_argument("--silicon", action="store_true", help="Execute open-source DUTs on live SVVP silicon")
    ap.add_argument("--silicon-target", default=None, help="Target name override for --silicon (rfsoc4x2 or pynq_z2)")
    ap.add_argument("--silicon-cycles", type=int, default=None, help="Override cycle count for --export-fixtures / --silicon")
    ap.add_argument("--fixtures-dir", default=None, help="Reuse pre-exported fixtures directory in --silicon mode")
    ap.add_argument("--svvp-url", default=None, help="Live svvpd HTTP URL (default: $SVVP_URL / $SVVP_SERVER / http://127.0.0.1:8787)")
    ap.add_argument("--board-host", default=os.environ.get("SVVP_BOARD_HOST"), help="Optional board SSH host metadata")
    ap.add_argument("--bitstream", default=None, help="Run --silicon directly on local PYNQ board without svvpd")
    ap.add_argument("--hwh", default=None, help="Optional .hwh path for local --bitstream mode")
    ap.add_argument("--repeats", type=int, default=3, help="Measured repeats per DUT in --silicon mode")
    ap.add_argument("--fresh-overlay", action="store_true", help="Reload overlay per repeat for cold run_gate timing")
    ap.add_argument("--allow-mock", action="store_true", help="Permit --mock svvpd in --silicon dry-run tests")
    args = ap.parse_args()

    svvp_bin = resolve_svvp_cc(args.svvp_bin)
    verilator_bin = resolve_binary(args.verilator_bin, "VERILATOR_BIN", "verilator")
    iverilog_bin = resolve_binary(args.iverilog_bin, "IVERILOG_BIN", "iverilog")
    vvp_bin = resolve_binary(args.vvp_bin, "VVP_BIN", "vvp")

    if args.export_fixtures:
        return export_fixtures_mode(args, svvp_bin)

    if args.silicon:
        return run_silicon_mode(args, svvp_bin)

    if not args.out:
        ap.error("--out is required unless --export-fixtures or --silicon is used")

    baseline = json.load(open(args.baseline_json)) if args.baseline_json and os.path.exists(args.baseline_json) else {}
    base_map = {r["name"]: r for r in baseline.get("results", [])}

    if args.add_verilator_only:
        assert base_map, "--add-verilator-only requires --baseline-json"
        results = []
        for name, top, files, four_state, stim_mode, v_cyc, ver_cyc, _xsim_cyc, _vvp_cyc in DUTS:
            if name not in base_map:
                continue
            rec = dict(base_map[name])
            if args.only and name not in args.only:
                results.append(rec)
                continue
            print(f"\n==================== [VER-MT] {name} (4state={four_state}) ====================", flush=True)
            with tempfile.TemporaryDirectory(prefix=f"svvp_vermt_{name}_") as td:
                cmd = [svvp_bin, "compile", *files, "--top", top, "-p", "64", "--imem-depth", "8192", "--hop-lat", "5", "--cmd-channels", "4", "--out-dir", td]
                if four_state:
                    cmd.append("--four-state")
                subprocess.check_call(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                manifest = json.load(open(os.path.join(td, "program.json")))
                in_map, out_map, clk_name = manifest["io_in_map"], manifest["io_out_map"], manifest.get("clk_name", "clk")
            exp_hash = rec["svvp_rfsoc"]["verify_hash"]
            for th in args.verilator_threads:
                key = f"verilator_{th}t"
                if key in rec and rec[key].get("ok"):
                    continue
                rec[key] = run_verilator(verilator_bin, top, files, clk_name, in_map, out_map, stim_mode, v_cyc, ver_cyc, th, exp_hash, four_state)
            if args.verilator_spatial and not four_state:
                rec["verilator_spatial"] = run_verilator_spatial(verilator_bin, top, files, clk_name, in_map, out_map, stim_mode, v_cyc, ver_cyc, args.verilator_spatial, exp_hash, four_state)
            results.append(rec)
        payload = dict(baseline)
        payload["results"] = results
        with open(args.out, "w") as f:
            json.dump(payload, f, indent=2)
        return 0

    cfg_map = _target_cfg_map(args)
    rfsoc_cfg = cfg_map["rfsoc4x2"]
    z2_cfg = cfg_map["pynq_z2"]
    results = []
    for name, top, files, four_state, stim_mode, v_cyc, ver_cyc, xsim_cyc, vvp_cyc in DUTS:
        if args.only and name not in args.only:
            continue
        print(f"\n==================== [{args.tag}] {name} (4state={four_state}) ====================", flush=True)
        src_hashes = {os.path.basename(f): sha256_file(f) for f in files}
        with tempfile.TemporaryDirectory(prefix=f"svvp_open_{name}_") as td:
            rf = run_svvp_target(svvp_bin, top, files, four_state, stim_mode, v_cyc, rfsoc_cfg, os.path.join(td, "rfsoc"), golden_verify=not args.no_golden_verify)
            z2 = run_svvp_target(svvp_bin, top, files, four_state, stim_mode, v_cyc, z2_cfg, os.path.join(td, "z2"), golden_verify=not args.no_golden_verify)
            assert rf["ok"], f"RFSoC failed on {name}: {rf.get('error')}"
            exp_hash = rf["verify_hash"]
            if z2["ok"]:
                assert rf["verify_hash"] == z2["verify_hash"], f"RFSoC vs Z2 hash mismatch on {name}!"
                print(f"  SVVP RFSoC ({rfsoc_cfg['lanes']}c @ {rfsoc_cfg['f_clk_mhz']}MHz): ops={rf['ops32_opt']} pl={rf['prog_len']} ({rf['mode']}) khz={rf['khz_model']} cc={rf['compile_wall_s']}s hash={exp_hash}", flush=True)
                print(f"  SVVP Z2    ({z2_cfg['lanes']}c @ {z2_cfg['f_clk_mhz']}MHz): pl={z2['prog_len']} ({z2['mode']}) khz={z2['khz_model']} cc={z2['compile_wall_s']}s", flush=True)
            else:
                err_txt = str(z2.get("error", ""))
                z2_tag = "CAPACITY_EXCEEDED" if any(k in err_txt.lower() for k in ("shmem", "spill", "capacity", "exceed")) else "COMPILE_FAIL"
                print(f"  SVVP RFSoC ({rfsoc_cfg['lanes']}c @ {rfsoc_cfg['f_clk_mhz']}MHz): ops={rf['ops32_opt']} pl={rf['prog_len']} ({rf['mode']}) khz={rf['khz_model']} cc={rf['compile_wall_s']}s hash={exp_hash}", flush=True)
                print(f"  SVVP Z2    ({z2_cfg['lanes']}c @ {z2_cfg['f_clk_mhz']}MHz): {z2_tag} ({err_txt[:120]})", flush=True)

            rec: Dict[str, Any] = {
                "name": name,
                "top": top,
                "four_state": four_state,
                "verify_cycles": v_cyc,
                "source_sha256": src_hashes,
                "svvp_rfsoc": {k: v for k, v in rf.items() if k not in ("io_in_map", "io_out_map")},
                "svvp_z2": {k: v for k, v in z2.items() if k not in ("io_in_map", "io_out_map")},
            }
            if args.svvp_only and name in base_map:
                for k in ("verilator_1t", "verilator_4t", "verilator_8t", "verilator_16t", "verilator_32t", "verilator_spatial", "xsim", "iverilog"):
                    if k in base_map[name]:
                        rec[k] = base_map[name][k]
                        if k in ("iverilog", "xsim") and rec[k].get("ok"):
                            assert rec[k]["verify_hash"] == exp_hash, f"{name}: SVVP hash {exp_hash} != {k} baseline {rec[k]['verify_hash']}"
            elif not args.svvp_only:
                in_map, out_map, clk_name = rf["io_in_map"], rf["io_out_map"], rf["clk_name"]
                for th in args.verilator_threads:
                    rec[f"verilator_{th}t"] = run_verilator(verilator_bin, top, files, clk_name, in_map, out_map, stim_mode, v_cyc, ver_cyc, th, exp_hash, four_state)
                if args.verilator_spatial and not four_state:
                    rec["verilator_spatial"] = run_verilator_spatial(verilator_bin, top, files, clk_name, in_map, out_map, stim_mode, v_cyc, ver_cyc, args.verilator_spatial, exp_hash, four_state)
                rec["iverilog"] = run_iverilog_bench(iverilog_bin, vvp_bin, top, files, clk_name, in_map, out_map, stim_mode, v_cyc, vvp_cyc, exp_hash, four_state)
                if not args.skip_xsim:
                    rec["xsim"] = run_xsim_bench(args.vivado_bin, top, files, clk_name, in_map, out_map, stim_mode, v_cyc, xsim_cyc, exp_hash, four_state)
            results.append(rec)

    payload = {"tag": args.tag, "rfsoc_cfg": rfsoc_cfg, "z2_cfg": z2_cfg, "results": results}
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w") as f:
        json.dump(payload, f, indent=2)
    print(f"\nSaved {len(results)} benchmark results to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
