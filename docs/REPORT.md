# SVVP: Architecture, Verification & Live Silicon Report

## 1. Executive Summary

**SVVP** (*Siderix VVP*) is a Bulk-Synchronous Parallel (BSP) 2D-Torus behavioral Verilog accelerator compiled with [Siderix](https://siderix.io) for **PYNQ-Z2 (`xc7z020clg400-1`, `2×4`, `P = 8`, `4K × 72b` BRAM IMEM, `100.0 MHz`, `II = 1`)** and **RFSoC 4x2 (`xczu48dr-ffvg1517-2-e`, `8×8`, `P = 64`, `4K × 72b` IMEM across `63` `URAM288` workers + `1` BRAM I/O tile, `250.0 MHz`, `II = 1`)**. SVVP compiles the persistent processor mesh, torus router, barrier, and AXI DataMover DDR portal with Siderix, achieves uniform `II = 1` across every core, and wraps the RTL exclusively in standard AMD/Xilinx Vivado catalog IP (`cmd_dma_0..3`, `dma`, `rsp_fifo`, `ddr_dm`, `run_gate`, `run_clock`).

1. **Unified 72-bit ISA (`isa/`):**
   - Programmable 32-bit 4-input `OP_LUT4` (`Insn72 { lo: u64, hi: u8 }`, 16-bit arbitrary truth table, 4 independent 10-bit RF read ports + 3-tap bypass, `H_ALU = 2`, zero extra ALU mux level).
   - Bidirectional 2D torus DOR routing (`E/W/S/N` on RFSoC 4x2, `E/S/N` on PYNQ-Z2 `2×4`), Mode 0 resident (`CMD_RUN`), Mode 1 Bank A/B paged streaming (`CMD_RUN_PAGE`), and DDR DUT Memory Portal (`OP_DDR_RD_REQ` / `OP_DDR_RD_VAL` / `OP_DDR_WR_REQ` + `DDR_REQ_FENCE`).
   - Single-source `TargetDescriptor` (`TARGET_RFSOC4X2`, `TARGET_RFSOC4X2_8K`, `TARGET_RFSOC4X2_80C`, `TARGET_PYNQ_Z2`, `TARGET_ARTIX7`) shared across compiler, simulator, and runtime.
2. **Siderix-Compiled Persistent `II = 1` Mesh RTL & Vivado Flows (`rtl/`, `scripts/`):**
   - Unified `II = 1` execution across both I/O and worker tiles via 4-stage decoupled prefetch, 1-stage sink capture, and parallel bypass pre-muxing, plus lockstep 4-channel start barrier (`cmd_barrier4`), command/response tap chains, torus links, and AXI DataMover DDR portal.
   - Standalone Vivado 2025.2 TCL build flows (`scripts/run_build.sh`, `scripts/{pynq_z2,rfsoc4x2}/`) synthesize, place-and-route, verify timing closure, and emit `.bit` / `.hwh` artifacts directly from `rtl/{pynq_z2,rfsoc4x2}/svvp_*.v`.
3. **Compiler Shared-DAG Min-Cut Partitioning & Load-Aware Multicast (`compiler/`):**
   - Exact node-topological 2-round Shared-DAG Min-Cut (`Dedup -> Vertical Split -> Dedup`) + load-aware binomial torus multicast trees collapse cross-lane duplication to `1.01×–1.05×` on large circuits (`open_aes128` PYNQ-Z2 `6,322 -> 3,945` resident; `open_aes128_4x` RFSoC `2,953 -> 2,042`; `open_soc_2x` RFSoC `1,608 -> 1,196`).
4. **Unified Production Runtime, Daemon & Open-Source Benchmark Suite (`host/`, `service/`, `bench/`):**
   - Single authoritative `HardwareBackend` in `service/svvpd.py` drives `svvpd`, standalone `host/pynq_svvp_driver.py` and `host/svvp_board_run.py`, `service/svvp_client.py`, `service/svvp-ctl`, and `service/svvp_mcp.py`.
   - Benchmark suite in `bench/open_duts/` (`5/5` core module KAT groups PASS; `16/16` RFSoC 4x2 and `14/14` fitting PYNQ-Z2 DUTs verified bit-exact on physical silicon).

## 2. Full-Mesh Post-Route Timing, Utilization & Signoff (Vivado 2025.2)

Both production builds close timing cleanly at `II = 1` across every core with zero failing setup, hold, or pulse-width endpoints, zero DRC errors, zero DRC critical warnings, zero unsafe CDC paths, and zero unresolved blackboxes (reproducible locally via `./scripts/run_build.sh`):

| Post-Route Signoff Metric | PYNQ-Z2 (`2×4 = 8` cores, `xc7z020clg400-1`) | RFSoC 4x2 (`8×8 = 64` cores, `xczu48dr-ffvg1517-2-e`) |
| :--- | :--- | :--- |
| Closed Clock / `II` (I/O + Worker) | **`100.000 MHz` / `II = 1`** (`Fmax = 102.04 MHz`) | **`250.000 MHz` (`249.999954 MHz`) / `II = 1`** (`Fmax = 250.06 MHz`) |
| Setup / Hold / Pulse-Width Slack | `WNS = +0.200 ns`, `WHS = +0.006 ns`, `WPWS = +3.750 ns` | `WNS = +0.001 ns`, `WHS = +0.001 ns`, `WPWS = +0.500 ns` |
| Failing Timing Endpoints | `0 / 183,089` (`TNS = 0.000 ns`, `THS = 0.000 ns`) | `0 / 843,790` (`TNS = 0.000 ns`, `THS = 0.000 ns`) |
| Full-SoC LUTs / FFs | `47,841` (`89.9%`) / `45,908` (`43.1%`) | `254,877` (`59.9%`) / `241,451` (`28.4%`) |
| `siderix_kernel` LUTs / FFs | `35,326` / `28,810` | `242,563` / `223,075` |
| Full-SoC BRAM / URAM / DSP | `42` RAMB36 + `149` RAMB18 (`83.2%`) / `0` / `32` (`14.5%`) | `335` RAMB36 + `133` RAMB18 (`37.2%`) / `63` URAM (`78.8%`) / `262` (`6.1%`) |
| DRC Errors / Critical Warnings / Unsafe CDC | `0` / `0` / `0` (`All paths are Safely Timed`) | `0` / `0` / `0` (`All paths are Safely Timed`) |
| `C_S2MM_INCLUDE_SF` / Mode 1 Paging | `1` / `true` | `1` / `true` |
| Pre-Silicon XSim RTL Co-Sim | `7/7` PASS (`stream512`: `1.040 cc/step` incl. load) | `7/7` PASS (`stream512`: `1.057 cc/step` incl. load) |
| Verified Release Bitstream SHA-256 | `92c1cfb5a1611ca117da94b8f4e855b1281ff2a6fc4c4d378bc65cf3b2e51bb5` | `41d7ffef88ed4b08dcc188b12bb3d54695552558768dae3cc2185ec5beea11db` |

*Notes: On RFSoC 4x2, the `63` worker cores map IMEM into `URAM288` (`1` each) while Core 0 (`IS_IO_CORE`) maps IMEM into `BRAM36` (`63` URAM288 total). Single-core OOC synthesis measured `3,466` LUTs on RFSoC worker (`+0.803 ns` slack @ `300 MHz`) and `3,401` LUTs on PYNQ-Z2 worker (`+0.515 ns` slack @ `125 MHz`).*

## 3. Live Physical Silicon Verification Summary

### 3.1 Core Streaming & Active DDR CMA Fixtures (Live `II = 1` Silicon)

Verified on physical **PYNQ-Z2 (`100.000 MHz`, `6/6` fixtures × `3` runs = `18/18` PASS)** and physical **RFSoC 4x2 (`249.998 MHz`, `7/7` fixtures × `3` runs = `21/21` PASS)** via standalone `host/svvp_board_run.py` with lockstep `run_gate`/`run_clock` capture (`start < rsp` on all runs, `0` mismatches, `0` traps) and post-fence DDR CMA delta inspection:

| Fixture | Board (`F_clk`) | Grid | Active DDR | `prog_len` | Cycles | Measured `run_clock` (min CC, incl. lockstep DMA) | Post-Fence DDR Delta *(diagnostic)* | Verified 64-bit ARX Hash |
| :--- | :--- | :---: | :---: | ---: | ---: | ---: | :---: | :--- |
| `fib_z2` | PYNQ-Z2 (`100.0 MHz`) | `2×4` | No | 45 | 64 | `38,331` | None | `0xb0b6d7a6254cce47` |
| `fsm2s_z2` | PYNQ-Z2 (`100.0 MHz`) | `2×4` | No | 57 | 64 | `38,803` | None | `0x0323514cb19ee921` |
| `fsm2s_ddr_z2` | PYNQ-Z2 (`100.0 MHz`) | `2×4` | **Yes** | 62 | 64 | `55,879` | `13/16` words changed | `0x0323514cb19ee921` |
| `fsm2s_ddr_z2_128` | PYNQ-Z2 (`100.0 MHz`) | `2×4` | **Yes** | 62 | 128 | `76,804` | `15/16` words changed | `0xee7f013906fa7c6b` |
| `rs255_z2` | PYNQ-Z2 (`100.0 MHz`) | `2×4` | No | 534 | 64 | `75,781` | None | `0xb3d750fed1350569` |
| `fsm2s_z2_stream512` | PYNQ-Z2 (`100.0 MHz`) | `2×4` | No | 57 | 512 | `64,845` | None | `0xeff159ce087e69bb` |
| `fib_rfsoc` | RFSoC 4x2 (`250.0 MHz`) | `8×8` | No | 48 | 64 | `34,612` | None | `0xb0b6d7a6254cce47` |
| `fsm2s_rfsoc` | RFSoC 4x2 (`250.0 MHz`) | `8×8` | No | 57 | 64 | `34,695` | None | `0x0323514cb19ee921` |
| `fsm2s_ddr_rf` | RFSoC 4x2 (`250.0 MHz`) | `8×8` | **Yes** | 63 | 64 | `57,589` | `13/16` words changed | `0x0323514cb19ee921` |
| `fsm2s_ddr_rf_128` | RFSoC 4x2 (`250.0 MHz`) | `8×8` | **Yes** | 63 | 128 | `84,729` | `15/16` words changed | `0xee7f013906fa7c6b` |
| `rs255_rfsoc` | RFSoC 4x2 (`250.0 MHz`) | `8×8` | No | 207 | 64 | `51,540` | None | `0xb3d750fed1350569` |
| `rs544_rfsoc` | RFSoC 4x2 (`250.0 MHz`) | `8×8` | No | 253 | 64 | `59,347` | None | `0x1fb2863222904c80` |
| `fsm2s_rf_stream512` | RFSoC 4x2 (`250.0 MHz`) | `8×8` | No | 57 | 512 | `60,104` | None | `0xeff159ce087e69bb` |

*Notes: `svvp_board_run.py` starts `run_clock` immediately before the final lockstep command DMA transfer (`cmd_dma_3`), so short 64-cycle runs include roughly `30k–35k` cycles of host-to-PL AXI DMA trigger/response round-trip. On active DDR fixtures, trace outputs and rolling 64-bit ARX hashes match golden expectations bit-exact (confirming round-trip DDR load/store behavior fed back into the DUT outputs), while post-fence CMA word deltas (`13/16` and `15/16` words, identical across both boards) are reported as diagnostic readback observations rather than golden full-memory image comparisons.*

### 3.2 Live Open-Source 16-DUT Silicon Suite (`bench/run_open_bench.py --silicon`)

Executed end-to-end through the persistent `svvpd` HTTP/1.1 daemon (`3` repeats per DUT, `0` mismatches, `0` traps):

- **RFSoC 4x2 (`8×8`, `249.998 MHz`, `II = 1`):**
  - **16/16** DUTs PASS golden `verify_cycles` bit-exact (`mism=0`, `trap=0`).
  - **16/16** DUTs PASS sustained `1,024`-cycle throughput sweep bit-exact (`mism=0`, `trap=0`), reaching **`2,907.1 kHz` on-chip (`794.8 kHz` wall)** on `eth_axis_rx`, **`1,233.6 kHz` on-chip (`569.1 kHz` wall)** on native 4-state `open_4state_bus`, **`1,074.5 kHz` on-chip (`544.6 kHz` wall)** on `open_eth_10g_rx_4x`, **`362.9 kHz` on-chip (`274.6 kHz` wall)** on `open_aes128`, **`352.2 kHz` on-chip (`265.3 kHz` wall)** on `open_soc_1x`, **`204.1 kHz` on-chip (`171.7 kHz` wall)** on `open_soc_2x` (`97.7%` of theoretical `II = 1` peak), and **`120.7 kHz` on-chip (`108.5 kHz` wall)** on 117.8K-op `open_aes128_4x` (`98.6%` of peak).
  - Across all 16 DUTs: **`1,523×` geomean (`40×–235,391×`) vs. Icarus Verilog `vvp` 12.0** and **`1,693×` geomean (`402×–14,767×`) vs. Vivado 2025.2 XSim** (unrounded denominators). Across all 15 two-state DUTs: `0.81×` geomean vs. Verilator `1T` and `1.01×` vs. `16T` on-chip (`0.47×` / `0.59×` host wall-clock). Across the 7 large multi-engine DUTs (`>= 2.9K` ops): **`2.76×` geomean vs. Verilator `1T`** (`1.96×` wall), **`2.04×` vs. `16T`** (`1.45×` wall), and **`3.37×` vs. `32T`** (`2.40×` wall).
- **PYNQ-Z2 (`2×4`, `100.000 MHz`, `II = 1`):**
  - **14/14** fitting DUTs PASS golden `verify_cycles` bit-exact (`mism=0`, `trap=0`), including native 4-state `open_4state_bus` and **Mode 1 Bank A/B paged `open_soc_1x`** (`prog_len = 4,434 > 4,096`, `hash = 0xc8af4c634ae21e9b`).
  - **13/13** resident DUTs PASS sustained `1,024`-cycle throughput sweep bit-exact (`mism=0`, `trap=0`), reaching **`897.3 kHz` on-chip (`279.2 kHz` wall)** on `eth_axis_rx`, **`564.0 kHz` on-chip (`242.2 kHz` wall)** on `open_4state_bus`, **`273.7 kHz` on-chip (`159.3 kHz` wall)** on `open_rv32im_soc`, and **`25.1 kHz` on-chip (`23.7 kHz` wall)** on resident `open_aes128` (`99.2%` of theoretical `II = 1` peak at `100 MHz`), delivering **`166×` geomean (`16×–8,090×`) vs. Icarus `vvp`** and **`276×` geomean (`35×–805×`) vs. Vivado XSim** across the 14 fitting DUTs.
  - All shared hashes across `verify_cycles` (`14/14`) and `1,024`-cycle (`13/13`) runs agree bit-for-bit between physical RFSoC 4x2 and physical PYNQ-Z2.

See [BENCHMARK_REPORT.md](BENCHMARK_REPORT.md) for complete 16-DUT tables, Verilator `K×1T` spatial scaling, and turnaround projections.

## 4. Honest Architectural Scope & Limitations

1. **Synchronous Single-Clock Behavioral Subset:** SVVP targets synchronous single-clock behavioral Verilog (2-state and dual value/XZ 4-state via `--four-state`). `#delay`, multi-clock async domains, `real` nets, bidirectional `inout` buses, and `$fopen` host I/O are outside the Static-BSP model. In 2-state verification mode, golden `X` is mapped to `0` and `Z` to `1`.
2. **Mode 1 Paging Transfer Limit:** Host-expanded Mode 1 page streams are bounded per submission by the 26-bit AXI DMA direct-mode ceiling (`67,108,863` bytes/channel); immutable on-board page storage with streaming prefetch remains future work.
3. **8-Core Spill Capacity on PYNQ-Z2:** Very large multi-engine SoCs (`open_soc_2x` at 64.9K ops and `open_aes128_4x` at 117.8K ops) exceed the 8-core PYNQ-Z2 local SHMEM spill budget (`1,023` words/lane) and target the 64-core RFSoC 4x2 mesh.
4. **Hardware Rebuild:** Rebuilding the FPGA bitstreams from the compiled `II = 1` Verilog RTL (`rtl/`) uses standard Vivado 2025.2 (`./scripts/run_build.sh`).
