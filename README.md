# SVVP: Open-Source FPGA Accelerator for Verilog Simulation Compiled with Siderix

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/HW_Lic-CERN--OHL--S_v2-blue.svg" alt="HW License: CERN-OHL-S-2.0"></a>
  <a href="LICENSES/GPL-3.0-or-later.txt"><img src="https://img.shields.io/badge/SW_Lic-GPLv3%2B-blue.svg" alt="SW License: GPL-3.0-or-later"></a>
  <img src="https://img.shields.io/badge/Board-RFSoC_4x2_(8x8_@_250_MHz)-D55E00.svg" alt="Board: RFSoC 4x2">
  <img src="https://img.shields.io/badge/Board-PYNQ--Z2_(2x4_@_100_MHz)-0072B2.svg" alt="Board: PYNQ-Z2">
  <img src="https://img.shields.io/badge/Vivado-2025.2-56B4E9.svg" alt="Vivado 2025.2">
  <a href="https://siderix.io"><img src="https://img.shields.io/badge/Compiled_with-Siderix-black.svg" alt="Compiled with Siderix"></a>
</p>

**SVVP** (*Siderix VVP*) is an open-source, Bulk-Synchronous Parallel (BSP) 2D-Torus **FPGA accelerator for behavioral Verilog simulation** (2-state and native 4-state `0/1/X/Z`). Its fixed-bitstream `II = 1` processor mesh RTL (`rtl/pynq_z2/svvp_pynq_z2.v` and `rtl/rfsoc4x2/svvp_rfsoc4x2.v`) is compiled with [Siderix](https://siderix.io) for **TUL PYNQ-Z2 (`2×4` @ `100.0 MHz`)** and **AMD RFSoC 4x2 (`8×8` @ `250.0 MHz`)**.

Users compile synchronous single-clock behavioral Verilog (`iverilog -g2012 -t vvp`) in seconds using the included `svvp-cc` compiler (`compiler/`) and execute directly on a fixed FPGA bitstream without per-DUT Vivado synthesis or place-and-route.

On live physical silicon across our 16-DUT benchmark suite (including native 4-state `X`/`Z`), **AMD RFSoC 4x2** delivers **`40×`–`235,391×` (`1,523×` geomean)** simulation speedup over **Icarus Verilog `vvp` 12.0** and **`402×`–`14,767×` (`1,693×` geomean)** over **Vivado 2025.2 XSim**, while **PYNQ-Z2** achieves **`16×`–`8,090×` (`166×` geomean)** over Icarus `vvp` and **`35×`–`805×` (`276×` geomean)** over XSim. On the 7 large multi-engine benchmarks (`>= 2.9K` ops), a single RFSoC 4x2 also outperforms **Verilator 5.054** on a 112-thread Xeon: **`2.76×` geomean** (up to **`11.38×`** on `open_aes128_4x`) vs. single-threaded `1T`, and **`1.73×`** vs. `8T`, **`2.04×`** vs. `16T`, and **`3.37×`** vs. `32T` multi-threaded runs (up to **`3.39×`** vs. `16T` and **`8.25×`** vs. `32T` on `open_soc_1x`), while small single-engine blocks (`< 2K` ops) remain faster in host CPU L1 cache (`0.81×` vs. `1T` / `1.01×` vs. `16T` geomean across all 15 two-state DUTs).

When **Verilog compilation time** is included (`compile + load + run`), SVVP saves even more end-to-end turnaround time: `svvp-cc` compiles large benchmarks in **`0.6 s`–`31.0 s`** (`4×`–`14×` faster than Verilator C++ compilation, with zero per-DUT FPGA synthesis). As a result, projected `1k`–`1M`-cycle turnaround beats Verilator end-to-end even on designs where Verilator's steady-state rate is higher (e.g., `open_rv32im_8x` and `open_sha256_4x`), and achieves **`5×`–`12×` faster** projected `1M`-cycle turnaround on large SoCs (`open_soc_1x`: **`11.5 s`** vs. `101.5 s`–`136.8 s`; `open_soc_2x`: **`24.5 s`** vs. `209.2 s`–`232.8 s`; even 8-core PYNQ-Z2 finishes `open_aes128` faster end-to-end at **`44.2 s`** vs. `47.0 s`–`62.9 s`).

## Architecture Highlights (72-bit ISA)

- **Fixed-Bitstream `II = 1` Processor Mesh (`rtl/`, `scripts/`):**
  - Siderix-compiled `II = 1` processor tiles, lockstep 4-channel command barrier, command/response tap chains, bidirectional 2D torus links (`E/S/N` on PYNQ-Z2, `E/W/S/N` on RFSoC 4x2), hardware 64-bit ARX rolling trace hashing, and an AXI DataMover DDR portal for DUT arrays exceeding on-chip `SHMEM`.
  - Standalone Vivado 2025.2 build scripts (`scripts/run_build.sh`, `scripts/{pynq_z2,rfsoc4x2}/`) wrap the mesh RTL exclusively in standard AMD/Xilinx catalog IP (`cmd_dma_0..3`, `dma`, `rsp_fifo`, `ddr_dm`, `run_gate`, `run_clock`).
- **Unified 72-bit ISA (`isa/`):**
  - Native 4-input programmable `OP_LUT4` (`16`-bit arbitrary truth table, 4 independent 10-bit RF read ports + 3-tap bypass, `H_ALU = 2`). Each tile holds `4K × 72b` IMEM (`63` `URAM288` worker tiles + `1` `BRAM36` I/O tile on RFSoC 4x2; all `8` tiles in `BRAM` on PYNQ-Z2).
  - Bidirectional 2D torus direct-write `OP_SEND` (`HOP_LAT = 4` on PYNQ-Z2, `HOP_LAT = 5` on RFSoC 4x2), Mode 0 resident execution (`CMD_RUN`), Mode 1 Bank A/B paged streaming (`CMD_RUN_PAGE`), and DDR DUT Memory Portal (`OP_DDR_RD_REQ` / `OP_DDR_RD_VAL` / `OP_DDR_WR_REQ` + `DDR_REQ_FENCE`).
- **Verilog-to-SVVP Compiler (`compiler/` -> `svvp-cc`):**
  - 2-state and dual value/XZ 4-state lowering from `iverilog -g2012 -t vvp`, `k = 4` cone packing into `OP_LUT4`, priority-mux tree balancing, 2-round Shared-DAG Min-Cut Partitioning + load-aware binomial torus multicast trees, spatial multi-instance packing (`--instances K`), `ExecSim` bit-exact reference model, golden `iverilog`/`vvp` cross-verification, and fixture export.
- **Runtime, HTTP Daemon, CLI & MCP (`host/`, `service/`):**
  - Single authoritative hardware backend (`HardwareBackend` in [service/svvpd.py](service/svvpd.py)) shared by the persistent HTTP/1.1 daemon (`svvpd`), standalone board drivers ([host/pynq_svvp_driver.py](host/pynq_svvp_driver.py), [host/svvp_board_run.py](host/svvp_board_run.py)), multi-board host client ([service/svvp_client.py](service/svvp_client.py)), CLI ([service/svvp-ctl](service/svvp-ctl)), and zero-dependency MCP stdio server ([service/svvp_mcp.py](service/svvp_mcp.py)).

## Live Silicon Verification & Benchmark Summary

### Closed Hardware Targets (Vivado 2025.2, 0 DRC Errors, 0 Unsafe CDC)

| Board Target | Grid ($P$) | Closed Clock / `II` | Post-Route Utilization (Full SoC) | On-Chip IMEM (`4K × 72b`) | Live Silicon Signoff (`run_clock`) |
| :--- | :---: | :---: | :--- | :--- | :--- |
| **PYNQ-Z2** (`xc7z020clg400-1`) | `2×4` (`8`) | `100.0 MHz` / **`II = 1`** | `47,841` LUT (`89.9%`), `45,908` FF (`43.1%`), `42` RAMB36 + `149` RAMB18 (`83.2%`), `32` DSP | `8/8` BRAM | **14/14** fitting benchmark DUTs + **6/6** core DDR/stream fixtures PASS (`0` mism, `0` traps; incl. Mode 1 paged `open_soc_1x`) |
| **RFSoC 4x2** (`xczu48dr-ffvg1517-2-e`) | `8×8` (`64`) | `250.0 MHz` / **`II = 1`** | `254,877` LUT (`59.9%`), `241,451` FF (`28.4%`), `335` RAMB36 + `133` RAMB18 (`37.2%`), `63` URAM (`78.8%`), `262` DSP | `63` `URAM288` workers + `1` BRAM I/O tile | **16/16** benchmark DUTs + **7/7** core DDR/stream fixtures PASS (`0` mism, `0` traps) |

Both targets close timing with zero failing setup, hold, or pulse-width endpoints. Prebuilt bitstreams (`.bit` and `.hwh`) are not committed in Git; build them locally from `rtl/` via `./scripts/run_build.sh` (or download from GitHub Releases when published).

### Open-Source Verilog Benchmark Suite (`bench/open_duts/`, All 16 DUTs)

Five Known-Answer Test (KAT) groups (`bench/open_duts/verify_kats.py`: `5/5` PASS) verify the six core functional modules (`open_aes128`, `open_sha256`, `open_rv32im_soc`, `open_fir32`, `open_cordic16`, and vendored MIT `verilog-ethernet` `axis_eth_fcs_check_64`). All 16 DUTs execute on physical silicon with `0` mismatches and `0` traps, matching golden `iverilog`/`vvp` and Vivado 2025.2 XSim hashes bit-for-bit:

| Benchmark DUT | Fused Ops | Icarus `vvp` (`kHz`) | XSim (`kHz`) | Ver 1T (`kHz`) | Ver 16T (`kHz`) | **PYNQ-Z2 On-Chip / Wall (`kHz`)** | **RFSoC 4x2 On-Chip / Wall (`kHz`)** | **RFSoC 4x2 On-Chip vs. `vvp` / XSim / Ver 1T / Ver 16T** |
| :--- | ---: | ---: | ---: | ---: | ---: | :---: | :---: | :--- |
| `open_4state_bus` *(4-state)* | 220 | 6.08 | 1.66 | *UNSUP* | *UNSUP* | 564.0 / 242.2 | **1,233.6** / 569.1 | **`203×`** / **`743×`** / 4-state / 4-state |
| `eth_axis_rx` *(MIT)* | 157 | 12.62 | 1.77 | 4,597.1 | 2,511.9 | 897.3 / 279.2 | **2,907.1** / 794.8 | **`230×`** / **`1,646×`** / `0.63×` / **`1.16×`** |
| `axis_xgmii_rx_64` *(MIT)* | 540 | 2.19 | 1.69 | 3,160.4 | 1,938.8 | 522.4 / 226.3 | **1,383.4** / 617.9 | **`632×`** / **`818×`** / `0.44×` / `0.71×` |
| `axis_eth_fcs_check_64` *(MIT)* | 745 | 0.75 | 1.48 | 2,141.5 | 1,495.1 | 428.8 / 206.4 | **1,163.7** / 535.1 | **`1,560×`** / **`784×`** / `0.54×` / `0.78×` |
| `open_fir32` | 97 | 16.99 | 1.81 | 7,066.4 | 3,357.1 | 513.7 / 220.1 | **1,306.8** / 582.9 | **`77×`** / **`721×`** / `0.18×` / `0.39×` |
| `open_cordic16` | 437 | 10.60 | 1.78 | 4,609.4 | 1,603.9 | 416.1 / 206.0 | **1,015.2** / 511.6 | **`96×`** / **`569×`** / `0.22×` / `0.63×` |
| `open_rv32im_soc` | 462 | 17.05 | 1.70 | 5,559.6 | 3,179.8 | 273.7 / 159.3 | **684.1** / 410.4 | **`40×`** / **`402×`** / `0.12×` / `0.22×` |
| `open_sha256` | 1,356 | 1.90 | 0.84 | 2,718.2 | 1,268.0 | 207.8 / 136.8 | **522.4** / 356.8 | **`274×`** / **`620×`** / `0.19×` / `0.41×` |
| `open_rv32im_4x` | 1,852 | 5.44 | 0.88 | 2,643.2 | 1,228.3 | 234.4 / 149.3 | **663.8** / 406.0 | **`122×`** / **`751×`** / `0.25×` / `0.54×` |
| `open_rv32im_8x` | 3,700 | 2.48 | 0.34 | 1,404.2 | 404.9 | 172.2 / 120.6 | **640.3** / 407.8 | **`258×`** / **`1,903×`** / `0.46×` / **`1.58×`** |
| `open_eth_10g_rx_4x` *(MIT)* | 2,935 | 0.14 | 0.25 | 826.3 | 617.9 | 203.1 / 136.0 | **1,074.5** / 544.6 | **`7,858×`** / **`4,259×`** / **`1.30×`** / **`1.74×`** |
| `open_sha256_4x` | 5,480 | 0.39 | 0.27 | 911.0 | 505.2 | 110.1 / 86.4 | **542.4** / 357.1 | **`1,376×`** / **`2,005×`** / `0.60×` / **`1.07×`** |
| `open_aes128` | 29,438 | 0.0031 | 0.11 | 61.9 | 111.5 | 25.1 / 23.7 | **362.9** / 274.6 | **`116,754×`** / **`3,371×`** / **`5.86×`** / **`3.25×`** |
| `open_soc_1x` | 32,455 | 0.0025 | 0.05 | 60.1 | 103.9 | 1.6 / 1.5 *(paged)* | **352.2** / 265.3 | **`142,883×`** / **`7,654×`** / **`5.86×`** / **`3.39×`** |
| `open_soc_2x` | 64,900 | 0.0009 | 0.02 | 23.3 | 86.0 | *CAP*\* | **204.1** / 171.7 | **`235,391×`** / **`12,213×`** / **`8.76×`** / **`2.37×`** |
| `open_aes128_4x` | 117,767 | 0.0007 | 0.01 | 10.6 | 63.2 | *CAP*\* | **120.7** / 108.5 | **`168,657×`** / **`14,767×`** / **`11.38×`** / **`1.91×`** |

*Live silicon rates report both **On-Chip** throughput (measured by the hardware `run_clock` AXI timer from `run_gate` start to final response) and board-side **Wall** throughput (including `~0.95 ms` fixed per-call ARM Python/DMA setup and trace readback overhead, which dominates sub-millisecond `1,024`-cycle runs of small DUTs and amortizes out on longer simulations) over `1,024`-cycle runs (median of 3 repeats; `open_soc_1x` paged PYNQ-Z2 measured over `32` cycles), with unrounded raw `cycles / sim_s` denominators for Icarus `vvp` and XSim ratios. Small single-engine blocks (`< 2K` ops) are faster on host CPU Verilator (`0.81×` geomean vs. Verilator `1T` and `1.01×` vs. `16T` across all 15 two-state DUTs on-chip; `0.47×` / `0.59×` board wall-clock). On the 7 large multi-engine DUTs (`>= 2.9K` ops), live RFSoC 4x2 silicon achieves **`2.76×` geomean vs. Verilator `1T`** (`1.96×` wall), **`2.04×` vs. Verilator `16T`** (`1.45×` wall), and **`3.37×` vs. Verilator `32T`** (`2.40×` wall); across all 16 DUTs, it delivers **`1,523×` geomean (`40×` to `235,391×`) vs. Icarus Verilog `vvp` 12.0** and **`1,693×` geomean (`402×` to `14,767×`) vs. Vivado 2025.2 XSim** (PYNQ-Z2 achieves **`166×` geomean vs. `vvp`** and **`276×` geomean vs. XSim** across 14 fitting DUTs). In `16×1T` independent-process Xeon comparisons, a single RFSoC 4x2 exceeds `16×1T` aggregate on `open_soc_2x` (`204.1` vs. `150.8 kHz`), while trailing `16×1T` aggregate on `open_aes128_4x` (`120.7` vs. `139.6 kHz`) and smaller blocks. `CAP`: `open_soc_2x` and `open_aes128_4x` exceed 8-core PYNQ-Z2 local SHMEM spill capacity (`1,023` words/lane) and target RFSoC 4x2 `8×8`.*

See [docs/BENCHMARK_REPORT.md](docs/BENCHMARK_REPORT.md) and [docs/REPORT.md](docs/REPORT.md) for full 16-DUT tables, Verilator `K×1T` spatial scaling, and hardware signoff summaries.

## Repository Layout

```text
svvp/
├── isa/          # 72-bit ISA definitions, TargetDescriptor, and ARX trace hash
├── compiler/     # Standalone `svvp-cc` behavioral Verilog compiler & ExecSim reference model
├── rtl/          # Siderix-compiled II=1 Verilog RTL (pynq_z2/svvp_pynq_z2.v, rfsoc4x2/svvp_rfsoc4x2.v)
├── scripts/      # Self-contained Vivado 2025.2 build entry point (run_build.sh) & board TCL flows
├── host/         # Standalone PYNQ board driver & fixture verifier (pynq_svvp_driver.py, svvp_board_run.py)
├── service/      # Persistent HTTP daemon (svvpd.py), client/router, CLI (svvp-ctl), MCP server, unit tests
├── bench/        # Reproducible cross-engine benchmark harness (run_open_bench.py) & MIT DUTs (open_duts/)
├── tests/        # Standalone 4-state + BRAM Verilog DUT and compiled service unit-test fixtures
└── docs/         # Architecture/silicon report (REPORT.md) & full benchmark analysis (BENCHMARK_REPORT.md)
```

## Quick Start

### Prerequisites
- **Host compiler & tests:** Rust toolchain supporting Rust 2024 edition (`rustc >= 1.85`), Icarus Verilog (`iverilog` + `vvp`), Python `3.10+`, and `numpy` (for `service/test_service.py`; `svvpd.py --mock` and `svvp_client.py` use Python stdlib only).
- **Board execution:** PYNQ-Z2 (PYNQ 3.0.1) or AMD RFSoC 4x2 (PYNQ 3.1.2) with stock PYNQ Python environment.
- **Bitstream build:** Vivado 2025.2 with board files (`tul.com.tw:pynq-z2:part0:1.0` / `realdigital.org:rfsoc4x2:part0:1.0`).

### 1. Build `svvp-cc`, Verify Core KATs, and Run Service Tests

```bash
cargo build --release
cargo test
python3 -O bench/open_duts/verify_kats.py
python3 -m unittest discover -s service -v
```

### 2. Build FPGA Bitstreams from RTL (Vivado 2025.2)

```bash
# Set VIVADO_BOARD_REPO=/path/to/board_files if board definitions are not installed globally.
./scripts/run_build.sh pynq_z2 bitstream
./scripts/run_build.sh rfsoc4x2 bitstream
```

Bitstreams and `.hwh` handoff files are emitted to `build/vivado/<board>/artifacts/`.

### 3. Compile & Verify a Verilog DUT

```bash
./target/release/svvp-cc verify \
  bench/open_duts/open_aes128.v --top open_aes128 \
  --target rfsoc4x2 --cycles 64 --out-dir build/fx_aes128
```

### 4. Run on PYNQ-Z2 / RFSoC 4x2 (Standalone or Persistent Daemon)

```bash
# Direct board execution (no daemon required)
python3 -m host.pynq_svvp_driver \
  --bitstream build/vivado/pynq_z2/artifacts/svvp_pynq_z2.bit \
  --program tests/fixtures/fsm2s_z2 --fresh-overlay

python3 host/svvp_board_run.py \
  build/vivado/rfsoc4x2/artifacts/svvp_rfsoc4x2.bit 3 build/fx_aes128

# Or deploy persistent svvpd HTTP service + CLI + MCP server
SVVP_BOARD_HOST=xilinx@<board-ip> ./service/deploy_svvpd.sh \
  --bitstream build/vivado/rfsoc4x2/artifacts/svvp_rfsoc4x2.bit

export SVVP_URL=http://<board-ip>:8787
./service/svvp-ctl health
./service/svvp-ctl status
./service/svvp-ctl run-dir build/fx_aes128 --repeat 3
./service/svvp-ctl verify

# Local mock daemon (zero hardware required) & MCP stdio server
python3 service/svvpd.py --mock --bind 127.0.0.1 --port 8787 --no-disk-cache \
  --mock-grid 8x8 --mock-imem-depth 4096 --mock-num-cmd-dmas 4 --mock-has-ddr-imem --mock-has-ddr-mem
python3 service/svvp_mcp.py
```

### 5. Reproduce the Cross-Engine Benchmark Suite

```bash
# Run host baselines (SVVP model, Verilator, XSim, Icarus) and export verified fixtures
python3 bench/run_open_bench.py --out build/results_open.json
python3 bench/run_open_bench.py --export-fixtures build/open_fixtures_verify

# Run live RFSoC 4x2 verification and 1,024-cycle throughput sweep
python3 bench/run_open_bench.py --silicon --silicon-target rfsoc4x2 \
  --svvp-url http://<rfsoc-ip>:8787 --fixtures-dir build/open_fixtures_verify \
  --baseline-json build/results_open.json --repeats 3 --out build/rfsoc_verify.json
python3 bench/run_open_bench.py --silicon --silicon-target rfsoc4x2 --silicon-cycles 1024 \
  --no-golden-verify --svvp-url http://<rfsoc-ip>:8787 \
  --baseline-json build/results_open.json --repeats 3 --out build/rfsoc_1024c.json
```

Optional environment variables: `SVVP_CC_BIN`, `VERILATOR_BIN`, `VIVADO_BIN`, `IVERILOG_BIN`, `VVP_BIN`, `SVVP_URL`, `SVVP_SERVERS`, `SVVP_BOARD_HOST`, `SVVP_AUTH_TOKEN`, `VIVADO_BOARD_REPO`.

## Scope, Security & Licensing

- **Supported Verilog Subset:** Synchronous single-clock behavioral Verilog (2-state and dual value/XZ 4-state via `--four-state`). `#delay` timing controls, multi-clock async CDCs, `real` nets, bidirectional `inout` pads, and `$fopen` host I/O are outside the Static-BSP model. In 2-state mode, golden verification maps `X -> 0` and `Z -> 1`; use `--four-state` when `X`/`Z` semantics matter.
- **Mode 1 Paging Transfer Cap:** Single-submission paged streams are bounded by the 26-bit AXI DMA direct-mode ceiling (`67,108,863` bytes/channel).
- **Security:** See [SECURITY.md](SECURITY.md) for `SVVPD_AUTH_TOKEN`, interface binding, and `/reload` confinement guidance before running `svvpd` on a shared network.
- **Hardware, RTL & SoC Build Scripts (`CERN-OHL-S-2.0`):** Distributed under the **CERN Open Hardware Licence Version 2 - Strongly Reciprocal** ([LICENSE](LICENSE) and [LICENSES/CERN-OHL-S-2.0.txt](LICENSES/CERN-OHL-S-2.0.txt)), covering `rtl/`, `scripts/`, derived FPGA bitstreams, modified RTL, and fabricated ASICs / mask works.
- **Compiler, ISA, Runtime & Service (`GPL-3.0-or-later`):** Software under `isa/`, `compiler/`, `host/`, `service/`, and `bench/run_open_bench.py` is distributed under **[GPL-3.0-or-later](LICENSES/GPL-3.0-or-later.txt)**. Benchmark DUTs in [bench/open_duts/](bench/open_duts/) are MIT-licensed ([bench/open_duts/LICENSE](bench/open_duts/LICENSE)), and vendored `verilog-ethernet` files retain their original MIT license. See [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md) for the complete license matrix and AMD/Xilinx Vivado IP notice.
- **Inbound Contributions & Commercial Licensing:** External contributions are accepted under an Apache-2.0-based CLA ([CLA.md](CLA.md)) and DCO 1.1 (`git commit -s`); see [CONTRIBUTING.md](CONTRIBUTING.md). Organizations seeking proprietary FPGA or ASIC licensing without copyleft obligations may contact the authors or [Siderix](https://siderix.io).
