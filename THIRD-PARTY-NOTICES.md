# Third-Party Notices & Component Licensing

**SVVP** (*Siderix VVP*) uses a dual-license open-source model separating
hardware from software:

- **Hardware, RTL & Vivado SoC Build Scripts (`CERN-OHL-S-2.0`):**
  Distributed under the **CERN Open Hardware Licence Version 2 - Strongly Reciprocal**
  ([LICENSE](LICENSE) and [LICENSES/CERN-OHL-S-2.0.txt](LICENSES/CERN-OHL-S-2.0.txt)).
- **Compiler, ISA, Runtime, Service & Benchmark Harness (`GPL-3.0-or-later`):**
  Distributed under the **GNU General Public License, version 3 or later**
  ([LICENSES/GPL-3.0-or-later.txt](LICENSES/GPL-3.0-or-later.txt)).
- **Open-Source Benchmark Verilog DUTs (`MIT`):**
  Distributed under the **MIT License** ([bench/open_duts/LICENSE](bench/open_duts/LICENSE)).

## License Matrix

| Path / Component | License (SPDX) | Origin |
| :--- | :--- | :--- |
| `rtl/`, `scripts/run_build.sh`, `scripts/pynq_z2/*.tcl`, `scripts/rfsoc4x2/*.tcl` | `CERN-OHL-S-2.0` | Copyright (c) 2026 SVVP Contributors |
| `isa/`, `compiler/`, `host/`, `service/`, `bench/run_open_bench.py`, `tests/`, `docs/` | `GPL-3.0-or-later` | Copyright (c) 2026 SVVP Contributors |
| `bench/open_duts/*.v`, `bench/open_duts/verify_kats.py` | `MIT` | SVVP Benchmark Suite ([bench/open_duts/LICENSE](bench/open_duts/LICENSE)) |
| `bench/open_duts/third_party/verilog_ethernet/*.v` | `MIT` | Alex Forencich [`verilog-ethernet`](https://github.com/alexforencich/verilog-ethernet) ([LICENSE](bench/open_duts/third_party/verilog_ethernet/LICENSE)) |

## 1. Rust Crate Dependencies (`Cargo.lock`)

The standalone `svvp-cc` compiler (`isa/` + `compiler/`) uses only standard Rust stdlib and lockfile-resolved crates (no vendored third-party Rust crates are committed in this repository).

## 2. AMD/Xilinx Vivado Catalog IP Cores (Not Redistributed)

No proprietary AMD/Xilinx IP source files, encrypted netlists, `.xci` outputs, generated IP wrappers, or precompiled FPGA bitstreams (`.bit`, `.hwh`, `.xsa`) are redistributed in this repository:

- Running `./scripts/run_build.sh [pynq_z2|rfsoc4x2] bitstream` invokes your local AMD Vivado installation (verified on **Vivado 2025.2**) to instantiate standard Vivado catalog IP cores under your AMD/Xilinx license agreement, including:
  - `processing_system7` (PYNQ-Z2) / `zynq_ultra_ps_e` (RFSoC 4x2)
  - `axi_dma:7.1`, `axi_fifo_mm_s:4.3`, `axi_datamover:5.1`, `axi_gpio:2.0`, `axi_timer:2.0`, `smartconnect:1.0`, `proc_sys_reset:5.0`, `xlconstant`, and `xlconcat`.
- Top-level block-design wrappers are generated locally by Vivado (`make_wrapper`) during synthesis.
- Note on distributing compiled FPGA bitstreams: if you distribute precompiled bitstreams combining `CERN-OHL-S-2.0` SVVP RTL with AMD/Xilinx Vivado IP cores, ensure compliance with both `CERN-OHL-S-2.0` and your AMD/Xilinx tool and IP license terms.
