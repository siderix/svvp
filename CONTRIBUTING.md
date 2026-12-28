# Contributing to SVVP

Thank you for your interest in contributing to **SVVP** (*Siderix VVP*).

## Licensing Model

SVVP separates **outbound** strongly reciprocal open licenses from an **Apache-2.0-based inbound CLA**:

- **Hardware, RTL & Vivado SoC Scripts (Outbound):** Distributed under **`CERN-OHL-S-2.0`** (*CERN Open Hardware Licence Version 2 - Strongly Reciprocal*; see [LICENSE](LICENSE) and [LICENSES/CERN-OHL-S-2.0.txt](LICENSES/CERN-OHL-S-2.0.txt)). This strongly reciprocal open-hardware license applies to FPGA bitstreams, modified RTL, and fabricated ASICs / mask works derived from SVVP hardware sources.
- **Compiler, ISA, Runtime, Service & Benchmark Harness (Outbound):** Software under `isa/`, `compiler/`, `host/`, `service/`, and `bench/run_open_bench.py` is distributed under **`GPL-3.0-or-later`** (see [LICENSES/GPL-3.0-or-later.txt](LICENSES/GPL-3.0-or-later.txt)).
- **Benchmark Verilog DUTs (`bench/open_duts/`):** Distributed under **`MIT`** (see [bench/open_duts/LICENSE](bench/open_duts/LICENSE) and [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md)).
- **Inbound External Contributions (Apache-2.0-Based CLA + DCO 1.1):** Include a [DCO 1.1](https://developercertificate.org/) `Signed-off-by` trailer (`git commit -s`) and accept [CLA.md](CLA.md).

## File Headers & Repository Hygiene

- Include an `SPDX-License-Identifier` header (`CERN-OHL-S-2.0` for hardware/RTL/Vivado scripts; `GPL-3.0-or-later` for software) on newly added authored files.
- **Never commit** Vivado `.bit`, `.hwh`, `.xsa`, or `.dcp` binary blobs, proprietary AMD/Xilinx generated IP netlists or wrappers, raw benchmark log/JSON dumps, or personal workstation paths and credentials.

## Before Opening a Pull Request

```bash
cargo build --release
cargo test
python3 -O bench/open_duts/verify_kats.py
python3 -m unittest discover -s service -v
(cd bench/open_duts && sha256sum -c MANIFEST.sha256)
```
