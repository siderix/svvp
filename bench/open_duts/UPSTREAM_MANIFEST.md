# Open-Source Verilog Benchmark Suite (`bench/open_duts/`)

Every benchmark in this directory is either:
1. Third-party open-source RTL vendored from `alexforencich/verilog-ethernet` with its original MIT `LICENSE`, or
2. MIT-licensed hand-written Verilog RTL authored for this benchmark suite (`bench/open_duts/LICENSE`) and verified against standard test vectors (`verify_kats.py`) and cross-engine golden hashes (`bench/run_open_bench.py`).

## Third-Party Vendored RTL

Upstream repository: `https://github.com/alexforencich/verilog-ethernet` (MIT license; original headers and `third_party/verilog_ethernet/LICENSE` retained; files vendored from upstream `rtl/` and `lib/axis/rtl/` without functional modification).

| Source | License | Files | SHA-256 |
|---|---|---|---|
| Alex Forencich `verilog-ethernet` | MIT (`third_party/verilog_ethernet/LICENSE`) | `lfsr.v` | `5502c8203b0dfc7246c1a2de93e60c199ded3c1d7840b106350d714f72a9a079` |
| Alex Forencich `verilog-ethernet` | MIT | `axis_eth_fcs_check_64.v` | `5d5d06c813a8b108173db5636266f4511de5fa6cf5478fb48472e72e6a752ad9` |
| Alex Forencich `verilog-ethernet` | MIT | `axis_xgmii_rx_64.v` | `99d2b9578a440f03232030ae3da72eeb26b1cc8321d8eb24aa34b98fc46b8ccb` |
| Alex Forencich `verilog-ethernet` | MIT | `eth_axis_rx.v` | `4fb3ab7e0ccafdc85a46f37e533b7fb6e74a7101cfc18757126175ed01354d59` |
| Alex Forencich `verilog-ethernet` | MIT | `eth_axis_tx.v` | `5f17bd77f979ca97218bd161d421e4230190c7f0f47d1556c4e3e0ad7166aa3e` |

## Suite-Authored MIT Verilog Benchmarks & KAT Verification

Run `python3 bench/open_duts/verify_kats.py` to execute the 5 Known-Answer Test (KAT) groups covering the 6 core functional modules (`open_aes128`, `open_sha256`, `open_rv32im_soc`, `open_fir32`, `open_cordic16`, and `axis_eth_fcs_check_64`) in Icarus Verilog (the replicated/composed multi-engine variants `open_*_4x`, `open_rv32im_8x`, `open_eth_10g_rx_4x`, `open_soc_1x`, `open_soc_2x`, and `open_4state_bus` are cross-verified across SVVP, Vivado XSim, and Icarus `vvp` in `bench/run_open_bench.py`):

| File | Modules | Verification Scope |
|---|---|---|
| `open_aes128.v` | `open_aes128`, `open_aes128_4x`, `open_aes128_8x` | NIST FIPS-197 Appendix B (`3925841d...`) & Appendix C.1 (`69c4e0d8...`) KATs on `open_aes128` (`GF((2^4)^2)` composite-field S-box) |
| `open_sha256.v` | `open_sha256`, `open_sha256_4x`, `open_sha256_8x` | NIST FIPS-180-4 `"abc"` (`ba7816bf...`) & 2-block `"abcdbcdecdef..."` (`248d6a61...`) KATs on `open_sha256` |
| `open_rv32im_soc.v` | `open_rv32im_soc`, `open_rv32im_2x`, `open_rv32im_4x`, `open_rv32im_8x` | Independent Python RV32I + Zmmul reference simulator covering the resident firmware instruction subset (`LUI`, `OP-IMM`, `OP`/`Zmmul`, `LW`/`LBU`/`LH`, `SW`/`SB`, `BLT`, `JAL`) |
| `open_dsp.v` | `open_fir32`, `open_fir32_4x`, `open_cordic16` | Fixed-point impulse response (`open_fir32`) & `cos/sin(pi/4)` precision `< 2e-4` (`open_cordic16`) |
| `open_4state_bus.v` | `open_4state_bus` | IEEE-1364 / SystemVerilog 4-state (`tri`/`tri0`/`tri1`/`wand`/`wor`, `==?`/`!=?`, power-on `X`/`Z` propagation) cross-verified vs. Icarus 12 & Vivado XSim |
| `open_soc.v` | `open_eth_10g_rx_4x`, `open_eth_10g_rx_8x`, `open_soc_1x`, `open_soc_2x` | Composes vendored `axis_eth_fcs_check_64` (IEEE 802.3 CRC32 KAT) + all above engines |
