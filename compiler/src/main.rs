//! `svvp-cc`: Siderix VVP ("SVVP") Static-BSP Behavioral Verilog (`iverilog -t vvp`)
//! Compiler, DAG Optimizer (`LUT3` Cone Packing + Associative Tree Balancing + CSE/DCE),
//! Fiber-Level 2D Torus XY Scheduler, Automatic `SHMEM` Spill/Reload Allocator,
//! Cycle-Exact Host Executor Model, Golden `vvp` Cross-Verifier, Multi-Batch AXI-HP DMA
//! Image Emitter, and Wall-Clock Speedup & Ablation Benchmark Driver.

mod lower;
mod opt32;
mod schedule;
mod sim;
mod vcd;
mod vvp_parser;
#[cfg(test)]
mod tests;

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Instant;

use svvp_isa::*;

use crate::lower::lower_vvp;
use crate::opt32::{OptConfig, lower_and_optimize_32, replicate_design32};
use crate::schedule::{CompiledProgram, RF_USABLE_SLOTS, SchedConfig, schedule_torus};
use crate::sim::{ExecSim, ExecutionPlan, RunResult, plan_execution};
use crate::vvp_parser::parse_vvp;

fn usage() {
    eprintln!(
        "Usage:
  svvp-cc compile <in.v|in.vvp>... [--target rfsoc4x2|rfsoc4x2_8k|rfsoc4x2_80c|pynq_z2|artix7] [--top MOD] [--clk CLK] [-p LANES] [--instances K] [--imem-depth N] [--hop-lat N] [--bidir-x 0|1] [--bidir-y 0|1] [--cmd-channels C] [--ddr-mem-threshold W] [--four-state] [--no-dag-opt] [--no-lut3] [--no-lut4] [--no-mux-tree] [--no-torus-opt] [--hazard-alu N] [--out-dir DIR]
  svvp-cc verify  <in.v>... --cycles N [--target NAME] [--top MOD] [--clk CLK] [-p LANES] [--instances K] [--imem-depth N] [--hop-lat N] [--bidir-x 0|1] [--bidir-y 0|1] [--cmd-channels C] [--ddr-mem-threshold W] [--four-state] [--stim-mode MODE] [--no-dag-opt] [--no-lut3] [--no-lut4] [--no-mux-tree] [--no-torus-opt] [--hazard-alu N] [--out-dir DIR] [--vcd OUT.vcd]
  svvp-cc bench   <in.v>... --cycles N [--top MOD] [--clk CLK] [--hop-lat N] [--four-state] [--stim-mode MODE] [--ablation]"
    );
}

fn iverilog_bin() -> String {
    std::env::var("IVERILOG_BIN")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "iverilog".to_string())
}

fn vvp_bin() -> String {
    std::env::var("VVP_BIN")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "vvp".to_string())
}

fn parse_usize_arg(flag: &str, val: Option<&String>, min_val: usize) -> usize {
    let raw = match val {
        Some(s) => s,
        None => {
            eprintln!("ERROR: {flag} requires an integer argument");
            std::process::exit(1);
        }
    };
    match raw.parse::<usize>() {
        Ok(n) if n >= min_val => n,
        _ => {
            eprintln!("ERROR: invalid integer for {flag}: `{raw}` (expected >= {min_val})");
            std::process::exit(1);
        }
    }
}

fn compile_verilog_to_vvp(
    inputs: &[PathBuf],
    tmp_vvp: &Path,
    top: Option<&str>,
    defines: &[String],
) -> Result<(String, f64), String> {
    if inputs.len() == 1 && inputs[0].extension().and_then(|e| e.to_str()) == Some("vvp") {
        let t0 = Instant::now();
        let text = std::fs::read_to_string(&inputs[0]).map_err(|e| e.to_string())?;
        return Ok((text, t0.elapsed().as_secs_f64() * 1000.0));
    }
    let t0 = Instant::now();
    let mut cmd = Command::new(iverilog_bin());
    cmd.arg("-g2012").arg("-t").arg("vvp").arg("-o").arg(tmp_vvp);
    for d in defines {
        cmd.arg(format!("-D{d}"));
    }
    if let Some(m) = top {
        cmd.arg("-s").arg(m);
    }
    for f in inputs {
        cmd.arg(f);
    }
    let out = cmd.output().map_err(|e| format!("Failed to launch iverilog: {e}"))?;
    if !out.status.success() {
        return Err(format!(
            "iverilog failed:\n{}\n{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ));
    }
    let iverilog_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let text = std::fs::read_to_string(tmp_vvp).map_err(|e| e.to_string())?;
    Ok((text, iverilog_ms))
}

/// Deterministic XorShift64 stimulus generator tailored to Siderix / AXI-Stream port semantics.
fn generate_stimulus_with_seed(
    io_in_map: &[(String, usize, bool, u32)],
    num_cycles: usize,
    mode: &str,
    seed: u64,
) -> Vec<Vec<u32>> {
    let mut rng: u64 = seed;
    let mut next_rng = || -> u32 {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng as u32
    };

    let mut stim = Vec::with_capacity(num_cycles);
    for c in 0..num_cycles {
        let mut row = Vec::with_capacity(io_in_map.len());
        for (name, _limb, is_xz, width) in io_in_map {
            let mask = width_mask32(*width);
            let lname = name.to_ascii_lowercase();
            let val = if *is_xz {
                if mode == "fourstate" && lname != "rst" && lname != "rst_n" && lname != "reset" {
                    if c % 3 == 1 {
                        next_rng() & mask
                    } else if c % 3 == 2 {
                        0x5555_5555u32 & mask
                    } else {
                        0
                    }
                } else {
                    0
                }
            } else if lname == "rst_n" || lname == "reset_n" || lname == "aresetn" {
                if c < 3 { 0 } else { 1 }
            } else if lname == "rst" || lname == "reset" || lname == "initialize" {
                if c < 3 { 1 } else { 0 }
            } else if lname == "start" || lname == "ap_start" {
                if c == 4 || (mode == "repeat" && c > 4 && c % 40 == 4) { 1 } else { 0 }
            } else if lname.ends_with("tready") {
                if c < 3 { 0 } else { 1 }
            } else if lname.ends_with("tvalid") {
                if c < 5 { 0 } else { 1 }
            } else if lname.ends_with("tlast") {
                if c >= 5 && ((c - 5) % 30 == 29) { 1 } else { 0 }
            } else if (lname == "n" && *width <= 8) || lname == "in_param_0" {
                12 & mask
            } else {
                if c < 3 { 0 } else { next_rng() & mask }
            };
            row.push(val & mask);
        }
        stim.push(row);
    }
    stim
}

fn strip_instance_suffix(name: &str, inst: usize) -> String {
    let pref = format!("i{inst}_");
    name.strip_prefix(&pref).unwrap_or(name).to_string()
}

/// Generates independent per-instance stimulus streams (with distinct seeds!) and interleaves them
/// cleanly into Core 0's cycle-by-cycle `stim` stream. Returns `(combined_stim, per_instance_stims)`.
fn generate_stimulus_instances(
    prog: &CompiledProgram,
    num_cycles: usize,
    mode: &str,
) -> (Vec<Vec<u32>>, Vec<Vec<Vec<u32>>>) {
    let k = prog.instances.max(1);
    if k == 1 {
        let s = generate_stimulus_with_seed(&prog.io_in_map, num_cycles, mode, 0x9e37_79b9_7f4a_7c15);
        return (s.clone(), vec![s]);
    }
    let per_in = prog.io_in_map.len() / k;
    let mut inst_stims: Vec<Vec<Vec<u32>>> = Vec::with_capacity(k);
    for inst in 0..k {
        let sub_map: Vec<(String, usize, bool, u32)> = prog.io_in_map[inst * per_in..(inst + 1) * per_in]
            .iter()
            .map(|(n, l, x, w)| (strip_instance_suffix(n, inst), *l, *x, *w))
            .collect();
        let seed = 0x9e37_79b9_7f4a_7c15u64 ^ ((inst as u64).wrapping_mul(0x517c_c1b7_2722_0a95));
        inst_stims.push(generate_stimulus_with_seed(&sub_map, num_cycles, mode, seed));
    }
    let mut combined = Vec::with_capacity(num_cycles);
    for c in 0..num_cycles {
        let mut row = Vec::with_capacity(prog.io_in_map.len());
        for inst in 0..k {
            row.extend_from_slice(&inst_stims[inst][c]);
        }
        combined.push(row);
    }
    (combined, inst_stims)
}

fn fmt_verilog_bits4(val: u32, xz: u32, width: u32) -> String {
    let mut s = String::with_capacity(width as usize);
    for b in (0..width).rev() {
        let vb = (val >> b) & 1;
        let xb = (xz >> b) & 1;
        s.push(match (vb, xb) {
            (0, 0) => '0',
            (1, 0) => '1',
            (0, 1) => 'x',
            _ => 'z',
        });
    }
    s
}

fn parse_verilog_bits4(s: &str) -> (u32, u32) {
    let mut val = 0u32;
    let mut xz = 0u32;
    let t = s.trim();
    let n = t.len();
    for (i, ch) in t.chars().enumerate() {
        let bit = n - 1 - i;
        if bit >= 32 { continue; }
        match ch {
            '0' => {}
            '1' => { val |= 1u32 << bit; }
            'x' | 'X' => { xz |= 1u32 << bit; }
            'z' | 'Z' => { val |= 1u32 << bit; xz |= 1u32 << bit; }
            _ => { xz |= 1u32 << bit; }
        }
    }
    (val, xz)
}

#[derive(Clone)]
struct PortSpec {
    name: String,
    total_width: u32,
    val_indices: Vec<(usize, u32)>, // (io_map_idx, limb_width)
    xz_indices: Vec<usize>,
}

fn collect_ports(map: &[(String, usize, bool, u32)]) -> Vec<PortSpec> {
    let mut out: Vec<PortSpec> = Vec::new();
    for (idx, (name, limb, is_xz, lw)) in map.iter().enumerate() {
        if let Some(p) = out.iter_mut().find(|p| p.name == *name) {
            if *is_xz {
                if p.xz_indices.len() <= *limb { p.xz_indices.resize(*limb + 1, 0); }
                p.xz_indices[*limb] = idx;
            } else {
                if p.val_indices.len() <= *limb { p.val_indices.resize(*limb + 1, (0, 0)); }
                p.val_indices[*limb] = (idx, *lw);
                p.total_width = p.val_indices.iter().map(|&(_, w)| w).sum();
            }
        } else {
            let mut ps = PortSpec {
                name: name.clone(),
                total_width: 0,
                val_indices: Vec::new(),
                xz_indices: Vec::new(),
            };
            if *is_xz {
                ps.xz_indices.resize(*limb + 1, 0);
                ps.xz_indices[*limb] = idx;
            } else {
                ps.val_indices.resize(*limb + 1, (0, 0));
                ps.val_indices[*limb] = (idx, *lw);
                ps.total_width = *lw;
            }
            out.push(ps);
        }
    }
    out
}

/// Runs golden `iverilog` + `vvp` behavioral simulation on the exact same cycle-by-cycle
/// stimulus and captures EVERY output port on EVERY cycle!
fn run_golden_vvp(
    verilog_files: &[PathBuf],
    top_module: &str,
    io_in_map: &[(String, usize, bool, u32)],
    io_out_map: &[(String, usize, bool, u32)],
    clk_name: Option<&str>,
    stim: &[Vec<u32>],
    work_dir: &Path,
    defines: &[String],
) -> Result<(Vec<Vec<u32>>, f64), String> {
    std::fs::create_dir_all(work_dir).map_err(|e| e.to_string())?;
    let tb_path = work_dir.join("golden_tb.sv");
    let stim_path = work_dir.join("golden_stim.txt");
    let sim_bin = work_dir.join("golden.vvp");

    let in_ports = collect_ports(io_in_map);
    let out_ports = collect_ports(io_out_map);

    let mut stim_txt = String::new();
    for row in stim {
        for (pi, p) in in_ports.iter().enumerate() {
            if pi > 0 { stim_txt.push(' '); }
            for l in (0..p.val_indices.len()).rev() {
                let (v_idx, lw) = p.val_indices[l];
                let v = row[v_idx];
                let x = p.xz_indices.get(l).map(|&xi| row[xi]).unwrap_or(0);
                stim_txt.push_str(&fmt_verilog_bits4(v, x, lw));
            }
        }
        stim_txt.push('\n');
    }
    std::fs::write(&stim_path, &stim_txt).map_err(|e| e.to_string())?;

    let mut tb = String::new();
    let _ = writeln!(tb, "`timescale 1ns/1ps");
    let _ = writeln!(tb, "module golden_tb;");
    if let Some(clk) = clk_name {
        let _ = writeln!(tb, "  reg {clk} = 1'b0;");
    }
    for p in &in_ports {
        let _ = writeln!(tb, "  reg [{}:0] in_{};", p.total_width.saturating_sub(1), p.name);
    }
    for p in &out_ports {
        let _ = writeln!(tb, "  wire [{}:0] out_{};", p.total_width.saturating_sub(1), p.name);
    }
    let _ = writeln!(tb, "  {} dut (", top_module);
    let mut conns = Vec::new();
    if let Some(clk) = clk_name {
        conns.push(format!("    .{clk}({clk})"));
    }
    for p in &in_ports { conns.push(format!("    .{} (in_{})", p.name, p.name)); }
    for p in &out_ports { conns.push(format!("    .{} (out_{})", p.name, p.name)); }
    let _ = writeln!(tb, "{}", conns.join(",\n"));
    let _ = writeln!(tb, "  );");
    let _ = writeln!(tb, "  integer fd, rc, cyc;");
    let _ = writeln!(tb, "  initial begin");
    let _ = writeln!(tb, "    fd = $fopen(\"{}\", \"r\");", stim_path.display());
    let _ = writeln!(tb, "    for (cyc = 0; cyc < {}; cyc = cyc + 1) begin", stim.len());
    if !in_ports.is_empty() {
        let fmt: Vec<&str> = in_ports.iter().map(|_| "%b").collect();
        let vars: Vec<String> = in_ports.iter().map(|p| format!("in_{}", p.name)).collect();
        let _ = writeln!(tb, "      rc = $fscanf(fd, \"{}\", {});", fmt.join(" "), vars.join(", "));
    }
    let _ = writeln!(tb, "      #1;");
    if !out_ports.is_empty() {
        let fmt: Vec<&str> = out_ports.iter().map(|_| "%b").collect();
        let vars: Vec<String> = out_ports.iter().map(|p| format!("out_{}", p.name)).collect();
        let _ = writeln!(tb, "      $display(\"CYC %0d {}\", cyc, {});", fmt.join(" "), vars.join(", "));
    }
    if let Some(clk) = clk_name {
        let _ = writeln!(tb, "      #4 {clk} = 1'b1; #5 {clk} = 1'b0;");
    } else {
        let _ = writeln!(tb, "      #9;");
    }
    let _ = writeln!(tb, "    end");
    let _ = writeln!(tb, "    $fclose(fd);");
    let _ = writeln!(tb, "    $finish;");
    let _ = writeln!(tb, "  end");
    let _ = writeln!(tb, "endmodule");
    std::fs::write(&tb_path, &tb).map_err(|e| e.to_string())?;

    let mut cmd = Command::new(iverilog_bin());
    cmd.arg("-g2012").arg("-s").arg("golden_tb").arg("-o").arg(&sim_bin);
    for d in defines {
        cmd.arg(format!("-D{d}"));
    }
    cmd.arg(&tb_path);
    for f in verilog_files { cmd.arg(f); }
    let c_out = cmd.output().map_err(|e| format!("iverilog tb failed: {e}"))?;
    if !c_out.status.success() {
        return Err(format!(
            "iverilog golden tb failed:\n{}\n{}",
            String::from_utf8_lossy(&c_out.stdout),
            String::from_utf8_lossy(&c_out.stderr)
        ));
    }

    let t0 = Instant::now();
    let r_out = Command::new(vvp_bin()).arg(&sim_bin).output().map_err(|e| e.to_string())?;
    let vvp_ms = t0.elapsed().as_secs_f64() * 1000.0;
    if !r_out.status.success() {
        let out_tail: Vec<&str> = std::str::from_utf8(&r_out.stdout)
            .unwrap_or("")
            .lines()
            .rev()
            .take(5)
            .collect();
        let out_msg: Vec<&str> = out_tail.into_iter().rev().collect();
        return Err(format!(
            "vvp failed: {} {}",
            String::from_utf8_lossy(&r_out.stderr).trim(),
            out_msg.join(" | ")
        ));
    }

    let stdout = String::from_utf8_lossy(&r_out.stdout);
    let mut golden_rows = Vec::with_capacity(stim.len());
    for line in stdout.lines() {
        if let Some(rest) = line.strip_prefix("CYC ") {
            let toks: Vec<&str> = rest.split_whitespace().collect();
            let mut row = vec![0u32; io_out_map.len()];
            for (pi, p) in out_ports.iter().enumerate() {
                if let Some(&bstr) = toks.get(1 + pi) {
                    let total_len = bstr.len();
                    for l in 0..p.val_indices.len() {
                        let (v_idx, lw) = p.val_indices[l];
                        let bit_lo = l * 32;
                        let end_pos = total_len.saturating_sub(bit_lo);
                        let start_pos = end_pos.saturating_sub(lw as usize);
                        let slice = if start_pos < end_pos && end_pos <= total_len {
                            &bstr[start_pos..end_pos]
                        } else {
                            ""
                        };
                        let (v, x) = parse_verilog_bits4(slice);
                        row[v_idx] = v;
                        if let Some(&xi) = p.xz_indices.get(l) {
                            row[xi] = x;
                        }
                    }
                }
            }
            golden_rows.push(row);
        }
    }
    Ok((golden_rows, vvp_ms))
}

/// Pure-simulation (no `$display` I/O overhead) wall-clock host `vvp` benchmark.
fn bench_raw_vvp(
    verilog_files: &[PathBuf],
    prog: &CompiledProgram,
    clk_name: Option<&str>,
    num_cycles: usize,
    work_dir: &Path,
    defines: &[String],
) -> Result<f64, String> {
    std::fs::create_dir_all(work_dir).map_err(|e| e.to_string())?;
    let tb_path = work_dir.join("bench_tb.sv");
    let sim_bin = work_dir.join("bench.vvp");

    let in_ports = collect_ports(&prog.io_in_map);
    let out_ports = collect_ports(&prog.io_out_map);

    let mut tb = String::new();
    let _ = writeln!(tb, "`timescale 1ns/1ps");
    let _ = writeln!(tb, "module bench_tb;");
    if let Some(clk) = clk_name {
        let _ = writeln!(tb, "  reg {clk} = 1'b0;");
    }
    for p in &in_ports {
        let _ = writeln!(tb, "  reg [{}:0] in_{} = 0;", p.total_width.saturating_sub(1), p.name);
    }
    for p in &out_ports {
        let _ = writeln!(tb, "  wire [{}:0] out_{};", p.total_width.saturating_sub(1), p.name);
    }
    let _ = writeln!(tb, "  {} dut (", prog.top_module);
    let mut conns = Vec::new();
    if let Some(clk) = clk_name { conns.push(format!("    .{clk}({clk})")); }
    for p in &in_ports { conns.push(format!("    .{} (in_{})", p.name, p.name)); }
    for p in &out_ports { conns.push(format!("    .{} (out_{})", p.name, p.name)); }
    let _ = writeln!(tb, "{}", conns.join(",\n"));
    let _ = writeln!(tb, "  );");
    let _ = writeln!(tb, "  integer cyc;");
    let _ = writeln!(tb, "  reg [63:0] rng = 64'h9e3779b97f4a7c15;");
    let _ = writeln!(tb, "  reg [63:0] acc = 64'd0;");
    let _ = writeln!(tb, "  initial begin");
    let _ = writeln!(tb, "    for (cyc = 0; cyc < {num_cycles}; cyc = cyc + 1) begin");
    let _ = writeln!(tb, "      rng = rng ^ (rng << 13); rng = rng ^ (rng >> 7); rng = rng ^ (rng << 17);");
    for p in &in_ports {
        let lname = p.name.to_ascii_lowercase();
        if lname == "rst_n" || lname == "reset_n" {
            let _ = writeln!(tb, "      in_{} = (cyc < 3) ? 1'b0 : 1'b1;", p.name);
        } else if lname == "rst" || lname == "reset" {
            let _ = writeln!(tb, "      in_{} = (cyc < 3) ? 1'b1 : 1'b0;", p.name);
        } else if lname.ends_with("tready") || lname.ends_with("tvalid") {
            let _ = writeln!(tb, "      in_{} = (cyc >= 5);", p.name);
        } else if lname.ends_with("tlast") {
            let _ = writeln!(tb, "      in_{} = (cyc >= 5) && (((cyc - 5) % 30) == 29);", p.name);
        } else {
            let _ = writeln!(tb, "      in_{} = rng;", p.name);
        }
    }
    if let Some(clk) = clk_name {
        let _ = writeln!(tb, "      #5 {clk} = 1'b1;");
        for p in &out_ports {
            let _ = writeln!(tb, "      acc = acc ^ out_{};", p.name);
        }
        let _ = writeln!(tb, "      #5 {clk} = 1'b0;");
    } else {
        let _ = writeln!(tb, "      #10;");
    }
    let _ = writeln!(tb, "    end");
    let _ = writeln!(tb, "    $display(\"BENCH_DONE acc=%0h\", acc);");
    let _ = writeln!(tb, "    $finish;");
    let _ = writeln!(tb, "  end");
    let _ = writeln!(tb, "endmodule");
    std::fs::write(&tb_path, &tb).map_err(|e| e.to_string())?;

    let mut cmd = Command::new(iverilog_bin());
    cmd.arg("-g2012").arg("-s").arg("bench_tb").arg("-o").arg(&sim_bin);
    for d in defines {
        cmd.arg(format!("-D{d}"));
    }
    cmd.arg(&tb_path);
    for f in verilog_files { cmd.arg(f); }
    let c_out = cmd.output().map_err(|e| e.to_string())?;
    if !c_out.status.success() {
        return Err(format!("bench iverilog failed: {}", String::from_utf8_lossy(&c_out.stderr)));
    }
    let t0 = Instant::now();
    let r_out = Command::new(vvp_bin()).arg(&sim_bin).output().map_err(|e| e.to_string())?;
    let elapsed_s = t0.elapsed().as_secs_f64();
    if !r_out.status.success() {
        return Err(format!("bench vvp failed: {}", String::from_utf8_lossy(&r_out.stderr)));
    }
    Ok((num_cycles as f64) / elapsed_s.max(1e-9))
}

fn write_atomic(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let tmp = path.with_extension(format!("tmp.{}", std::process::id()));
    std::fs::write(&tmp, bytes).map_err(|e| format!("Failed writing {}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        format!("Failed committing {}: {e}", path.display())
    })
}

fn write_cmd_files(out_dir: &Path, stem: &str, cmds: &[[u32; 4]]) -> Result<(), String> {
    let mut cmd_hex = String::new();
    let mut cmd_bin: Vec<u8> = Vec::with_capacity(cmds.len() * 16);
    for &[w0_lo, w0_hi, w1_lo, w1_hi] in cmds {
        let _ = writeln!(cmd_hex, "{w1_hi:08x}{w1_lo:08x}{w0_hi:08x}{w0_lo:08x}");
        cmd_bin.extend_from_slice(&w0_lo.to_le_bytes());
        cmd_bin.extend_from_slice(&w0_hi.to_le_bytes());
        cmd_bin.extend_from_slice(&w1_lo.to_le_bytes());
        cmd_bin.extend_from_slice(&w1_hi.to_le_bytes());
    }
    write_atomic(&out_dir.join(format!("{stem}.hex")), cmd_hex.as_bytes())?;
    write_atomic(&out_dir.join(format!("{stem}.bin")), &cmd_bin)?;
    Ok(())
}

/// Emits SVVP AXI-Stream / multi-channel AXI-HP DMA hardware images for Vivado 2025.2 XSim & PYNQ/RFSoC.
/// Consumes ONE authoritative `ExecutionPlan` (ZERO silent cycle truncation!):
/// - Mode 0 Resident (`CMD_RUN` when `tail_cycles == 0 && full_batches <= 65535`, or bank-0 `CMD_RUN_PAGE`
///   sequence when `tail_cycles > 0 || full_batches > 65535`)
/// - Mode 1 Paged (`CMD_RUN_PAGE` Bank 0/1 streaming)
/// - 1 or 4 parallel command channels (`cmds.bin` + `cmds_ch0..3.bin`)
/// - DDR DUT Memory Portal (`ddr_init.bin` + `CMD_SET_DDR_BASE`)
fn emit_hw_artifacts(
    out_dir: &Path,
    prog: &CompiledProgram,
    plan: &ExecutionPlan,
    stim: &[Vec<u32>],
    imem_depth: usize,
    num_cmd_channels: usize,
    run_res: &RunResult,
    verified_golden: Option<&[Vec<u32>]>,
) -> Result<(), String> {
    std::fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    if stim.len() != plan.total_cycles {
        return Err(format!(
            "Artifact emission cycle mismatch: stim.len()={} != plan.total_cycles={}",
            stim.len(),
            plan.total_cycles
        ));
    }

    // Remove stale optional files from previous runs in the same output directory.
    for ch in 0..4 {
        let _ = std::fs::remove_file(out_dir.join(format!("cmds_ch{ch}.bin")));
        let _ = std::fs::remove_file(out_dir.join(format!("cmds_ch{ch}.hex")));
    }
    let _ = std::fs::remove_file(out_dir.join("ddr_init.bin"));
    let _ = std::fs::remove_file(out_dir.join("ddr_init.hex"));

    let num_ch = if num_cmd_channels > 1 && prog.grid_y % num_cmd_channels == 0 {
        num_cmd_channels
    } else {
        1
    };
    let rows_per_ch = (prog.grid_y / num_ch).max(1);

    let total_cycles = plan.total_cycles;
    let batch_cycles = plan.full_batch_cycles;
    let num_batches = plan.total_batches;
    let has_ddr_mem = plan.has_ddr_mem;
    let is_paged = plan.is_paged;
    let page_len = plan.page_len;
    let num_pages = plan.num_pages;

    let batch_stim_words = plan.full_batch_cycles * plan.stim_words_per_cycle;
    let batch_trace_words = plan.full_batch_cycles * plan.trace_words_per_cycle;
    let batch_steps = plan.full_batch_cycles * prog.prog_len;

    // Helper: append command to global `cmds` AND appropriate channel stream(s) `ch_cmds[0..num_ch]`
    let mut cmds: Vec<[u32; 4]> = Vec::new();
    let mut ch_cmds: Vec<Vec<[u32; 4]>> = vec![Vec::new(); num_ch];
    let push_bcast = |w: [u32; 4], cmds: &mut Vec<[u32; 4]>, ch_cmds: &mut [Vec<[u32; 4]>]| {
        cmds.push(w);
        for c in ch_cmds.iter_mut() {
            c.push(w);
        }
    };
    let push_lane = |lid: usize, w: [u32; 4], cmds: &mut Vec<[u32; 4]>, ch_cmds: &mut [Vec<[u32; 4]>]| {
        cmds.push(w);
        let row = lid / prog.grid_x;
        let ch = (row / rows_per_ch).min(num_ch - 1);
        ch_cmds[ch].push(w);
    };

    let nop_insn = encode(OP_NOP, crate::schedule::RF_DISCARD_SLOT, 0, 0, 0, 0);
    let mk_imem_cmd = |addr: usize, lid_u: u32, insn: Insn72| -> [u32; 4] {
        [
            ((addr as u32) & 0xffff) | (((insn.hi as u32) & 0xff) << 16),
            ((CMD_WRITE_IMEM as u32) << 24) | lid_u,
            insn.lo as u32,
            (insn.lo >> 32) as u32,
        ]
    };
    let warmup_u = (prog.warmup_steps as u32) & 0xff;

    // 1. Emit initial RF, SHMEM, and optional DDR portal config ONCE before execution!
    for lp in &prog.lanes {
        let lid = lp.lane_id;
        let lid_u = (lid as u32) & 0xffff;
        for &(slot, val) in &lp.init_rf {
            push_lane(
                lid,
                [(slot as u32) & 0xffff, ((CMD_WRITE_RF as u32) << 24) | lid_u, val, 0],
                &mut cmds,
                &mut ch_cmds,
            );
        }
        for &(addr, val) in &lp.init_shmem {
            push_lane(
                lid,
                [(addr as u32) & 0xffff, ((CMD_WRITE_SHMEM as u32) << 24) | lid_u, val, 0],
                &mut cmds,
                &mut ch_cmds,
            );
        }
    }
    if has_ddr_mem {
        // Broadcast `CMD_SET_DDR_BASE` matching the SVVP RTL DDR portal:
        //   w0_lo = rd_cnt | (wr_cnt << 8), w0_hi = (CMD_SET_DDR_BASE << 24) | 0xFFFF,
        //   w1_lo = ddr_base (0 placeholder; driver patches physical CMA base!), w1_hi = ddr_phase1_len.
        push_bcast(
            [
                ((prog.ddr_rd_cnt as u32) & 0xff) | (((prog.ddr_wr_cnt as u32) & 0xff) << 8),
                ((CMD_SET_DDR_BASE as u32) << 24) | (LANE_BROADCAST as u32),
                0u32,
                (prog.ddr_phase1_len as u32) & 0xffff,
            ],
            &mut cmds,
            &mut ch_cmds,
        );
    }

    if !is_paged {
        // Mode 0 Resident: broadcast-clear active IMEM (`0..prog_len`) to NOP, load non-NOPs!
        for addr in 0..prog.prog_len {
            push_bcast(
                mk_imem_cmd(addr, LANE_BROADCAST as u32, nop_insn),
                &mut cmds,
                &mut ch_cmds,
            );
        }
        for lp in &prog.lanes {
            let lid = lp.lane_id;
            let lid_u = (lid as u32) & 0xffff;
            for (addr, &insn) in lp.insns.iter().enumerate() {
                if decode_op(insn) == OP_NOP {
                    continue;
                }
                push_lane(
                    lid,
                    mk_imem_cmd(addr, lid_u, insn),
                    &mut cmds,
                    &mut ch_cmds,
                );
            }
        }
        if plan.tail_cycles == 0 && plan.full_batches <= (u16::MAX as usize) {
            // Fast single-command resident run (`w0_lo[23:16] = warmup_steps`)!
            push_bcast(
                [
                    ((prog.prog_len as u32) & 0xffff) | (warmup_u << 16),
                    ((CMD_RUN as u32) << 24) | ((batch_stim_words as u32) & 0xffff),
                    batch_steps as u32,
                    ((batch_trace_words as u32) << 16) | ((plan.full_batches as u32) & 0xffff),
                ],
                &mut cmds,
                &mut ch_cmds,
            );
        } else {
            // Exact full batches + tail batch via Bank-0 `CMD_RUN_PAGE` (ZERO cycle truncation, ZERO IMEM reload!).
            let mut sizes: Vec<usize> = vec![plan.full_batch_cycles; plan.full_batches];
            if plan.tail_cycles > 0 {
                sizes.push(plan.tail_cycles);
            }
            let total_chunks = sizes.len();
            for (ci, b_cyc) in sizes.into_iter().enumerate() {
                let b_stim = b_cyc * plan.stim_words_per_cycle;
                let b_trace = b_cyc * plan.trace_words_per_cycle;
                let b_steps = b_cyc * prog.prog_len;
                let mut pflags: u32 = PAGE_FLAG_FIRST | PAGE_FLAG_LAST;
                if ci == 0 { pflags |= PAGE_FLAG_RESET_HASH; }
                if ci + 1 == total_chunks { pflags |= PAGE_FLAG_FINAL | PAGE_FLAG_FINAL_CYCLE; }
                if prog.ddr_wr_cnt > 0 && prog.ddr_rd_cnt == 0 {
                    pflags |= PAGE_FLAG_DDR_WR;
                }
                push_bcast(
                    [
                        ((prog.prog_len as u32) & 0xffff) | (warmup_u << 16),
                        ((CMD_RUN_PAGE as u32) << 24) | (pflags & 0xffff),
                        ((b_trace as u32) << 16) | ((b_stim as u32) & 0xffff),
                        b_steps as u32,
                    ],
                    &mut cmds,
                    &mut ch_cmds,
                );
            }
        }
    } else {
        // Mode 1 Paged: pre-extract per-page non-NOP 72-bit instruction packets and stream Bank 0/1 pages!
        let mut page_writes: Vec<Vec<(usize, usize, Insn72)>> = vec![Vec::new(); num_pages];
        for lp in &prog.lanes {
            for (addr, &insn) in lp.insns.iter().enumerate() {
                if decode_op(insn) == OP_NOP {
                    continue;
                }
                let pg = addr / page_len;
                let off = addr % page_len;
                if pg < num_pages {
                    page_writes[pg].push((lp.lane_id, off, insn));
                }
            }
        }
        let ddr_rd_page = if prog.ddr_rd_cnt > 0 && prog.ddr_phase1_len > 0 {
            Some((prog.ddr_phase1_len - 1) / page_len)
        } else {
            None
        };

        for cyc in 0..total_cycles {
            for pg in 0..num_pages {
                let bank = pg & 1;
                let bank_base = bank * page_len;
                let plen = (prog.prog_len - pg * page_len).min(page_len).max(1);
                for off in 0..plen {
                    push_bcast(
                        mk_imem_cmd(bank_base + off, LANE_BROADCAST as u32, nop_insn),
                        &mut cmds,
                        &mut ch_cmds,
                    );
                }
                for &(lid, off, insn) in &page_writes[pg] {
                    push_lane(
                        lid,
                        mk_imem_cmd(bank_base + off, (lid as u32) & 0xffff, insn),
                        &mut cmds,
                        &mut ch_cmds,
                    );
                }
                let mut pflags: u32 = 0;
                if bank != 0 { pflags |= PAGE_FLAG_BANK; }
                if pg == 0 { pflags |= PAGE_FLAG_FIRST; }
                if pg + 1 == num_pages { pflags |= PAGE_FLAG_LAST; }
                if cyc == 0 && pg == 0 { pflags |= PAGE_FLAG_RESET_HASH; }
                if cyc + 1 == total_cycles && pg + 1 == num_pages { pflags |= PAGE_FLAG_FINAL; }
                if cyc + 1 == total_cycles { pflags |= PAGE_FLAG_FINAL_CYCLE; }
                if ddr_rd_page == Some(pg) { pflags |= PAGE_FLAG_DDR_RD; }
                if pg + 1 == num_pages && prog.ddr_wr_cnt > 0 { pflags |= PAGE_FLAG_DDR_WR; }

                push_bcast(
                    [
                        ((plen as u32) & 0xffff) | (warmup_u << 16),
                        ((CMD_RUN_PAGE as u32) << 24) | (pflags & 0xffff),
                        ((batch_trace_words as u32) << 16) | ((batch_stim_words as u32) & 0xffff),
                        plen as u32,
                    ],
                    &mut cmds,
                    &mut ch_cmds,
                );
            }
        }
    }

    write_cmd_files(out_dir, "cmds", &cmds)?;
    if num_ch > 1 {
        for (ch, cvec) in ch_cmds.iter().enumerate() {
            write_cmd_files(out_dir, &format!("cmds_ch{ch}"), cvec)?;
        }
    }

    // 2. Emit DDR initial image (`ddr_init.hex` + `ddr_init.bin`) when DDR portal is active
    let mut ddr_hex = String::new();
    let mut ddr_bin: Vec<u8> = Vec::with_capacity(prog.ddr_init_words.len() * 4);
    for &w in &prog.ddr_init_words {
        let _ = writeln!(ddr_hex, "{w:08x}");
        ddr_bin.extend_from_slice(&w.to_le_bytes());
    }
    if has_ddr_mem || !prog.ddr_init_words.is_empty() {
        write_atomic(&out_dir.join("ddr_init.hex"), ddr_hex.as_bytes())?;
        write_atomic(&out_dir.join("ddr_init.bin"), &ddr_bin)?;
    }

    // 3. Emit continuous 32-bit stimulus stream (`stim.hex` + `stim.bin`)
    let mut stim_words: Vec<u32> = Vec::with_capacity(plan.expected_stim_words);
    for row in stim {
        stim_words.extend_from_slice(row);
    }
    assert_eq!(stim_words.len(), plan.expected_stim_words);
    let mut stim_hex = String::new();
    let mut stim_bin: Vec<u8> = Vec::with_capacity(stim_words.len() * 4);
    for &w in &stim_words {
        let _ = writeln!(stim_hex, "{w:08x}");
        stim_bin.extend_from_slice(&w.to_le_bytes());
    }
    write_atomic(&out_dir.join("stim.hex"), stim_hex.as_bytes())?;
    write_atomic(&out_dir.join("stim.bin"), &stim_bin)?;

    // 4. Emit continuous 32-bit expected trace stream (`expected_trace.hex` + `expected_trace.bin`)
    //    Uses golden `iverilog`/`vvp` reference outputs whenever verified!
    let trace_src: &[Vec<u32>] = verified_golden.unwrap_or(&run_res.outputs);
    let mut trace_words: Vec<u32> = Vec::with_capacity(plan.expected_trace_words);
    for row in trace_src {
        trace_words.extend_from_slice(row);
    }
    assert_eq!(trace_words.len(), plan.expected_trace_words);
    let mut tr_hex = String::new();
    let mut tr_bin: Vec<u8> = Vec::with_capacity(trace_words.len() * 4);
    for &w in &trace_words {
        let _ = writeln!(tr_hex, "{w:08x}");
        tr_bin.extend_from_slice(&w.to_le_bytes());
    }
    write_atomic(&out_dir.join("expected_trace.hex"), tr_hex.as_bytes())?;
    write_atomic(&out_dir.join("expected_trace.bin"), &tr_bin)?;

    // 5. Emit `sim_meta.vh` & SVVP `program.json` (with `hardware_descriptor` + `execution_constraints`!)
    let ch_lens: [usize; 4] = [
        ch_cmds.first().map_or(0, |v| v.len()),
        ch_cmds.get(1).map_or(0, |v| v.len()),
        ch_cmds.get(2).map_or(0, |v| v.len()),
        ch_cmds.get(3).map_or(0, |v| v.len()),
    ];
    let meta = format!(
        "localparam integer GRID_X = {};\n\
         localparam integer GRID_Y = {};\n\
         localparam integer NUM_LANES = {};\n\
         localparam integer INSTANCES = {};\n\
         localparam integer PROG_LEN = {};\n\
         localparam integer IMEM_DEPTH = {};\n\
         localparam integer TORUS_HOP_LAT = {};\n\
         localparam integer IS_PAGED = {};\n\
         localparam integer PAGE_LEN = {};\n\
         localparam integer NUM_PAGES = {};\n\
         localparam integer NUM_CMD_CH = {};\n\
         localparam integer BATCH_CYCLES = {};\n\
         localparam integer NUM_BATCHES = {};\n\
         localparam integer TAIL_CYCLES = {};\n\
         localparam integer TOTAL_CYCLES = {};\n\
         localparam integer NUM_CMDS = {};\n\
         localparam integer NUM_CMDS_CH0 = {};\n\
         localparam integer NUM_CMDS_CH1 = {};\n\
         localparam integer NUM_CMDS_CH2 = {};\n\
         localparam integer NUM_CMDS_CH3 = {};\n\
         localparam integer HAS_DDR_MEM = {};\n\
         localparam integer DDR_INIT_WORDS = {};\n\
         localparam integer NUM_STIM = {};\n\
         localparam integer NUM_TRACE = {};\n\
         localparam [63:0] EXPECTED_HASH = 64'h{:016x};\n",
        prog.grid_x,
        prog.grid_y,
        prog.num_lanes,
        prog.instances,
        prog.prog_len,
        imem_depth,
        prog.torus_hop_lat,
        if is_paged { 1 } else { 0 },
        page_len,
        num_pages,
        num_ch,
        batch_cycles,
        num_batches,
        plan.tail_cycles,
        total_cycles,
        cmds.len(),
        ch_lens[0],
        ch_lens[1],
        ch_lens[2],
        ch_lens[3],
        if has_ddr_mem { 1 } else { 0 },
        prog.ddr_init_words.len(),
        stim_words.len(),
        trace_words.len(),
        run_res.lane0_trace_hash
    );
    write_atomic(&out_dir.join("sim_meta.vh"), meta.as_bytes())?;

    let ch_json: String = (0..num_ch)
        .map(|c| ch_cmds[c].len().to_string())
        .collect::<Vec<_>>()
        .join(", ");
    let ref_source = if verified_golden.is_some() {
        "iverilog_vvp"
    } else {
        "exec_sim_unverified"
    };
    let fmt_io_map = |m: &[(String, usize, bool, u32)]| -> String {
        m.iter()
            .map(|(n, l, x, w)| format!("[\"{}\", {}, {}, {}]", n, l, x, w))
            .collect::<Vec<_>>()
            .join(", ")
    };
    let io_in_json = fmt_io_map(&prog.io_in_map);
    let io_out_json = fmt_io_map(&prog.io_out_map);
    let json = format!(
        "{{\n\
           \"isa_version\": {},\n\
           \"mode\": \"{}\",\n\
           \"top_module\": \"{}\",\n\
           \"four_state\": {},\n\
           \"io_in_map\": [{}],\n\
           \"io_out_map\": [{}],\n\
           \"instances\": {},\n\
           \"grid_x\": {},\n\
           \"grid_y\": {},\n\
           \"num_lanes\": {},\n\
           \"prog_len\": {},\n\
           \"imem_depth\": {},\n\
           \"torus_hop_lat\": {},\n\
           \"imem_page_len\": {},\n\
           \"num_pages\": {},\n\
           \"num_cmd_channels\": {},\n\
           \"num_cmds_ch\": [{}],\n\
           \"has_ddr_mem\": {},\n\
           \"ddr_init_words\": {},\n\
           \"ddr_rd_cnt\": {},\n\
           \"ddr_wr_cnt\": {},\n\
           \"ddr_phase1_len\": {},\n\
           \"total_sends\": {},\n\
           \"total_hops\": {},\n\
           \"total_spills\": {},\n\
           \"batch_cycles\": {},\n\
           \"num_batches\": {},\n\
           \"tail_cycles\": {},\n\
           \"total_cycles\": {},\n\
           \"num_cmds\": {},\n\
           \"num_stim\": {},\n\
           \"num_trace\": {},\n\
           \"expected_hash\": \"0x{:016x}\",\n\
           \"hardware_descriptor\": {{\n\
             \"isa_version\": {},\n\
             \"insn_bits\": 72,\n\
             \"grid_rows\": {},\n\
             \"grid_cols\": {},\n\
             \"bidir_x\": {},\n\
             \"bidir_y\": {},\n\
             \"num_lanes\": {},\n\
             \"imem_depth\": {},\n\
             \"bank_offset\": {},\n\
             \"hop_latency\": {},\n\
             \"warmup_steps\": {},\n\
             \"cmd_channels\": {},\n\
             \"h_alu\": {},\n\
             \"h_arr_ld\": {},\n\
             \"h_mul\": {},\n\
             \"io_batch_cap\": {},\n\
             \"io_usable_words\": {},\n\
             \"ddr_portal_cap\": {}\n\
           }},\n\
           \"execution_constraints\": {{\n\
             \"max_cycles_per_batch\": {},\n\
             \"ddr_requires_single_cycle_batch\": {},\n\
             \"paged_requires_single_cycle_batch\": {},\n\
             \"full_batch_cycles\": {},\n\
             \"full_batches\": {},\n\
             \"tail_cycles\": {},\n\
             \"total_batches\": {},\n\
             \"total_cycles\": {},\n\
             \"stim_words_per_cycle\": {},\n\
             \"trace_words_per_cycle\": {},\n\
             \"expected_stim_words\": {},\n\
             \"expected_trace_words\": {}\n\
           }},\n\
           \"verification\": {{\n\
             \"reference_source\": \"{}\",\n\
             \"trap_code\": {}\n\
           }}\n\
         }}\n",
        ISA_VERSION,
        if is_paged { "paged" } else { "resident" },
        prog.top_module,
        prog.four_state,
        io_in_json,
        io_out_json,
        prog.instances,
        prog.grid_x,
        prog.grid_y,
        prog.num_lanes,
        prog.prog_len,
        imem_depth,
        prog.torus_hop_lat,
        page_len,
        num_pages,
        num_ch,
        ch_json,
        has_ddr_mem,
        prog.ddr_init_words.len(),
        prog.ddr_rd_cnt,
        prog.ddr_wr_cnt,
        prog.ddr_phase1_len,
        prog.total_sends,
        prog.total_hops,
        prog.total_spills,
        batch_cycles,
        num_batches,
        plan.tail_cycles,
        total_cycles,
        cmds.len(),
        stim_words.len(),
        trace_words.len(),
        run_res.lane0_trace_hash,
        // hardware_descriptor
        ISA_VERSION,
        prog.grid_y,
        prog.grid_x,
        prog.bidir_x,
        prog.bidir_y,
        prog.num_lanes,
        imem_depth,
        imem_depth / 2,
        prog.torus_hop_lat,
        prog.warmup_steps,
        num_ch,
        prog.hazard_alu,
        H_ARR_LD_DEFAULT,
        H_MUL_DEFAULT,
        IO_BATCH_CAP,
        IO_USABLE_WORDS,
        DDR_PORTAL_CAP,
        // execution_constraints
        plan.max_cycles_per_batch,
        plan.ddr_requires_single_cycle_batch,
        plan.paged_requires_single_cycle_batch,
        plan.full_batch_cycles,
        plan.full_batches,
        plan.tail_cycles,
        plan.total_batches,
        plan.total_cycles,
        plan.stim_words_per_cycle,
        plan.trace_words_per_cycle,
        plan.expected_stim_words,
        plan.expected_trace_words,
        // verification
        ref_source,
        run_res.lane0_trap_code
    );
    write_atomic(&out_dir.join("program.json"), json.as_bytes())?;

    Ok(())
}

fn default_target_for_lanes(p: usize) -> TargetDescriptor {
    if p >= 80 {
        TARGET_RFSOC4X2_80C
    } else if p >= 32 {
        TARGET_RFSOC4X2
    } else if p >= 8 {
        TARGET_PYNQ_Z2
    } else {
        TARGET_ARTIX7
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        usage();
        std::process::exit(1);
    }
    let subcmd = args[0].as_str();
    if !matches!(subcmd, "compile" | "verify" | "bench") {
        eprintln!("ERROR: unknown subcommand `{subcmd}` (expected: compile, verify, or bench)");
        usage();
        std::process::exit(1);
    }
    let mut files: Vec<PathBuf> = Vec::new();
    let mut target_opt: Option<TargetDescriptor> = None;
    let mut top: Option<String> = None;
    let mut clk: Option<String> = None;
    let mut num_lanes_opt: Option<usize> = None;
    let mut instances: usize = 1;
    let mut imem_depth_opt: Option<usize> = None;
    let mut hop_lat_opt: Option<usize> = None;
    let mut bidir_x_opt: Option<bool> = None;
    let mut bidir_y_opt: Option<bool> = None;
    let mut cmd_channels_opt: Option<usize> = None;
    let mut four_state = false;
    let mut cycles: usize = 64;
    let mut stim_mode = "default".to_string();
    let mut out_dir: Option<PathBuf> = None;
    let mut vcd_path: Option<PathBuf> = None;
    let mut opt_cfg = OptConfig::default();
    let mut hazard_alu: usize = H_ALU_DEFAULT;
    let mut enable_cone_split = true;
    let mut enable_torus_opt = true;
    let mut run_ablation = false;
    let mut show_profile = false;
    let mut defines: Vec<String> = Vec::new();

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--target" => {
                i += 1;
                let tname = args.get(i).map(|s| s.as_str()).unwrap_or("");
                match target_by_name(tname) {
                    Some(td) => target_opt = Some(td),
                    None => {
                        eprintln!("Unknown --target `{tname}` (expected: rfsoc4x2, rfsoc4x2_8k, rfsoc4x2_80c, pynq_z2, artix7)");
                        std::process::exit(1);
                    }
                }
            }
            "--top" => { i += 1; top = args.get(i).cloned(); }
            "--clk" => { i += 1; clk = args.get(i).cloned(); }
            "-D" => { i += 1; if let Some(d) = args.get(i) { defines.push(d.clone()); } }
            s if s.starts_with("-D") && s.len() > 2 => { defines.push(s[2..].to_string()); }
            "-p" | "--lanes" => { i += 1; num_lanes_opt = Some(parse_usize_arg("--lanes", args.get(i), 1)); }
            "--instances" | "--pack-threads" => {
                i += 1;
                instances = parse_usize_arg("--instances", args.get(i), 1);
            }
            "--imem-depth" => { i += 1; imem_depth_opt = Some(parse_usize_arg("--imem-depth", args.get(i), 1)); }
            "--hop-lat" => { i += 1; hop_lat_opt = Some(parse_usize_arg("--hop-lat", args.get(i), 1)); }
            "--bidir-x" => { i += 1; bidir_x_opt = args.get(i).map(|s| s != "0" && s != "false"); }
            "--bidir-y" => { i += 1; bidir_y_opt = args.get(i).map(|s| s != "0" && s != "false"); }
            "--cmd-channels" => {
                i += 1;
                let ch = parse_usize_arg("--cmd-channels", args.get(i), 1);
                if !matches!(ch, 1 | 2 | 4) {
                    eprintln!("ERROR: unsupported --cmd-channels `{ch}` (expected 1, 2, or 4)");
                    std::process::exit(1);
                }
                cmd_channels_opt = Some(ch);
            }
            "--ddr-mem-threshold" => {
                i += 1;
                opt_cfg.ddr_mem_threshold = Some(parse_usize_arg("--ddr-mem-threshold", args.get(i), 1));
            }
            "--four-state" | "--4state" => { four_state = true; }
            "--cycles" => { i += 1; cycles = parse_usize_arg("--cycles", args.get(i), 1); }
            "--stim-mode" => { i += 1; stim_mode = args.get(i).cloned().unwrap_or_else(|| "default".into()); }
            "--out-dir" => { i += 1; out_dir = args.get(i).map(PathBuf::from); }
            "--vcd" => { i += 1; vcd_path = args.get(i).map(PathBuf::from); }
            "--no-dag-opt" => { opt_cfg.enable_dag_opt = false; }
            "--no-lut3" => { opt_cfg.enable_lut3_pack = false; opt_cfg.enable_lut4_pack = false; }
            "--no-lut4" => { opt_cfg.enable_lut4_pack = false; }
            "--no-mux-tree" => { opt_cfg.enable_mux_tree = false; }
            "--no-cone-split" => { enable_cone_split = false; }
            "--no-torus-opt" => { enable_torus_opt = false; }
            "--hazard-alu" => { i += 1; hazard_alu = parse_usize_arg("--hazard-alu", args.get(i), 1); }
            "--ablation" => { run_ablation = true; }
            "--profile" => { show_profile = true; }
            s if s.starts_with('-') => { eprintln!("Unknown flag: {s}"); std::process::exit(1); }
            s => files.push(PathBuf::from(s)),
        }
        i += 1;
    }
    if files.is_empty() {
        usage();
        std::process::exit(1);
    }

    let tmp_ns = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let tmp_base = PathBuf::from(format!("/tmp/svvp_cc_{}_{}", std::process::id(), tmp_ns));
    let _ = std::fs::create_dir_all(&tmp_base);
    let tmp_vvp = tmp_base.join("design.vvp");

    let (vvp_text, iverilog_ms) = match compile_verilog_to_vvp(&files, &tmp_vvp, top.as_deref(), &defines) {
        Ok(x) => x,
        Err(e) => { eprintln!("ERROR: {e}"); std::process::exit(1); }
    };

    let t_cc = Instant::now();
    let vvp_prog = match parse_vvp(&vvp_text) {
        Ok(p) => p,
        Err(e) => { eprintln!("PARSE ERROR: {e}"); std::process::exit(1); }
    };
    let lowered = match lower_vvp(&vvp_prog, top.as_deref(), clk.as_deref(), four_state) {
        Ok(d) => d,
        Err(e) => { eprintln!("LOWER ERROR: {e}"); std::process::exit(1); }
    };

    if subcmd == "bench" {
        let d32 = lower_and_optimize_32(&lowered, opt_cfg);
        let lower_opt_ms = t_cc.elapsed().as_secs_f64() * 1000.0;
        let mut ref_prog = None;
        let mut results = Vec::new();
        for &p in &[1usize, 2, 4, 6, 8, 12, 16, 32, 48, 64] {
            let ts = Instant::now();
            let mut sc = SchedConfig::for_lanes(p);
            sc.hazard_alu = hazard_alu;
            sc.torus_hop_lat = hop_lat_opt.unwrap_or_else(|| default_target_for_lanes(p).hop_lat);
            sc.enable_cone_split = enable_cone_split;
            sc.enable_torus_opt = enable_torus_opt;
            match schedule_torus(&d32, sc) {
                Ok(comp) => {
                    let sched_ms = ts.elapsed().as_secs_f64() * 1000.0;
                    if ref_prog.is_none() { ref_prog = Some(comp.clone()); }
                    results.push((p, Ok((comp, sched_ms))));
                }
                Err(e) => results.push((p, Err(e))),
            }
        }
        let ref_p = ref_prog.expect("Design did not fit at any lane count P in 1..=64");
        let raw_vvp_hz = match bench_raw_vvp(&files, &ref_p, lowered.clk_name.as_deref(), cycles, &tmp_base, &defines) {
            Ok(hz) => hz,
            Err(e) => { eprintln!("BENCH ERROR: {e}"); std::process::exit(1); }
        };
        println!(
            "BENCH top={} 4state={} raw32={} bal32={} lut3_opt={} fused={} depth={}->{} regs32={} arrays={} ddr_arrays={} iverilog_ms={:.2} raw_vvp_khz={:.2}",
            d32.top_module,
            four_state,
            d32.stats.raw_32_nodes,
            d32.stats.after_cse_balance,
            d32.stats.after_lut3_pack,
            d32.stats.lut3_fused_nodes,
            d32.stats.crit_depth_before,
            d32.stats.crit_depth_after,
            d32.regs.len(),
            d32.arrays.len(),
            d32.ddr_arrays.len(),
            iverilog_ms,
            raw_vvp_hz / 1000.0
        );
        for (p, r) in results {
            match r {
                Ok((comp, sched_ms)) => {
                    let total_active: usize = comp.lanes.iter().map(|l| l.active_ops).sum();
                    let peak_rf: usize = comp.lanes.iter().map(|l| l.peak_rf_slots).max().unwrap_or(0);
                    let util = 100.0 * (total_active as f64) / ((comp.prog_len * comp.num_lanes).max(1) as f64);
                    println!(
                        "  P={:2} ({}x{}): prog_len={:4} sends={:4} hops={:4} spills={:2} active={:5} util={:4.1}% peak_rf={:3} cc_ms={:.2}",
                        p, comp.grid_x, comp.grid_y, comp.prog_len, comp.total_sends, comp.total_hops, comp.total_spills, total_active, util, peak_rf, lower_opt_ms + sched_ms
                    );
                }
                Err(e) => println!("  P={:2}: N/A ({e})", p),
            }
        }
        if run_ablation {
            println!("  ABLATION (P=64, 8x8 torus):");
            let base = OptConfig::default();
            let configs = [
                ("1) No DAG opt, No LUT, H=8",           OptConfig { enable_dag_opt: false, enable_lut3_pack: false, enable_lut4_pack: false, enable_mux_tree: false, ..base }, 8, false, false, false),
                ("2) +CSE & Tree Balance (H=4)",         OptConfig { enable_dag_opt: true,  enable_lut3_pack: false, enable_lut4_pack: false, enable_mux_tree: false, ..base }, 4, false, false, false),
                ("3) +LUT3 Cone Packing (H=4)",           OptConfig { enable_dag_opt: true,  enable_lut3_pack: true,  enable_lut4_pack: false, enable_mux_tree: false, ..base }, 4, false, false, false),
                ("4) +3-Tap Bypass (H=2)",                OptConfig { enable_dag_opt: true,  enable_lut3_pack: true,  enable_lut4_pack: false, enable_mux_tree: false, ..base }, 2, false, false, false),
                ("5) +Cone Factor/Split",                 OptConfig { enable_dag_opt: true,  enable_lut3_pack: true,  enable_lut4_pack: false, enable_mux_tree: false, ..base }, 2, true,  false, false),
                ("6) +Unidir Torus 2-Opt + Mux Balance",  OptConfig { enable_dag_opt: true,  enable_lut3_pack: true,  enable_lut4_pack: false, enable_mux_tree: true,  ..base }, 2, true,  true,  false),
                ("7) +LUT4 + Bidir DOR (SVVP full)",      OptConfig { enable_dag_opt: true,  enable_lut3_pack: true,  enable_lut4_pack: true,  enable_mux_tree: true,  ..base }, 2, true,  true,  true),
            ];
            for (label, oc, h, cs, topt, bidir) in configs {
                let da = lower_and_optimize_32(&lowered, oc);
                let mut sc = SchedConfig::for_lanes(64);
                sc.hazard_alu = h;
                sc.bidir_x = bidir;
                sc.bidir_y = bidir;
                sc.torus_hop_lat = hop_lat_opt.unwrap_or(TORUS_HOP_LAT_RFSOC);
                sc.enable_cone_split = cs;
                sc.enable_torus_opt = topt;
                if let Ok(c) = schedule_torus(&da, sc) {
                    let active: usize = c.lanes.iter().map(|l| l.active_ops).sum();
                    let util = 100.0 * (active as f64) / ((c.prog_len * c.num_lanes).max(1) as f64);
                    println!(
                        "    {:40} | ops32={:5} depth={:3} prog_len={:4} hops={:4} util={:4.1}%",
                        label, da.stats.after_lut3_pack, da.stats.crit_depth_after, c.prog_len, c.total_hops, util
                    );
                }
            }
        }
        let _ = std::fs::remove_dir_all(&tmp_base);
        return;
    }

    // Resolve single-source TargetDescriptor (NEVER infer hop latency from IMEM depth!)
    let td = if let Some(t) = target_opt {
        t
    } else {
        default_target_for_lanes(num_lanes_opt.unwrap_or(6))
    };
    let num_lanes = num_lanes_opt.unwrap_or_else(|| td.num_lanes());

    // Set on-chip SHMEM budget according to total cores (when user did not override threshold)
    opt_cfg.max_onchip_shmem_words = num_lanes.saturating_mul(crate::schedule::SHMEM_USABLE_ADDRS);
    let base_d32 = lower_and_optimize_32(&lowered, opt_cfg);
    let d32 = if instances > 1 {
        replicate_design32(&base_d32, instances)
    } else {
        base_d32
    };

    let imem_depth = imem_depth_opt.unwrap_or(td.imem_depth);
    let torus_hop_lat = hop_lat_opt.unwrap_or(td.hop_lat);
    let mut sched_cfg = if target_opt.is_some() && num_lanes_opt.is_none() {
        SchedConfig::from_target(&td)
    } else {
        let mut s = SchedConfig::for_lanes(num_lanes);
        s.torus_hop_lat = torus_hop_lat;
        s
    };
    if let Some(bx) = bidir_x_opt { sched_cfg.bidir_x = bx && sched_cfg.grid_x > 2; }
    if let Some(by) = bidir_y_opt { sched_cfg.bidir_y = by && sched_cfg.grid_y > 2; }
    sched_cfg.hazard_alu = hazard_alu;
    sched_cfg.torus_hop_lat = torus_hop_lat;
    sched_cfg.enable_cone_split = enable_cone_split;
    sched_cfg.enable_torus_opt = enable_torus_opt;
    let num_cmd_channels = cmd_channels_opt.unwrap_or_else(|| {
        if target_opt.is_some() { td.cmd_channels } else if sched_cfg.grid_y % 4 == 0 { 4 } else { 1 }
    });

    let mut compiled = match schedule_torus(&d32, sched_cfg) {
        Ok(c) => c,
        Err(e) => { eprintln!("SCHEDULE ERROR: {e}"); std::process::exit(1); }
    };
    if compiled.prog_len > imem_depth {
        sched_cfg.page_len = Some((imem_depth / 2).max(64));
        compiled = match schedule_torus(&d32, sched_cfg) {
            Ok(c) => c,
            Err(e) => { eprintln!("PAGED SCHEDULE ERROR: {e}"); std::process::exit(1); }
        };
    }

    let cc_ms = t_cc.elapsed().as_secs_f64() * 1000.0;
    let total_active: usize = compiled.lanes.iter().map(|l| l.active_ops).sum();
    let total_nops: usize = compiled.lanes.iter().map(|l| l.nop_ops).sum();
    let peak_rf: usize = compiled.lanes.iter().map(|l| l.peak_rf_slots).max().unwrap_or(0);
    let util = 100.0 * (total_active as f64) / ((compiled.prog_len * compiled.num_lanes).max(1) as f64);
    let mode_str = if compiled.page_len.is_some() { "paged" } else { "resident" };

    println!(
        "COMPILED top={} P={}({}x{}) K={} mode={} imem={} ch={} 4state={} ops32={}->{} (fused={}, depth={}->{}) regs={} arrays={} ddr_arr={}(rd={},wr={}) prog_len={} sends={} hops={} spills={} util={:.1}% peak_rf={}/{} iverilog_ms={:.2} cc_ms={:.2}",
        compiled.top_module,
        compiled.num_lanes,
        compiled.grid_x,
        compiled.grid_y,
        compiled.instances,
        mode_str,
        imem_depth,
        num_cmd_channels,
        compiled.four_state,
        d32.stats.raw_32_nodes,
        d32.stats.after_lut3_pack,
        d32.stats.lut3_fused_nodes,
        d32.stats.crit_depth_before,
        d32.stats.crit_depth_after,
        d32.regs.len(),
        d32.arrays.len(),
        d32.ddr_arrays.len(),
        compiled.ddr_rd_cnt,
        compiled.ddr_wr_cnt,
        compiled.prog_len,
        compiled.total_sends,
        compiled.total_hops,
        compiled.total_spills,
        util,
        peak_rf,
        RF_USABLE_SLOTS,
        iverilog_ms,
        cc_ms
    );
    if show_profile {
        let mut by_last: Vec<(usize, usize, usize, usize, usize)> = compiled
            .lanes
            .iter()
            .map(|l| {
                let last_pc = l
                    .insns
                    .iter()
                    .rposition(|&w| decode_op(w) != OP_NOP)
                    .map(|p| p + 1)
                    .unwrap_or(0);
                (last_pc, l.lane_id, l.active_ops, l.send_ops, l.num_reg_slots)
            })
            .collect();
        by_last.sort_by(|a, b| b.0.cmp(&a.0));
        for &(last_pc, lid, act, snd, nreg) in by_last.iter().take(8) {
            println!("    lane {:2} ({},{}): last_pc={:4} active={:4} sends={:3} regs={:3}",
                lid, lid % compiled.grid_x, lid / compiled.grid_x, last_pc, act, snd, nreg);
        }
    }
    let _ = total_nops;

    if subcmd == "compile" {
        if let Some(ref dir) = out_dir {
            let plan = match plan_execution(&compiled, cycles, imem_depth) {
                Ok(p) => p,
                Err(e) => { eprintln!("PLAN ERROR: {e}"); std::process::exit(1); }
            };
            let (stim, _) = generate_stimulus_instances(&compiled, plan.total_cycles, &stim_mode);
            let mut sim = ExecSim::new(compiled.clone());
            let run_res = match sim.run_cycles_planned(&stim, &plan) {
                Ok(r) => r,
                Err(e) => { eprintln!("SIM ERROR: {e}"); std::process::exit(1); }
            };
            if let Err(e) = emit_hw_artifacts(
                dir, &compiled, &plan, &stim, imem_depth, num_cmd_channels, &run_res, None,
            ) {
                eprintln!("EMIT ERROR: {e}");
                std::process::exit(1);
            }
        }
        let _ = std::fs::remove_dir_all(&tmp_base);
        return;
    }

    if subcmd == "verify" {
        let plan = match plan_execution(&compiled, cycles, imem_depth) {
            Ok(p) => p,
            Err(e) => { eprintln!("PLAN ERROR: {e}"); std::process::exit(1); }
        };
        let (stim, inst_stims) = generate_stimulus_instances(&compiled, plan.total_cycles, &stim_mode);
        let mut sim = ExecSim::new(compiled.clone());
        let hw_res = match sim.run_cycles_planned(&stim, &plan) {
            Ok(r) => r,
            Err(e) => { eprintln!("SIM ERROR: {e}"); std::process::exit(1); }
        };

        let k = compiled.instances.max(1);
        let (golden, vvp_ms) = if k == 1 {
            match run_golden_vvp(
                &files,
                &compiled.top_module,
                &compiled.io_in_map,
                &compiled.io_out_map,
                lowered.clk_name.as_deref(),
                &stim,
                &tmp_base,
                &defines,
            ) {
                Ok(x) => x,
                Err(e) => { eprintln!("GOLDEN VVP ERROR: {e}"); std::process::exit(1); }
            }
        } else {
            let per_in = compiled.io_in_map.len() / k;
            let per_out = compiled.io_out_map.len() / k;
            let base_in: Vec<(String, usize, bool, u32)> = compiled.io_in_map[..per_in]
                .iter()
                .map(|(n, l, x, w)| (strip_instance_suffix(n, 0), *l, *x, *w))
                .collect();
            let base_out: Vec<(String, usize, bool, u32)> = compiled.io_out_map[..per_out]
                .iter()
                .map(|(n, l, x, w)| (strip_instance_suffix(n, 0), *l, *x, *w))
                .collect();
            let mut per_inst_golden: Vec<Vec<Vec<u32>>> = Vec::with_capacity(k);
            let mut tot_ms = 0.0f64;
            for inst in 0..k {
                let wdir = tmp_base.join(format!("inst_{inst}"));
                let (g_rows, ms) = match run_golden_vvp(
                    &files,
                    &compiled.top_module,
                    &base_in,
                    &base_out,
                    lowered.clk_name.as_deref(),
                    &inst_stims[inst],
                    &wdir,
                    &defines,
                ) {
                    Ok(x) => x,
                    Err(e) => { eprintln!("GOLDEN VVP ERROR (inst {inst}): {e}"); std::process::exit(1); }
                };
                tot_ms += ms;
                per_inst_golden.push(g_rows);
            }
            let min_c = per_inst_golden.iter().map(|g| g.len()).min().unwrap_or(0);
            let mut merged = Vec::with_capacity(min_c);
            for c in 0..min_c {
                let mut row = Vec::with_capacity(compiled.io_out_map.len());
                for inst in 0..k {
                    row.extend_from_slice(&per_inst_golden[inst][c]);
                }
                merged.push(row);
            }
            (merged, tot_ms)
        };

        let mut mismatches = 0usize;
        let check_cycles = hw_res.outputs.len().min(golden.len());
        if hw_res.outputs.len() != golden.len() || hw_res.outputs.len() != plan.total_cycles {
            eprintln!(
                "Cycle count mismatch: planned={} exec={} golden={}",
                plan.total_cycles,
                hw_res.outputs.len(),
                golden.len()
            );
            mismatches += 1;
        }
        for c in 0..check_cycles {
            for (oi, (name, limb, is_xz, width)) in compiled.io_out_map.iter().enumerate() {
                let got = hw_res.outputs[c][oi];
                let exp = golden[c][oi];
                if got != exp {
                    if mismatches < 12 {
                        eprintln!(
                            "MISMATCH cyc={c} port={name}[limb={limb},xz={is_xz},w={width}]: got=0x{got:08x} exp=0x{exp:08x}"
                        );
                    }
                    mismatches += 1;
                }
            }
        }

        if let Some(ref vp) = vcd_path {
            if let Some(parent) = vp.parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = std::fs::create_dir_all(parent);
                }
            }
            if let Err(e) = vcd::write_vcd(vp, &compiled, &stim, &hw_res.outputs) {
                eprintln!("VCD ERROR: {e}");
                std::process::exit(1);
            }
        }

        // Never emit verified artifacts when mismatch or nonzero trap occurred.
        if mismatches == 0 && hw_res.lane0_trap_code == 0 {
            if let Some(ref dir) = out_dir {
                if let Err(e) = emit_hw_artifacts(
                    dir,
                    &compiled,
                    &plan,
                    &stim,
                    imem_depth,
                    num_cmd_channels,
                    &hw_res,
                    Some(&golden),
                ) {
                    eprintln!("EMIT ERROR: {e}");
                    std::process::exit(1);
                }
            }
        }

        println!(
            "VERIFY top={} P={}({}x{}) K={} mode={} 4state={} cycles={} batches={} tail={} words_checked={} mismatches={} trap={} hash=0x{:016x} golden_vvp_ms={:.2}",
            compiled.top_module,
            compiled.num_lanes,
            compiled.grid_x,
            compiled.grid_y,
            compiled.instances,
            mode_str,
            compiled.four_state,
            check_cycles,
            hw_res.num_batches,
            hw_res.tail_cycles,
            check_cycles * compiled.io_out_map.len(),
            mismatches,
            hw_res.lane0_trap_code,
            hw_res.lane0_trace_hash,
            vvp_ms
        );
        let _ = std::fs::remove_dir_all(&tmp_base);
        if mismatches != 0 {
            std::process::exit(2);
        }
        if hw_res.lane0_trap_code != 0 {
            eprintln!("VERIFY FAILED: non-zero hardware trap code 0x{:04x}", hw_res.lane0_trap_code);
            std::process::exit(3);
        }
    }
}
