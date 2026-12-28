//! Minimal IEEE-1364 VCD waveform writer (supports 2-state and 4-state `0/1/x/z` on 32-bit limbs).

use std::fmt::Write as _;
use std::path::Path;

use crate::schedule::CompiledProgram;

fn fmt_bin4(val: u32, xz: u32, width: u32) -> String {
    let mut s = String::with_capacity(width as usize);
    for b in (0..width).rev() {
        let vb = (val >> b) & 1;
        let xb = (xz >> b) & 1;
        let ch = match (vb, xb) {
            (0, 0) => '0',
            (1, 0) => '1',
            (0, 1) => 'x',
            _ => 'z',
        };
        s.push(ch);
    }
    s
}

pub fn write_vcd(
    path: &Path,
    prog: &CompiledProgram,
    inputs: &[Vec<u32>],
    outputs: &[Vec<u32>],
) -> std::io::Result<()> {
    let mut out = String::new();
    let _ = writeln!(out, "$timescale 1ns $end");
    let _ = writeln!(out, "$scope module {} $end", prog.top_module);
    let _ = writeln!(out, "$var wire 1 ! clk $end");

    let mut sigs: Vec<(String, u32, usize, Option<usize>, char)> = Vec::new();
    let mut id_ch = b'"';
    for (i, (name, limb, is_xz, width)) in prog.io_out_map.iter().enumerate() {
        if *limb == 0 && !*is_xz {
            let xz_idx = prog.io_out_map.iter().position(|(n, l, x, _)| n == name && *l == 0 && *x);
            let sym = id_ch as char;
            id_ch = id_ch.saturating_add(1);
            let w = (*width).min(32);
            let _ = writeln!(out, "$var wire {w} {sym} {name} $end");
            sigs.push((name.clone(), w, i, xz_idx, sym));
        }
    }
    let _ = writeln!(out, "$upscope $end");
    let _ = writeln!(out, "$enddefinitions $end");

    let n_cyc = outputs.len().max(inputs.len());
    for c in 0..n_cyc {
        let t = c * 10;
        let _ = writeln!(out, "#{t}");
        let _ = writeln!(out, "0!");
        if c < outputs.len() {
            for &(_, w, v_idx, xz_opt, sym) in &sigs {
                let v = *outputs[c].get(v_idx).unwrap_or(&0);
                let x = xz_opt.and_then(|xi| outputs[c].get(xi).copied()).unwrap_or(0);
                if w == 1 {
                    let ch = fmt_bin4(v, x, 1);
                    let _ = writeln!(out, "{ch}{sym}");
                } else {
                    let _ = writeln!(out, "b{} {sym}", fmt_bin4(v, x, w));
                }
            }
        }
        let _ = writeln!(out, "#{}", t + 5);
        let _ = writeln!(out, "1!");
    }

    std::fs::write(path, out)
}
