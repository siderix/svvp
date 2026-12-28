//! 32-bit Legalization + Compiler DAG Optimizer (`opt32.rs`):
//!
//! Transforms a 64-bit `LoweredDesign` into an optimized 32-bit word-level SSA DAG
//! targeting `svvp_isa` v3 (`32-bit` stateless ALU + programmable `OP_LUT3`):
//! 1. Bit-width-aware 64->32 limb legalization (`<=32b` stays 1 word; `33..64b` splits into `(lo, hi)`
//!    with stateless `AddCy`/`AddC` & `SubCy`/`SubC`).
//! 2. Constant propagation, algebraic simplification, global CSE, and DCE.
//! 3. Logarithmic associative tree-height balancing on `AND`, `OR`, `XOR`, `ADD` chains
//!    (cuts critical-path depth logarithmically to keep `II=1` cores bubble-free!).
//! 4. Greedy `OP_LUT3(imm8, a, b, c)` cone packing / super-node fusion (collapses 2–5 sequential
//!    bitwise/NOT/BITMUX ops into a single 1-cycle `OP_LUT3` instruction!).

use std::collections::HashMap;

use svvp_isa::*;

use crate::lower::{DagOp, LoweredDesign, NodeId};

#[derive(Clone, Copy, Debug)]
pub struct OptConfig {
    pub enable_dag_opt: bool,
    pub enable_lut3_pack: bool,
    /// Enable 4-input `OP_LUT4` bottom-up cut packing (subsumes `LUT3` packing).
    pub enable_lut4_pack: bool,
    /// Enable priority-mux tree balancing & algebraic mux reduction.
    pub enable_mux_tree: bool,
    /// Optional word-depth threshold above which DUT arrays map to the DDR DUT Memory Portal
    /// instead of on-chip SHMEM (`None` = automatic based on `max_onchip_shmem_words`).
    pub ddr_mem_threshold: Option<usize>,
    /// Total on-chip SHMEM capacity budget across lanes (default `usize::MAX` until set by caller).
    pub max_onchip_shmem_words: usize,
}

impl Default for OptConfig {
    fn default() -> Self {
        Self {
            enable_dag_opt: true,
            enable_lut3_pack: true,
            enable_lut4_pack: true,
            enable_mux_tree: true,
            ddr_mem_threshold: None,
            max_onchip_shmem_words: usize::MAX,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum Op32 {
    Const(u32),
    RegRead(usize),
    IoIn(usize),
    /// 3-input programmable bitwise LUT (`imm8`, `a`, `b`, `c`).
    Lut3(u8, NodeId, NodeId, NodeId),
    /// 4-input programmable bitwise LUT (`imm16`, `a`, `b`, `c`, `d`; 72-bit `OP_LUT4`).
    Lut4(u16, NodeId, NodeId, NodeId, NodeId),
    Part(NodeId, u32, u32),   // a, off(0..31), width(1..32)
    Sext(NodeId, u32, u32),   // a, src_w(1..32), dst_w(1..32)
    Concat(NodeId, NodeId, u32), // lo, hi, lo_w(1..31)
    Shl(NodeId, NodeId),
    ShlImm(NodeId, u32),
    Lsr(NodeId, NodeId),
    LsrImm(NodeId, u32),
    Asr(NodeId, NodeId),
    AsrImm(NodeId, u32),
    Red(u32, NodeId),         // RED_OR / RED_NOR / RED_XOR
    /// `(a + b + (use_cin ? (c & 1) : 0)) & mask(w)`, or carry-out bit if `ret_cy`.
    Add { a: NodeId, b: NodeId, c: Option<NodeId>, w: u32, ret_cy: bool },
    /// `(a - b - (use_cin ? (c & 1) : 0)) & mask(w)`, or borrow-out bit if `ret_cy`.
    Sub { a: NodeId, b: NodeId, c: Option<NodeId>, w: u32, ret_cy: bool },
    Cmp(u32, NodeId, NodeId), // CMP_EQ..CMP_LES
    Mux(NodeId, NodeId, NodeId), // cond, if_t, if_f
    MulLo(NodeId, NodeId),
    MulHi(NodeId, NodeId),
    ArrLd { base: u32, mask: u32, addr: NodeId },
    /// Core 0 DDR DUT Memory Portal load (`word_addr = base + (addr & mask)`).
    DdrLd { base: u32, mask: u32, addr: NodeId },
}

#[derive(Clone, Debug)]
pub struct Reg32 {
    pub name: String,
    pub init: u32,
    pub next: NodeId,
    /// Spatial instance index (`0` for single-instance; `0..K` for `--instances K`).
    pub instance: usize,
}

#[derive(Clone, Debug)]
pub struct ArrWrite32 {
    pub base: u32,
    pub mask: u32,
    pub cond: NodeId,
    pub addr: NodeId,
    pub data: NodeId,
}

#[derive(Clone, Debug)]
pub struct ArrLayout32 {
    pub name: String,
    pub base_addr: u32,
    pub addr_mask: u32,
    pub init_words: Vec<u32>,
    pub instance: usize,
}

#[derive(Clone, Debug)]
pub struct DdrWrite32 {
    pub base: u32,
    pub mask: u32,
    pub cond: NodeId,
    pub addr: NodeId,
    pub data: NodeId,
}

#[derive(Clone, Debug)]
pub struct DdrArrayLayout32 {
    pub name: String,
    pub base_word: u32,
    pub addr_mask: u32,
    pub init_words: Vec<u32>,
}

#[derive(Clone, Debug)]
pub struct Port32 {
    pub name: String,
    pub width: u32,
    /// Ordered 32-bit limbs (`val_nodes[l]` covers bits `[32*l .. 32*(l+1))`).
    pub val_nodes: Vec<NodeId>,
    pub xz_nodes: Vec<NodeId>,
}

#[derive(Clone, Debug)]
pub struct OptStats {
    pub raw_32_nodes: usize,
    pub after_cse_balance: usize,
    pub after_lut3_pack: usize,
    pub lut3_fused_nodes: usize,
    pub crit_depth_before: usize,
    pub crit_depth_after: usize,
}

#[derive(Clone, Debug)]
pub struct Design32 {
    pub top_module: String,
    pub four_state: bool,
    pub instances: usize,
    pub nodes: Vec<Op32>,
    pub regs: Vec<Reg32>,
    pub arrays: Vec<ArrLayout32>,
    pub arr_writes: Vec<ArrWrite32>,
    pub ddr_arrays: Vec<DdrArrayLayout32>,
    pub ddr_writes: Vec<DdrWrite32>,
    pub inputs: Vec<Port32>,
    pub outputs: Vec<Port32>,
    pub traps: Vec<(NodeId, u32)>,
    pub stats: OptStats,
}

pub fn op32_preds(op: &Op32) -> Vec<NodeId> {
    match *op {
        Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) => Vec::new(),
        Op32::Part(a, _, _) | Op32::Sext(a, _, _) | Op32::ShlImm(a, _)
        | Op32::LsrImm(a, _) | Op32::AsrImm(a, _) | Op32::Red(_, a)
        | Op32::ArrLd { addr: a, .. } | Op32::DdrLd { addr: a, .. } => vec![a],
        Op32::Concat(a, b, _) | Op32::Shl(a, b) | Op32::Lsr(a, b) | Op32::Asr(a, b)
        | Op32::Cmp(_, a, b) | Op32::MulLo(a, b) | Op32::MulHi(a, b) => vec![a, b],
        Op32::Add { a, b, c, .. } | Op32::Sub { a, b, c, .. } => {
            if let Some(cc) = c { vec![a, b, cc] } else { vec![a, b] }
        }
        Op32::Mux(c, a, b) => vec![c, a, b],
        Op32::Lut3(imm, a, b, c) => {
            let mut v = Vec::with_capacity(3);
            if lut3_uses_a(imm) { v.push(a); }
            if lut3_uses_b(imm) { v.push(b); }
            if lut3_uses_c(imm) { v.push(c); }
            v
        }
        Op32::Lut4(imm, a, b, c, d) => {
            let mut v = Vec::with_capacity(4);
            if lut4_uses_k(imm, 0) { v.push(a); }
            if lut4_uses_k(imm, 1) { v.push(b); }
            if lut4_uses_k(imm, 2) { v.push(c); }
            if lut4_uses_k(imm, 3) { v.push(d); }
            v
        }
    }
}

#[inline]
pub fn lut3_uses_a(imm: u8) -> bool {
    ((imm & 0xAA) >> 1) != (imm & 0x55)
}
#[inline]
pub fn lut3_uses_b(imm: u8) -> bool {
    ((imm & 0xCC) >> 2) != (imm & 0x33)
}
#[inline]
pub fn lut3_uses_c(imm: u8) -> bool {
    ((imm & 0xF0) >> 4) != (imm & 0x0F)
}

#[inline]
pub fn lut4_uses_k(imm: u16, k: usize) -> bool {
    match k {
        0 => ((imm & 0xAAAA) >> 1) != (imm & 0x5555),
        1 => ((imm & 0xCCCC) >> 2) != (imm & 0x3333),
        2 => ((imm & 0xF0F0) >> 4) != (imm & 0x0F0F),
        3 => (imm >> 8) != (imm & 0x00FF),
        _ => false,
    }
}

#[inline]
fn mask32(w: u32) -> u32 {
    width_mask32(w)
}

struct Builder32 {
    nodes: Vec<Op32>,
    widths: Vec<u32>,
    cse: HashMap<Op32, NodeId>,
    c0: NodeId,
    c1: NodeId,
    enable_cse: bool,
}

impl Builder32 {
    fn new(enable_cse: bool) -> Self {
        let mut b = Self {
            nodes: Vec::new(),
            widths: Vec::new(),
            cse: HashMap::new(),
            c0: 0,
            c1: 0,
            enable_cse,
        };
        b.c0 = b.raw_emit(Op32::Const(0), 0);
        b.c1 = b.raw_emit(Op32::Const(1), 1);
        b
    }

    fn raw_emit(&mut self, op: Op32, w: u32) -> NodeId {
        if self.enable_cse {
            if let Some(&id) = self.cse.get(&op) {
                return id;
            }
        }
        let id = self.nodes.len();
        self.nodes.push(op.clone());
        self.widths.push(w.min(32));
        if self.enable_cse {
            self.cse.insert(op, id);
        }
        id
    }

    fn c32(&mut self, v: u32) -> NodeId {
        if v == 0 { return self.c0; }
        if v == 1 { return self.c1; }
        let w = 32 - v.leading_zeros();
        self.raw_emit(Op32::Const(v), w)
    }

    fn as_const(&self, n: NodeId) -> Option<u32> {
        match self.nodes[n] {
            Op32::Const(v) => Some(v),
            _ => None,
        }
    }

    fn op_w(&self, op: &Op32) -> u32 {
        match *op {
            Op32::Const(v) => if v == 0 { 0 } else { 32 - v.leading_zeros() },
            Op32::RegRead(_) | Op32::IoIn(_) | Op32::ArrLd { .. } | Op32::DdrLd { .. }
            | Op32::Shl(_, _) | Op32::Lsr(_, _) | Op32::Asr(_, _) | Op32::AsrImm(_, _)
            | Op32::MulLo(_, _) | Op32::MulHi(_, _) => 32,
            Op32::Part(_, _, w) | Op32::Sext(_, _, w) => if w == 0 { 32 } else { w.min(32) },
            Op32::Concat(_, hi, lw) => (lw + self.widths[hi]).min(32),
            Op32::ShlImm(a, s) => (self.widths[a] + s).min(32),
            Op32::LsrImm(a, s) => self.widths[a].saturating_sub(s),
            Op32::Red(_, _) | Op32::Cmp(_, _, _) => 1,
            Op32::Add { w, ret_cy, .. } | Op32::Sub { w, ret_cy, .. } => {
                if ret_cy { 1 } else if w == 0 { 32 } else { w.min(32) }
            }
            Op32::Mux(_, a, b) => self.widths[a].max(self.widths[b]),
            Op32::Lut3(imm, a, b, c) => {
                if (imm & 1) != 0 {
                    32
                } else {
                    let mut w = 0u32;
                    if lut3_uses_a(imm) { w = w.max(self.widths[a]); }
                    if lut3_uses_b(imm) { w = w.max(self.widths[b]); }
                    if lut3_uses_c(imm) { w = w.max(self.widths[c]); }
                    w
                }
            }
            Op32::Lut4(imm, a, b, c, d) => {
                if (imm & 1) != 0 {
                    32
                } else {
                    let mut w = 0u32;
                    if lut4_uses_k(imm, 0) { w = w.max(self.widths[a]); }
                    if lut4_uses_k(imm, 1) { w = w.max(self.widths[b]); }
                    if lut4_uses_k(imm, 2) { w = w.max(self.widths[c]); }
                    if lut4_uses_k(imm, 3) { w = w.max(self.widths[d]); }
                    w
                }
            }
        }
    }

    /// Canonicalize a `Lut3(imm, a, b, c)`: fold constants, collapse identical inputs, detect trivial!
    fn emit_lut3(&mut self, mut imm: u8, mut a: NodeId, mut b: NodeId, mut c: NodeId) -> NodeId {
        // Fold constant inputs into truth table
        if lut3_uses_a(imm) {
            if let Some(va) = self.as_const(a) {
                if va == 0 {
                    // a == 0 everywhere -> keep even bits duplicated
                    imm = ((imm & 0x55) << 1) | (imm & 0x55);
                    a = self.c0;
                } else if va == u32::MAX {
                    imm = (imm & 0xAA) | ((imm & 0xAA) >> 1);
                    a = self.c0;
                }
            }
        } else {
            a = self.c0;
        }
        if lut3_uses_b(imm) {
            if let Some(vb) = self.as_const(b) {
                if vb == 0 {
                    imm = ((imm & 0x33) << 2) | (imm & 0x33);
                    b = self.c0;
                } else if vb == u32::MAX {
                    imm = (imm & 0xCC) | ((imm & 0xCC) >> 2);
                    b = self.c0;
                }
            }
        } else {
            b = self.c0;
        }
        if lut3_uses_c(imm) {
            if let Some(vc) = self.as_const(c) {
                if vc == 0 {
                    imm = ((imm & 0x0F) << 4) | (imm & 0x0F);
                    c = self.c0;
                } else if vc == u32::MAX {
                    imm = (imm & 0xF0) | ((imm & 0xF0) >> 4);
                    c = self.c0;
                }
            }
        } else {
            c = self.c0;
        }

        // Collapse duplicate input variables
        if lut3_uses_a(imm) && lut3_uses_b(imm) && a == b {
            let mut nimm = 0u8;
            for idx in 0..8 {
                let av = idx & 1;
                let cv = (idx >> 2) & 1;
                let src_idx = (cv << 2) | (av << 1) | av;
                if ((imm >> src_idx) & 1) != 0 { nimm |= 1 << idx; }
            }
            imm = nimm;
            b = self.c0;
        }
        if lut3_uses_a(imm) && lut3_uses_c(imm) && a == c {
            let mut nimm = 0u8;
            for idx in 0..8 {
                let av = idx & 1;
                let bv = (idx >> 1) & 1;
                let src_idx = (av << 2) | (bv << 1) | av;
                if ((imm >> src_idx) & 1) != 0 { nimm |= 1 << idx; }
            }
            imm = nimm;
            c = self.c0;
        }
        if lut3_uses_b(imm) && lut3_uses_c(imm) && b == c {
            let mut nimm = 0u8;
            for idx in 0..8 {
                let av = idx & 1;
                let bv = (idx >> 1) & 1;
                let src_idx = (bv << 2) | (bv << 1) | av;
                if ((imm >> src_idx) & 1) != 0 { nimm |= 1 << idx; }
            }
            imm = nimm;
            c = self.c0;
        }

        // Trivial constants / pass-throughs
        if imm == 0x00 { return self.c0; }
        if imm == 0xFF { return self.c32(u32::MAX); }
        if imm == 0xAA { return a; }
        if imm == 0xCC { return b; }
        if imm == 0xF0 { return c; }

        // Constant evaluation if all active inputs are constants
        let ca = if lut3_uses_a(imm) { self.as_const(a) } else { Some(0) };
        let cb = if lut3_uses_b(imm) { self.as_const(b) } else { Some(0) };
        let cc = if lut3_uses_c(imm) { self.as_const(c) } else { Some(0) };
        if let (Some(va), Some(vb), Some(vc)) = (ca, cb, cc) {
            return self.c32(eval_lut3_32(imm as u32, va, vb, vc));
        }

        // Canonicalize input ordering (pack active inputs into a, b, c sorted by NodeId for max CSE!)
        let mut active: Vec<(NodeId, usize)> = Vec::with_capacity(3);
        if lut3_uses_a(imm) { active.push((a, 0)); }
        if lut3_uses_b(imm) { active.push((b, 1)); }
        if lut3_uses_c(imm) { active.push((c, 2)); }
        active.sort_by_key(|&(id, _)| id);

        let mut new_inputs = [self.c0; 3];
        let mut old_pos_for_new = [None; 3];
        for (new_slot, &(nid, old_slot)) in active.iter().enumerate() {
            new_inputs[new_slot] = nid;
            old_pos_for_new[old_slot] = Some(new_slot);
        }
        let mut cimm = 0u8;
        for new_idx in 0..8 {
            let mut old_idx = 0usize;
            for old_bit in 0..3 {
                if let Some(ns) = old_pos_for_new[old_bit] {
                    if ((new_idx >> ns) & 1) != 0 {
                        old_idx |= 1 << old_bit;
                    }
                }
            }
            if ((imm >> old_idx) & 1) != 0 {
                cimm |= 1 << new_idx;
            }
        }
        let op = Op32::Lut3(cimm, new_inputs[0], new_inputs[1], new_inputs[2]);
        let w = self.op_w(&op);
        self.raw_emit(op, w)
    }

    /// Canonicalize a 4-input `Lut4(imm16, a, b, c, d)`: fold constants, collapse duplicate operands,
    /// sort live inputs ascending for max CSE, and demote to `Lut3` whenever `<= 3` live inputs remain!
    fn emit_lut4(&mut self, mut imm: u16, a: NodeId, b: NodeId, c: NodeId, d: NodeId) -> NodeId {
        let mut ins = [a, b, c, d];
        // 1. Fold all-0 / all-1 constants directly into the 16-bit truth table
        for slot in 0..4 {
            if !lut4_uses_k(imm, slot) {
                ins[slot] = self.c0;
                continue;
            }
            if let Some(v) = self.as_const(ins[slot]) {
                if v == 0 || v == u32::MAX {
                    let bit_val = if v == 0 { 0usize } else { 1usize };
                    let mut nimm = 0u16;
                    for idx in 0..16usize {
                        let src_idx = (idx & !(1 << slot)) | (bit_val << slot);
                        if ((imm >> src_idx) & 1) != 0 {
                            nimm |= 1 << idx;
                        }
                    }
                    imm = nimm;
                    ins[slot] = self.c0;
                }
            }
        }
        // 2. Collapse identical active operands (operates on ALREADY 4-state-lowered Boolean rails!)
        for s1 in 0..4 {
            if !lut4_uses_k(imm, s1) { continue; }
            for s2 in (s1 + 1)..4 {
                if lut4_uses_k(imm, s2) && ins[s1] == ins[s2] {
                    let mut nimm = 0u16;
                    for idx in 0..16usize {
                        let b1 = (idx >> s1) & 1;
                        let src_idx = (idx & !(1 << s2)) | (b1 << s2);
                        if ((imm >> src_idx) & 1) != 0 {
                            nimm |= 1 << idx;
                        }
                    }
                    imm = nimm;
                    ins[s2] = self.c0;
                }
            }
        }
        // 3. Constant evaluation if all active inputs are constants
        let mut consts = [0u32; 4];
        let mut all_const = true;
        for slot in 0..4 {
            if lut4_uses_k(imm, slot) {
                if let Some(v) = self.as_const(ins[slot]) {
                    consts[slot] = v;
                } else {
                    all_const = false;
                }
            }
        }
        if all_const {
            return self.c32(eval_lut4_32(imm as u32, consts[0], consts[1], consts[2], consts[3]));
        }
        // 4. Trivial constants / single-input pass-throughs
        if imm == 0x0000 { return self.c0; }
        if imm == 0xFFFF { return self.c32(u32::MAX); }
        if imm == 0xAAAA { return ins[0]; }
        if imm == 0xCCCC { return ins[1]; }
        if imm == 0xF0F0 { return ins[2]; }
        if imm == 0xFF00 { return ins[3]; }

        // 5. Canonicalize live inputs sorted ascending by NodeId; demote to `Lut3` if `<= 3` live!
        let mut active: Vec<(NodeId, usize)> = Vec::with_capacity(4);
        for slot in 0..4 {
            if lut4_uses_k(imm, slot) {
                active.push((ins[slot], slot));
            }
        }
        active.sort_by_key(|&(id, _)| id);
        let mut new_inputs = [self.c0; 4];
        let mut old_pos_for_new = [None; 4];
        for (new_slot, &(nid, old_slot)) in active.iter().enumerate() {
            new_inputs[new_slot] = nid;
            old_pos_for_new[old_slot] = Some(new_slot);
        }
        let mut cimm = 0u16;
        for new_idx in 0..16usize {
            let mut old_idx = 0usize;
            for old_bit in 0..4 {
                if let Some(ns) = old_pos_for_new[old_bit] {
                    if ((new_idx >> ns) & 1) != 0 {
                        old_idx |= 1 << old_bit;
                    }
                }
            }
            if ((imm >> old_idx) & 1) != 0 {
                cimm |= 1 << new_idx;
            }
        }
        if active.len() <= 3 {
            return self.emit_lut3((cimm & 0xff) as u8, new_inputs[0], new_inputs[1], new_inputs[2]);
        }
        let op = Op32::Lut4(cimm, new_inputs[0], new_inputs[1], new_inputs[2], new_inputs[3]);
        let w = self.op_w(&op);
        self.raw_emit(op, w)
    }

    fn emit(&mut self, op: Op32) -> NodeId {
        match op {
            Op32::Const(v) => self.c32(v),
            Op32::Lut3(imm, a, b, c) => self.emit_lut3(imm, a, b, c),
            Op32::Lut4(imm, a, b, c, d) => self.emit_lut4(imm, a, b, c, d),
            Op32::Part(a, off, w) => {
                let eff_w = if w == 0 || w >= 32 { 32 } else { w };
                if off >= 32 { return self.c0; }
                if let Some(va) = self.as_const(a) {
                    return self.c32((va >> off) & mask32(eff_w));
                }
                if off == 0 && self.widths[a] <= eff_w { return a; }
                if off >= self.widths[a] { return self.c0; }
                if let Op32::Part(inner, o1, w1) = self.nodes[a] {
                    if off >= w1 { return self.c0; }
                    let nw = eff_w.min(w1 - off);
                    return self.emit(Op32::Part(inner, o1 + off, nw));
                }
                if let Op32::Concat(lo, hi, lw) = self.nodes[a] {
                    if off >= lw {
                        return self.emit(Op32::Part(hi, off - lw, eff_w));
                    }
                    if off + eff_w <= lw {
                        return self.emit(Op32::Part(lo, off, eff_w));
                    }
                }
                if let Op32::ShlImm(inner, s) = self.nodes[a] {
                    if off >= s {
                        return self.emit(Op32::Part(inner, off - s, eff_w));
                    }
                    if off + eff_w <= s {
                        return self.c0;
                    }
                }
                if off == 0 && eff_w < 32 {
                    // Notice: `a & mask32(eff_w)` can fuse with `Lut3`! Keep `Part(a, 0, w)` unless
                    // `a` is already a `Lut3` with <= 2 inputs; we let `pack_lut3_cones` handle fusion!
                }
                self.raw_emit(Op32::Part(a, off, eff_w), eff_w)
            }
            Op32::Sext(a, sw, dw) => {
                let sw = sw.clamp(1, 32);
                let dw = dw.clamp(1, 32);
                if sw >= dw {
                    return self.emit(Op32::Part(a, 0, dw));
                }
                if let Some(va) = self.as_const(a) {
                    let neg = ((va >> (sw - 1)) & 1) != 0;
                    let lm = mask32(sw);
                    let raw = if neg { va | !lm } else { va & lm };
                    return self.c32(raw & mask32(dw));
                }
                self.raw_emit(Op32::Sext(a, sw, dw), dw)
            }
            Op32::Concat(lo, hi, lw) => {
                if lw == 0 { return hi; }
                if lw >= 32 { return lo; }
                if let Some(vh) = self.as_const(hi) {
                    if vh == 0 {
                        return self.emit(Op32::Part(lo, 0, lw));
                    }
                    if let Some(vl) = self.as_const(lo) {
                        return self.c32((vl & mask32(lw)) | (vh.wrapping_shl(lw)));
                    }
                }
                if let Some(vl) = self.as_const(lo) {
                    if vl == 0 {
                        return self.emit(Op32::ShlImm(hi, lw));
                    }
                }
                let w = (lw + self.widths[hi]).min(32);
                self.raw_emit(Op32::Concat(lo, hi, lw), w)
            }
            Op32::ShlImm(a, s) => {
                if s == 0 { return a; }
                if s >= 32 { return self.c0; }
                if let Some(va) = self.as_const(a) {
                    return self.c32(va.wrapping_shl(s));
                }
                let w = (self.widths[a] + s).min(32);
                self.raw_emit(Op32::ShlImm(a, s), w)
            }
            Op32::LsrImm(a, s) => {
                if s == 0 { return a; }
                if s >= 32 { return self.c0; }
                if let Some(va) = self.as_const(a) {
                    return self.c32(va >> s);
                }
                let w = self.widths[a].saturating_sub(s);
                self.raw_emit(Op32::LsrImm(a, s), w)
            }
            Op32::AsrImm(a, s) => {
                if s == 0 { return a; }
                if let Some(va) = self.as_const(a) {
                    let r = if s >= 32 { if (va as i32) < 0 { u32::MAX } else { 0 } } else { ((va as i32) >> s) as u32 };
                    return self.c32(r);
                }
                self.raw_emit(Op32::AsrImm(a, s.min(32)), 32)
            }
            Op32::Shl(a, b) => {
                if let Some(vb) = self.as_const(b) {
                    return self.emit(Op32::ShlImm(a, vb.min(32)));
                }
                self.raw_emit(Op32::Shl(a, b), 32)
            }
            Op32::Lsr(a, b) => {
                if let Some(vb) = self.as_const(b) {
                    return self.emit(Op32::LsrImm(a, vb.min(32)));
                }
                self.raw_emit(Op32::Lsr(a, b), 32)
            }
            Op32::Asr(a, b) => {
                if let Some(vb) = self.as_const(b) {
                    return self.emit(Op32::AsrImm(a, vb.min(32)));
                }
                self.raw_emit(Op32::Asr(a, b), 32)
            }
            Op32::Red(kind, a) => {
                if let Some(va) = self.as_const(a) {
                    let r = match kind {
                        RED_OR => (va != 0) as u32,
                        RED_NOR => (va == 0) as u32,
                        _ => (va.count_ones() & 1) as u32,
                    };
                    return self.c32(r);
                }
                if self.widths[a] <= 1 {
                    match kind {
                        RED_OR | RED_XOR => return a,
                        RED_NOR => {
                            let m1 = self.c1;
                            return self.emit_lut3(LUT3_NOT_A_MASK_B as u8, a, m1, self.c0);
                        }
                        _ => {}
                    }
                }
                self.raw_emit(Op32::Red(kind, a), 1)
            }
            Op32::Add { a, b, c, w, ret_cy } => {
                let eff_w = if w == 0 || w >= 32 { 32 } else { w };
                let c_clean = c.and_then(|cc| if self.as_const(cc) == Some(0) { None } else { Some(cc) });
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    let cv_opt = match c_clean {
                        None => Some(0u64),
                        Some(cc) => self.as_const(cc).map(|v| (v & 1) as u64),
                    };
                    if let Some(vc) = cv_opt {
                        let sum = (va as u64) + (vb as u64) + vc;
                        return self.c32(if ret_cy { ((sum >> 32) & 1) as u32 } else { (sum as u32) & mask32(eff_w) });
                    }
                }
                if !ret_cy && c_clean.is_none() {
                    if self.as_const(a) == Some(0) { return self.emit(Op32::Part(b, 0, eff_w)); }
                    if self.as_const(b) == Some(0) { return self.emit(Op32::Part(a, 0, eff_w)); }
                }
                let (aa, bb) = (a.min(b), a.max(b));
                let op = Op32::Add { a: aa, b: bb, c: c_clean, w: eff_w, ret_cy };
                let ow = self.op_w(&op);
                self.raw_emit(op, ow)
            }
            Op32::Sub { a, b, c, w, ret_cy } => {
                let eff_w = if w == 0 || w >= 32 { 32 } else { w };
                let c_clean = c.and_then(|cc| if self.as_const(cc) == Some(0) { None } else { Some(cc) });
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    let cv_opt = match c_clean {
                        None => Some(0u64),
                        Some(cc) => self.as_const(cc).map(|v| (v & 1) as u64),
                    };
                    if let Some(vc) = cv_opt {
                        let diff = (va as u64).wrapping_sub((vb as u64) + vc);
                        let bo = if (va as u64) < (vb as u64) + vc { 1u32 } else { 0u32 };
                        return self.c32(if ret_cy { bo } else { (diff as u32) & mask32(eff_w) });
                    }
                }
                if !ret_cy && c_clean.is_none() && self.as_const(b) == Some(0) {
                    return self.emit(Op32::Part(a, 0, eff_w));
                }
                let op = Op32::Sub { a, b, c: c_clean, w: eff_w, ret_cy };
                let ow = self.op_w(&op);
                self.raw_emit(op, ow)
            }
            Op32::Cmp(kind, a, b) => {
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    let r = match kind {
                        CMP_EQ => va == vb,
                        CMP_NE => va != vb,
                        CMP_LTU => va < vb,
                        CMP_LTS => (va as i32) < (vb as i32),
                        CMP_LEU => va <= vb,
                        CMP_LES => (va as i32) <= (vb as i32),
                        _ => false,
                    };
                    return self.c32(r as u32);
                }
                if a == b {
                    let r = matches!(kind, CMP_EQ | CMP_LEU | CMP_LES);
                    return self.c32(r as u32);
                }
                let (aa, bb) = if matches!(kind, CMP_EQ | CMP_NE) { (a.min(b), a.max(b)) } else { (a, b) };
                self.raw_emit(Op32::Cmp(kind, aa, bb), 1)
            }
            Op32::Mux(mut c, mut t, mut f) => {
                if t == f { return t; }
                if let Some(vc) = self.as_const(c) {
                    return if (vc & 1) != 0 { t } else { f };
                }
                // Algebraic mux simplifications: peel inverted 1-bit selects and redundant nested selects!
                match self.nodes[c] {
                    Op32::Red(RED_NOR, inner) if self.widths[inner] <= 1 => {
                        c = inner;
                        core::mem::swap(&mut t, &mut f);
                    }
                    Op32::Lut3(imm, a, b, _)
                        if !lut3_uses_c(imm)
                            && imm == LUT3_NOT_A_MASK_B as u8
                            && self.as_const(b) == Some(1) =>
                    {
                        c = a;
                        core::mem::swap(&mut t, &mut f);
                    }
                    Op32::Lut3(imm, a, _, _)
                        if !lut3_uses_b(imm) && !lut3_uses_c(imm) && imm == LUT3_NOT_A as u8 =>
                    {
                        c = a;
                        core::mem::swap(&mut t, &mut f);
                    }
                    _ => {}
                }
                if let Op32::Mux(tc, tt, _tf) = self.nodes[t] {
                    if tc == c {
                        t = tt;
                    }
                }
                if let Op32::Mux(fc, _ft, ff) = self.nodes[f] {
                    if fc == c {
                        f = ff;
                    }
                }
                if t == f { return t; }
                // 1-bit Mux(c, t, f) where widths[t]<=1 && widths[f]<=1 && widths[c]<=1
                // is IDENTICAL to `Lut3(0xAC, t, f, c)` — unlocks massive LUT3 cone packing!!
                if self.widths[t] <= 1 && self.widths[f] <= 1 && self.widths[c] <= 1 {
                    return self.emit_lut3(LUT3_BITMUX as u8, t, f, c);
                }
                let w = self.widths[t].max(self.widths[f]);
                self.raw_emit(Op32::Mux(c, t, f), w)
            }
            Op32::MulLo(a, b) => {
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return self.c32(va.wrapping_mul(vb));
                }
                if self.as_const(a) == Some(0) || self.as_const(b) == Some(0) { return self.c0; }
                if self.as_const(a) == Some(1) { return b; }
                if self.as_const(b) == Some(1) { return a; }
                self.raw_emit(Op32::MulLo(a.min(b), a.max(b)), 32)
            }
            Op32::MulHi(a, b) => {
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return self.c32((((va as u64) * (vb as u64)) >> 32) as u32);
                }
                if self.as_const(a) == Some(0) || self.as_const(b) == Some(0) { return self.c0; }
                self.raw_emit(Op32::MulHi(a.min(b), a.max(b)), 32)
            }
            other => {
                let w = self.op_w(&other);
                self.raw_emit(other, w)
            }
        }
    }

    fn and(&mut self, a: NodeId, b: NodeId) -> NodeId {
        self.emit_lut3(LUT3_AND_AB as u8, a, b, self.c0)
    }
    fn or(&mut self, a: NodeId, b: NodeId) -> NodeId {
        self.emit_lut3(LUT3_OR_AB as u8, a, b, self.c0)
    }
    fn xor(&mut self, a: NodeId, b: NodeId) -> NodeId {
        self.emit_lut3(LUT3_XOR_AB as u8, a, b, self.c0)
    }
    fn andn(&mut self, a: NodeId, b: NodeId) -> NodeId {
        self.emit_lut3(LUT3_ANDN_AB as u8, a, b, self.c0)
    }
    fn not_w(&mut self, a: NodeId, w: u32) -> NodeId {
        if w == 0 || w >= 32 {
            self.emit_lut3(LUT3_NOT_A as u8, a, self.c0, self.c0)
        } else {
            let m = self.c32(mask32(w));
            self.emit_lut3(LUT3_NOT_A_MASK_B as u8, a, m, self.c0)
        }
    }
    fn bitmux(&mut self, mask: NodeId, t: NodeId, f: NodeId) -> NodeId {
        self.emit_lut3(LUT3_BITMUX as u8, t, f, mask)
    }
}

/// Computes exact upper-bound active bit width (0..=64) of every 64-bit node in `LoweredDesign`.
fn compute_64_widths(d: &LoweredDesign) -> Vec<u32> {
    let mut w = vec![64u32; d.nodes.len()];
    // Also know exact widths of primary inputs & arrays
    let mut io_w: HashMap<usize, u32> = HashMap::new();
    let mut io_idx = 0usize;
    for inp in &d.inputs {
        let nl = inp.val_nodes.len();
        for l in 0..nl {
            let lw = inp.width.saturating_sub((l as u32) * 64).min(64);
            io_w.insert(io_idx, lw);
            io_idx += 1;
            if d.four_state {
                io_w.insert(io_idx, lw);
                io_idx += 1;
            }
        }
    }
    let mut arr_w: HashMap<u32, u32> = HashMap::new();
    for arr in &d.arrays {
        arr_w.insert(arr.base_addr, arr.elem_width.min(64));
    }

    for (i, op) in d.nodes.iter().enumerate() {
        w[i] = match *op {
            DagOp::Const(v) => if v == 0 { 0 } else { 64 - v.leading_zeros() },
            DagOp::IoIn(idx) => *io_w.get(&idx).unwrap_or(&64),
            DagOp::ArrLd { base, .. } => *arr_w.get(&base).unwrap_or(&64),
            DagOp::RegRead(_) => 64,
            DagOp::Mov(a) => w[a],
            DagOp::And(a, b) => w[a].min(w[b]),
            DagOp::Or(a, b) | DagOp::Xor(a, b) | DagOp::Mux(_, a, b) => w[a].max(w[b]),
            DagOp::BitMux(m, a, b) => w[a].min(w[m]).max(w[b]),
            DagOp::AndN(a, _) => w[a],
            DagOp::Not(_, bw) => if bw == 0 { 64 } else { bw.min(64) },
            DagOp::Part(_, _, bw) | DagOp::Sext(_, _, bw) => if bw == 0 { 64 } else { bw.min(64) },
            DagOp::Concat(_, hi, lw) => (lw + w[hi]).min(64),
            DagOp::ShlImm(a, s) => (w[a] + s).min(64),
            DagOp::LsrImm(a, s) => w[a].saturating_sub(s),
            DagOp::Shl(_, _) | DagOp::Lsr(_, _) | DagOp::Asr(_, _) | DagOp::AsrImm(_, _) | DagOp::Mul(_, _) => 64,
            DagOp::Add(_, _, bw) | DagOp::Sub(_, _, bw) => if bw == 0 { 64 } else { bw.min(64) },
            DagOp::RedOr(_) | DagOp::RedNor(_) | DagOp::RedXor(_)
            | DagOp::Eq(_, _) | DagOp::Ne(_, _) | DagOp::Ltu(_, _) | DagOp::Lts(_, _)
            | DagOp::Leu(_, _) | DagOp::Les(_, _) => 1,
        };
    }

    // Refine RegRead widths via 3 fixpoint passes over `regs[r].next` & `regs[r].init`!
    let mut reg_w: Vec<u32> = d.regs.iter().map(|r| {
        if r.init == 0 { 0 } else { 64 - r.init.leading_zeros() }
    }).collect();
    for _ in 0..4 {
        let mut changed = false;
        for (ri, r) in d.regs.iter().enumerate() {
            let nw = w[r.next].max(reg_w[ri]);
            if nw != reg_w[ri] {
                reg_w[ri] = nw;
                changed = true;
            }
        }
        // Only shrink RegRead width after checking next-state width
        for (i, op) in d.nodes.iter().enumerate() {
            let nw = match *op {
                DagOp::RegRead(r) => reg_w[r].max(1),
                DagOp::Mov(a) => w[a],
                DagOp::And(a, b) => w[a].min(w[b]),
                DagOp::Or(a, b) | DagOp::Xor(a, b) | DagOp::Mux(_, a, b) => w[a].max(w[b]),
                DagOp::BitMux(m, a, b) => w[a].min(w[m]).max(w[b]),
                DagOp::AndN(a, _) => w[a],
                DagOp::Concat(_, hi, lw) => (lw + w[hi]).min(64),
                DagOp::ShlImm(a, s) => (w[a] + s).min(64),
                DagOp::LsrImm(a, s) => w[a].saturating_sub(s),
                _ => w[i],
            };
            if nw != w[i] {
                w[i] = nw;
                changed = true;
            }
        }
        if !changed { break; }
    }
    // Conservative check: if any RegRead had next referencing itself, ensure width >= actual needed
    w
}

/// Computes critical-path depth (number of dependent non-leaf ops) of a `Design32`.
fn compute_crit_depth(nodes: &[Op32], roots: &[NodeId]) -> usize {
    let mut depth = vec![0usize; nodes.len()];
    for (i, op) in nodes.iter().enumerate() {
        let d = match *op {
            Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) => 0,
            _ => op32_preds(op).into_iter().map(|p| depth[p]).max().unwrap_or(0) + 1,
        };
        depth[i] = d;
    }
    roots.iter().map(|&r| depth[r]).max().unwrap_or(0)
}

/// Legalizes a 64-bit `LoweredDesign` into 32-bit SSA (`Design32`), then runs:
/// - Associative tree-height balancing (`AND`/`OR`/`XOR`/`ADD`)
/// - Greedy `OP_LUT3` super-node cone packing
/// - Global CSE + DCE!
pub fn lower_and_optimize_32(design: &LoweredDesign, cfg: OptConfig) -> Design32 {
    let w64 = compute_64_widths(design);
    let mut b = Builder32::new(cfg.enable_dag_opt);

    // 1. Allocate 32-bit sequential registers (1 slot if width <= 32, 2 slots if > 32)
    let mut reg_map: Vec<(usize, Option<usize>)> = Vec::with_capacity(design.regs.len());
    let mut regs32: Vec<Reg32> = Vec::new();
    for (ri, r) in design.regs.iter().enumerate() {
        let mut rw = if r.init == 0 { 0 } else { 64 - r.init.leading_zeros() };
        rw = rw.max(w64[r.next]);
        // Also check if any RegRead(ri) exists
        for (ni, op) in design.nodes.iter().enumerate() {
            if matches!(*op, DagOp::RegRead(x) if x == ri) {
                rw = rw.max(w64[ni]);
            }
        }
        let lo_idx = regs32.len();
        regs32.push(Reg32 { name: r.name.clone(), init: r.init as u32, next: b.c0, instance: 0 });
        let hi_opt = if rw > 32 {
            let hi_idx = regs32.len();
            regs32.push(Reg32 { name: format!("{}_hi32", r.name), init: (r.init >> 32) as u32, next: b.c0, instance: 0 });
            Some(hi_idx)
        } else {
            None
        };
        reg_map.push((lo_idx, hi_opt));
    }

    // 2. Allocate 32-bit shadow arrays (on-chip SHMEM OR DDR DUT Memory Portal for large arrays!):
    const BANK_WORDS: usize = 512;
    const BANK_SHIFT: u32 = 9;
    let total_arr_words_est: usize = design
        .arrays
        .iter()
        .map(|a| {
            let pow2 = (a.addr_mask as usize + 1).max(1);
            let nl = a.limbs_per_elem.max(1);
            let total_subs = (a.init_words.len() / pow2).max(1);
            let mut w = 0usize;
            for sub in 0..total_subs {
                let sw = a.elem_width.saturating_sub(((sub % nl) as u32) * 64).min(64).max(1);
                w += pow2 * if sw > 32 { 2 } else { 1 };
            }
            w
        })
        .sum();
    let ddr_thresh = cfg.ddr_mem_threshold.unwrap_or_else(|| {
        if total_arr_words_est * 2 > cfg.max_onchip_shmem_words {
            1023
        } else {
            2048
        }
    });

    let mut arrays32: Vec<ArrLayout32> = Vec::new();
    let mut ddr_arrays32: Vec<DdrArrayLayout32> = Vec::new();
    // old_sub_base -> (lo_bank_bases, opt_hi_bank_bases, orig_mask, is_ddr)
    let mut arr_base_map: HashMap<u32, (Vec<u32>, Option<Vec<u32>>, u32, bool)> = HashMap::new();
    let mut next_sh_base: u32 = 0;
    let mut next_ddr_word: u32 = 0;
    for arr in &design.arrays {
        let pow2 = (arr.addr_mask as usize + 1).max(1);
        let nl = arr.limbs_per_elem.max(1);
        let total_subs = (arr.init_words.len() / pow2).max(1);
        let use_ddr = pow2 > ddr_thresh;
        for sub in 0..total_subs {
            let old_base = arr.base_addr + (sub * pow2) as u32;
            let limb_idx = sub % nl;
            let sub_w = arr.elem_width.saturating_sub((limb_idx as u32) * 64).min(64).max(1);
            let sub_slice = &arr.init_words[sub * pow2..((sub + 1) * pow2).min(arr.init_words.len())];
            if use_ddr {
                let lo_word = next_ddr_word;
                let lo_init: Vec<u32> = sub_slice.iter().map(|&v| v as u32).collect();
                let cnt = lo_init.len().max(1);
                ddr_arrays32.push(DdrArrayLayout32 {
                    name: format!("{}_s{}_ddr", arr.name, sub),
                    base_word: lo_word,
                    addr_mask: arr.addr_mask,
                    init_words: lo_init,
                });
                next_ddr_word += cnt as u32;
                let hi_bases_opt = if sub_w > 32 {
                    let hi_word = next_ddr_word;
                    let hi_init: Vec<u32> = sub_slice.iter().map(|&v| (v >> 32) as u32).collect();
                    let hcnt = hi_init.len().max(1);
                    ddr_arrays32.push(DdrArrayLayout32 {
                        name: format!("{}_s{}_hi32_ddr", arr.name, sub),
                        base_word: hi_word,
                        addr_mask: arr.addr_mask,
                        init_words: hi_init,
                    });
                    next_ddr_word += hcnt as u32;
                    Some(vec![hi_word])
                } else {
                    None
                };
                arr_base_map.insert(old_base, (vec![lo_word], hi_bases_opt, arr.addr_mask, true));
                continue;
            }
            let num_banks = if pow2 > 1023 { (pow2 + BANK_WORDS - 1) / BANK_WORDS } else { 1 };
            let mut lo_bases = Vec::with_capacity(num_banks);
            for bk in 0..num_banks {
                let start = bk * BANK_WORDS;
                let end = if num_banks == 1 { sub_slice.len() } else { (start + BANK_WORDS).min(sub_slice.len()) };
                let lo_base = next_sh_base;
                let lo_init: Vec<u32> = if start < sub_slice.len() {
                    sub_slice[start..end].iter().map(|&v| v as u32).collect()
                } else {
                    vec![0]
                };
                let bmask = if num_banks == 1 { arr.addr_mask } else { (BANK_WORDS - 1) as u32 };
                let bcnt = lo_init.len().max(1);
                arrays32.push(ArrLayout32 {
                    name: format!("{}_s{}_b{}", arr.name, sub, bk),
                    base_addr: lo_base,
                    addr_mask: bmask,
                    init_words: lo_init,
                    instance: 0,
                });
                lo_bases.push(lo_base);
                next_sh_base += bcnt as u32;
            }
            let hi_bases_opt = if sub_w > 32 {
                let mut hi_bases = Vec::with_capacity(num_banks);
                for bk in 0..num_banks {
                    let start = bk * BANK_WORDS;
                    let end = if num_banks == 1 { sub_slice.len() } else { (start + BANK_WORDS).min(sub_slice.len()) };
                    let hb = next_sh_base;
                    let hi_init: Vec<u32> = if start < sub_slice.len() {
                        sub_slice[start..end].iter().map(|&v| (v >> 32) as u32).collect()
                    } else {
                        vec![0]
                    };
                    let bmask = if num_banks == 1 { arr.addr_mask } else { (BANK_WORDS - 1) as u32 };
                    let bcnt = hi_init.len().max(1);
                    arrays32.push(ArrLayout32 {
                        name: format!("{}_s{}_hi32_b{}", arr.name, sub, bk),
                        base_addr: hb,
                        addr_mask: bmask,
                        init_words: hi_init,
                        instance: 0,
                    });
                    hi_bases.push(hb);
                    next_sh_base += bcnt as u32;
                }
                Some(hi_bases)
            } else {
                None
            };
            arr_base_map.insert(old_base, (lo_bases, hi_bases_opt, arr.addr_mask, false));
        }
    }

    // 3. Allocate 32-bit primary input words (matching `io_in` 64-bit limbs -> 1 or 2 32-bit words!)
    let mut io64_to_32: HashMap<usize, (NodeId, NodeId)> = HashMap::new();
    let mut inputs32: Vec<Port32> = Vec::new();
    let mut next_io32: usize = 0;
    for inp in &design.inputs {
        let mut v_nodes = Vec::new();
        let mut x_nodes = Vec::new();
        let n32 = ((inp.width.max(1) + 31) / 32) as usize;
        for l64 in 0..inp.val_nodes.len() {
            let lo_io = next_io32;
            next_io32 += 1;
            let lo_n = b.emit(Op32::IoIn(lo_io));
            v_nodes.push(lo_n);
            let hi_n = if 2 * l64 + 1 < n32 {
                let hi_io = next_io32;
                next_io32 += 1;
                let hn = b.emit(Op32::IoIn(hi_io));
                v_nodes.push(hn);
                hn
            } else {
                b.c0
            };
            if let DagOp::IoIn(old_idx) = design.nodes[inp.val_nodes[l64]] {
                io64_to_32.insert(old_idx, (lo_n, hi_n));
            }
            if design.four_state {
                let x_lo_io = next_io32;
                next_io32 += 1;
                let x_lo_n = b.emit(Op32::IoIn(x_lo_io));
                x_nodes.push(x_lo_n);
                let x_hi_n = if 2 * l64 + 1 < n32 {
                    let x_hi_io = next_io32;
                    next_io32 += 1;
                    let xhn = b.emit(Op32::IoIn(x_hi_io));
                    x_nodes.push(xhn);
                    xhn
                } else {
                    b.c0
                };
                if let DagOp::IoIn(old_x_idx) = design.nodes[inp.xz_nodes[l64]] {
                    io64_to_32.insert(old_x_idx, (x_lo_n, x_hi_n));
                }
            }
        }
        inputs32.push(Port32 {
            name: inp.name.clone(),
            width: inp.width,
            val_nodes: v_nodes,
            xz_nodes: x_nodes,
        });
    }

    // 4. Lower every 64-bit DAG node -> `(lo32, hi32)` pair in `Builder32`!
    let mut n2p: Vec<(NodeId, NodeId)> = vec![(b.c0, b.c0); design.nodes.len()];
    for (i, op) in design.nodes.iter().enumerate() {
        let wide = w64[i] > 32;
        let pair = match *op {
            DagOp::Const(v) => (b.c32(v as u32), b.c32((v >> 32) as u32)),
            DagOp::RegRead(ri) => {
                let (lo_r, hi_r) = reg_map[ri];
                let lo = b.emit(Op32::RegRead(lo_r));
                let hi = match hi_r {
                    Some(hr) => b.emit(Op32::RegRead(hr)),
                    None => b.c0,
                };
                (lo, hi)
            }
            DagOp::IoIn(idx) => *io64_to_32.get(&idx).unwrap_or(&(b.c0, b.c0)),
            DagOp::Mov(a) => n2p[a],
            DagOp::And(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                (b.and(al, bl), if wide { b.and(ah, bh) } else { b.c0 })
            }
            DagOp::Or(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                (b.or(al, bl), if wide { b.or(ah, bh) } else { b.c0 })
            }
            DagOp::Xor(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                (b.xor(al, bl), if wide { b.xor(ah, bh) } else { b.c0 })
            }
            DagOp::AndN(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                (b.andn(al, bl), if wide { b.andn(ah, bh) } else { b.c0 })
            }
            DagOp::Not(a, bw) => {
                let (al, ah) = n2p[a];
                let eff_w = if bw == 0 || bw >= 64 { 64 } else { bw };
                if eff_w <= 32 {
                    (b.not_w(al, eff_w), b.c0)
                } else {
                    (b.not_w(al, 32), b.not_w(ah, eff_w - 32))
                }
            }
            DagOp::BitMux(m, t, f) => {
                let (ml, mh) = n2p[m];
                let (tl, th) = n2p[t];
                let (fl, fh) = n2p[f];
                (b.bitmux(ml, tl, fl), if wide { b.bitmux(mh, th, fh) } else { b.c0 })
            }
            DagOp::Mux(c, t, f) => {
                let (cl, _) = n2p[c];
                let (tl, th) = n2p[t];
                let (fl, fh) = n2p[f];
                let lo = b.emit(Op32::Mux(cl, tl, fl));
                let hi = if wide || th != b.c0 || fh != b.c0 {
                    b.emit(Op32::Mux(cl, th, fh))
                } else {
                    b.c0
                };
                (lo, hi)
            }
            DagOp::Part(a, off, bw) => {
                let (al, ah) = n2p[a];
                let eff_w = if bw == 0 || bw >= 64 { 64 } else { bw };
                // Extract `[off .. off + eff_w)` from 64-bit `(al, ah)`
                let extract_slice = |b: &mut Builder32, s_off: u32, s_w: u32| -> NodeId {
                    if s_w == 0 || s_off >= 64 { return b.c0; }
                    if s_off >= 32 {
                        b.emit(Op32::Part(ah, s_off - 32, s_w.min(64 - s_off)))
                    } else if s_off + s_w <= 32 {
                        b.emit(Op32::Part(al, s_off, s_w))
                    } else {
                        let lo_bits = 32 - s_off;
                        let hi_bits = (s_w - lo_bits).min(32);
                        let p_lo = b.emit(Op32::Part(al, s_off, lo_bits));
                        let p_hi = b.emit(Op32::Part(ah, 0, hi_bits));
                        b.emit(Op32::Concat(p_lo, p_hi, lo_bits))
                    }
                };
                let lo = extract_slice(&mut b, off, eff_w.min(32));
                let hi = if eff_w > 32 { extract_slice(&mut b, off + 32, eff_w - 32) } else { b.c0 };
                (lo, hi)
            }
            DagOp::Sext(a, sw, dw) => {
                let (al, ah) = n2p[a];
                let sw = sw.clamp(1, 64);
                let dw = dw.clamp(1, 64);
                if sw <= 32 && dw <= 32 {
                    (b.emit(Op32::Sext(al, sw, dw)), b.c0)
                } else if sw <= 32 && dw > 32 {
                    let lo = b.emit(Op32::Sext(al, sw, 32));
                    let sbit = b.emit(Op32::Part(al, sw - 1, 1));
                    let fill = b.c32(mask32(dw - 32));
                    let hi = b.emit(Op32::Mux(sbit, fill, b.c0));
                    (lo, hi)
                } else {
                    // sw > 32
                    let hi = if dw > 32 {
                        b.emit(Op32::Sext(ah, sw - 32, dw - 32))
                    } else {
                        b.c0
                    };
                    let lo = if dw < 32 { b.emit(Op32::Part(al, 0, dw)) } else { al };
                    (lo, hi)
                }
            }
            DagOp::Concat(lo_id, hi_id, lw) => {
                let (ll, lh) = n2p[lo_id];
                let (hl, hh) = n2p[hi_id];
                if lw == 0 {
                    (hl, hh)
                } else if lw < 32 {
                    let out_lo = b.emit(Op32::Concat(ll, hl, lw));
                    let carry_from_hl = b.emit(Op32::LsrImm(hl, 32 - lw));
                    let out_hi = b.emit(Op32::Concat(carry_from_hl, hh, lw));
                    (out_lo, out_hi)
                } else if lw == 32 {
                    (ll, hl)
                } else if lw < 64 {
                    let rem = lw - 32;
                    let out_hi = b.emit(Op32::Concat(lh, hl, rem));
                    (ll, out_hi)
                } else {
                    (ll, lh)
                }
            }
            DagOp::ShlImm(a, s) => {
                let (al, ah) = n2p[a];
                if s == 0 {
                    (al, ah)
                } else if s >= 64 {
                    (b.c0, b.c0)
                } else if s < 32 {
                    let lo = b.emit(Op32::ShlImm(al, s));
                    let hi = if wide {
                        let a_top = b.emit(Op32::LsrImm(al, 32 - s));
                        let ah_sh = b.emit(Op32::ShlImm(ah, s));
                        b.or(ah_sh, a_top)
                    } else {
                        b.c0
                    };
                    (lo, hi)
                } else {
                    (b.c0, b.emit(Op32::ShlImm(al, s - 32)))
                }
            }
            DagOp::LsrImm(a, s) => {
                let (al, ah) = n2p[a];
                if s == 0 {
                    (al, ah)
                } else if s >= 64 {
                    (b.c0, b.c0)
                } else if s < 32 {
                    let lo_l = b.emit(Op32::LsrImm(al, s));
                    let lo = if ah != b.c0 {
                        let ah_bot = b.emit(Op32::ShlImm(ah, 32 - s));
                        b.or(lo_l, ah_bot)
                    } else {
                        lo_l
                    };
                    let hi = if ah != b.c0 { b.emit(Op32::LsrImm(ah, s)) } else { b.c0 };
                    (lo, hi)
                } else {
                    (b.emit(Op32::LsrImm(ah, s - 32)), b.c0)
                }
            }
            DagOp::AsrImm(a, s) => {
                let (al, ah) = n2p[a];
                if !wide && w64[a] <= 32 && ah == b.c0 {
                    (b.emit(Op32::AsrImm(al, s)), b.c0)
                } else if s == 0 {
                    (al, ah)
                } else if s < 32 {
                    let lo_l = b.emit(Op32::LsrImm(al, s));
                    let ah_bot = b.emit(Op32::ShlImm(ah, 32 - s));
                    let lo = b.or(lo_l, ah_bot);
                    let hi = b.emit(Op32::AsrImm(ah, s));
                    (lo, hi)
                } else {
                    let lo = b.emit(Op32::AsrImm(ah, (s - 32).min(31)));
                    let hi = b.emit(Op32::AsrImm(ah, 31));
                    (lo, hi)
                }
            }
            DagOp::Shl(a, sh) => {
                let (al, ah) = n2p[a];
                let (sl, _) = n2p[sh];
                if !wide && w64[a] <= 32 {
                    (b.emit(Op32::Shl(al, sl)), b.c0)
                } else {
                    let c32 = b.c32(32);
                    let c64 = b.c32(64);
                    let ge32 = b.emit(Op32::Cmp(CMP_LTU, sl, c32)); // 1 if sl < 32
                    let ge64 = b.emit(Op32::Cmp(CMP_LTU, sl, c64)); // 1 if sl < 64
                    let lo_lt32 = b.emit(Op32::Shl(al, sl));
                    let lo = b.emit(Op32::Mux(ge32, lo_lt32, b.c0));
                    let inv = b.emit(Op32::Sub { a: c32, b: sl, c: None, w: 32, ret_cy: false });
                    let sl_nz = b.emit(Op32::Cmp(CMP_NE, sl, b.c0));
                    let al_lsr = b.emit(Op32::Lsr(al, inv));
                    let carry = b.emit(Op32::Mux(sl_nz, al_lsr, b.c0));
                    let ah_sh = b.emit(Op32::Shl(ah, sl));
                    let hi_lt32 = b.or(ah_sh, carry);
                    let sub32 = b.emit(Op32::Sub { a: sl, b: c32, c: None, w: 32, ret_cy: false });
                    let hi_ge32 = b.emit(Op32::Shl(al, sub32));
                    let hi_raw = b.emit(Op32::Mux(ge32, hi_lt32, hi_ge32));
                    let hi = b.emit(Op32::Mux(ge64, hi_raw, b.c0));
                    (lo, hi)
                }
            }
            DagOp::Lsr(a, sh) => {
                let (al, ah) = n2p[a];
                let (sl, _) = n2p[sh];
                if ah == b.c0 {
                    (b.emit(Op32::Lsr(al, sl)), b.c0)
                } else {
                    let c32 = b.c32(32);
                    let c64 = b.c32(64);
                    let lt32 = b.emit(Op32::Cmp(CMP_LTU, sl, c32));
                    let lt64 = b.emit(Op32::Cmp(CMP_LTU, sl, c64));
                    let inv = b.emit(Op32::Sub { a: c32, b: sl, c: None, w: 32, ret_cy: false });
                    let sl_nz = b.emit(Op32::Cmp(CMP_NE, sl, b.c0));
                    let ah_shl = b.emit(Op32::Shl(ah, inv));
                    let borrow = b.emit(Op32::Mux(sl_nz, ah_shl, b.c0));
                    let al_sh = b.emit(Op32::Lsr(al, sl));
                    let lo_lt32 = b.or(al_sh, borrow);
                    let sub32 = b.emit(Op32::Sub { a: sl, b: c32, c: None, w: 32, ret_cy: false });
                    let lo_ge32 = b.emit(Op32::Lsr(ah, sub32));
                    let lo_raw = b.emit(Op32::Mux(lt32, lo_lt32, lo_ge32));
                    let lo = b.emit(Op32::Mux(lt64, lo_raw, b.c0));
                    let hi_lt32 = b.emit(Op32::Lsr(ah, sl));
                    let hi = b.emit(Op32::Mux(lt32, hi_lt32, b.c0));
                    (lo, hi)
                }
            }
            DagOp::Asr(a, sh) => {
                let (al, ah) = n2p[a];
                let (sl, _) = n2p[sh];
                if ah == b.c0 && w64[a] <= 32 {
                    (b.emit(Op32::Asr(al, sl)), b.c0)
                } else {
                    let c32 = b.c32(32);
                    let lt32 = b.emit(Op32::Cmp(CMP_LTU, sl, c32));
                    let inv = b.emit(Op32::Sub { a: c32, b: sl, c: None, w: 32, ret_cy: false });
                    let sl_nz = b.emit(Op32::Cmp(CMP_NE, sl, b.c0));
                    let ah_shl = b.emit(Op32::Shl(ah, inv));
                    let borrow = b.emit(Op32::Mux(sl_nz, ah_shl, b.c0));
                    let al_sh = b.emit(Op32::Lsr(al, sl));
                    let lo_lt32 = b.or(al_sh, borrow);
                    let sub32 = b.emit(Op32::Sub { a: sl, b: c32, c: None, w: 32, ret_cy: false });
                    let lo_ge32 = b.emit(Op32::Asr(ah, sub32));
                    let lo = b.emit(Op32::Mux(lt32, lo_lt32, lo_ge32));
                    let hi_lt32 = b.emit(Op32::Asr(ah, sl));
                    let sign_all = b.emit(Op32::AsrImm(ah, 31));
                    let hi = b.emit(Op32::Mux(lt32, hi_lt32, sign_all));
                    (lo, hi)
                }
            }
            DagOp::RedOr(a) => {
                let (al, ah) = n2p[a];
                let u = b.or(al, ah);
                (b.emit(Op32::Red(RED_OR, u)), b.c0)
            }
            DagOp::RedNor(a) => {
                let (al, ah) = n2p[a];
                let u = b.or(al, ah);
                (b.emit(Op32::Red(RED_NOR, u)), b.c0)
            }
            DagOp::RedXor(a) => {
                let (al, ah) = n2p[a];
                let u = b.xor(al, ah);
                (b.emit(Op32::Red(RED_XOR, u)), b.c0)
            }
            DagOp::Add(a, bb, bw) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                let eff_w = if bw == 0 || bw >= 64 { 64 } else { bw };
                if eff_w <= 32 {
                    (b.emit(Op32::Add { a: al, b: bl, c: None, w: eff_w, ret_cy: false }), b.c0)
                } else {
                    let lo = b.emit(Op32::Add { a: al, b: bl, c: None, w: 32, ret_cy: false });
                    let cy = b.emit(Op32::Add { a: al, b: bl, c: None, w: 32, ret_cy: true });
                    let hi = b.emit(Op32::Add { a: ah, b: bh, c: Some(cy), w: eff_w - 32, ret_cy: false });
                    (lo, hi)
                }
            }
            DagOp::Sub(a, bb, bw) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                let eff_w = if bw == 0 || bw >= 64 { 64 } else { bw };
                if eff_w <= 32 {
                    (b.emit(Op32::Sub { a: al, b: bl, c: None, w: eff_w, ret_cy: false }), b.c0)
                } else {
                    let lo = b.emit(Op32::Sub { a: al, b: bl, c: None, w: 32, ret_cy: false });
                    let bo = b.emit(Op32::Sub { a: al, b: bl, c: None, w: 32, ret_cy: true });
                    let hi = b.emit(Op32::Sub { a: ah, b: bh, c: Some(bo), w: eff_w - 32, ret_cy: false });
                    (lo, hi)
                }
            }
            DagOp::Mul(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                let lo = b.emit(Op32::MulLo(al, bl));
                let hi = if wide {
                    let hh = b.emit(Op32::MulHi(al, bl));
                    let c1 = if bh != b.c0 { b.emit(Op32::MulLo(al, bh)) } else { b.c0 };
                    let c2 = if ah != b.c0 { b.emit(Op32::MulLo(ah, bl)) } else { b.c0 };
                    let s1 = b.emit(Op32::Add { a: hh, b: c1, c: None, w: 32, ret_cy: false });
                    b.emit(Op32::Add { a: s1, b: c2, c: None, w: 32, ret_cy: false })
                } else {
                    b.c0
                };
                (lo, hi)
            }
            DagOp::Eq(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                let e_lo = b.emit(Op32::Cmp(CMP_EQ, al, bl));
                if ah == b.c0 && bh == b.c0 {
                    (e_lo, b.c0)
                } else {
                    let e_hi = b.emit(Op32::Cmp(CMP_EQ, ah, bh));
                    (b.and(e_lo, e_hi), b.c0)
                }
            }
            DagOp::Ne(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                let n_lo = b.emit(Op32::Cmp(CMP_NE, al, bl));
                if ah == b.c0 && bh == b.c0 {
                    (n_lo, b.c0)
                } else {
                    let n_hi = b.emit(Op32::Cmp(CMP_NE, ah, bh));
                    (b.or(n_lo, n_hi), b.c0)
                }
            }
            DagOp::Ltu(a, bb) | DagOp::Leu(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                let lo_cmp = if matches!(*op, DagOp::Ltu(..)) { CMP_LTU } else { CMP_LEU };
                if ah == b.c0 && bh == b.c0 {
                    (b.emit(Op32::Cmp(lo_cmp, al, bl)), b.c0)
                } else {
                    let hi_lt = b.emit(Op32::Cmp(CMP_LTU, ah, bh));
                    let hi_eq = b.emit(Op32::Cmp(CMP_EQ, ah, bh));
                    let lo_ok = b.emit(Op32::Cmp(lo_cmp, al, bl));
                    let eq_and_lo = b.and(hi_eq, lo_ok);
                    (b.or(hi_lt, eq_and_lo), b.c0)
                }
            }
            DagOp::Lts(a, bb) | DagOp::Les(a, bb) => {
                let (al, ah) = n2p[a];
                let (bl, bh) = n2p[bb];
                let is_lt = matches!(*op, DagOp::Lts(..));
                if w64[a] <= 32 && w64[bb] <= 32 && ah == b.c0 && bh == b.c0 {
                    (b.emit(Op32::Cmp(if is_lt { CMP_LTS } else { CMP_LES }, al, bl)), b.c0)
                } else {
                    let hi_lt = b.emit(Op32::Cmp(CMP_LTS, ah, bh));
                    let hi_eq = b.emit(Op32::Cmp(CMP_EQ, ah, bh));
                    let lo_ok = b.emit(Op32::Cmp(if is_lt { CMP_LTU } else { CMP_LEU }, al, bl));
                    let eq_and_lo = b.and(hi_eq, lo_ok);
                    (b.or(hi_lt, eq_and_lo), b.c0)
                }
            }
            DagOp::ArrLd { base, mask, addr } => {
                let (addr_lo, _) = n2p[addr];
                if let Some((lo_banks, hi_banks_opt, new_mask, is_ddr)) = arr_base_map.get(&base) {
                    if *is_ddr {
                        let lo = b.emit(Op32::DdrLd { base: lo_banks[0], mask: *new_mask, addr: addr_lo });
                        let hi = match hi_banks_opt {
                            Some(hb) if wide => b.emit(Op32::DdrLd { base: hb[0], mask: *new_mask, addr: addr_lo }),
                            _ => b.c0,
                        };
                        (lo, hi)
                    } else if lo_banks.len() == 1 {
                        let lo = b.emit(Op32::ArrLd { base: lo_banks[0], mask: *new_mask, addr: addr_lo });
                        let hi = match hi_banks_opt {
                            Some(hb) if wide => b.emit(Op32::ArrLd { base: hb[0], mask: *new_mask, addr: addr_lo }),
                            _ => b.c0,
                        };
                        (lo, hi)
                    } else {
                        // Striped multi-bank array load (`sub = addr & 511`, `bank = addr >> 9`)
                        let sub_addr = b.emit(Op32::Part(addr_lo, 0, BANK_SHIFT));
                        let bmask = (BANK_WORDS - 1) as u32;
                        let emit_banked_ld = |b: &mut Builder32, banks: &[u32]| -> NodeId {
                            let mut vals: Vec<NodeId> = banks
                                .iter()
                                .map(|&bk_base| b.emit(Op32::ArrLd { base: bk_base, mask: bmask, addr: sub_addr }))
                                .collect();
                            let mut bit = 0u32;
                            while vals.len() > 1 {
                                let sel = b.emit(Op32::Part(addr_lo, BANK_SHIFT + bit, 1));
                                let mut next = Vec::with_capacity((vals.len() + 1) / 2);
                                let mut k = 0;
                                while k < vals.len() {
                                    if k + 1 < vals.len() {
                                        next.push(b.emit(Op32::Mux(sel, vals[k + 1], vals[k])));
                                    } else {
                                        next.push(vals[k]);
                                    }
                                    k += 2;
                                }
                                vals = next;
                                bit += 1;
                            }
                            vals[0]
                        };
                        let lo = emit_banked_ld(&mut b, lo_banks);
                        let hi = match hi_banks_opt {
                            Some(hb) if wide => emit_banked_ld(&mut b, hb),
                            _ => b.c0,
                        };
                        (lo, hi)
                    }
                } else {
                    (b.emit(Op32::ArrLd { base, mask, addr: addr_lo }), b.c0)
                }
            }
        };
        n2p[i] = pair;
    }

    // 5. Wire next-state registers, array writes, outputs, and traps
    for (ri, r) in design.regs.iter().enumerate() {
        let (lo_r, hi_opt) = reg_map[ri];
        let (nl, nh) = n2p[r.next];
        regs32[lo_r].next = nl;
        if let Some(hr) = hi_opt {
            regs32[hr].next = nh;
        }
    }

    let mut arr_writes32 = Vec::new();
    let mut ddr_writes32 = Vec::new();
    for aw in &design.arr_writes {
        let (cl, _) = n2p[aw.cond];
        let (al, _) = n2p[aw.addr];
        let (dl, dh) = n2p[aw.data];
        if let Some((lo_banks, hi_banks_opt, new_mask, is_ddr)) = arr_base_map.get(&aw.base) {
            if *is_ddr {
                ddr_writes32.push(DdrWrite32 { base: lo_banks[0], mask: *new_mask, cond: cl, addr: al, data: dl });
                if let Some(hb) = hi_banks_opt {
                    ddr_writes32.push(DdrWrite32 { base: hb[0], mask: *new_mask, cond: cl, addr: al, data: dh });
                }
            } else if lo_banks.len() == 1 {
                arr_writes32.push(ArrWrite32 { base: lo_banks[0], mask: *new_mask, cond: cl, addr: al, data: dl });
                if let Some(hb) = hi_banks_opt {
                    arr_writes32.push(ArrWrite32 { base: hb[0], mask: *new_mask, cond: cl, addr: al, data: dh });
                }
            } else {
                let sub_addr = b.emit(Op32::Part(al, 0, BANK_SHIFT));
                let bank_bits = (32 - ((lo_banks.len() - 1) as u32).leading_zeros()).max(1);
                let bank_id = b.emit(Op32::Part(al, BANK_SHIFT, bank_bits));
                let bmask = (BANK_WORDS - 1) as u32;
                for (bk, &lb) in lo_banks.iter().enumerate() {
                    let kc = b.c32(bk as u32);
                    let eq_k = b.emit(Op32::Cmp(CMP_EQ, bank_id, kc));
                    let cond_k = b.and(cl, eq_k);
                    arr_writes32.push(ArrWrite32 { base: lb, mask: bmask, cond: cond_k, addr: sub_addr, data: dl });
                    if let Some(hb) = hi_banks_opt {
                        arr_writes32.push(ArrWrite32 { base: hb[bk], mask: bmask, cond: cond_k, addr: sub_addr, data: dh });
                    }
                }
            }
        } else {
            arr_writes32.push(ArrWrite32 { base: aw.base, mask: aw.mask, cond: cl, addr: al, data: dl });
        }
    }

    let mut outputs32 = Vec::new();
    for out in &design.outputs {
        let n32 = ((out.width.max(1) + 31) / 32) as usize;
        let mut vn = Vec::with_capacity(n32);
        let mut xn = Vec::new();
        for l64 in 0..out.val_nodes.len() {
            let (vl, vh) = n2p[out.val_nodes[l64]];
            vn.push(vl);
            if 2 * l64 + 1 < n32 { vn.push(vh); }
            if design.four_state && l64 < out.xz_nodes.len() {
                let (xl, xh) = n2p[out.xz_nodes[l64]];
                xn.push(xl);
                if 2 * l64 + 1 < n32 { xn.push(xh); }
            }
        }
        outputs32.push(Port32 { name: out.name.clone(), width: out.width, val_nodes: vn, xz_nodes: xn });
    }

    let traps32: Vec<(NodeId, u32)> = design.traps.iter().map(|&(c, code)| (n2p[c].0, code)).collect();

    let mut d32 = Design32 {
        top_module: design.top_module.clone(),
        four_state: design.four_state,
        instances: 1,
        nodes: b.nodes,
        regs: regs32,
        arrays: arrays32,
        arr_writes: arr_writes32,
        ddr_arrays: ddr_arrays32,
        ddr_writes: ddr_writes32,
        inputs: inputs32,
        outputs: outputs32,
        traps: traps32,
        stats: OptStats {
            raw_32_nodes: 0,
            after_cse_balance: 0,
            after_lut3_pack: 0,
            lut3_fused_nodes: 0,
            crit_depth_before: 0,
            crit_depth_after: 0,
        },
    };
    compact_design32(&mut d32);
    let raw_roots = collect_roots(&d32);
    d32.stats.raw_32_nodes = count_active_ops(&d32.nodes);
    d32.stats.crit_depth_before = compute_crit_depth(&d32.nodes, &raw_roots);

    // Pass 2: Logarithmic Associative Tree-Height Balancing (AND, OR, XOR, ADD) +
    //         Exact Associative Priority-Mux Tree Balancing (Mux & 1-bit BitMux chains!) + CSE!
    if cfg.enable_dag_opt {
        balance_associative_trees(&mut d32);
        compact_design32(&mut d32);
        if cfg.enable_mux_tree {
            let roots_pre = collect_roots(&d32);
            let dep_pre = compute_crit_depth(&d32.nodes, &roots_pre);
            let mut cand = d32.clone();
            balance_priority_mux_trees(&mut cand);
            compact_design32(&mut cand);
            balance_associative_trees(&mut cand);
            compact_design32(&mut cand);
            let roots_post = collect_roots(&cand);
            let dep_post = compute_crit_depth(&cand.nodes, &roots_post);
            // Accept priority-mux tree rewrite only when it strictly cuts whole-DAG critical depth!
            if dep_post < dep_pre {
                d32 = cand;
            }
        }
    }
    d32.stats.after_cse_balance = count_active_ops(&d32.nodes);

    // Pass 3: Bottom-up `OP_LUT4` (or `OP_LUT3`) Cone Packing / Super-Node Fusion!
    // Runs strictly AFTER 4-state lowering so Boolean value and X/Z rails are completely independent.
    if cfg.enable_lut4_pack {
        let mut total_fused = 0usize;
        for _ in 0..6 {
            let f = pack_lut4_cones(&mut d32);
            compact_design32(&mut d32);
            total_fused += f;
            if f == 0 { break; }
        }
        d32.stats.lut3_fused_nodes = total_fused;
    } else if cfg.enable_lut3_pack {
        let mut total_fused = 0usize;
        for _ in 0..4 {
            let f = pack_lut3_cones(&mut d32);
            compact_design32(&mut d32);
            total_fused += f;
            if f == 0 { break; }
        }
        d32.stats.lut3_fused_nodes = total_fused;
    }
    let final_roots = collect_roots(&d32);
    d32.stats.after_lut3_pack = count_active_ops(&d32.nodes);
    d32.stats.crit_depth_after = compute_crit_depth(&d32.nodes, &final_roots);
    d32
}

fn count_active_ops(nodes: &[Op32]) -> usize {
    nodes.iter().filter(|op| !matches!(op, Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_))).count()
}

fn collect_roots(d: &Design32) -> Vec<NodeId> {
    let mut roots = Vec::new();
    for r in &d.regs { roots.push(r.next); }
    for aw in &d.arr_writes {
        roots.push(aw.cond);
        roots.push(aw.addr);
        roots.push(aw.data);
    }
    for dw in &d.ddr_writes {
        roots.push(dw.cond);
        roots.push(dw.addr);
        roots.push(dw.data);
    }
    for o in &d.outputs {
        roots.extend_from_slice(&o.val_nodes);
        roots.extend_from_slice(&o.xz_nodes);
    }
    for &(c, _) in &d.traps { roots.push(c); }
    roots
}

/// Global DCE + topological compaction of `Design32`.
fn compact_design32(d: &mut Design32) {
    let n = d.nodes.len();
    let mut live = vec![false; n];
    let mut stack = collect_roots(d);
    for inp in &d.inputs {
        stack.extend_from_slice(&inp.val_nodes);
        stack.extend_from_slice(&inp.xz_nodes);
    }
    while let Some(id) = stack.pop() {
        if id >= n || live[id] { continue; }
        live[id] = true;
        for p in op32_preds(&d.nodes[id]) {
            if !live[p] { stack.push(p); }
        }
    }
    let mut remap = vec![usize::MAX; n];
    let mut new_nodes = Vec::with_capacity(n);
    for i in 0..n {
        if !live[i] { continue; }
        let remapped = remap_op32(&d.nodes[i], &remap);
        remap[i] = new_nodes.len();
        new_nodes.push(remapped);
    }
    for r in &mut d.regs { r.next = remap[r.next]; }
    for aw in &mut d.arr_writes {
        aw.cond = remap[aw.cond];
        aw.addr = remap[aw.addr];
        aw.data = remap[aw.data];
    }
    for dw in &mut d.ddr_writes {
        dw.cond = remap[dw.cond];
        dw.addr = remap[dw.addr];
        dw.data = remap[dw.data];
    }
    for inp in &mut d.inputs {
        for x in &mut inp.val_nodes { *x = remap[*x]; }
        for x in &mut inp.xz_nodes { *x = remap[*x]; }
    }
    for out in &mut d.outputs {
        for x in &mut out.val_nodes { *x = remap[*x]; }
        for x in &mut out.xz_nodes { *x = remap[*x]; }
    }
    for (c, _) in &mut d.traps { *c = remap[*c]; }
    d.nodes = new_nodes;
}

fn remap_op32(op: &Op32, remap: &[NodeId]) -> Op32 {
    match *op {
        Op32::Const(v) => Op32::Const(v),
        Op32::RegRead(r) => Op32::RegRead(r),
        Op32::IoIn(i) => Op32::IoIn(i),
        Op32::Lut3(imm, a, b, c) => Op32::Lut3(
            imm,
            if lut3_uses_a(imm) { remap[a] } else { 0 },
            if lut3_uses_b(imm) { remap[b] } else { 0 },
            if lut3_uses_c(imm) { remap[c] } else { 0 },
        ),
        Op32::Lut4(imm, a, b, c, d) => Op32::Lut4(
            imm,
            if lut4_uses_k(imm, 0) { remap[a] } else { 0 },
            if lut4_uses_k(imm, 1) { remap[b] } else { 0 },
            if lut4_uses_k(imm, 2) { remap[c] } else { 0 },
            if lut4_uses_k(imm, 3) { remap[d] } else { 0 },
        ),
        Op32::Part(a, o, w) => Op32::Part(remap[a], o, w),
        Op32::Sext(a, s, d) => Op32::Sext(remap[a], s, d),
        Op32::Concat(a, b, lw) => Op32::Concat(remap[a], remap[b], lw),
        Op32::Shl(a, b) => Op32::Shl(remap[a], remap[b]),
        Op32::ShlImm(a, s) => Op32::ShlImm(remap[a], s),
        Op32::Lsr(a, b) => Op32::Lsr(remap[a], remap[b]),
        Op32::LsrImm(a, s) => Op32::LsrImm(remap[a], s),
        Op32::Asr(a, b) => Op32::Asr(remap[a], remap[b]),
        Op32::AsrImm(a, s) => Op32::AsrImm(remap[a], s),
        Op32::Red(k, a) => Op32::Red(k, remap[a]),
        Op32::Add { a, b, c, w, ret_cy } => Op32::Add { a: remap[a], b: remap[b], c: c.map(|x| remap[x]), w, ret_cy },
        Op32::Sub { a, b, c, w, ret_cy } => Op32::Sub { a: remap[a], b: remap[b], c: c.map(|x| remap[x]), w, ret_cy },
        Op32::Cmp(k, a, b) => Op32::Cmp(k, remap[a], remap[b]),
        Op32::Mux(c, a, b) => Op32::Mux(remap[c], remap[a], remap[b]),
        Op32::MulLo(a, b) => Op32::MulLo(remap[a], remap[b]),
        Op32::MulHi(a, b) => Op32::MulHi(remap[a], remap[b]),
        Op32::ArrLd { base, mask, addr } => Op32::ArrLd { base, mask, addr: remap[addr] },
        Op32::DdrLd { base, mask, addr } => Op32::DdrLd { base, mask, addr: remap[addr] },
    }
}

/// Logarithmic associative tree-height reduction on 2-input `AND`/`OR`/`XOR` (`Lut3`) and `ADD` chains!
///
/// Flattens linear chains (e.g., `(((a ^ b) ^ c) ^ d) ^ e`) into a balanced Huffman-style
/// min-height tree ordered by input depth — cutting critical path from `O(K)` to `O(log K)`!
fn balance_associative_trees(d: &mut Design32) {
    let n = d.nodes.len();
    let mut use_cnt = vec![0usize; n];
    for op in &d.nodes {
        for p in op32_preds(op) { use_cnt[p] += 1; }
    }
    for r in collect_roots(d) { use_cnt[r] += 1; }

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum AssocKind { And, Or, Xor, Add(u32) }

    let classify = |op: &Op32| -> Option<(AssocKind, NodeId, NodeId)> {
        match *op {
            Op32::Lut3(imm, a, b, _) if !lut3_uses_c(imm) => {
                if imm == LUT3_AND_AB as u8 { Some((AssocKind::And, a, b)) }
                else if imm == LUT3_OR_AB as u8 { Some((AssocKind::Or, a, b)) }
                else if imm == LUT3_XOR_AB as u8 { Some((AssocKind::Xor, a, b)) }
                else { None }
            }
            Op32::Add { a, b, c: None, w, ret_cy: false } => Some((AssocKind::Add(w), a, b)),
            _ => None,
        }
    };

    let mut b = Builder32::new(true);
    let mut map = vec![0usize; n];
    let mut depth = vec![0usize; n];

    for i in 0..n {
        if let Some((kind, a, bb)) = classify(&d.nodes[i]) {
            // Collect leaves of single-use internal chain nodes of the same associative op
            let mut leaves: Vec<(usize, NodeId)> = Vec::new();
            let mut work = vec![a, bb];
            while let Some(x) = work.pop() {
                if use_cnt[x] == 1 {
                    if let Some((k2, x1, x2)) = classify(&d.nodes[x]) {
                        if k2 == kind {
                            work.push(x1);
                            work.push(x2);
                            continue;
                        }
                    }
                }
                leaves.push((depth[x], map[x]));
            }
            if leaves.len() >= 3 {
                // Min-depth Huffman pairing (guaranteed minimum tree height!)
                while leaves.len() > 1 {
                    leaves.sort_by_key(|&(dep, id)| (dep, id));
                    let (d1, n1) = leaves.remove(0);
                    let (d2, n2) = leaves.remove(0);
                    let comb = match kind {
                        AssocKind::And => b.and(n1, n2),
                        AssocKind::Or => b.or(n1, n2),
                        AssocKind::Xor => b.xor(n1, n2),
                        AssocKind::Add(w) => b.emit(Op32::Add { a: n1, b: n2, c: None, w, ret_cy: false }),
                    };
                    leaves.push((d1.max(d2) + 1, comb));
                }
                let (fd, fid) = leaves[0];
                map[i] = fid;
                depth[i] = fd;
                continue;
            }
        }
        let remapped = remap_op32(&d.nodes[i], &map);
        let new_id = b.emit(remapped);
        map[i] = new_id;
        depth[i] = match d.nodes[i] {
            Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) => 0,
            _ => op32_preds(&d.nodes[i]).into_iter().map(|p| depth[p]).max().unwrap_or(0) + 1,
        };
    }

    for r in &mut d.regs { r.next = map[r.next]; }
    for aw in &mut d.arr_writes {
        aw.cond = map[aw.cond];
        aw.addr = map[aw.addr];
        aw.data = map[aw.data];
    }
    for dw in &mut d.ddr_writes {
        dw.cond = map[dw.cond];
        dw.addr = map[dw.addr];
        dw.data = map[dw.data];
    }
    for inp in &mut d.inputs {
        for x in &mut inp.val_nodes { *x = map[*x]; }
        for x in &mut inp.xz_nodes { *x = map[*x]; }
    }
    for out in &mut d.outputs {
        for x in &mut out.val_nodes { *x = map[*x]; }
        for x in &mut out.xz_nodes { *x = map[*x]; }
    }
    for (c, _) in &mut d.traps { *c = map[*c]; }
    d.nodes = b.nodes;
}

/// Evaluates a `Lut3` truth table on 3 single bits `(a, b, c) in {0,1}^3`.
#[inline]
fn eval_lut3_bit(imm: u8, a: u8, b: u8, c: u8) -> u8 {
    let idx = ((c & 1) << 2) | ((b & 1) << 1) | (a & 1);
    (imm >> idx) & 1
}

/// Composes `outer = Lut3(o_imm, o_inputs)` where `o_inputs[slot]` is replaced by
/// `inner = Lut3(i_imm, i_inputs)` whenever `union(remaining_outer, inner) <= 3` distinct inputs!
fn try_compose_lut3(
    o_imm: u8,
    o_in: [NodeId; 3],
    replace_slot: usize,
    i_imm: u8,
    i_in: [NodeId; 3],
    c0: NodeId,
) -> Option<(u8, NodeId, NodeId, NodeId)> {
    let mut vars: Vec<NodeId> = Vec::with_capacity(4);
    let o_used = [lut3_uses_a(o_imm), lut3_uses_b(o_imm), lut3_uses_c(o_imm)];
    let i_used = [lut3_uses_a(i_imm), lut3_uses_b(i_imm), lut3_uses_c(i_imm)];
    for s in 0..3 {
        if s != replace_slot && o_used[s] && !vars.contains(&o_in[s]) {
            vars.push(o_in[s]);
        }
    }
    for s in 0..3 {
        if i_used[s] && !vars.contains(&i_in[s]) {
            vars.push(i_in[s]);
        }
    }
    if vars.len() > 3 {
        return None;
    }
    vars.sort_unstable();
    let v_slot = |id: NodeId| -> usize { vars.iter().position(|&x| x == id).unwrap_or(0) };

    let mut new_imm = 0u8;
    for idx in 0..8u8 {
        let bits = [idx & 1, (idx >> 1) & 1, (idx >> 2) & 1];
        let ia = if i_used[0] { bits[v_slot(i_in[0])] } else { 0 };
        let ib = if i_used[1] { bits[v_slot(i_in[1])] } else { 0 };
        let ic = if i_used[2] { bits[v_slot(i_in[2])] } else { 0 };
        let iv = eval_lut3_bit(i_imm, ia, ib, ic);

        let mut ov = [0u8; 3];
        for s in 0..3 {
            if s == replace_slot {
                ov[s] = iv;
            } else if o_used[s] {
                ov[s] = bits[v_slot(o_in[s])];
            }
        }
        let out_b = eval_lut3_bit(o_imm, ov[0], ov[1], ov[2]);
        if out_b != 0 {
            new_imm |= 1 << idx;
        }
    }
    let na = *vars.get(0).unwrap_or(&c0);
    let nb = *vars.get(1).unwrap_or(&c0);
    let nc = *vars.get(2).unwrap_or(&c0);
    Some((new_imm, na, nb, nc))
}

/// Greedy bottom-up `OP_LUT3` super-node cone packing pass (Manticore CFU / LUT3 fusion).
///
/// Absorbs single-use (or depth-reducing!) `Lut3` producers into `Lut3` consumers whenever
/// the combined cone has `<= 3` distinct inputs — collapsing 2–5 bitwise/NOT/BITMUX ops
/// into ONE single-cycle `OP_LUT3` instruction!
fn pack_lut3_cones(d: &mut Design32) -> usize {
    let n = d.nodes.len();
    let mut use_cnt = vec![0usize; n];
    for op in &d.nodes {
        for p in op32_preds(op) { use_cnt[p] += 1; }
    }
    for r in collect_roots(d) { use_cnt[r] += 1; }

    let mut b = Builder32::new(true);
    let mut map = vec![0usize; n];
    let mut fused_count = 0usize;

    for i in 0..n {
        if let Op32::Lut3(o_imm, oa, ob, oc) = d.nodes[i] {
            let mut cur_imm = o_imm;
            let mut cur_in = [
                if lut3_uses_a(o_imm) { map[oa] } else { b.c0 },
                if lut3_uses_b(o_imm) { map[ob] } else { b.c0 },
                if lut3_uses_c(o_imm) { map[oc] } else { b.c0 },
            ];
            let orig_preds = [oa, ob, oc];
            let orig_used = [lut3_uses_a(o_imm), lut3_uses_b(o_imm), lut3_uses_c(o_imm)];
            // Try absorbing any child `Lut3` (prefer single-use first, OR allow multi-use if it
            // strictly reduces critical depth without growing total input count past 3!)
            let mut absorbed_any = true;
            while absorbed_any {
                absorbed_any = false;
                let cur_used = [lut3_uses_a(cur_imm), lut3_uses_b(cur_imm), lut3_uses_c(cur_imm)];
                for slot in 0..3 {
                    if !cur_used[slot] { continue; }
                    let child = cur_in[slot];
                    if let Op32::Lut3(i_imm, ia, ib, ic) = b.nodes[child] {
                        // Prefer absorbing if single-use OR if it's a 1-2 input LUT3 whose inputs
                        // are already partially shared with outer!
                        let is_single_orig = (0..3).any(|k| orig_used[k] && map[orig_preds[k]] == child && use_cnt[orig_preds[k]] == 1);
                        let i_in = [ia, ib, ic];
                        if let Some((nimm, na, nb, nc)) = try_compose_lut3(cur_imm, cur_in, slot, i_imm, i_in, b.c0) {
                            let new_nvars = (lut3_uses_a(nimm) as usize) + (lut3_uses_b(nimm) as usize) + (lut3_uses_c(nimm) as usize);
                            let old_nvars = (cur_used[0] as usize) + (cur_used[1] as usize) + (cur_used[2] as usize);
                            if is_single_orig || new_nvars <= old_nvars {
                                cur_imm = nimm;
                                cur_in = [na, nb, nc];
                                fused_count += 1;
                                absorbed_any = true;
                                break;
                            }
                        }
                    }
                }
            }
            map[i] = b.emit_lut3(cur_imm, cur_in[0], cur_in[1], cur_in[2]);
            continue;
        }
        // Also fold `Part(x, 0, w)` into `Lut3(AND, x, Const(mask32(w)))` when `x` is a `Lut3`
        // with <= 2 active inputs, saving an entire `OP_PART` instruction!
        if let Op32::Part(a, 0, w) = d.nodes[i] {
            if w > 0 && w < 32 {
                let ma = map[a];
                if let Op32::Lut3(i_imm, ia, ib, ic) = b.nodes[ma] {
                    let nvars = (lut3_uses_a(i_imm) as usize) + (lut3_uses_b(i_imm) as usize) + (lut3_uses_c(i_imm) as usize);
                    if nvars <= 2 {
                        let cmask = b.c32(mask32(w));
                        if let Some((nimm, na, nb, nc)) = try_compose_lut3(
                            LUT3_AND_AB as u8,
                            [ma, cmask, b.c0],
                            0,
                            i_imm,
                            [ia, ib, ic],
                            b.c0,
                        ) {
                            map[i] = b.emit_lut3(nimm, na, nb, nc);
                            fused_count += 1;
                            continue;
                        }
                    }
                }
            }
        }
        let remapped = remap_op32(&d.nodes[i], &map);
        map[i] = b.emit(remapped);
    }

    for r in &mut d.regs { r.next = map[r.next]; }
    for aw in &mut d.arr_writes {
        aw.cond = map[aw.cond];
        aw.addr = map[aw.addr];
        aw.data = map[aw.data];
    }
    for dw in &mut d.ddr_writes {
        dw.cond = map[dw.cond];
        dw.addr = map[dw.addr];
        dw.data = map[dw.data];
    }
    for inp in &mut d.inputs {
        for x in &mut inp.val_nodes { *x = map[*x]; }
        for x in &mut inp.xz_nodes { *x = map[*x]; }
    }
    for out in &mut d.outputs {
        for x in &mut out.val_nodes { *x = map[*x]; }
        for x in &mut out.xz_nodes { *x = map[*x]; }
    }
    for (c, _) in &mut d.traps { *c = map[*c]; }
    d.nodes = b.nodes;
    fused_count
}

/// Composes outer `Lut4(o_imm, o_in[0..4])` with inner `Lut4(i_imm, i_in[0..4])` replacing
/// `o_in[slot]` whenever the union of active non-constant inputs has `<= 4` distinct variables!
fn try_compose_lut4(
    o_imm: u16,
    o_in: [NodeId; 4],
    slot: usize,
    i_imm: u16,
    i_in: [NodeId; 4],
    c0: NodeId,
) -> Option<(u16, [NodeId; 4])> {
    let mut vars: Vec<NodeId> = Vec::with_capacity(7);
    let mut add_var = |v: NodeId| -> usize {
        if let Some(pos) = vars.iter().position(|&x| x == v) {
            pos
        } else {
            vars.push(v);
            vars.len() - 1
        }
    };
    let mut o_map = [0usize; 4];
    for s in 0..4 {
        if s != slot && lut4_uses_k(o_imm, s) {
            o_map[s] = add_var(o_in[s]);
        }
    }
    let mut i_map = [0usize; 4];
    for s in 0..4 {
        if lut4_uses_k(i_imm, s) {
            i_map[s] = add_var(i_in[s]);
        }
    }
    if vars.len() > 4 {
        return None;
    }
    let mut new_imm = 0u16;
    for idx in 0..16usize {
        let mut i_idx = 0usize;
        for s in 0..4 {
            if lut4_uses_k(i_imm, s) && ((idx >> i_map[s]) & 1) != 0 {
                i_idx |= 1 << s;
            }
        }
        let child_bit = ((i_imm >> i_idx) & 1) as usize;
        let mut o_idx = 0usize;
        for s in 0..4 {
            let bit = if s == slot {
                child_bit
            } else if lut4_uses_k(o_imm, s) {
                (idx >> o_map[s]) & 1
            } else {
                0
            };
            o_idx |= bit << s;
        }
        if ((o_imm >> o_idx) & 1) != 0 {
            new_imm |= 1 << idx;
        }
    }
    let n_in = [
        *vars.first().unwrap_or(&c0),
        *vars.get(1).unwrap_or(&c0),
        *vars.get(2).unwrap_or(&c0),
        *vars.get(3).unwrap_or(&c0),
    ];
    Some((new_imm, n_in))
}

#[inline]
fn op_as_lut4(op: &Op32, c0: NodeId) -> Option<(u16, [NodeId; 4])> {
    match *op {
        Op32::Lut3(imm8, a, b, c) => Some(((imm8 as u16) | ((imm8 as u16) << 8), [a, b, c, c0])),
        Op32::Lut4(imm16, a, b, c, d) => Some((imm16, [a, b, c, d])),
        _ => None,
    }
}

/// Bottom-up depth- and area-aware `OP_LUT4` cut packing pass.
///
/// Runs strictly AFTER 4-state lowering over independent Boolean value & X/Z rails:
/// - Absorbs single-use `Lut3`/`Lut4` children unconditionally into 4-feasible cuts.
/// - Absorbs multi-use children ONLY when it strictly reduces critical arrival depth
///   OR preserves/reduces input count (zero fan-in growth).
/// - Also folds `Part(x, 0, w)` masks into 3-input LUTs and 1-bit `Mux`es into `Lut4` cones!
fn pack_lut4_cones(d: &mut Design32) -> usize {
    // !HEURISTIC!: Greedy depth-prioritized bottom-up 4-cut absorption over already-lowered Boolean rails.
    let n = d.nodes.len();
    let mut use_cnt = vec![0usize; n];
    for op in &d.nodes {
        for p in op32_preds(op) { use_cnt[p] += 1; }
    }
    for r in collect_roots(d) { use_cnt[r] += 1; }

    let mut b = Builder32::new(true);
    let mut map = vec![0usize; n];
    let mut b_depth: Vec<usize> = Vec::with_capacity(n + 64);
    let mut fused_count = 0usize;

    let ensure_depth = |b: &Builder32, b_depth: &mut Vec<usize>, id: NodeId| -> usize {
        while b_depth.len() < b.nodes.len() {
            let k = b_depth.len();
            let dep = match b.nodes[k] {
                Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) => 0,
                ref op => op32_preds(op).into_iter().map(|p| b_depth[p]).max().unwrap_or(0) + 1,
            };
            b_depth.push(dep);
        }
        b_depth[id]
    };

    for i in 0..n {
        // Normalize 1-bit `Op32::Mux(c, t, f)` (where `t` and `f` are proven <= 1-bit wide!)
        // into `LUT3_BITMUX(t, f, c)` so control/flag mux chains fuse directly into `OP_LUT4`!
        let lut_init: Option<(u16, [NodeId; 4], [Option<NodeId>; 4])> = match d.nodes[i] {
            Op32::Lut3(imm8, oa, ob, oc) => {
                let tt = (imm8 as u16) | ((imm8 as u16) << 8);
                let ins = [
                    if lut3_uses_a(imm8) { map[oa] } else { b.c0 },
                    if lut3_uses_b(imm8) { map[ob] } else { b.c0 },
                    if lut3_uses_c(imm8) { map[oc] } else { b.c0 },
                    b.c0,
                ];
                let orig = [
                    if lut3_uses_a(imm8) { Some(oa) } else { None },
                    if lut3_uses_b(imm8) { Some(ob) } else { None },
                    if lut3_uses_c(imm8) { Some(oc) } else { None },
                    None,
                ];
                Some((tt, ins, orig))
            }
            Op32::Lut4(imm16, oa, ob, oc, od) => {
                let ins = [
                    if lut4_uses_k(imm16, 0) { map[oa] } else { b.c0 },
                    if lut4_uses_k(imm16, 1) { map[ob] } else { b.c0 },
                    if lut4_uses_k(imm16, 2) { map[oc] } else { b.c0 },
                    if lut4_uses_k(imm16, 3) { map[od] } else { b.c0 },
                ];
                let orig = [
                    if lut4_uses_k(imm16, 0) { Some(oa) } else { None },
                    if lut4_uses_k(imm16, 1) { Some(ob) } else { None },
                    if lut4_uses_k(imm16, 2) { Some(oc) } else { None },
                    if lut4_uses_k(imm16, 3) { Some(od) } else { None },
                ];
                Some((imm16, ins, orig))
            }
            Op32::Mux(oc, ot, of) if b.widths[map[ot]] <= 1 && b.widths[map[of]] <= 1 => {
                let mc = if b.widths[map[oc]] > 1 {
                    b.emit(Op32::Part(map[oc], 0, 1))
                } else {
                    map[oc]
                };
                let tt8 = LUT3_BITMUX as u16;
                let tt = tt8 | (tt8 << 8);
                let orig_c = if b.widths[map[oc]] <= 1 { Some(oc) } else { None };
                Some((tt, [map[ot], map[of], mc, b.c0], [Some(ot), Some(of), orig_c, None]))
            }
            _ => None,
        };

        if let Some((mut cur_imm, mut cur_in, orig_preds)) = lut_init {
            let mut absorbed_any = true;
            while absorbed_any {
                absorbed_any = false;
                let cur_used = [
                    lut4_uses_k(cur_imm, 0),
                    lut4_uses_k(cur_imm, 1),
                    lut4_uses_k(cur_imm, 2),
                    lut4_uses_k(cur_imm, 3),
                ];
                let old_nvars = cur_used.iter().filter(|&&u| u).count();
                let cur_dep = (0..4)
                    .filter(|&s| cur_used[s])
                    .map(|s| ensure_depth(&b, &mut b_depth, cur_in[s]))
                    .max()
                    .unwrap_or(0)
                    + 1;

                // Pick the single highest-value absorbable child (prioritize critical-path depth cut,
                // then single-use elimination!).
                let mut best_cand: Option<(isize, u16, [NodeId; 4])> = None;
                for slot in 0..4 {
                    if !cur_used[slot] { continue; }
                    let child = cur_in[slot];
                    let Some((i_imm, i_in)) = op_as_lut4(&b.nodes[child], b.c0) else { continue; };
                    let child_uses = orig_preds
                        .iter()
                        .filter_map(|&op| op.filter(|&orig_p| map[orig_p] == child).map(|orig_p| use_cnt[orig_p]))
                        .min()
                        .unwrap_or(4);
                    let is_single_orig = child_uses == 1;
                    if let Some((nimm, nin)) = try_compose_lut4(cur_imm, cur_in, slot, i_imm, i_in, b.c0) {
                        let new_nvars = (0..4).filter(|&s| lut4_uses_k(nimm, s)).count();
                        let new_dep = (0..4)
                            .filter(|&s| lut4_uses_k(nimm, s))
                            .map(|s| ensure_depth(&b, &mut b_depth, nin[s]))
                            .max()
                            .unwrap_or(0)
                            + 1;
                        let cuts_depth = new_dep < cur_dep;
                        if is_single_orig || (cuts_depth && child_uses <= 3 && new_nvars <= old_nvars + 1) {
                            // Prefer depth reduction first, then single-use op removal, then smaller fan-in!
                            let score = ((cur_dep as isize) - (new_dep as isize)) * 100
                                + if is_single_orig { 20 } else { 0 }
                                - (new_nvars as isize);
                            if best_cand.as_ref().map_or(true, |bc| score > bc.0) {
                                best_cand = Some((score, nimm, nin));
                            }
                        }
                    }
                }
                if let Some((_, nimm, nin)) = best_cand {
                    cur_imm = nimm;
                    cur_in = nin;
                    fused_count += 1;
                    absorbed_any = true;
                }
            }
            let nid = b.emit_lut4(cur_imm, cur_in[0], cur_in[1], cur_in[2], cur_in[3]);
            ensure_depth(&b, &mut b_depth, nid);
            map[i] = nid;
            continue;
        }

        // Fold `Part(x, 0, w)` into `Lut4(AND, x, Const(mask32(w)))` when `x` is a `Lut3`/`Lut4`
        // with `<= 3` active inputs, saving an entire `OP_PART` instruction!
        if let Op32::Part(a, 0, w) = d.nodes[i] {
            if w > 0 && w < 32 {
                let ma = map[a];
                if let Some((i_imm, i_in)) = op_as_lut4(&b.nodes[ma], b.c0) {
                    let nvars = (0..4).filter(|&s| lut4_uses_k(i_imm, s)).count();
                    if nvars <= 3 {
                        let cmask = b.c32(mask32(w));
                        let and_tt16 = (LUT3_AND_AB as u16) | ((LUT3_AND_AB as u16) << 8);
                        if let Some((nimm, nin)) = try_compose_lut4(
                            and_tt16,
                            [ma, cmask, b.c0, b.c0],
                            0,
                            i_imm,
                            i_in,
                            b.c0,
                        ) {
                            let nid = b.emit_lut4(nimm, nin[0], nin[1], nin[2], nin[3]);
                            ensure_depth(&b, &mut b_depth, nid);
                            map[i] = nid;
                            fused_count += 1;
                            continue;
                        }
                    }
                }
            }
        }
        let remapped = remap_op32(&d.nodes[i], &map);
        let nid = b.emit(remapped);
        ensure_depth(&b, &mut b_depth, nid);
        map[i] = nid;
    }

    for r in &mut d.regs { r.next = map[r.next]; }
    for aw in &mut d.arr_writes {
        aw.cond = map[aw.cond];
        aw.addr = map[aw.addr];
        aw.data = map[aw.data];
    }
    for dw in &mut d.ddr_writes {
        dw.cond = map[dw.cond];
        dw.addr = map[dw.addr];
        dw.data = map[dw.data];
    }
    for inp in &mut d.inputs {
        for x in &mut inp.val_nodes { *x = map[*x]; }
        for x in &mut inp.xz_nodes { *x = map[*x]; }
    }
    for out in &mut d.outputs {
        for x in &mut out.val_nodes { *x = map[*x]; }
        for x in &mut out.xz_nodes { *x = map[*x]; }
    }
    for (c, _) in &mut d.traps { *c = map[*c]; }
    d.nodes = b.nodes;
    fused_count
}

/// Checks if a canonical `Op32::Lut3(imm, a, b, c)` encodes a pure 1-bit 2:1 mux
/// `(sel ? t : f)` across any permutation of the 3 input slots!
fn decode_lut3_mux(imm: u8, a: NodeId, b: NodeId, c: NodeId) -> Option<(NodeId, NodeId, NodeId)> {
    if !(lut3_uses_a(imm) && lut3_uses_b(imm) && lut3_uses_c(imm)) {
        return None;
    }
    let ins = [a, b, c];
    for sel_s in 0..3 {
        let o0 = (sel_s + 1) % 3;
        let o1 = (sel_s + 2) % 3;
        for (t_s, f_s) in [(o0, o1), (o1, o0)] {
            let mut ok = true;
            for idx in 0..8u8 {
                let sv = (idx >> sel_s) & 1;
                let tv = (idx >> t_s) & 1;
                let fv = (idx >> f_s) & 1;
                let exp = if sv != 0 { tv } else { fv };
                if ((imm >> idx) & 1) != exp {
                    ok = false;
                    break;
                }
            }
            if ok {
                return Some((ins[sel_s], ins[t_s], ins[f_s]));
            }
        }
    }
    None
}

/// Exact Order-Preserving Priority-Mux Tree Balancing (Depth Reduction).
///
/// Linear priority mux chains (`mux(c_k, v_k, mux(c_{k-1}, v_{k-1}, ... default))`, both 32-bit
/// `Op32::Mux` and 1-bit `Op32::Lut3` bit-muxes!) obey the strictly associative semigroup law:
///   `(t_hi, v_hi) ∘ (t_lo, v_lo) = (t_hi | t_lo, Mux(t_hi, v_hi, v_lo))`
/// which holds BIT-EXACTLY even when select conditions overlap! Greedy adjacent min-depth merging
/// collapses linear `O(L)` FSM `case`/`if-else-if` chains into optimal `O(log L)` arrival-time trees.
fn balance_priority_mux_trees(d: &mut Design32) {
    // !HEURISTIC!: Greedy adjacent min-depth semigroup pairing accepted only when whole-DAG depth strictly improves.
    let n = d.nodes.len();
    let mut use_cnt = vec![0usize; n];
    for op in &d.nodes {
        for p in op32_preds(op) {
            use_cnt[p] += 1;
        }
    }
    for r in collect_roots(d) {
        use_cnt[r] += 1;
    }

    let as_mux = |op: &Op32| -> Option<(NodeId, NodeId, NodeId, bool)> {
        match *op {
            Op32::Mux(c, t, f) => Some((c, t, f, false)),
            Op32::Lut3(imm, a, b, c) => decode_lut3_mux(imm, a, b, c).map(|(s, t, f)| (s, t, f, true)),
            _ => None,
        }
    };

    let mut b = Builder32::new(true);
    let mut map = vec![0usize; n];
    let mut depth = vec![0usize; n];

    for i in 0..n {
        let orig_dep = match d.nodes[i] {
            Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) => 0,
            _ => op32_preds(&d.nodes[i]).into_iter().map(|p| depth[p]).max().unwrap_or(0) + 1,
        };
        if let Some((c0, t0, f0, is_1b)) = as_mux(&d.nodes[i]) {
            let mut chain: Vec<(NodeId, NodeId)> = vec![(c0, t0)];
            let mut cur_f = f0;
            let mut shared_steps = 0usize;
            while chain.len() < 256 {
                if let Some((cn, tn, fnxt, n1b)) = as_mux(&d.nodes[cur_f]) {
                    if n1b != is_1b {
                        break;
                    }
                    if use_cnt[cur_f] > 1 {
                        shared_steps += 1;
                        if shared_steps > 2 && chain.len() < 5 {
                            break;
                        }
                    }
                    chain.push((cn, tn));
                    cur_f = fnxt;
                } else {
                    break;
                }
            }
            let min_len = if shared_steps > 0 { 6 } else { 4 };
            if chain.len() >= min_len {
                let mut items: Vec<(Option<NodeId>, NodeId, usize)> = Vec::with_capacity(chain.len() + 1);
                for (c_old, v_old) in chain {
                    let mc = map[c_old];
                    // For word-level `Op32::Mux`, hardware selects on bit 0; for bitwise `Op32::Lut3`
                    // bit-muxes (`is_1b == true`), preserve the full per-bit select mask!
                    let mc_eff = if !is_1b && b.widths[mc] > 1 {
                        b.emit(Op32::Part(mc, 0, 1))
                    } else {
                        mc
                    };
                    let mv = map[v_old];
                    let dep = depth[c_old].max(depth[v_old]);
                    items.push((Some(mc_eff), mv, dep));
                }
                items.push((None, map[cur_f], depth[cur_f]));

                while items.len() > 1 {
                    let mut best_j = 0usize;
                    let mut best_d = usize::MAX;
                    for j in 0..(items.len() - 1) {
                        let d_pair = items[j].2.max(items[j + 1].2);
                        if d_pair < best_d {
                            best_d = d_pair;
                            best_j = j;
                        }
                    }
                    let hi = items[best_j];
                    let lo = items.remove(best_j + 1);
                    let hc = hi.0.expect("non-tail priority item has select");
                    let new_v = if is_1b {
                        b.bitmux(hc, hi.1, lo.1)
                    } else {
                        b.emit(Op32::Mux(hc, hi.1, lo.1))
                    };
                    let new_c = lo.0.map(|lc| b.or(hc, lc));
                    items[best_j] = (new_c, new_v, best_d + 1);
                }
                map[i] = items[0].1;
                depth[i] = items[0].2;
                continue;
            }
        }
        let remapped = remap_op32(&d.nodes[i], &map);
        let new_id = b.emit(remapped);
        map[i] = new_id;
        depth[i] = orig_dep;
    }

    for r in &mut d.regs { r.next = map[r.next]; }
    for aw in &mut d.arr_writes {
        aw.cond = map[aw.cond];
        aw.addr = map[aw.addr];
        aw.data = map[aw.data];
    }
    for dw in &mut d.ddr_writes {
        dw.cond = map[dw.cond];
        dw.addr = map[dw.addr];
        dw.data = map[dw.data];
    }
    for inp in &mut d.inputs {
        for x in &mut inp.val_nodes { *x = map[*x]; }
        for x in &mut inp.xz_nodes { *x = map[*x]; }
    }
    for out in &mut d.outputs {
        for x in &mut out.val_nodes { *x = map[*x]; }
        for x in &mut out.xz_nodes { *x = map[*x]; }
    }
    for (c, _) in &mut d.traps { *c = map[*c]; }
    d.nodes = b.nodes;
}

/// Spatially replicates a compiled `Design32` into `instances` (`K >= 1`) completely independent
/// simulation instances executing in lockstep on disjoint sub-grids of the physical 2D Torus!
pub fn replicate_design32(base: &Design32, instances: usize) -> Design32 {
    if instances <= 1 {
        return base.clone();
    }
    let mut nodes: Vec<Op32> = Vec::with_capacity(base.nodes.len() * instances);
    let mut regs: Vec<Reg32> = Vec::with_capacity(base.regs.len() * instances);
    let mut arrays: Vec<ArrLayout32> = Vec::with_capacity(base.arrays.len() * instances);
    let mut arr_writes: Vec<ArrWrite32> = Vec::with_capacity(base.arr_writes.len() * instances);
    let mut ddr_arrays: Vec<DdrArrayLayout32> = Vec::with_capacity(base.ddr_arrays.len() * instances);
    let mut ddr_writes: Vec<DdrWrite32> = Vec::with_capacity(base.ddr_writes.len() * instances);
    let mut inputs: Vec<Port32> = Vec::with_capacity(base.inputs.len() * instances);
    let mut outputs: Vec<Port32> = Vec::with_capacity(base.outputs.len() * instances);
    let mut traps: Vec<(NodeId, u32)> = Vec::with_capacity(base.traps.len() * instances);

    let mut next_arr_base: u32 = 0;
    let mut next_ddr_word: u32 = 0;
    let mut next_io_idx: usize = 0;

    for inst in 0..instances {
        let reg_off = regs.len();
        let mut arr_base_remap: HashMap<u32, u32> = HashMap::new();
        for a in &base.arrays {
            let nb = next_arr_base;
            arr_base_remap.insert(a.base_addr, nb);
            let cnt = a.init_words.len().max(1) as u32;
            arrays.push(ArrLayout32 {
                name: format!("i{inst}_{}", a.name),
                base_addr: nb,
                addr_mask: a.addr_mask,
                init_words: a.init_words.clone(),
                instance: inst,
            });
            next_arr_base += cnt;
        }
        let mut ddr_base_remap: HashMap<u32, u32> = HashMap::new();
        for da in &base.ddr_arrays {
            let nw = next_ddr_word;
            ddr_base_remap.insert(da.base_word, nw);
            let cnt = da.init_words.len().max(1) as u32;
            ddr_arrays.push(DdrArrayLayout32 {
                name: format!("i{inst}_{}", da.name),
                base_word: nw,
                addr_mask: da.addr_mask,
                init_words: da.init_words.clone(),
            });
            next_ddr_word += cnt;
        }

        let mut io_remap: HashMap<usize, usize> = HashMap::new();
        for op in &base.nodes {
            if let Op32::IoIn(old_i) = *op {
                io_remap.entry(old_i).or_insert_with(|| {
                    let ni = next_io_idx;
                    next_io_idx += 1;
                    ni
                });
            }
        }

        let node_off = nodes.len();
        let mut nmap = vec![0usize; base.nodes.len()];
        for (i, op) in base.nodes.iter().enumerate() {
            nmap[i] = node_off + i;
            let cloned = match *op {
                Op32::Const(v) => Op32::Const(v),
                Op32::RegRead(r) => Op32::RegRead(reg_off + r),
                Op32::IoIn(k) => Op32::IoIn(io_remap[&k]),
                Op32::ArrLd { base: ab, mask, addr } => Op32::ArrLd {
                    base: *arr_base_remap.get(&ab).unwrap_or(&ab),
                    mask,
                    addr: node_off + addr,
                },
                Op32::DdrLd { base: db, mask, addr } => Op32::DdrLd {
                    base: *ddr_base_remap.get(&db).unwrap_or(&db),
                    mask,
                    addr: node_off + addr,
                },
                ref other => remap_op32(other, &nmap),
            };
            nodes.push(cloned);
        }

        for r in &base.regs {
            regs.push(Reg32 {
                name: format!("i{inst}_{}", r.name),
                init: r.init,
                next: node_off + r.next,
                instance: inst,
            });
        }
        for aw in &base.arr_writes {
            arr_writes.push(ArrWrite32 {
                base: *arr_base_remap.get(&aw.base).unwrap_or(&aw.base),
                mask: aw.mask,
                cond: node_off + aw.cond,
                addr: node_off + aw.addr,
                data: node_off + aw.data,
            });
        }
        for dw in &base.ddr_writes {
            ddr_writes.push(DdrWrite32 {
                base: *ddr_base_remap.get(&dw.base).unwrap_or(&dw.base),
                mask: dw.mask,
                cond: node_off + dw.cond,
                addr: node_off + dw.addr,
                data: node_off + dw.data,
            });
        }
        for inp in &base.inputs {
            inputs.push(Port32 {
                name: format!("i{inst}_{}", inp.name),
                width: inp.width,
                val_nodes: inp.val_nodes.iter().map(|&x| node_off + x).collect(),
                xz_nodes: inp.xz_nodes.iter().map(|&x| node_off + x).collect(),
            });
        }
        for out in &base.outputs {
            outputs.push(Port32 {
                name: format!("i{inst}_{}", out.name),
                width: out.width,
                val_nodes: out.val_nodes.iter().map(|&x| node_off + x).collect(),
                xz_nodes: out.xz_nodes.iter().map(|&x| node_off + x).collect(),
            });
        }
        for &(c, code) in &base.traps {
            traps.push((node_off + c, ((inst as u32) << 8) | (code & 0xff)));
        }
    }

    let mut stats = base.stats.clone();
    stats.after_lut3_pack = count_active_ops(&nodes);
    Design32 {
        top_module: base.top_module.clone(),
        four_state: base.four_state,
        instances,
        nodes,
        regs,
        arrays,
        arr_writes,
        ddr_arrays,
        ddr_writes,
        inputs,
        outputs,
        traps,
        stats,
    }
}
