//! Lowering from parsed Icarus Verilog 12.0 (`.vvp`) into a word-level
//! 64-bit SSA DAG with optional IEEE-1364 4-state `(val, xz)` semantics,
//! compile-time `initial` evaluation, symbolic if-conversion of behavioral
//! `.thread` blocks (`always @*` and `always @(posedge clk)`), shadow-RAM
//! array mapping, constant folding, copy propagation, and DCE.

use std::collections::{BTreeMap, HashMap, HashSet};

use crate::vvp_parser::*;

pub type NodeId = usize;

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
#[allow(dead_code)]
pub enum DagOp {
    Const(u64),
    /// Current-cycle value of a sequential register limb `(reg_idx, limb_idx, is_xz)`.
    RegRead(usize),
    /// Primary input stimulus word `io_in_idx` (value limb; in 4-state, xz is separate word or 0).
    IoIn(usize),
    Mov(NodeId),
    And(NodeId, NodeId),
    Or(NodeId, NodeId),
    Xor(NodeId, NodeId),
    Not(NodeId, u32),      // width
    AndN(NodeId, NodeId),  // a & !b
    Part(NodeId, u32, u32), // src, offset, width
    Sext(NodeId, u32, u32), // src, src_w, dst_w
    Concat(NodeId, NodeId, u32), // lo, hi, lo_w
    Shl(NodeId, NodeId),
    ShlImm(NodeId, u32),
    Lsr(NodeId, NodeId),
    LsrImm(NodeId, u32),
    Asr(NodeId, NodeId),
    AsrImm(NodeId, u32),
    RedOr(NodeId),
    RedNor(NodeId),
    RedXor(NodeId),
    Add(NodeId, NodeId, u32), // width
    Sub(NodeId, NodeId, u32), // width
    Mul(NodeId, NodeId),      // 32x32 -> 64
    Eq(NodeId, NodeId),
    Ne(NodeId, NodeId),
    Ltu(NodeId, NodeId),
    Lts(NodeId, NodeId),
    Leu(NodeId, NodeId),
    Les(NodeId, NodeId),
    Mux(NodeId, NodeId, NodeId),    // cond, if_true, if_false
    BitMux(NodeId, NodeId, NodeId), // mask, if_1, if_0 => (if_1 & mask) | (if_0 & !mask)
    ArrLd { base: u32, mask: u32, addr: NodeId },
}

#[derive(Clone, Debug)]
pub struct WordVec {
    pub width: u32,
    pub val: Vec<NodeId>,
    /// Present only when `four_state == true`; otherwise empty (all-zero xz).
    pub xz: Vec<NodeId>,
}

#[derive(Clone, Debug)]
#[allow(dead_code)]
pub struct RegSlot {
    pub name: String,
    pub var_id: String,
    pub limb: usize,
    pub is_xz: bool,
    pub init: u64,
    pub next: NodeId,
}

#[derive(Clone, Debug)]
#[allow(dead_code)]
pub struct ArrWrite {
    pub base: u32,
    pub mask: u32,
    pub cond: NodeId,
    pub addr: NodeId,
    pub data: NodeId,
}

#[derive(Clone, Debug)]
pub struct PortBinding {
    pub name: String,
    pub width: u32,
    pub val_nodes: Vec<NodeId>,
    pub xz_nodes: Vec<NodeId>,
}

#[derive(Clone, Debug)]
#[allow(dead_code)]
pub struct ArrayLayout {
    pub array_id: String,
    pub name: String,
    pub count: usize,
    pub elem_width: u32,
    pub limbs_per_elem: usize,
    pub base_addr: u32,
    pub addr_mask: u32,
    pub init_words: Vec<u64>,
}

#[derive(Clone, Debug)]
pub struct LoweredDesign {
    pub top_module: String,
    pub clk_name: Option<String>,
    pub four_state: bool,
    pub nodes: Vec<DagOp>,
    pub regs: Vec<RegSlot>,
    pub arrays: Vec<ArrayLayout>,
    pub arr_writes: Vec<ArrWrite>,
    pub inputs: Vec<PortBinding>,
    pub outputs: Vec<PortBinding>,
    pub traps: Vec<(NodeId, u32)>,
}

fn mask_u64(w: u32) -> u64 {
    if w == 0 || w >= 64 { u64::MAX } else { (1u64 << w) - 1 }
}

fn limb_width(total_w: u32, limb: usize) -> u32 {
    let rem = total_w.saturating_sub((limb as u32) * 64);
    rem.min(64)
}

fn num_limbs(w: u32) -> usize {
    ((w.max(1) + 63) / 64) as usize
}

struct DagBuilder {
    four_state: bool,
    nodes: Vec<DagOp>,
    /// Upper bound on active bit width of each node (0..=64) to eliminate redundant `Part(x, 0, w)`!
    widths: Vec<u32>,
    cse: HashMap<DagOp, NodeId>,
    c0: NodeId,
    c1: NodeId,
}

impl DagBuilder {
    fn new(four_state: bool) -> Self {
        let mut b = Self {
            four_state,
            nodes: Vec::new(),
            widths: Vec::new(),
            cse: HashMap::new(),
            c0: 0,
            c1: 0,
        };
        b.c0 = b.emit(DagOp::Const(0));
        b.c1 = b.emit(DagOp::Const(1));
        b
    }

    fn op_width(&self, op: &DagOp) -> u32 {
        match *op {
            DagOp::Const(v) => if v == 0 { 0 } else { 64 - v.leading_zeros() },
            DagOp::RegRead(_) | DagOp::IoIn(_) | DagOp::ArrLd { .. } => 64,
            DagOp::Mov(a) => self.widths[a],
            DagOp::And(a, b) => self.widths[a].min(self.widths[b]),
            DagOp::Or(a, b) | DagOp::Xor(a, b) | DagOp::Mux(_, a, b) => self.widths[a].max(self.widths[b]),
            DagOp::BitMux(m, a, b) => self.widths[a].min(self.widths[m]).max(self.widths[b]),
            DagOp::AndN(a, _) => self.widths[a],
            DagOp::Not(_, w) => w.min(64),
            DagOp::Part(_, _, w) => if w == 0 { 64 } else { w.min(64) },
            DagOp::Sext(_, _, dw) => if dw == 0 { 64 } else { dw.min(64) },
            DagOp::Concat(_, hi, lo_w) => (lo_w + self.widths[hi]).min(64),
            DagOp::ShlImm(a, s) => (self.widths[a] + s).min(64),
            DagOp::LsrImm(a, s) => self.widths[a].saturating_sub(s),
            DagOp::Shl(_, _) | DagOp::Lsr(_, _) | DagOp::Asr(_, _) | DagOp::AsrImm(_, _) | DagOp::Mul(_, _) => 64,
            DagOp::Add(_, _, w) | DagOp::Sub(_, _, w) => if w == 0 { 64 } else { w.min(64) },
            DagOp::RedOr(_) | DagOp::RedNor(_) | DagOp::RedXor(_)
            | DagOp::Eq(_, _) | DagOp::Ne(_, _) | DagOp::Ltu(_, _) | DagOp::Lts(_, _)
            | DagOp::Leu(_, _) | DagOp::Les(_, _) => 1,
        }
    }

    fn as_const(&self, id: NodeId) -> Option<u64> {
        match self.nodes[id] {
            DagOp::Const(v) => Some(v),
            _ => None,
        }
    }

    fn collect_and_terms(&self, id: NodeId, or_depth: u32, out: &mut Vec<NodeId>) {
        if out.len() >= 128 { return; }
        if !out.contains(&id) {
            out.push(id);
        }
        match self.nodes[id] {
            DagOp::And(x, y) => {
                self.collect_and_terms(x, or_depth, out);
                self.collect_and_terms(y, or_depth, out);
            }
            DagOp::Or(x, y) if or_depth > 0 => {
                let mut tx = Vec::new();
                let mut ty = Vec::new();
                self.collect_and_terms(x, or_depth - 1, &mut tx);
                self.collect_and_terms(y, or_depth - 1, &mut ty);
                for t in tx {
                    if ty.contains(&t) && !out.contains(&t) {
                        out.push(t);
                    }
                }
            }
            _ => {}
        }
    }

    fn is_bool_complement(&self, a: NodeId, b: NodeId) -> bool {
        if self.widths[a] > 1 || self.widths[b] > 1 {
            return false;
        }
        matches!(self.nodes[a], DagOp::RedNor(x) if x == b)
            || matches!(self.nodes[b], DagOp::RedNor(x) if x == a)
    }

    fn try_combine_or1(&mut self, a: NodeId, b: NodeId) -> Option<NodeId> {
        if a == b { return Some(a); }
        if self.is_bool_complement(a, b) { return Some(self.c1); }
        if let (DagOp::And(a0, a1), DagOp::And(b0, b1)) = (self.nodes[a].clone(), self.nodes[b].clone()) {
            if a0 == b0 {
                let o = self.emit(DagOp::Or(a1, b1));
                return Some(self.emit(DagOp::And(a0, o)));
            }
            if a0 == b1 {
                let o = self.emit(DagOp::Or(a1, b0));
                return Some(self.emit(DagOp::And(a0, o)));
            }
            if a1 == b0 {
                let o = self.emit(DagOp::Or(a0, b1));
                return Some(self.emit(DagOp::And(a1, o)));
            }
            if a1 == b1 {
                let o = self.emit(DagOp::Or(a0, b0));
                return Some(self.emit(DagOp::And(a1, o)));
            }
        }
        if let DagOp::And(a0, a1) = self.nodes[a] {
            if a0 == b || a1 == b { return Some(b); }
            if self.is_bool_complement(a0, b) { return Some(self.emit(DagOp::Or(a1, b))); }
            if self.is_bool_complement(a1, b) { return Some(self.emit(DagOp::Or(a0, b))); }
        }
        if let DagOp::And(b0, b1) = self.nodes[b] {
            if b0 == a || b1 == a { return Some(a); }
            if self.is_bool_complement(b0, a) { return Some(self.emit(DagOp::Or(a, b1))); }
            if self.is_bool_complement(b1, a) { return Some(self.emit(DagOp::Or(a, b0))); }
        }
        None
    }

    fn bool_contradicts(&self, a: NodeId, b: NodeId) -> bool {
        if self.widths[a] > 1 || self.widths[b] > 1 {
            return false;
        }
        let mut ta = Vec::new();
        let mut tb = Vec::new();
        self.collect_and_terms(a, 8, &mut ta);
        self.collect_and_terms(b, 8, &mut tb);
        for &x in &ta {
            if let DagOp::RedNor(inner) = self.nodes[x] {
                if tb.contains(&inner) { return true; }
            }
        }
        for &y in &tb {
            if let DagOp::RedNor(inner) = self.nodes[y] {
                if ta.contains(&inner) { return true; }
            }
        }
        false
    }

    fn emit(&mut self, op: DagOp) -> NodeId {
        // Algebraic & constant folding before CSE.
        let simplified = match op {
            DagOp::Mov(a) => return a,
            DagOp::And(a, b) => {
                if a == b { return a; }
                if let Some(va) = self.as_const(a) {
                    if va == 0 { return self.c0; }
                    if va == u64::MAX { return b; }
                    if let Some(vb) = self.as_const(b) {
                        return self.const_u64(va & vb);
                    }
                }
                if let Some(vb) = self.as_const(b) {
                    if vb == 0 { return self.c0; }
                    if vb == u64::MAX { return a; }
                }
                // Boolean contradiction, idempotence & dead-disjunct pruning for 1-bit control predicates:
                // `x & !x == 0`, `(c & x) & x == c & x`, and `(p | q) & c == q & c` when `p & c == 0`!
                if self.widths[a] <= 1 && self.widths[b] <= 1 {
                    let mut ta = Vec::new();
                    let mut tb = Vec::new();
                    self.collect_and_terms(a, 8, &mut ta);
                    self.collect_and_terms(b, 8, &mut tb);
                    if ta.contains(&b) { return a; }
                    if tb.contains(&a) { return b; }
                    for &x in &ta {
                        if let DagOp::RedNor(inner) = self.nodes[x] {
                            if tb.contains(&inner) { return self.c0; }
                        }
                    }
                    for &y in &tb {
                        if let DagOp::RedNor(inner) = self.nodes[y] {
                            if ta.contains(&inner) { return self.c0; }
                        }
                    }
                    if let DagOp::Or(a0, a1) = self.nodes[a] {
                        if self.bool_contradicts(a0, b) {
                            return self.emit(DagOp::And(a1, b));
                        }
                        if self.bool_contradicts(a1, b) {
                            return self.emit(DagOp::And(a0, b));
                        }
                    }
                    if let DagOp::Or(b0, b1) = self.nodes[b] {
                        if self.bool_contradicts(a, b0) {
                            return self.emit(DagOp::And(a, b1));
                        }
                        if self.bool_contradicts(a, b1) {
                            return self.emit(DagOp::And(a, b0));
                        }
                    }
                }
                DagOp::And(a.min(b), a.max(b))
            }
            DagOp::Or(a, b) => {
                if a == b { return a; }
                if let Some(va) = self.as_const(a) {
                    if va == 0 { return b; }
                    if va == u64::MAX { return a; }
                    if let Some(vb) = self.as_const(b) {
                        return self.const_u64(va | vb);
                    }
                }
                if let Some(vb) = self.as_const(b) {
                    if vb == 0 { return a; }
                    if vb == u64::MAX { return b; }
                }
                // Fuse `Or(lo, ShlImm(hi, k))` where `widths[lo] <= k` -> single `OP_CONCAT`!
                if let DagOp::ShlImm(hi, k) = self.nodes[b] {
                    if k > 0 && k < 64 && self.widths[a] <= k {
                        return self.emit(DagOp::Concat(a, hi, k));
                    }
                }
                if let DagOp::ShlImm(hi, k) = self.nodes[a] {
                    if k > 0 && k < 64 && self.widths[b] <= k {
                        return self.emit(DagOp::Concat(b, hi, k));
                    }
                }
                if self.widths[a] <= 1 && self.widths[b] <= 1 {
                    if let Some(c) = self.try_combine_or1(a, b) {
                        return c;
                    }
                    if let DagOp::Or(a0, a1) = self.nodes[a] {
                        if let Some(c) = self.try_combine_or1(a0, b) {
                            return self.emit(DagOp::Or(c, a1));
                        }
                        if let Some(c) = self.try_combine_or1(a1, b) {
                            return self.emit(DagOp::Or(a0, c));
                        }
                    }
                    if let DagOp::Or(b0, b1) = self.nodes[b] {
                        if let Some(c) = self.try_combine_or1(a, b0) {
                            return self.emit(DagOp::Or(c, b1));
                        }
                        if let Some(c) = self.try_combine_or1(a, b1) {
                            return self.emit(DagOp::Or(b0, c));
                        }
                    }
                }
                DagOp::Or(a.min(b), a.max(b))
            }
            DagOp::Xor(a, b) => {
                if a == b { return self.c0; }
                if let Some(va) = self.as_const(a) {
                    if va == 0 { return b; }
                    if let Some(vb) = self.as_const(b) {
                        return self.const_u64(va ^ vb);
                    }
                }
                if let Some(vb) = self.as_const(b) {
                    if vb == 0 { return a; }
                }
                DagOp::Xor(a.min(b), a.max(b))
            }
            DagOp::Not(a, w) => {
                if let Some(va) = self.as_const(a) {
                    return self.const_u64((!va) & mask_u64(w));
                }
                DagOp::Not(a, w)
            }
            DagOp::AndN(a, b) => {
                if a == b { return self.c0; }
                if let Some(va) = self.as_const(a) {
                    if va == 0 { return self.c0; }
                    if let Some(vb) = self.as_const(b) {
                        return self.const_u64(va & !vb);
                    }
                }
                if let Some(vb) = self.as_const(b) {
                    if vb == 0 { return a; }
                    if vb == u64::MAX { return self.c0; }
                }
                DagOp::AndN(a, b)
            }
            DagOp::Part(a, off, w) => {
                if let Some(va) = self.as_const(a) {
                    let v = if off >= 64 { 0 } else { (va >> off) & mask_u64(w) };
                    return self.const_u64(v);
                }
                let eff_w = if w == 0 || w >= 64 { 64 } else { w };
                if off == 0 && self.widths[a] <= eff_w {
                    return a;
                }
                if off >= self.widths[a] {
                    return self.c0;
                }
                // Collapse nested `Part(Part(x, o1, w1), o2, w2)` -> single `Part`!
                if let DagOp::Part(inner, o1, w1) = self.nodes[a] {
                    let w1_eff = if w1 == 0 || w1 >= 64 { 64 } else { w1 };
                    if off >= w1_eff {
                        return self.c0;
                    }
                    let new_w = eff_w.min(w1_eff - off);
                    return self.emit(DagOp::Part(inner, o1 + off, new_w));
                }
                // Collapse `Part(ShlImm(x, s), off, w)` when `off >= s`!
                if let DagOp::ShlImm(inner, s) = self.nodes[a] {
                    if off >= s {
                        return self.emit(DagOp::Part(inner, off - s, eff_w));
                    }
                    if off + eff_w <= s {
                        return self.c0;
                    }
                }
                // Collapse `Part(Concat(lo, hi, lo_w), off, w)` when wholly inside lo or hi!
                if let DagOp::Concat(lo, hi, lo_w) = self.nodes[a] {
                    if off >= lo_w {
                        return self.emit(DagOp::Part(hi, off - lo_w, eff_w));
                    }
                    if off + eff_w <= lo_w {
                        return self.emit(DagOp::Part(lo, off, eff_w));
                    }
                }
                DagOp::Part(a, off, eff_w)
            }
            DagOp::Sext(a, sw, dw) => {
                if let Some(va) = self.as_const(a) {
                    let sbit = sw.saturating_sub(1).min(63);
                    let neg = ((va >> sbit) & 1) != 0;
                    let lo_m = mask_u64(sw);
                    let raw = if neg { va | !lo_m } else { va & lo_m };
                    return self.const_u64(raw & mask_u64(dw));
                }
                DagOp::Sext(a, sw, dw)
            }
            DagOp::Concat(lo, hi, lo_w) => {
                if lo_w == 0 { return hi; }
                if lo_w >= 64 { return lo; }
                if let (Some(vl), Some(vh)) = (self.as_const(lo), self.as_const(hi)) {
                    return self.const_u64((vl & mask_u64(lo_w)) | (vh << lo_w));
                }
                if let Some(vh) = self.as_const(hi) {
                    if vh == 0 {
                        return self.emit(DagOp::Part(lo, 0, lo_w));
                    }
                }
                DagOp::Concat(lo, hi, lo_w)
            }
            DagOp::ShlImm(a, s) => {
                if s == 0 { return a; }
                if s >= 64 { return self.c0; }
                if let Some(va) = self.as_const(a) {
                    return self.const_u64(va << s);
                }
                DagOp::ShlImm(a, s)
            }
            DagOp::LsrImm(a, s) => {
                if s == 0 { return a; }
                if s >= 64 || s >= self.widths[a] { return self.c0; }
                if let Some(va) = self.as_const(a) {
                    return self.const_u64(va >> s);
                }
                DagOp::LsrImm(a, s)
            }
            DagOp::AsrImm(a, s) => {
                if s == 0 { return a; }
                if let Some(va) = self.as_const(a) {
                    return self.const_u64(((va as i64) >> s.min(63)) as u64);
                }
                DagOp::AsrImm(a, s)
            }
            DagOp::RedOr(a) => {
                if let Some(va) = self.as_const(a) {
                    return if va != 0 { self.c1 } else { self.c0 };
                }
                DagOp::RedOr(a)
            }
            DagOp::RedNor(a) => {
                if let Some(va) = self.as_const(a) {
                    return if va == 0 { self.c1 } else { self.c0 };
                }
                if let DagOp::RedNor(inner) = self.nodes[a] {
                    if self.widths[inner] <= 1 {
                        return inner;
                    }
                }
                DagOp::RedNor(a)
            }
            DagOp::RedXor(a) => {
                if let Some(va) = self.as_const(a) {
                    return self.const_u64((va.count_ones() & 1) as u64);
                }
                DagOp::RedXor(a)
            }
            DagOp::Add(a, b, w) => {
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return self.const_u64(va.wrapping_add(vb) & mask_u64(w));
                }
                if let Some(va) = self.as_const(a) {
                    if va == 0 { return self.emit(DagOp::Part(b, 0, w)); }
                }
                if let Some(vb) = self.as_const(b) {
                    if vb == 0 { return self.emit(DagOp::Part(a, 0, w)); }
                }
                DagOp::Add(a.min(b), a.max(b), w)
            }
            DagOp::Sub(a, b, w) => {
                if a == b { return self.c0; }
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return self.const_u64(va.wrapping_sub(vb) & mask_u64(w));
                }
                if let Some(vb) = self.as_const(b) {
                    if vb == 0 { return self.emit(DagOp::Part(a, 0, w)); }
                }
                DagOp::Sub(a, b, w)
            }
            DagOp::Mul(a, b) => {
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return self.const_u64((va as u32 as u64).wrapping_mul(vb as u32 as u64));
                }
                if let Some(va) = self.as_const(a) {
                    if va == 0 { return self.c0; }
                    if va == 1 { return self.emit(DagOp::Part(b, 0, 32)); }
                }
                if let Some(vb) = self.as_const(b) {
                    if vb == 0 { return self.c0; }
                    if vb == 1 { return self.emit(DagOp::Part(a, 0, 32)); }
                }
                DagOp::Mul(a.min(b), a.max(b))
            }
            DagOp::Eq(a, b) => {
                if a == b { return self.c1; }
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return if va == vb { self.c1 } else { self.c0 };
                }
                DagOp::Eq(a.min(b), a.max(b))
            }
            DagOp::Ne(a, b) => {
                if a == b { return self.c0; }
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return if va != vb { self.c1 } else { self.c0 };
                }
                DagOp::Ne(a.min(b), a.max(b))
            }
            DagOp::Ltu(a, b) => {
                if a == b { return self.c0; }
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return if va < vb { self.c1 } else { self.c0 };
                }
                DagOp::Ltu(a, b)
            }
            DagOp::Lts(a, b) => {
                if a == b { return self.c0; }
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return if (va as i64) < (vb as i64) { self.c1 } else { self.c0 };
                }
                DagOp::Lts(a, b)
            }
            DagOp::Leu(a, b) => {
                if a == b { return self.c1; }
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return if va <= vb { self.c1 } else { self.c0 };
                }
                DagOp::Leu(a, b)
            }
            DagOp::Les(a, b) => {
                if a == b { return self.c1; }
                if let (Some(va), Some(vb)) = (self.as_const(a), self.as_const(b)) {
                    return if (va as i64) <= (vb as i64) { self.c1 } else { self.c0 };
                }
                DagOp::Les(a, b)
            }
            DagOp::Mux(c, t, f) => {
                if t == f { return t; }
                if let Some(vc) = self.as_const(c) {
                    return if (vc & 1) != 0 { t } else { f };
                }
                DagOp::Mux(c, t, f)
            }
            DagOp::BitMux(m, t, f) => {
                if t == f { return t; }
                if let Some(vm) = self.as_const(m) {
                    if vm == 0 { return f; }
                    if vm == u64::MAX { return t; }
                    if let (Some(vt), Some(vf)) = (self.as_const(t), self.as_const(f)) {
                        return self.const_u64((vt & vm) | (vf & !vm));
                    }
                }
                DagOp::BitMux(m, t, f)
            }
            other => other,
        };

        // Do not CSE stateful/non-pure ArrLd across writes? Actually in a single cycle
        // all combinational array reads happen BEFORE sequential clock-edge writes commit!
        // So ArrLd(base, mask, addr) IS pure within a cycle!
        if let Some(&existing) = self.cse.get(&simplified) {
            return existing;
        }
        let w = self.op_width(&simplified);
        let id = self.nodes.len();
        self.nodes.push(simplified.clone());
        self.widths.push(w);
        self.cse.insert(simplified, id);
        id
    }

    fn const_u64(&mut self, v: u64) -> NodeId {
        self.emit(DagOp::Const(v))
    }

    fn const_bits4(&mut self, b: &Bits4) -> WordVec {
        let w = b.width.max(1);
        let nl = num_limbs(w);
        let keep_xz = self.four_state || b.xz.iter().any(|&x| x != 0);
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if keep_xz { nl } else { 0 });
        for l in 0..nl {
            let lw = limb_width(w, l);
            let m = mask_u64(lw);
            val.push(self.const_u64(b.val_limb(l) & m));
            if keep_xz {
                xz.push(self.const_u64(b.xz_limb(l) & m));
            }
        }
        WordVec { width: w, val, xz }
    }

    fn const_vec(&mut self, v: u64, x: u64, w: u32) -> WordVec {
        let b = Bits4::from_val_xz(v, x, w.max(1));
        self.const_bits4(&b)
    }

    /// Decodes an Icarus VVP `(a_bits, b_bits)` immediate pair into SVVP `(val, xz)`.
    fn const_vvp_imm(&mut self, a_bits: u64, b_bits: u64, w: u32) -> WordVec {
        let b = Bits4::from_vvp_imm(a_bits, b_bits, w.max(1));
        self.const_bits4(&b)
    }

    fn resize_unsigned(&mut self, src: &WordVec, dst_w: u32) -> WordVec {
        let dst_w = dst_w.max(1);
        let nl = num_limbs(dst_w);
        let keep_xz = self.four_state || !src.xz.is_empty();
        if dst_w == src.width && src.val.len() == nl && (!keep_xz || src.xz.len() == nl) {
            let last_lw = limb_width(dst_w, nl - 1);
            let val_tight = last_lw == 64 || self.widths[src.val[nl - 1]] <= last_lw;
            let xz_tight = !keep_xz || last_lw == 64 || self.widths[src.xz[nl - 1]] <= last_lw;
            if val_tight && xz_tight {
                return src.clone();
            }
        }
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if keep_xz { nl } else { 0 });
        for l in 0..nl {
            let lw = limb_width(dst_w, l);
            if l < src.val.len() {
                let v = if lw < 64 && l == nl - 1 {
                    self.emit(DagOp::Part(src.val[l], 0, lw))
                } else {
                    src.val[l]
                };
                val.push(v);
                if keep_xz {
                    let sx = src.xz.get(l).copied().unwrap_or(self.c0);
                    let x = if lw < 64 && l == nl - 1 {
                        self.emit(DagOp::Part(sx, 0, lw))
                    } else {
                        sx
                    };
                    xz.push(x);
                }
            } else {
                val.push(self.c0);
                if keep_xz {
                    xz.push(self.c0);
                }
            }
        }
        WordVec { width: dst_w, val, xz }
    }

    fn resize_signed(&mut self, src: &WordVec, dst_w: u32) -> WordVec {
        let dst_w = dst_w.max(1);
        if dst_w <= src.width {
            return self.resize_unsigned(src, dst_w);
        }
        let nl = num_limbs(dst_w);
        let top_bit = src.width.saturating_sub(1);
        let top_limb = (top_bit / 64) as usize;
        let top_off = top_bit % 64;
        let sgn_v = self.emit(DagOp::Part(src.val[top_limb], top_off, 1));
        let all_ones = self.const_u64(u64::MAX);
        let fill_v = self.emit(DagOp::Mux(sgn_v, all_ones, self.c0));
        let fill_x = if self.four_state {
            let sgn_x = self.emit(DagOp::Part(src.xz[top_limb], top_off, 1));
            self.emit(DagOp::Mux(sgn_x, all_ones, self.c0))
        } else {
            self.c0
        };

        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if self.four_state { nl } else { 0 });
        for l in 0..nl {
            let lw = limb_width(dst_w, l);
            if l < top_limb {
                val.push(src.val[l]);
                if self.four_state { xz.push(src.xz[l]); }
            } else if l == top_limb {
                let sw = top_off + 1;
                let v = self.emit(DagOp::Sext(src.val[l], sw, lw));
                val.push(v);
                if self.four_state {
                    let x = self.emit(DagOp::Sext(src.xz[l], sw, lw));
                    xz.push(x);
                }
            } else {
                let v = if lw < 64 { self.emit(DagOp::Part(fill_v, 0, lw)) } else { fill_v };
                val.push(v);
                if self.four_state {
                    let x = if lw < 64 { self.emit(DagOp::Part(fill_x, 0, lw)) } else { fill_x };
                    xz.push(x);
                }
            }
        }
        WordVec { width: dst_w, val, xz }
    }

    fn part(&mut self, src: &WordVec, base: u32, width: u32) -> WordVec {
        let width = width.max(1);
        let nl = num_limbs(width);
        let keep_xz = self.four_state || !src.xz.is_empty();
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if keep_xz { nl } else { 0 });
        for l in 0..nl {
            let lw = limb_width(width, l);
            let bit_start = base + (l as u32) * 64;
            let src_l = (bit_start / 64) as usize;
            let bit_off = bit_start % 64;
            let extract = |b: &mut DagBuilder, limbs: &[NodeId]| -> NodeId {
                if src_l >= limbs.len() {
                    return b.c0;
                }
                if bit_off == 0 {
                    b.emit(DagOp::Part(limbs[src_l], 0, lw))
                } else if bit_off + lw <= 64 {
                    b.emit(DagOp::Part(limbs[src_l], bit_off, lw))
                } else {
                    let lo_bits = 64 - bit_off;
                    let lo = b.emit(DagOp::LsrImm(limbs[src_l], bit_off));
                    let hi = if src_l + 1 < limbs.len() {
                        limbs[src_l + 1]
                    } else {
                        b.c0
                    };
                    let cat = b.emit(DagOp::Concat(lo, hi, lo_bits));
                    if lw < 64 {
                        b.emit(DagOp::Part(cat, 0, lw))
                    } else {
                        cat
                    }
                }
            };
            val.push(extract(self, &src.val));
            if keep_xz {
                xz.push(extract(self, &src.xz));
            }
        }
        WordVec { width, val, xz }
    }

    /// Concatenate inputs where `inputs[0]` is LSB (Icarus `.concat` convention!).
    fn concat(&mut self, parts: &[(&WordVec, u32)]) -> WordVec {
        let total_w: u32 = parts.iter().map(|(_, w)| *w).sum::<u32>().max(1);
        let nl = num_limbs(total_w);
        let keep_xz = self.four_state || parts.iter().any(|(wv, _)| !wv.xz.is_empty());
        let mut val = vec![self.c0; nl];
        let mut xz = if keep_xz { vec![self.c0; nl] } else { Vec::new() };

        let mut bit_pos = 0u32;
        for &(wv, pw) in parts {
            if pw == 0 { continue; }
            let resized = self.resize_unsigned(wv, pw);
            let mut rem = pw;
            let mut src_bit = 0u32;
            while rem > 0 {
                let dst_l = (bit_pos / 64) as usize;
                let dst_off = bit_pos % 64;
                let src_l = (src_bit / 64) as usize;
                let src_off = src_bit % 64;
                let take = rem.min(64 - dst_off).min(64 - src_off);

                if dst_off == 0 && src_off == 0 && take == 64 && val[dst_l] == self.c0 {
                    val[dst_l] = resized.val[src_l];
                } else if let (Some(dv), Some(sv)) = (self.as_const(val[dst_l]), self.as_const(resized.val[src_l])) {
                    let s = (sv >> src_off) & mask_u64(take);
                    val[dst_l] = self.const_u64(dv | (s << dst_off));
                } else {
                    let slice_v = self.emit(DagOp::Part(resized.val[src_l], src_off, take));
                    let shifted_v = self.emit(DagOp::ShlImm(slice_v, dst_off));
                    val[dst_l] = self.emit(DagOp::Or(val[dst_l], shifted_v));
                }

                if keep_xz {
                    let r_xz = resized.xz.get(src_l).copied().unwrap_or(self.c0);
                    if dst_off == 0 && src_off == 0 && take == 64 && xz[dst_l] == self.c0 {
                        xz[dst_l] = r_xz;
                    } else if let (Some(dx), Some(sx)) = (self.as_const(xz[dst_l]), self.as_const(r_xz)) {
                        let s = (sx >> src_off) & mask_u64(take);
                        xz[dst_l] = self.const_u64(dx | (s << dst_off));
                    } else {
                        let slice_x = self.emit(DagOp::Part(r_xz, src_off, take));
                        let shifted_x = self.emit(DagOp::ShlImm(slice_x, dst_off));
                        xz[dst_l] = self.emit(DagOp::Or(xz[dst_l], shifted_x));
                    }
                }

                bit_pos += take;
                src_bit += take;
                rem -= take;
            }
        }
        WordVec { width: total_w, val, xz }
    }

    fn any_xz(&mut self, wv: &WordVec) -> NodeId {
        if !self.four_state {
            return self.c0;
        }
        let mut acc = self.c0;
        for &x in &wv.xz {
            acc = self.emit(DagOp::Or(acc, x));
        }
        self.emit(DagOp::RedOr(acc))
    }

    fn all_x(&mut self, w: u32) -> WordVec {
        let w = w.max(1);
        let nl = num_limbs(w);
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if self.four_state { nl } else { 0 });
        for l in 0..nl {
            let lw = limb_width(w, l);
            val.push(self.c0);
            if self.four_state {
                xz.push(self.const_u64(mask_u64(lw)));
            }
        }
        WordVec { width: w, val, xz }
    }

    fn all_z(&mut self, w: u32) -> WordVec {
        let w = w.max(1);
        let nl = num_limbs(w);
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if self.four_state { nl } else { 0 });
        for l in 0..nl {
            let lw = limb_width(w, l);
            let m = self.const_u64(mask_u64(lw));
            if self.four_state {
                val.push(m);
                xz.push(m);
            } else {
                val.push(self.c0);
            }
        }
        WordVec { width: w, val, xz }
    }

    /// IEEE-1364 exact 4-state bitwise gate (collapses cleanly to 1 op in 2-state mode!).
    fn bitwise_op(&mut self, op: &str, a_in: &WordVec, b_in: &WordVec, width: u32) -> Result<WordVec, String> {
        let a = self.resize_unsigned(a_in, width);
        let b = self.resize_unsigned(b_in, width);
        let nl = num_limbs(width);
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if self.four_state { nl } else { 0 });

        for l in 0..nl {
            let lw = limb_width(width, l);
            let m = self.const_u64(mask_u64(lw));
            let (av, bv) = (a.val[l], b.val[l]);
            if !self.four_state {
                let r = match op {
                    "AND" => self.emit(DagOp::And(av, bv)),
                    "NAND" => {
                        let t = self.emit(DagOp::And(av, bv));
                        self.emit(DagOp::Not(t, lw))
                    }
                    "OR" => self.emit(DagOp::Or(av, bv)),
                    "NOR" => {
                        let t = self.emit(DagOp::Or(av, bv));
                        self.emit(DagOp::Not(t, lw))
                    }
                    "XOR" => self.emit(DagOp::Xor(av, bv)),
                    "XNOR" => {
                        let t = self.emit(DagOp::Xor(av, bv));
                        self.emit(DagOp::Not(t, lw))
                    }
                    other => return Err(format!("Unsupported bitwise operator `{other}` (width {width})")),
                };
                val.push(r);
            } else {
                // IEEE 1364 4-state encoding: 0=(0,0), 1=(1,0), X=(0,1), Z=(1,1)
                // Known-0 mask: a0 = !av & !ax; Known-1 mask: a1 = av & !ax
                let (ax, bx) = (a.xz[l], b.xz[l]);
                let a1 = self.emit(DagOp::AndN(av, ax));
                let b1 = self.emit(DagOp::AndN(bv, bx));
                let a_or_x = self.emit(DagOp::Or(av, ax));
                let b_or_x = self.emit(DagOp::Or(bv, bx));
                let a0 = self.emit(DagOp::AndN(m, a_or_x));
                let b0 = self.emit(DagOp::AndN(m, b_or_x));

                let (rv, rx) = match op {
                    "AND" | "NAND" => {
                        // Out is known 0 iff a0 | b0; known 1 iff a1 & b1; else X (0, 1).
                        let out0 = self.emit(DagOp::Or(a0, b0));
                        let out1 = self.emit(DagOp::And(a1, b1));
                        let known = self.emit(DagOp::Or(out0, out1));
                        let rx = self.emit(DagOp::AndN(m, known));
                        let rv = if op == "AND" { out1 } else { out0 };
                        (rv, rx)
                    }
                    "OR" | "NOR" => {
                        // Out is known 1 iff a1 | b1; known 0 iff a0 & b0; else X (0, 1).
                        let out1 = self.emit(DagOp::Or(a1, b1));
                        let out0 = self.emit(DagOp::And(a0, b0));
                        let known = self.emit(DagOp::Or(out0, out1));
                        let rx = self.emit(DagOp::AndN(m, known));
                        let rv = if op == "OR" { out1 } else { out0 };
                        (rv, rx)
                    }
                    "XOR" | "XNOR" => {
                        // Any X/Z bit produces X (0, 1); known bits XOR/XNOR.
                        let rx = self.emit(DagOp::Or(ax, bx));
                        let raw = self.emit(DagOp::Xor(av, bv));
                        let raw = if op == "XNOR" { self.emit(DagOp::Not(raw, lw)) } else { raw };
                        let rv = self.emit(DagOp::AndN(raw, rx));
                        (rv, rx)
                    }
                    other => return Err(format!("Unsupported bitwise operator `{other}` (width {width})")),
                };
                val.push(rv);
                xz.push(rx);
            }
        }
        Ok(WordVec { width: width.max(1), val, xz })
    }

    fn unary_not(&mut self, a_in: &WordVec, width: u32) -> WordVec {
        let a = self.resize_unsigned(a_in, width);
        let nl = num_limbs(width);
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if self.four_state { nl } else { 0 });
        for l in 0..nl {
            let lw = limb_width(width, l);
            let inv = self.emit(DagOp::Not(a.val[l], lw));
            if !self.four_state {
                val.push(inv);
            } else {
                // NOT(x/z) = x (0, 1)
                let rv = self.emit(DagOp::AndN(inv, a.xz[l]));
                val.push(rv);
                xz.push(a.xz[l]);
            }
        }
        WordVec { width: width.max(1), val, xz }
    }

    /// IEEE-1364 4-state `sel ? t : f` (MUXZ / ternary blend!).
    fn mux_vec(&mut self, sel: &WordVec, t_in: &WordVec, f_in: &WordVec, width: u32) -> WordVec {
        let t = self.resize_unsigned(t_in, width);
        let f = self.resize_unsigned(f_in, width);
        let s_val = self.emit(DagOp::Part(sel.val[0], 0, 1));
        let nl = num_limbs(width);
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if self.four_state { nl } else { 0 });

        if !self.four_state {
            for l in 0..nl {
                val.push(self.emit(DagOp::Mux(s_val, t.val[l], f.val[l])));
            }
        } else {
            let s_xz = self.emit(DagOp::Part(sel.xz[0], 0, 1));
            for l in 0..nl {
                let lw = limb_width(width, l);
                let m = self.const_u64(mask_u64(lw));
                let known_v = self.emit(DagOp::Mux(s_val, t.val[l], f.val[l]));
                let known_x = self.emit(DagOp::Mux(s_val, t.xz[l], f.xz[l]));
                // IEEE-1364 / Icarus MUXZ blend when sel is X/Z:
                // bit i preserves t[i] iff t[i] === f[i] (both 0, both 1, both X, or both Z);
                // otherwise bit i becomes X (val=0, xz=1)!
                let dv = self.emit(DagOp::Xor(t.val[l], f.val[l]));
                let dx = self.emit(DagOp::Xor(t.xz[l], f.xz[l]));
                let diff = self.emit(DagOp::Or(dv, dx));
                let same = self.emit(DagOp::AndN(m, diff));
                let blend_v = self.emit(DagOp::And(t.val[l], same));
                let keep_x = self.emit(DagOp::And(t.xz[l], same));
                let blend_x = self.emit(DagOp::Or(keep_x, diff));
                val.push(self.emit(DagOp::Mux(s_xz, blend_v, known_v)));
                xz.push(self.emit(DagOp::Mux(s_xz, blend_x, known_x)));
            }
        }
        WordVec { width: width.max(1), val, xz }
    }

    /// 2-state scalar condition mux (`cond_bit` is guaranteed 0/1 control predicate).
    fn mux_cond(&mut self, cond_bit: NodeId, t_in: &WordVec, f_in: &WordVec) -> WordVec {
        let w = t_in.width.max(f_in.width);
        let t = self.resize_unsigned(t_in, w);
        let f = self.resize_unsigned(f_in, w);
        let nl = num_limbs(w);
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if self.four_state { nl } else { 0 });
        for l in 0..nl {
            val.push(self.emit(DagOp::Mux(cond_bit, t.val[l], f.val[l])));
            if self.four_state {
                xz.push(self.emit(DagOp::Mux(cond_bit, t.xz[l], f.xz[l])));
            }
        }
        WordVec { width: w, val, xz }
    }

    fn blend_vec(&mut self, t_in: &WordVec, f_in: &WordVec) -> WordVec {
        let x_sel = self.const_vec(0, 1, 1);
        let w = t_in.width.max(f_in.width);
        self.mux_vec(&x_sel, t_in, f_in, w)
    }

    fn reduce_op(&mut self, op: &str, src: &WordVec) -> Result<WordVec, String> {
        let nl = src.val.len();
        if !self.four_state {
            let r = match op {
                "or" | "nor" => {
                    let mut acc = self.c0;
                    for &v in &src.val {
                        acc = self.emit(DagOp::Or(acc, v));
                    }
                    if op == "or" {
                        self.emit(DagOp::RedOr(acc))
                    } else {
                        self.emit(DagOp::RedNor(acc))
                    }
                }
                "and" | "nand" => {
                    let mut all_ones = self.c1;
                    for l in 0..nl {
                        let lw = limb_width(src.width, l);
                        let m = self.const_u64(mask_u64(lw));
                        let eq = self.emit(DagOp::Eq(src.val[l], m));
                        all_ones = self.emit(DagOp::And(all_ones, eq));
                    }
                    if op == "and" {
                        all_ones
                    } else {
                        self.emit(DagOp::RedNor(all_ones))
                    }
                }
                "xor" | "xnor" => {
                    let mut acc = self.c0;
                    for &v in &src.val {
                        acc = self.emit(DagOp::Xor(acc, v));
                    }
                    let p = self.emit(DagOp::RedXor(acc));
                    if op == "xor" { p } else { self.emit(DagOp::RedNor(p)) }
                }
                other => return Err(format!("Unsupported reduction operator `.reduce/{other}` (width {})", src.width)),
            };
            Ok(WordVec { width: 1, val: vec![r], xz: Vec::new() })
        } else {
            let mut has_1 = self.c0;
            let mut has_0 = self.c0;
            let mut has_x = self.c0;
            for l in 0..nl {
                let lw = limb_width(src.width, l);
                let m = self.const_u64(mask_u64(lw));
                let b1 = self.emit(DagOp::AndN(src.val[l], src.xz[l]));
                let bx = src.xz[l];
                let bor = self.emit(DagOp::Or(src.val[l], src.xz[l]));
                let b0 = self.emit(DagOp::AndN(m, bor));
                has_1 = self.emit(DagOp::Or(has_1, b1));
                has_0 = self.emit(DagOp::Or(has_0, b0));
                has_x = self.emit(DagOp::Or(has_x, bx));
            }
            let any1 = self.emit(DagOp::RedOr(has_1));
            let any0 = self.emit(DagOp::RedOr(has_0));
            let anyx = self.emit(DagOp::RedOr(has_x));
            let (rv, rx) = match op {
                "or" | "nor" => {
                    // If any1: known (1 for or, 0 for nor). Else if anyx: X (0,1). Else known (0 for or, 1 for nor).
                    let rx = self.emit(DagOp::AndN(anyx, any1));
                    let known = if op == "or" { any1 } else { self.emit(DagOp::RedNor(any1)) };
                    let rv = self.emit(DagOp::AndN(known, rx));
                    (rv, rx)
                }
                "and" | "nand" => {
                    // If any0: known (0 for and, 1 for nand). Else if anyx: X. Else known (1 for and, 0 for nand).
                    let rx = self.emit(DagOp::AndN(anyx, any0));
                    let known = if op == "and" { self.emit(DagOp::RedNor(any0)) } else { any0 };
                    let rv = self.emit(DagOp::AndN(known, rx));
                    (rv, rx)
                }
                "xor" | "xnor" => {
                    let mut acc = self.c0;
                    for &v in &src.val {
                        acc = self.emit(DagOp::Xor(acc, v));
                    }
                    let p = self.emit(DagOp::RedXor(acc));
                    let p = if op == "xnor" { self.emit(DagOp::RedNor(p)) } else { p };
                    let rv = self.emit(DagOp::AndN(p, anyx));
                    (rv, anyx)
                }
                other => return Err(format!("Unsupported reduction operator `.reduce/{other}` (width {})", src.width)),
            };
            Ok(WordVec { width: 1, val: vec![rv], xz: vec![rx] })
        }
    }

    fn arith_op(&mut self, op: &str, a_in: &WordVec, b_in: &WordVec, width: u32) -> Result<WordVec, String> {
        let a = self.resize_unsigned(a_in, width);
        let b = self.resize_unsigned(b_in, width);
        let nl = num_limbs(width);
        let mut val = Vec::with_capacity(nl);

        match op {
            "sum" => {
                let mut carry = self.c0;
                for l in 0..nl {
                    let lw = limb_width(width, l);
                    let s1 = self.emit(DagOp::Add(a.val[l], b.val[l], lw));
                    let s2 = self.emit(DagOp::Add(s1, carry, lw));
                    val.push(s2);
                    if l + 1 < nl {
                        let c1 = self.emit(DagOp::Ltu(s1, a.val[l]));
                        let c2 = self.emit(DagOp::Ltu(s2, s1));
                        carry = self.emit(DagOp::Or(c1, c2));
                    }
                }
            }
            "sub" => {
                let mut borrow = self.c0;
                for l in 0..nl {
                    let lw = limb_width(width, l);
                    let d1 = self.emit(DagOp::Sub(a.val[l], b.val[l], lw));
                    let d2 = self.emit(DagOp::Sub(d1, borrow, lw));
                    val.push(d2);
                    if l + 1 < nl {
                        let b1 = self.emit(DagOp::Ltu(a.val[l], b.val[l]));
                        let b2 = self.emit(DagOp::Ltu(d1, borrow));
                        borrow = self.emit(DagOp::Or(b1, b2));
                    }
                }
            }
            "mult" => {
                if width <= 32 {
                    let al = self.emit(DagOp::Part(a.val[0], 0, width));
                    let bl = self.emit(DagOp::Part(b.val[0], 0, width));
                    let p_ll = self.emit(DagOp::Mul(al, bl));
                    val.push(self.emit(DagOp::Part(p_ll, 0, width)));
                } else if width <= 64 {
                    // Fast <=64-bit multiply via 3x 32x32->64 hardware MUL.
                    let al = self.emit(DagOp::Part(a.val[0], 0, 32));
                    let ah = self.emit(DagOp::LsrImm(a.val[0], 32));
                    let bl = self.emit(DagOp::Part(b.val[0], 0, 32));
                    let bh = self.emit(DagOp::LsrImm(b.val[0], 32));
                    let p_ll = self.emit(DagOp::Mul(al, bl));
                    let p_lh = self.emit(DagOp::Mul(al, bh));
                    let p_hl = self.emit(DagOp::Mul(ah, bl));
                    let cross = self.emit(DagOp::Add(p_lh, p_hl, 32));
                    let cross_sh = self.emit(DagOp::ShlImm(cross, 32));
                    let lw0 = limb_width(width, 0);
                    val.push(self.emit(DagOp::Add(p_ll, cross_sh, lw0)));
                } else if width <= 256 {
                    // Exact multi-limb schoolbook multiply via 32-bit half-limbs (modulo 2^width).
                    let nh = ((width + 31) / 32) as usize;
                    let mut ah = Vec::with_capacity(nh);
                    let mut bh = Vec::with_capacity(nh);
                    for h in 0..nh {
                        let l = h / 2;
                        if h % 2 == 0 {
                            ah.push(self.emit(DagOp::Part(a.val[l], 0, 32)));
                            bh.push(self.emit(DagOp::Part(b.val[l], 0, 32)));
                        } else {
                            ah.push(self.emit(DagOp::LsrImm(a.val[l], 32)));
                            bh.push(self.emit(DagOp::LsrImm(b.val[l], 32)));
                        }
                    }
                    let mut res32 = Vec::with_capacity(nh);
                    let mut acc_lo = self.c0;
                    let mut acc_hi = self.c0;
                    for k in 0..nh {
                        for i in 0..=k {
                            let j = k - i;
                            let prod = self.emit(DagOp::Mul(ah[i], bh[j]));
                            let new_lo = self.emit(DagOp::Add(acc_lo, prod, 64));
                            let carry = self.emit(DagOp::Ltu(new_lo, acc_lo));
                            acc_hi = self.emit(DagOp::Add(acc_hi, carry, 64));
                            acc_lo = new_lo;
                        }
                        res32.push(self.emit(DagOp::Part(acc_lo, 0, 32)));
                        let lo_shift = self.emit(DagOp::LsrImm(acc_lo, 32));
                        let hi_lo = self.emit(DagOp::Part(acc_hi, 0, 32));
                        acc_lo = self.emit(DagOp::Concat(lo_shift, hi_lo, 32));
                        acc_hi = self.emit(DagOp::LsrImm(acc_hi, 32));
                    }
                    for l in 0..nl {
                        let lw = limb_width(width, l);
                        let combined = if 2 * l + 1 < nh {
                            self.emit(DagOp::Concat(res32[2 * l], res32[2 * l + 1], 32))
                        } else {
                            res32[2 * l]
                        };
                        val.push(if lw < 64 {
                            self.emit(DagOp::Part(combined, 0, lw))
                        } else {
                            combined
                        });
                    }
                } else {
                    return Err(format!("Unsupported `.arith/mult` width {width} (>256 bits)"));
                }
            }
            other => {
                return Err(format!("Unsupported arithmetic operator `.arith/{other}` (width {width})"));
            }
        }

        if !self.four_state {
            Ok(WordVec { width: width.max(1), val, xz: Vec::new() })
        } else {
            let ax = self.any_xz(&a);
            let bx = self.any_xz(&b);
            let bad = self.emit(DagOp::Or(ax, bx));
            let res_2s = WordVec { width: width.max(1), val, xz: vec![self.c0; nl] };
            let x_all = self.all_x(width);
            Ok(self.mux_cond(bad, &x_all, &res_2s))
        }
    }

    fn cmp_op(&mut self, op: &str, a_in: &WordVec, b_in: &WordVec, width: u32) -> Result<WordVec, String> {
        let signed = op.ends_with(".s");
        let a = if signed { self.resize_signed(a_in, width) } else { self.resize_unsigned(a_in, width) };
        let b = if signed { self.resize_signed(b_in, width) } else { self.resize_unsigned(b_in, width) };
        let nl = num_limbs(width);

        // Case equality `===` / `!==` (Icarus emits `.cmp/eeq` & `.cmp/nee`) checks BOTH val and xz!
        if op == "eeq" || op == "ene" || op == "nee" {
            let mut eq = self.c1;
            for l in 0..nl {
                let ev = self.emit(DagOp::Eq(a.val[l], b.val[l]));
                eq = self.emit(DagOp::And(eq, ev));
                if self.four_state {
                    let ex = self.emit(DagOp::Eq(a.xz[l], b.xz[l]));
                    eq = self.emit(DagOp::And(eq, ex));
                }
            }
            let r = if op == "eeq" { eq } else { self.emit(DagOp::RedNor(eq)) };
            return Ok(WordVec {
                width: 1,
                val: vec![r],
                xz: if self.four_state { vec![self.c0] } else { Vec::new() },
            });
        }

        // IEEE-1364 4-state `==` / `!=`: any known mismatching bit => known 0/1 (NOT X!).
        if op == "eq" || op == "ne" {
            if !self.four_state {
                let mut eq = self.c1;
                for l in 0..nl {
                    let ev = self.emit(DagOp::Eq(a.val[l], b.val[l]));
                    eq = self.emit(DagOp::And(eq, ev));
                }
                let r = if op == "eq" { eq } else { self.emit(DagOp::RedNor(eq)) };
                return Ok(WordVec { width: 1, val: vec![r], xz: Vec::new() });
            } else {
                let mut mismatch_acc = self.c0;
                let mut xz_acc = self.c0;
                for l in 0..nl {
                    let lw = limb_width(width, l);
                    let m = self.const_u64(mask_u64(lw));
                    let any_xz_l = self.emit(DagOp::Or(a.xz[l], b.xz[l]));
                    let both_known = self.emit(DagOp::AndN(m, any_xz_l));
                    let diff = self.emit(DagOp::Xor(a.val[l], b.val[l]));
                    let known_mismatch = self.emit(DagOp::And(both_known, diff));
                    mismatch_acc = self.emit(DagOp::Or(mismatch_acc, known_mismatch));
                    xz_acc = self.emit(DagOp::Or(xz_acc, any_xz_l));
                }
                let has_mismatch = self.emit(DagOp::RedOr(mismatch_acc));
                let has_xz = self.emit(DagOp::RedOr(xz_acc));
                let rx = self.emit(DagOp::AndN(has_xz, has_mismatch));
                let rv = if op == "eq" {
                    let bad_or_ne = self.emit(DagOp::Or(has_mismatch, has_xz));
                    self.emit(DagOp::RedNor(bad_or_ne))
                } else {
                    has_mismatch
                };
                return Ok(WordVec { width: 1, val: vec![rv], xz: vec![rx] });
            }
        }

        // IEEE-1800 wildcard equality `==?` / `!=?`: X/Z bits in RHS `b` are don't-care wildcards.
        if op == "weq" || op == "wne" {
            if !self.four_state {
                return Err(format!(
                    "Wildcard equality `.cmp/{op}` (width {width}) requires `--four-state` mode to preserve RHS X/Z wildcard bits"
                ));
            }
            let mut mismatch_acc = self.c0;
            let mut a_xz_care_acc = self.c0;
            for l in 0..nl {
                let lw = limb_width(width, l);
                let m = self.const_u64(mask_u64(lw));
                let care = self.emit(DagOp::AndN(m, b.xz[l]));
                let a_known_care = self.emit(DagOp::AndN(care, a.xz[l]));
                let diff = self.emit(DagOp::Xor(a.val[l], b.val[l]));
                let known_mismatch = self.emit(DagOp::And(a_known_care, diff));
                let a_xz_care = self.emit(DagOp::And(care, a.xz[l]));
                mismatch_acc = self.emit(DagOp::Or(mismatch_acc, known_mismatch));
                a_xz_care_acc = self.emit(DagOp::Or(a_xz_care_acc, a_xz_care));
            }
            let has_mismatch = self.emit(DagOp::RedOr(mismatch_acc));
            let has_a_xz = self.emit(DagOp::RedOr(a_xz_care_acc));
            let rx = self.emit(DagOp::AndN(has_a_xz, has_mismatch));
            let rv = if op == "weq" {
                let bad_or_ne = self.emit(DagOp::Or(has_mismatch, has_a_xz));
                self.emit(DagOp::RedNor(bad_or_ne))
            } else {
                has_mismatch
            };
            return Ok(WordVec { width: 1, val: vec![rv], xz: vec![rx] });
        }

        let res_bit = match op {
            "gt" | "ge" | "lt" | "le" => {
                // Multi-limb unsigned compare (MSB down to LSB)
                let mut gt = self.c0;
                let mut eq = self.c1;
                for l in (0..nl).rev() {
                    let l_gt = self.emit(DagOp::Ltu(b.val[l], a.val[l]));
                    let l_eq = self.emit(DagOp::Eq(a.val[l], b.val[l]));
                    let step_gt = self.emit(DagOp::And(eq, l_gt));
                    gt = self.emit(DagOp::Or(gt, step_gt));
                    eq = self.emit(DagOp::And(eq, l_eq));
                }
                match op {
                    "gt" => gt,
                    "ge" => self.emit(DagOp::Or(gt, eq)),
                    "lt" => {
                        let ge = self.emit(DagOp::Or(gt, eq));
                        self.emit(DagOp::RedNor(ge))
                    }
                    _ => self.emit(DagOp::RedNor(gt)), // le
                }
            }
            "gt.s" | "ge.s" | "lt.s" | "le.s" => {
                // Exact multi-limb signed compare: top limb signed, lower limbs unsigned!
                let top = nl - 1;
                let top_w = limb_width(width, top);
                let as_top = self.emit(DagOp::Sext(a.val[top], top_w, 64));
                let bs_top = self.emit(DagOp::Sext(b.val[top], top_w, 64));
                let mut gt = self.emit(DagOp::Lts(bs_top, as_top));
                let mut eq = self.emit(DagOp::Eq(as_top, bs_top));
                for l in (0..top).rev() {
                    let l_gt = self.emit(DagOp::Ltu(b.val[l], a.val[l]));
                    let l_eq = self.emit(DagOp::Eq(a.val[l], b.val[l]));
                    let step_gt = self.emit(DagOp::And(eq, l_gt));
                    gt = self.emit(DagOp::Or(gt, step_gt));
                    eq = self.emit(DagOp::And(eq, l_eq));
                }
                match op {
                    "gt.s" => gt,
                    "ge.s" => self.emit(DagOp::Or(gt, eq)),
                    "lt.s" => {
                        let ge = self.emit(DagOp::Or(gt, eq));
                        self.emit(DagOp::RedNor(ge))
                    }
                    _ => self.emit(DagOp::RedNor(gt)), // le.s
                }
            }
            other => return Err(format!("Unsupported comparison operator `.cmp/{other}` (width {width})")),
        };

        if !self.four_state {
            Ok(WordVec { width: 1, val: vec![res_bit], xz: Vec::new() })
        } else {
            let ax = self.any_xz(&a);
            let bx = self.any_xz(&b);
            let bad = self.emit(DagOp::Or(ax, bx));
            let rv = self.emit(DagOp::AndN(res_bit, bad));
            Ok(WordVec { width: 1, val: vec![rv], xz: vec![bad] })
        }
    }

    /// Arbitrary-width constant shift (`"l"`, `"r"`, `"rs"`), optionally filling vacated bits with X in 4-state.
    fn shift_const(&mut self, op: &str, src: &WordVec, k: u32, x_fill: bool) -> WordVec {
        let w = src.width.max(1);
        if k == 0 {
            return src.clone();
        }
        if k >= w {
            return match op {
                "rs" => {
                    let sign = self.part(src, w - 1, 1);
                    self.resize_signed(&sign, w)
                }
                _ => {
                    if x_fill && self.four_state {
                        self.all_x(w)
                    } else {
                        self.const_vec(0, 0, w)
                    }
                }
            };
        }
        match op {
            "l" => {
                let keep = self.part(src, 0, w - k);
                let fill = if x_fill && self.four_state {
                    self.all_x(k)
                } else {
                    self.const_vec(0, 0, k)
                };
                self.concat(&[(&fill, k), (&keep, w - k)])
            }
            "r" => {
                let keep = self.part(src, k, w - k);
                if x_fill && self.four_state {
                    let fill = self.all_x(k);
                    self.concat(&[(&keep, w - k), (&fill, k)])
                } else {
                    self.resize_unsigned(&keep, w)
                }
            }
            "rs" => {
                let keep = self.part(src, k, w - k);
                self.resize_signed(&keep, w)
            }
            _ => unreachable!(),
        }
    }

    fn shift_op(&mut self, op: &str, a_in: &WordVec, b_in: &WordVec, width: u32) -> Result<WordVec, String> {
        self.shift_op_inner(op, a_in, b_in, width, false)
    }

    fn shift_op_inner(
        &mut self,
        op: &str,
        a_in: &WordVec,
        b_in: &WordVec,
        width: u32,
        x_fill: bool,
    ) -> Result<WordVec, String> {
        if !matches!(op, "l" | "r" | "rs") {
            return Err(format!("Unsupported shift operator `.shift/{op}` (width {width})"));
        }
        let width = width.max(1);
        let a = self.resize_unsigned(a_in, width);
        let mut sh_hi = self.c0;
        for &limb in b_in.val.iter().skip(1) {
            sh_hi = self.emit(DagOp::Or(sh_hi, limb));
        }
        let sh_hi_nz = self.emit(DagOp::RedOr(sh_hi));

        // Constant shift amount: exact for arbitrary width with zero mux overhead!
        if self.as_const(sh_hi_nz) == Some(0) {
            if let Some(k) = self.as_const(b_in.val[0]) {
                let shifted = self.shift_const(op, &a, k.min(width as u64) as u32, x_fill);
                return if !self.four_state {
                    Ok(shifted)
                } else {
                    let bx = self.any_xz(b_in);
                    let x_all = self.all_x(width);
                    Ok(self.mux_cond(bx, &x_all, &shifted))
                };
            }
        }

        // Fast native single-limb 64-bit dynamic shift when <=64b and zero/sign fill.
        if width <= 64 && !x_fill {
            let lw = width;
            let sh = b_in.val[0];
            let c64 = self.const_u64(64);
            let c63 = self.const_u64(63);
            let sh_ge64_lo = self.emit(DagOp::Leu(c64, sh));
            let sh_ge64 = self.emit(DagOp::Or(sh_ge64_lo, sh_hi_nz));
            let raw = match op {
                "l" => {
                    let s0 = self.emit(DagOp::Shl(a.val[0], sh));
                    let s1 = self.emit(DagOp::Mux(sh_ge64, self.c0, s0));
                    self.emit(DagOp::Part(s1, 0, lw))
                }
                "r" => {
                    let s0 = self.emit(DagOp::Lsr(a.val[0], sh));
                    self.emit(DagOp::Mux(sh_ge64, self.c0, s0))
                }
                "rs" => {
                    let a_sext = self.emit(DagOp::Sext(a.val[0], lw, 64));
                    let clamped = self.emit(DagOp::Mux(sh_ge64, c63, sh));
                    let s = self.emit(DagOp::Asr(a_sext, clamped));
                    self.emit(DagOp::Part(s, 0, lw))
                }
                _ => unreachable!(),
            };
            if !self.four_state {
                return Ok(WordVec { width, val: vec![raw], xz: Vec::new() });
            }
            let bx = self.any_xz(b_in);
            let raw_x = match op {
                "l" => {
                    let s0 = self.emit(DagOp::Shl(a.xz[0], sh));
                    let s1 = self.emit(DagOp::Mux(sh_ge64, self.c0, s0));
                    self.emit(DagOp::Part(s1, 0, lw))
                }
                "r" => {
                    let s0 = self.emit(DagOp::Lsr(a.xz[0], sh));
                    self.emit(DagOp::Mux(sh_ge64, self.c0, s0))
                }
                "rs" => {
                    let x_sext = self.emit(DagOp::Sext(a.xz[0], lw, 64));
                    let clamped = self.emit(DagOp::Mux(sh_ge64, c63, sh));
                    let s0 = self.emit(DagOp::Asr(x_sext, clamped));
                    self.emit(DagOp::Part(s0, 0, lw))
                }
                _ => unreachable!(),
            };
            let shifted = WordVec { width, val: vec![raw], xz: vec![raw_x] };
            let x_all = self.all_x(width);
            return Ok(self.mux_cond(bx, &x_all, &shifted));
        }

        // General multi-limb (or 4-state x-fill) logarithmic barrel shifter!
        if width > 1024 {
            return Err(format!("Unsupported dynamic `.shift/{op}` width {width} (>1024 bits)"));
        }
        let w_const = self.const_u64(width as u64);
        let sh_ge_w_lo = self.emit(DagOp::Leu(w_const, b_in.val[0]));
        let sh_ge_w = self.emit(DagOp::Or(sh_ge_w_lo, sh_hi_nz));
        let stages = if width <= 1 { 0 } else { 32 - (width - 1).leading_zeros() };
        let mut cur = a.clone();
        for s in 0..stages {
            let bit = self.emit(DagOp::Part(b_in.val[0], s, 1));
            let sh = self.shift_const(op, &cur, 1u32 << s, x_fill);
            cur = self.mux_cond(bit, &sh, &cur);
        }
        let oob = self.shift_const(op, &a, width, x_fill);
        let shifted = self.mux_cond(sh_ge_w, &oob, &cur);
        if !self.four_state {
            Ok(shifted)
        } else {
            let bx = self.any_xz(b_in);
            let x_all = self.all_x(width);
            Ok(self.mux_cond(bx, &x_all, &shifted))
        }
    }

    fn part_dyn(
        &mut self,
        src: &WordVec,
        base: &WordVec,
        width: u32,
        signed_base: bool,
    ) -> Result<WordVec, String> {
        let width = width.max(1);
        let work_w = src.width.max(width);
        let padded = if work_w > src.width {
            if self.four_state {
                let pad = self.all_x(work_w - src.width);
                self.concat(&[(src, src.width), (&pad, work_w - src.width)])
            } else {
                self.resize_unsigned(src, work_w)
            }
        } else {
            src.clone()
        };
        let shifted = if !signed_base {
            self.shift_op_inner("r", &padded, base, work_w, true)?
        } else {
            let top_bit = base.width.saturating_sub(1);
            let top_l = (top_bit / 64) as usize;
            let top_off = top_bit % 64;
            let is_neg = self.emit(DagOp::Part(base.val[top_l], top_off, 1));
            let right = self.shift_op_inner("r", &padded, base, work_w, true)?;
            let zero_b = self.const_vec(0, 0, base.width);
            let neg_base = self.arith_op("sub", &zero_b, base, base.width)?;
            let left = self.shift_op_inner("l", &padded, &neg_base, work_w, true)?;
            self.mux_cond(is_neg, &left, &right)
        };
        Ok(self.part(&shifted, 0, width))
    }
}

fn bits4_insert_slice(dst: &mut Bits4, off: usize, src: &Bits4, w: u32) {
    let total_w = dst.width.max(1) as usize;
    let nl = (total_w + 63) / 64;
    if dst.val.len() < nl { dst.val.resize(nl, 0); }
    if dst.xz.len() < nl { dst.xz.resize(nl, 0); }
    for b in 0..(w as usize) {
        let dbit = off + b;
        if dbit >= total_w { break; }
        let dl = dbit / 64;
        let doff = dbit % 64;
        let sl = b / 64;
        let soff = b % 64;
        let sv = (src.val_limb(sl) >> soff) & 1;
        let sx = (src.xz_limb(sl) >> soff) & 1;
        let bit_m = 1u64 << doff;
        if sv != 0 { dst.val[dl] |= bit_m; } else { dst.val[dl] &= !bit_m; }
        if sx != 0 { dst.xz[dl] |= bit_m; } else { dst.xz[dl] &= !bit_m; }
    }
}

fn bits4_part(src: &Bits4, base: u32, w: u32) -> Bits4 {
    let w = w.max(1);
    let nl = ((w + 63) / 64) as usize;
    let mut val = vec![0u64; nl];
    let mut xz = vec![0u64; nl];
    for b in 0..w {
        let sbit = (base + b) as usize;
        if sbit >= src.width as usize { break; }
        let sl = sbit / 64;
        let soff = sbit % 64;
        let dl = (b / 64) as usize;
        let doff = b % 64;
        if ((src.val_limb(sl) >> soff) & 1) != 0 { val[dl] |= 1u64 << doff; }
        if ((src.xz_limb(sl) >> soff) & 1) != 0 { xz[dl] |= 1u64 << doff; }
    }
    Bits4 { width: w, val, xz }
}

fn bits4_resize_u(src: &Bits4, w: u32) -> Bits4 {
    bits4_part(src, 0, w)
}

fn bits4_resize_s(src: &Bits4, w: u32) -> Bits4 {
    let mut out = bits4_part(src, 0, w);
    if w > src.width && src.width > 0 {
        let sb = (src.width - 1) as usize;
        let sv = (src.val_limb(sb / 64) >> (sb % 64)) & 1;
        let sx = (src.xz_limb(sb / 64) >> (sb % 64)) & 1;
        for b in src.width..w {
            let dl = (b / 64) as usize;
            let doff = b % 64;
            if sv != 0 { out.val[dl] |= 1u64 << doff; }
            if sx != 0 { out.xz[dl] |= 1u64 << doff; }
        }
    }
    out
}

/// Compile-time interpreter for `initial` threads (power-up registers & memory arrays).
fn eval_init_threads(
    prog: &VvpProgram,
    init_vars: &mut HashMap<String, Bits4>,
    init_arrays: &mut HashMap<String, Vec<Bits4>>,
    four_state: bool,
) -> Result<(), String> {
    const MAX_INIT_STEPS: usize = 2_000_000;
    let eval_bin4 = |op: &str, a: &Bits4, b: &Bits4, w: u32| -> Bits4 {
        let m = mask_u64(w);
        let av = a.val_limb(0) & m;
        let ax = a.xz_limb(0) & m;
        let bv = b.val_limb(0) & m;
        let bx = b.xz_limb(0) & m;
        match op {
            "%add" | "%addi" => {
                if (ax | bx) != 0 {
                    if four_state { Bits4::all_x(w) } else { Bits4::from_u64(av.wrapping_add(bv) & m, w) }
                } else {
                    Bits4::from_u64(av.wrapping_add(bv) & m, w)
                }
            }
            "%sub" | "%subi" => {
                if (ax | bx) != 0 {
                    if four_state { Bits4::all_x(w) } else { Bits4::from_u64(av.wrapping_sub(bv) & m, w) }
                } else {
                    Bits4::from_u64(av.wrapping_sub(bv) & m, w)
                }
            }
            "%mul" | "%muli" => {
                if (ax | bx) != 0 {
                    if four_state { Bits4::all_x(w) } else { Bits4::from_u64(av.wrapping_mul(bv) & m, w) }
                } else {
                    Bits4::from_u64(av.wrapping_mul(bv) & m, w)
                }
            }
            "%and" | "%andi" => {
                let a0 = !ax & !av & m;
                let b0 = !bx & !bv & m;
                let a1 = !ax & av & m;
                let b1 = !bx & bv & m;
                let out1 = a1 & b1;
                let out0 = a0 | b0;
                let outx = if four_state { m & !(out1 | out0) } else { 0 };
                Bits4::from_val_xz(out1, outx, w)
            }
            "%or" | "%ori" => {
                let a0 = !ax & !av & m;
                let b0 = !bx & !bv & m;
                let a1 = !ax & av & m;
                let b1 = !bx & bv & m;
                let out1 = a1 | b1;
                let out0 = a0 & b0;
                let outx = if four_state { m & !(out1 | out0) } else { 0 };
                Bits4::from_val_xz(out1, outx, w)
            }
            _ => {
                // "%xor" | "%xori"
                let outx = if four_state { (ax | bx) & m } else { 0 };
                let outv = ((av ^ bv) & m) & !outx;
                Bits4::from_val_xz(outv, outx, w)
            }
        }
    };
    for th in &prog.threads {
        if th.stmts.iter().any(|s| s.op == "%wait") {
            continue;
        }
        let mut pc = 0usize;
        let mut stack: Vec<Bits4> = Vec::new();
        let mut flags = [0u8; 32]; // 0=0, 1=1, 2=x, 3=z
        let mut ix = [0i64; 16];
        let mut steps = 0usize;
        let mut ended = false;

        while pc < th.stmts.len() {
            if steps >= MAX_INIT_STEPS {
                return Err(format!(
                    "Initial thread `{}` (scope `{}`) exceeded {MAX_INIT_STEPS}-step evaluation limit (possible non-terminating initial loop)",
                    th.entry_label, th.scope
                ));
            }
            steps += 1;
            let st = &th.stmts[pc];
            pc += 1;
            let err_ctx = |msg: &str| {
                format!(
                    "Init thread `{}` (scope `{}`, line {}, op `{}`): {msg}",
                    th.entry_label, th.scope, st.line, st.op
                )
            };
            match st.op.as_str() {
                "%end" => {
                    ended = true;
                    break;
                }
                "%pushi/vec4" => {
                    let a_bits = st.args.first().and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid value immediate"))?;
                    let b_bits = st.args.get(1).and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid xz immediate"))?;
                    let w = st.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    stack.push(Bits4::from_vvp_imm(a_bits, b_bits, w));
                }
                "%load/vec4" => {
                    let id = st.args.first().ok_or_else(|| err_ctx("missing var id"))?;
                    let b = init_vars.get(id).cloned().unwrap_or_else(|| {
                        let w = prog.vars.get(id).map(|v| v.width()).unwrap_or(32);
                        if four_state { Bits4::all_x(w) } else { Bits4::from_u64(0, w) }
                    });
                    stack.push(b);
                }
                "%store/vec4" => {
                    let id = st.args.first().ok_or_else(|| err_ctx("missing var id"))?.clone();
                    let base_ix = st.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid base index register"))?;
                    let w = st.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let val = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let off = if base_ix == 0 { 0usize } else {
                        let raw = ix[base_ix & 15];
                        if raw < 0 {
                            return Err(err_ctx(&format!("negative bit offset {raw}")));
                        }
                        raw as usize
                    };
                    let vw = prog.vars.get(&id).map(|v| v.width()).unwrap_or((off as u32) + w);
                    if off == 0 && w >= vw {
                        init_vars.insert(id, bits4_resize_u(&val, vw));
                    } else {
                        let entry = init_vars.entry(id).or_insert_with(|| Bits4::from_u64(0, vw));
                        bits4_insert_slice(entry, off, &val, w);
                    }
                }
                "%store/vec4a" => {
                    let arr_id = st.args.first().ok_or_else(|| err_ctx("missing array id"))?;
                    let ix_reg = st.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid index register"))?;
                    let part_off_ix = st.args.get(2).and_then(|s| s.parse::<usize>().ok()).unwrap_or(0);
                    let val = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let raw_idx = ix[ix_reg & 15];
                    let arr = init_arrays.get_mut(arr_id)
                        .ok_or_else(|| err_ctx(&format!("unknown array `{arr_id}`")))?;
                    if raw_idx >= 0 && (raw_idx as usize) < arr.len() {
                        let ew = prog.arrays.get(arr_id).map(|a| a.elem_width).unwrap_or(val.width);
                        if part_off_ix == 0 && val.width >= ew {
                            arr[raw_idx as usize] = bits4_resize_u(&val, ew);
                        } else {
                            let off = if part_off_ix == 0 { 0i64 } else { ix[part_off_ix & 15] };
                            if off < 0 {
                                return Err(err_ctx(&format!("negative array slice bit offset {off}")));
                            }
                            bits4_insert_slice(&mut arr[raw_idx as usize], off as usize, &val, val.width);
                        }
                    }
                }
                "%ix/load" => {
                    let r = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid ix register"))?;
                    let lo = st.args.get(1).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                    let hi = st.args.get(2).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                    ix[r & 15] = (lo | (hi << 32)) as i64;
                }
                "%ix/getv/s" | "%ix/getv" => {
                    let r = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid ix register"))?;
                    let id = st.args.get(1).ok_or_else(|| err_ctx("missing var id"))?;
                    let b = init_vars.get(id).cloned().unwrap_or_else(|| Bits4::from_u64(0, 32));
                    let v = if st.op == "%ix/getv/s" {
                        let sh = 64u32.saturating_sub(b.width.min(64));
                        ((b.val_limb(0) << sh) as i64) >> sh
                    } else {
                        b.val_limb(0) as i64
                    };
                    ix[r & 15] = v;
                }
                "%ix/vec4" | "%ix/vec4/s" => {
                    let r = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid ix register"))?;
                    let b = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let v = if st.op == "%ix/vec4/s" {
                        let sh = 64u32.saturating_sub(b.width.min(64));
                        ((b.val_limb(0) << sh) as i64) >> sh
                    } else {
                        b.val_limb(0) as i64
                    };
                    ix[r & 15] = v;
                }
                "%concat/vec4" => {
                    let lsb = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let msb = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    stack.push(Bits4::concat_msb_lsb(&msb, &lsb));
                }
                "%concati/vec4" | "%concat/vec4i" => {
                    let a_bits = st.args.first().and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid value immediate"))?;
                    let b_bits = st.args.get(1).and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid xz immediate"))?;
                    let w = st.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let msb = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let lsb = Bits4::from_vvp_imm(a_bits, b_bits, w);
                    stack.push(Bits4::concat_msb_lsb(&msb, &lsb));
                }
                "%replicate" => {
                    let cnt = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid replicate count"))?;
                    let v = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    if cnt == 0 {
                        return Err(err_ctx("zero replicate count"));
                    }
                    let mut acc = v.clone();
                    for _ in 1..cnt {
                        acc = Bits4::concat_msb_lsb(&acc, &v);
                    }
                    stack.push(acc);
                }
                "%add" | "%sub" | "%mul" | "%and" | "%or" | "%xor" => {
                    let b = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let a = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let w = a.width.max(b.width);
                    if w > 64 {
                        return Err(err_ctx(&format!("wide ({w}-bit) `{}` not supported in initial thread", st.op)));
                    }
                    stack.push(eval_bin4(st.op.as_str(), &a, &b, w));
                }
                "%inv" => {
                    let a = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let nl = ((a.width.max(1) + 63) / 64) as usize;
                    let mut val = vec![0u64; nl];
                    let mut xz = vec![0u64; nl];
                    for l in 0..nl {
                        let m = mask_u64(limb_width(a.width, l));
                        let ax = a.xz_limb(l) & m;
                        val[l] = ((!a.val_limb(l)) & m) & !ax;
                        xz[l] = ax;
                    }
                    stack.push(Bits4 { width: a.width, val, xz });
                }
                "%parti/u" | "%parti/s" => {
                    let w = st.args.first().and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let base = st.args.get(1).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid base"))?;
                    let top = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    stack.push(bits4_part(&top, base, w));
                }
                "%part/u" | "%part/s" => {
                    let w = st.args.first().and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let base = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let src = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    if base.xz.iter().any(|&x| x != 0) {
                        stack.push(Bits4::all_x(w));
                    } else {
                        let off = if st.op == "%part/s" {
                            let sh = 64u32.saturating_sub(base.width.min(64));
                            ((base.val_limb(0) << sh) as i64) >> sh
                        } else {
                            base.val_limb(0) as i64
                        };
                        if off >= 0 {
                            stack.push(bits4_part(&src, off as u32, w));
                        } else {
                            let mut out = Bits4::from_u64(0, w);
                            let shift = (-off) as usize;
                            for b in shift..(w as usize) {
                                let sb = b - shift;
                                if sb >= src.width as usize { break; }
                                if ((src.val_limb(sb / 64) >> (sb % 64)) & 1) != 0 {
                                    out.val[b / 64] |= 1u64 << (b % 64);
                                }
                                if ((src.xz_limb(sb / 64) >> (sb % 64)) & 1) != 0 {
                                    out.xz[b / 64] |= 1u64 << (b % 64);
                                }
                            }
                            stack.push(out);
                        }
                    }
                }
                "%pad/u" => {
                    let w = st.args.first().and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let top = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    stack.push(bits4_resize_u(&top, w));
                }
                "%pad/s" => {
                    let w = st.args.first().and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let top = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    stack.push(bits4_resize_s(&top, w));
                }
                "%dup/vec4" => {
                    let top = stack.last().cloned().ok_or_else(|| err_ctx("stack underflow"))?;
                    stack.push(top);
                }
                "%pop/vec4" => {
                    let cnt = st.args.first().and_then(|s| s.parse::<usize>().ok()).unwrap_or(1);
                    for _ in 0..cnt {
                        stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    }
                }
                "%addi" | "%subi" | "%muli" | "%andi" | "%ori" | "%xori" => {
                    let a_bits = st.args.first().and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid immediate"))?;
                    let b_bits = st.args.get(1).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                    let w = st.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    if w > 64 {
                        return Err(err_ctx(&format!("wide ({w}-bit) `{}` not supported in initial thread", st.op)));
                    }
                    let top = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let rhs = Bits4::from_vvp_imm(a_bits, b_bits, w);
                    stack.push(eval_bin4(st.op.as_str(), &top, &rhs, w));
                }
                "%cmpi/s" | "%cmpi/u" | "%cmpi/e" | "%cmpi/ne" => {
                    let a_bits = st.args.first().and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid immediate"))?;
                    let b_bits = st.args.get(1).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                    let w = st.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    if w > 64 {
                        return Err(err_ctx(&format!("wide ({w}-bit) `{}` not supported in initial thread", st.op)));
                    }
                    let top = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let rhs = Bits4::from_vvp_imm(a_bits, b_bits, w);
                    let m = mask_u64(w);
                    let av = top.val_limb(0) & m;
                    let ax = top.xz_limb(0) & m;
                    let bv = rhs.val_limb(0) & m;
                    let bx = rhs.xz_limb(0) & m;
                    let any_xz = (ax | bx) != 0;
                    let both_k = m & !(ax | bx);
                    let known_mismatch = (both_k & (av ^ bv)) != 0;
                    let eeq = (av == bv) && (ax == bx);
                    let eq_f = if four_state && any_xz {
                        if known_mismatch { 0u8 } else { 2u8 }
                    } else {
                        (av == bv) as u8
                    };
                    let ne_f = if four_state && any_xz {
                        if known_mismatch { 1u8 } else { 2u8 }
                    } else {
                        (av != bv) as u8
                    };
                    let lt_f = if four_state && any_xz {
                        2u8
                    } else if st.op == "%cmpi/s" {
                        let sh = 64u32.saturating_sub(w);
                        let sa = ((av << sh) as i64) >> sh;
                        let sb = ((bv << sh) as i64) >> sh;
                        (sa < sb) as u8
                    } else {
                        (av < bv) as u8
                    };
                    let is_neg = st.op == "%cmpi/ne";
                    flags[4] = if is_neg { ne_f } else { eq_f };
                    flags[5] = lt_f;
                    flags[6] = if is_neg { (!eeq) as u8 } else { eeq as u8 };
                    flags[7] = ne_f;
                }
                "%flag_set/vec4" => {
                    let f = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))?;
                    let top = stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    flags[f & 31] = match ((top.val_limb(0) & 1), (top.xz_limb(0) & 1)) {
                        (0, 0) => 0,
                        (1, 0) => 1,
                        (0, 1) => 2,
                        _ => 3,
                    };
                }
                "%flag_set/imm" => {
                    let f = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))?;
                    let imm = st.args.get(1).and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid flag immediate"))?;
                    flags[f & 31] = (imm & 3) as u8;
                }
                "%flag_inv" => {
                    let f = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))?;
                    let cur = flags[f & 31];
                    flags[f & 31] = if cur >= 2 { 2 } else { cur ^ 1 };
                }
                "%flag_mov" => {
                    let dst = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid dst flag"))?;
                    let src = st.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid src flag"))?;
                    flags[dst & 31] = flags[src & 31];
                }
                "%flag_or" => {
                    let dst = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid dst flag"))?;
                    let src = st.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid src flag"))?;
                    let a = flags[dst & 31];
                    let b = flags[src & 31];
                    flags[dst & 31] = if a == 1 || b == 1 { 1 } else if a >= 2 || b >= 2 { 2 } else { 0 };
                }
                "%flag_and" => {
                    let dst = st.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid dst flag"))?;
                    let src = st.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid src flag"))?;
                    let a = flags[dst & 31];
                    let b = flags[src & 31];
                    flags[dst & 31] = if a == 0 || b == 0 { 0 } else if a >= 2 || b >= 2 { 2 } else { 1 };
                }
                "%jmp" => {
                    let lbl = st.args.first().ok_or_else(|| err_ctx("missing jump target"))?;
                    pc = *th.labels.get(lbl).ok_or_else(|| err_ctx(&format!("unresolved label `{lbl}`")))?;
                }
                "%jmp/0" => {
                    let lbl = st.args.first().ok_or_else(|| err_ctx("missing jump target"))?;
                    let f = st.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))?;
                    if flags[f & 31] == 0 {
                        pc = *th.labels.get(lbl).ok_or_else(|| err_ctx(&format!("unresolved label `{lbl}`")))?;
                    }
                }
                "%jmp/1" => {
                    let lbl = st.args.first().ok_or_else(|| err_ctx("missing jump target"))?;
                    let f = st.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))?;
                    if flags[f & 31] == 1 {
                        pc = *th.labels.get(lbl).ok_or_else(|| err_ctx(&format!("unresolved label `{lbl}`")))?;
                    }
                }
                "%jmp/0xz" => {
                    let lbl = st.args.first().ok_or_else(|| err_ctx("missing jump target"))?;
                    let f = st.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))?;
                    if flags[f & 31] != 1 {
                        pc = *th.labels.get(lbl).ok_or_else(|| err_ctx(&format!("unresolved label `{lbl}`")))?;
                    }
                }
                other => {
                    return Err(err_ctx(&format!("unsupported instruction `{other}` in initial block")));
                }
            }
        }
        if !ended && !th.stmts.is_empty() {
            return Err(format!(
                "Initial thread `{}` (scope `{}`) did not terminate with `%end`",
                th.entry_label, th.scope
            ));
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ThreadKind {
    SeqPosedgeClk,
    Comb,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ExecMode {
    Seq(usize),
    Comb(usize),
    Ufunc(u32),
}

fn classify_thread_event(
    prog: &VvpProgram,
    ev_id: &str,
    clk_ids: &HashSet<String>,
    clk_name: &Option<String>,
    in_or: bool,
) -> Result<ThreadKind, String> {
    match prog.events.get(ev_id) {
        Some(EventKind::Edge { kind, signals }) => match kind.as_str() {
            "anyedge" => Ok(ThreadKind::Comb),
            "posedge" => {
                if in_or {
                    return Err(format!(
                        "Unsupported asynchronous reset or compound `.event/or` containing `posedge` on `{signals:?}` (SVVP supports synchronous reset inside `always @(posedge clk)` only)"
                    ));
                }
                if signals.len() == 1 && clk_ids.contains(&signals[0]) {
                    Ok(ThreadKind::SeqPosedgeClk)
                } else {
                    Err(format!(
                        "Unsupported `posedge` event `{ev_id}` on non-clock signal(s) `{signals:?}` (selected clock: `{clk_name:?}`); SVVP supports a single posedge clock domain"
                    ))
                }
            }
            "negedge" => Err(format!(
                "Unsupported `negedge` event `{ev_id}` on `{signals:?}` (SVVP only supports single-domain synchronous `posedge` clocking)"
            )),
            other => Err(format!("Unsupported `.event` kind `{other}` on `{ev_id}`")),
        },
        Some(EventKind::Or { events }) => {
            if events.is_empty() {
                return Err(format!("Empty `.event/or` `{ev_id}`"));
            }
            for sub in events {
                let k = classify_thread_event(prog, sub, clk_ids, clk_name, true)?;
                if k != ThreadKind::Comb {
                    return Err(format!(
                        "Unsupported sequential `.event/or` `{ev_id}` (async reset / multi-edge sensitivity not supported)"
                    ));
                }
            }
            Ok(ThreadKind::Comb)
        }
        None => Err(format!("Unresolved event label `{ev_id}` in `%wait`")),
    }
}

fn collect_net_aliases(prog: &VvpProgram, seeds: &HashSet<String>) -> HashSet<String> {
    let mut ids = seeds.clone();
    loop {
        let before = ids.len();
        for net in prog.nets.values() {
            if let Ref::Label(ref dl) = net.driver {
                if ids.contains(dl) {
                    ids.insert(net.id.clone());
                }
                if ids.contains(&net.id) {
                    ids.insert(dl.clone());
                }
            }
        }
        for (id, node) in &prog.nodes {
            if let NodeKind::Functor { op, inputs, .. } = node {
                if (op == "BUFZ" || op == "BUFT" || op == "BUF") && !inputs.is_empty() {
                    if let Ref::Label(ref src) = inputs[0] {
                        if ids.contains(src) {
                            ids.insert(id.clone());
                        }
                    }
                }
            }
        }
        if ids.len() == before {
            break;
        }
    }
    ids
}

fn collect_clock_aliases(
    prog: &VvpProgram,
    top_scope: &str,
    explicit_clk: Option<&str>,
) -> Result<(Option<String>, HashSet<String>), String> {
    let top_inputs: Vec<&PortInfo> = prog
        .ports
        .iter()
        .filter(|p| p.scope == top_scope && p.dir == PortDir::Input)
        .collect();

    let clk_name = if let Some(cname) = explicit_clk {
        let Some(p) = top_inputs.iter().find(|p| p.name == cname) else {
            return Err(format!("Requested clock port `{cname}` not found among top-level input ports"));
        };
        if p.width != 1 {
            return Err(format!("Clock port `{cname}` must be 1-bit wide (got width {})", p.width));
        }
        Some(cname.to_string())
    } else if let Some(p) = top_inputs.iter().find(|p| p.name == "clk" || p.name == "clock") {
        if p.width != 1 {
            return Err(format!("Clock port `{}` must be 1-bit wide (got width {})", p.name, p.width));
        }
        Some(p.name.clone())
    } else {
        // Infer a single top-level input clock ONLY if all posedge wait events resolve to ONE top input!
        let mut candidate_ports: Vec<String> = Vec::new();
        let mut port_alias_sets: Vec<(String, HashSet<String>)> = Vec::new();
        for p in &top_inputs {
            if p.width != 1 { continue; }
            let mut seeds = HashSet::new();
            for net in prog.nets.values() {
                if net.scope == top_scope && net.name == p.name {
                    seeds.insert(net.id.clone());
                    if let Ref::Label(ref dl) = net.driver {
                        seeds.insert(dl.clone());
                    }
                }
            }
            port_alias_sets.push((p.name.clone(), collect_net_aliases(prog, &seeds)));
        }
        for th in &prog.threads {
            for st in &th.stmts {
                if st.op == "%wait" {
                    if let Some(ev_id) = st.args.first() {
                        if let Some(EventKind::Edge { kind, signals }) = prog.events.get(ev_id) {
                            if kind == "posedge" {
                                for s in signals {
                                    for (pname, aset) in &port_alias_sets {
                                        if aset.contains(s) && !candidate_ports.contains(pname) {
                                            candidate_ports.push(pname.clone());
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        if candidate_ports.len() > 1 {
            return Err(format!(
                "Multiple clock domains detected ({candidate_ports:?}); specify a single `--clk` or remove multi-clock logic"
            ));
        }
        candidate_ports.into_iter().next()
    };

    let mut seeds = HashSet::new();
    if let Some(ref cname) = clk_name {
        for net in prog.nets.values() {
            if net.scope == top_scope && net.name == *cname {
                seeds.insert(net.id.clone());
                if let Ref::Label(ref dl) = net.driver {
                    seeds.insert(dl.clone());
                }
            }
        }
    }
    let clk_ids = collect_net_aliases(prog, &seeds);
    Ok((clk_name, clk_ids))
}

#[inline]
fn is_function_scope(kind: &str) -> bool {
    kind.starts_with("function") || kind.starts_with("autofunction")
}

/// Extracts exact declared return width from Icarus VVP function scope kind
/// (e.g. `function.vec4.s8`, `autofunction.vec4.u16`, `function.vec4.s32`).
fn function_scope_ret_width(kind: &str) -> Option<u32> {
    let rest = kind.split(".vec4.").nth(1)?;
    let digits = rest.trim_start_matches(['u', 's']);
    digits.parse::<u32>().ok().filter(|&w| w > 0)
}

#[derive(Clone, Debug)]
struct SymState {
    cond: NodeId,
    stack: Vec<WordVec>,
    flags: [WordVec; 16], // flags 0..15 (4=eq, 5=lt, 6=eq_u, 7=ne, 8..15=user)
    ix: [WordVec; 8],
    locals: HashMap<String, WordVec>,
    /// Static-index blocking array element overlays (`(arr_id, idx) -> WordVec`).
    local_arrays: HashMap<(String, usize), WordVec>,
    /// Ordered dynamic-index blocking array writes `(arr_id, eff_cond, addr_wv, mask_opt, upd_val)`
    /// for same-thread read-after-write forwarding without unrolling large memories.
    dyn_arr_writes: Vec<(String, NodeId, WordVec, Option<WordVec>, WordVec)>,
    /// Automatic function stack frames pushed by `%alloc <scope>` and popped by `%free <scope>`.
    alloc_frames: Vec<(
        String,
        Vec<(String, Option<WordVec>)>,
        Vec<((String, usize), Option<WordVec>)>,
    )>,
    /// Unified per-variable bit-coverage mask guaranteed written along every path reaching this state.
    /// Full assignment is represented as an all-ones mask across `0..var_w`.
    written_masks: HashMap<String, Vec<u64>>,
}

struct LowerCtx<'a> {
    prog: &'a VvpProgram,
    // DAG IDs depend on emission order. VVP labels contain process-specific addresses.
    decl_order: HashMap<&'a str, usize>,
    dag: DagBuilder,
    clk_ids: HashSet<String>,
    /// Labels representing primary inputs (maps label -> input binding index).
    input_label_map: HashMap<String, usize>,
    input_vecs: Vec<WordVec>,
    /// Current-cycle register values for sequential `.var`s.
    var_cur: HashMap<String, WordVec>,
    /// Combinational `.var` definitions resolved from `always @*` threads.
    comb_var_threads: HashMap<String, usize>,
    comb_threads_done: HashSet<usize>,
    visiting_comb_threads: HashSet<usize>,
    comb_var_vals: HashMap<String, WordVec>,
    /// Shadow array layout map.
    array_map: HashMap<String, usize>,
    arrays: Vec<ArrayLayout>,
    shmem_cursor: u32,
    /// Deduplicated synthesized constant-ROM arrays keyed by `(val_limbs, xz_limbs, src_w, elem_w)`.
    const_rom_cache: HashMap<(Vec<u64>, Vec<u64>, u32, u32), String>,
    /// Memoized lowered structural nodes / nets.
    memo: HashMap<String, WordVec>,
    visiting: HashSet<String>,
    /// Accumulated sequential next-state writes: `(cond, optional_bit_mask, value)`.
    seq_var_writes: HashMap<String, Vec<(NodeId, Option<WordVec>, WordVec)>>,
    /// Tracks which sequential thread writes each sequential variable (catches cross-thread races).
    seq_var_writer_thread: HashMap<String, usize>,
    seq_arr_writes: Vec<ArrWrite>,
    /// Pending sequential blocking array writes (applied BEFORE NBA writes per IEEE-1364!).
    pending_blocking_arr_writes: Vec<(String, NodeId, WordVec, Option<WordVec>, WordVec)>,
    /// Pending sequential NBA array writes `(arr_id -> [(eff_cond, addr_wv, mask_opt, val_wv)])`,
    /// resolved after all threads so multi-lane bit/byte-enable writes fold cleanly without RMW clobbering.
    pending_arr_writes: Vec<(String, NodeId, WordVec, Option<WordVec>, WordVec)>,
    traps: Vec<(NodeId, u32)>,
}

impl<'a> LowerCtx<'a> {
    fn resolve_ref(&mut self, r: &Ref) -> Result<WordVec, String> {
        match r {
            Ref::Const(b) => Ok(self.dag.const_bits4(b)),
            Ref::Label(lbl) => self.resolve_label(lbl),
        }
    }

    /// Computes `(a_masked, in_range)` for an array address against declared `layout.count`.
    fn array_addr_bounds(&mut self, addr: &WordVec, layout: &ArrayLayout) -> (NodeId, NodeId) {
        let amask = self.dag.const_u64(layout.addr_mask as u64);
        let a_masked = self.dag.emit(DagOp::And(addr.val[0], amask));
        let mut hi_or = self.dag.c0;
        for &limb in addr.val.iter().skip(1) {
            hi_or = self.dag.emit(DagOp::Or(hi_or, limb));
        }
        let hi_nz = self.dag.emit(DagOp::RedOr(hi_or));
        let in_range = if layout.count.is_power_of_two()
            && self.dag.as_const(hi_nz) == Some(0)
            && self.dag.widths[addr.val[0]] <= layout.count.trailing_zeros()
        {
            self.dag.c1
        } else {
            let lim = self.dag.const_u64(layout.count as u64);
            let lo_ok = self.dag.emit(DagOp::Ltu(addr.val[0], lim));
            self.dag.emit(DagOp::AndN(lo_ok, hi_nz))
        };
        (a_masked, in_range)
    }

    fn emit_array_read(&mut self, array_id: &str, addr_wv: &WordVec) -> Result<WordVec, String> {
        if let Some(na) = self.prog.net_arrays.get(array_id) {
            let count = na.count.max(1);
            let elem_w = na.elem_width.max(1);
            let elems = na.elems.clone();
            let default_elem = if self.dag.four_state {
                self.dag.all_z(elem_w)
            } else {
                self.dag.const_vec(0, 0, elem_w)
            };
            let oob_val = if self.dag.four_state {
                self.dag.all_x(elem_w)
            } else {
                self.dag.const_vec(0, 0, elem_w)
            };
            let hi_zero = addr_wv.val.iter().skip(1).all(|&h| self.dag.as_const(h) == Some(0));
            if hi_zero {
                if let Some(k) = self.dag.as_const(addr_wv.val[0]) {
                    let chosen = if (k as usize) < count {
                        match &elems[k as usize] {
                            Some(r) => {
                                let v = self.resolve_ref(r)?;
                                self.dag.resize_unsigned(&v, elem_w)
                            }
                            None => default_elem,
                        }
                    } else {
                        oob_val.clone()
                    };
                    if self.dag.four_state {
                        let bad = self.dag.any_xz(addr_wv);
                        return Ok(self.dag.mux_cond(bad, &oob_val, &chosen));
                    }
                    return Ok(chosen);
                }
            }
            let mut resolved = Vec::with_capacity(count);
            for opt_r in &elems {
                let v = match opt_r {
                    Some(r) => {
                        let rv = self.resolve_ref(r)?;
                        self.dag.resize_unsigned(&rv, elem_w)
                    }
                    None => default_elem.clone(),
                };
                resolved.push(v);
            }
            // Balanced binary mux tree over `addr_wv.val[0]`!
            let pow2 = count.next_power_of_two();
            while resolved.len() < pow2 {
                resolved.push(oob_val.clone());
            }
            let mut level = resolved;
            let mut bit = 0u32;
            while level.len() > 1 {
                let sel = self.dag.emit(DagOp::Part(addr_wv.val[0], bit, 1));
                let mut next = Vec::with_capacity(level.len() / 2);
                for pair in level.chunks_exact(2) {
                    next.push(self.dag.mux_cond(sel, &pair[1], &pair[0]));
                }
                level = next;
                bit += 1;
            }
            let mut res = level.pop().unwrap();
            let mut hi_or = self.dag.c0;
            for &limb in addr_wv.val.iter().skip(1) {
                hi_or = self.dag.emit(DagOp::Or(hi_or, limb));
            }
            let hi_nz = self.dag.emit(DagOp::RedOr(hi_or));
            let lim = self.dag.const_u64(count as u64);
            let lo_ok = self.dag.emit(DagOp::Ltu(addr_wv.val[0], lim));
            let in_range = self.dag.emit(DagOp::AndN(lo_ok, hi_nz));
            let oob = self.dag.emit(DagOp::RedNor(in_range));
            let bad = if self.dag.four_state {
                let ax = self.dag.any_xz(addr_wv);
                self.dag.emit(DagOp::Or(oob, ax))
            } else {
                oob
            };
            res = self.dag.mux_cond(bad, &oob_val, &res);
            return Ok(res);
        }
        let &idx = self.array_map.get(array_id)
            .ok_or_else(|| format!("Unresolved array label `{array_id}` in array read"))?;
        let layout = self.arrays[idx].clone();
        let (a_masked, in_range) = self.array_addr_bounds(addr_wv, &layout);
        let oob = self.dag.emit(DagOp::RedNor(in_range));
        let addr_bad = self.dag.any_xz(addr_wv);
        let read_bad = self.dag.emit(DagOp::Or(addr_bad, oob));
        let nl = layout.limbs_per_elem;
        let pow2 = layout.count.next_power_of_two() as u32;
        let mut val = Vec::with_capacity(nl);
        let mut xz = Vec::with_capacity(if self.dag.four_state { nl } else { 0 });
        for l in 0..nl {
            let slot_base = layout.base_addr + (l as u32) * pow2;
            let rd = self.dag.emit(DagOp::ArrLd {
                base: slot_base,
                mask: layout.addr_mask,
                addr: a_masked,
            });
            if self.dag.four_state {
                let xz_base = layout.base_addr + ((nl + l) as u32) * pow2;
                let rd_x = self.dag.emit(DagOp::ArrLd {
                    base: xz_base,
                    mask: layout.addr_mask,
                    addr: a_masked,
                });
                let lw = limb_width(layout.elem_width, l);
                let xm = self.dag.const_u64(mask_u64(lw));
                val.push(self.dag.emit(DagOp::Mux(read_bad, self.dag.c0, rd)));
                xz.push(self.dag.emit(DagOp::Mux(read_bad, xm, rd_x)));
            } else {
                val.push(self.dag.emit(DagOp::Mux(oob, self.dag.c0, rd)));
            }
        }
        Ok(WordVec { width: layout.elem_width, val, xz })
    }

    /// Detects `base == idx * stride` (provably non-overflowing, non-negative in `base.width`)
    /// so wide constant ROM dynamic part-selects lower to a single `ArrLd` instead of a huge barrel shifter.
    fn extract_scaled_index(&self, base: &WordVec, stride: u32, signed_base: bool) -> Option<NodeId> {
        if stride == 0 || base.val.is_empty() {
            return None;
        }
        for &hi in base.val.iter().skip(1) {
            if self.dag.as_const(hi) != Some(0) {
                return None;
            }
        }
        let mut cur = base.val[0];
        let mut outer_w = base.width.min(64);
        if self.dag.four_state {
            if let DagOp::Mux(_, c_zero, real_cur) = self.dag.nodes[cur] {
                if c_zero == self.dag.c0 {
                    cur = real_cur;
                }
            }
        }
        while let DagOp::Part(inner, 0, w) = self.dag.nodes[cur] {
            outer_w = outer_w.min(w);
            cur = inner;
        }
        if stride == 1 {
            return if !signed_base || self.dag.widths[cur] < outer_w {
                Some(cur)
            } else {
                None
            };
        }
        match self.dag.nodes[cur] {
            DagOp::ShlImm(a, k) if stride.is_power_of_two() && stride.trailing_zeros() == k => {
                if self.dag.widths[a] + k < outer_w {
                    Some(a)
                } else {
                    None
                }
            }
            DagOp::Mul(a, b) => {
                let idx = if self.dag.as_const(a) == Some(stride as u64) {
                    b
                } else if self.dag.as_const(b) == Some(stride as u64) {
                    a
                } else {
                    return None;
                };
                let sbits = 32 - (stride - 1).leading_zeros();
                if self.dag.widths[idx] <= 32 && self.dag.widths[idx] + sbits < outer_w {
                    Some(idx)
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    fn lower_part_dyn(
        &mut self,
        src: &WordVec,
        base: &WordVec,
        width: u32,
        signed_base: bool,
    ) -> Result<WordVec, String> {
        let width = width.max(1);
        let base_hi_zero = base.val.iter().skip(1).all(|&h| self.dag.as_const(h) == Some(0));
        if base_hi_zero && self.dag.as_const(base.val[0]).is_some() {
            return self.dag.part_dyn(src, base, width, signed_base);
        }
        // Promote wide (>1024-bit) constant packed ROM slices `CONST[idx * W +: W]` into a read-only ArrayLayout!
        if src.width > 1024 {
            let val_consts: Option<Vec<u64>> = src.val.iter().map(|&n| self.dag.as_const(n)).collect();
            let xz_consts: Option<Vec<u64>> = if self.dag.four_state {
                src.xz.iter().map(|&n| self.dag.as_const(n)).collect()
            } else {
                Some(Vec::new())
            };
            if let (Some(vl), Some(xl)) = (val_consts, xz_consts) {
                if let Some(idx_node) = self.extract_scaled_index(base, width, signed_base) {
                    let key = (vl.clone(), xl.clone(), src.width, width);
                    let rom_id = if let Some(existing) = self.const_rom_cache.get(&key) {
                        existing.clone()
                    } else {
                        let count = ((src.width + width - 1) / width) as usize;
                        let pow2 = count.next_power_of_two().max(1);
                        let nl = num_limbs(width);
                        let total_banks = if self.dag.four_state { nl * 2 } else { nl };
                        let mut init_words = vec![0u64; pow2 * total_banks];
                        let src_bits = src.width as usize;
                        for e in 0..count {
                            for b in 0..(width as usize) {
                                let sb = e * (width as usize) + b;
                                let l = b / 64;
                                let boff = b % 64;
                                if sb < src_bits {
                                    let sl = sb / 64;
                                    let sboff = sb % 64;
                                    if ((vl[sl] >> sboff) & 1) != 0 {
                                        init_words[l * pow2 + e] |= 1u64 << boff;
                                    }
                                    if self.dag.four_state && ((xl[sl] >> sboff) & 1) != 0 {
                                        init_words[(nl + l) * pow2 + e] |= 1u64 << boff;
                                    }
                                } else if self.dag.four_state {
                                    init_words[(nl + l) * pow2 + e] |= 1u64 << boff;
                                }
                            }
                        }
                        let idx = self.arrays.len();
                        let rid = format!("__const_rom_{idx}");
                        self.array_map.insert(rid.clone(), idx);
                        self.arrays.push(ArrayLayout {
                            array_id: rid.clone(),
                            name: rid.clone(),
                            count,
                            elem_width: width,
                            limbs_per_elem: nl,
                            base_addr: self.shmem_cursor,
                            addr_mask: (pow2 - 1) as u32,
                            init_words,
                        });
                        self.shmem_cursor += (pow2 * total_banks) as u32;
                        self.const_rom_cache.insert(key, rid.clone());
                        rid
                    };
                    let idx_xz = if self.dag.four_state {
                        vec![self.dag.any_xz(base)]
                    } else {
                        Vec::new()
                    };
                    let idx_wv = WordVec { width: 32, val: vec![idx_node], xz: idx_xz };
                    return self.emit_array_read(&rom_id, &idx_wv);
                }
            }
        }
        self.dag.part_dyn(src, base, width, signed_base)
    }

    fn resolve_label(&mut self, lbl: &str) -> Result<WordVec, String> {
        if let Some(v) = self.memo.get(lbl) {
            return Ok(v.clone());
        }
        if let Some(&in_idx) = self.input_label_map.get(lbl) {
            return Ok(self.input_vecs[in_idx].clone());
        }
        if let Some(v) = self.comb_var_vals.get(lbl) {
            return Ok(v.clone());
        }
        if let Some(&th_idx) = self.comb_var_threads.get(lbl) {
            if self.visiting_comb_threads.contains(&th_idx) {
                let th = &self.prog.threads[th_idx];
                return Err(format!(
                    "Combinational loop (SCC) or self-referential latch detected in `always @*` thread `{}` (scope `{}`) while resolving `{lbl}`",
                    th.entry_label, th.scope
                ));
            }
            if !self.comb_threads_done.contains(&th_idx) {
                self.visiting_comb_threads.insert(th_idx);
                let res = self.lower_thread(th_idx, false);
                self.visiting_comb_threads.remove(&th_idx);
                res?;
                self.comb_threads_done.insert(th_idx);
            }
            if let Some(v) = self.comb_var_vals.get(lbl) {
                return Ok(v.clone());
            }
            return Err(format!(
                "Combinational variable `{lbl}` was not assigned by its owning `always @*` thread"
            ));
        }
        if let Some(v) = self.var_cur.get(lbl) {
            return Ok(v.clone());
        }
        if !self.visiting.insert(lbl.to_string()) {
            return Err(format!("Combinational loop (SCC) detected involving label `{lbl}`"));
        }

        let result_res: Result<WordVec, String> = if let Some(net) = self.prog.nets.get(lbl) {
            if net.zero_drivers {
                if let Ref::Label(ref dl) = net.driver {
                    if self.input_label_map.contains_key(dl) {
                        let v = self.resolve_ref(&net.driver)?;
                        Ok(self.dag.resize_unsigned(&v, net.width()))
                    } else if self.clk_ids.contains(dl) {
                        Err(format!(
                            "Clock net `{}` (`{lbl}`) cannot be read as combinational/data value",
                            net.name
                        ))
                    } else if dl.starts_with("o0x") {
                        // Genuine IEEE-1364 undriven wire (HiZ): Z in 4-state, 0 in 2-state.
                        Ok(if self.dag.four_state {
                            self.dag.all_z(net.width())
                        } else {
                            self.dag.const_vec(0, 0, net.width())
                        })
                    } else {
                        let v = self.resolve_ref(&net.driver)?;
                        Ok(self.dag.resize_unsigned(&v, net.width()))
                    }
                } else {
                    let v = self.resolve_ref(&net.driver)?;
                    Ok(self.dag.resize_unsigned(&v, net.width()))
                }
            } else {
                let v = self.resolve_ref(&net.driver)?;
                Ok(self.dag.resize_unsigned(&v, net.width()))
            }
        } else if let Some(node) = self.prog.nodes.get(lbl) {
            match node {
                NodeKind::Functor { op, width, inputs } => match op.as_str() {
                    "BUFT" | "BUFZ" | "BUF" => {
                        let inp0 = inputs.first().ok_or_else(|| format!("Malformed `.functor {op}` on `{lbl}`: missing input"))?;
                        let a = self.resolve_ref(inp0)?;
                        if op == "BUFT" && *width == 1 && a.width > 1 {
                            // Icarus emits `.functor BUFT 1, C4<000...>` where constant width > 1!
                            Ok(a)
                        } else {
                            Ok(self.dag.resize_unsigned(&a, *width))
                        }
                    }
                    "NOT" => {
                        let inp0 = inputs.first().ok_or_else(|| format!("Malformed `.functor NOT` on `{lbl}`: missing input"))?;
                        let a = self.resolve_ref(inp0)?;
                        Ok(self.dag.unary_not(&a, *width))
                    }
                    "AND" | "NAND" | "OR" | "NOR" | "XOR" | "XNOR" => {
                        let mut active: Vec<WordVec> = Vec::new();
                        for (idx, inp) in inputs.iter().enumerate() {
                            if idx >= 2 {
                                if let Ref::Const(b) = inp {
                                    if b.width == 0 { continue; }
                                }
                            }
                            active.push(self.resolve_ref(inp)?);
                        }
                        if active.is_empty() {
                            Err(format!("Malformed `.functor {op}` on `{lbl}`: no inputs"))
                        } else if active.len() == 1 {
                            let v = self.dag.resize_unsigned(&active[0], *width);
                            Ok(if matches!(op.as_str(), "NAND" | "NOR" | "XNOR") {
                                self.dag.unary_not(&v, *width)
                            } else {
                                v
                            })
                        } else {
                            let base_op = match op.as_str() {
                                "NAND" => "AND",
                                "NOR" => "OR",
                                "XNOR" => "XOR",
                                other => other,
                            };
                            let mut acc = self.dag.bitwise_op(base_op, &active[0], &active[1], *width)?;
                            for inp in &active[2..] {
                                let is_id = match (base_op, inp.val.len()) {
                                    ("OR" | "XOR", 1) => {
                                        self.dag.as_const(inp.val[0]) == Some(0)
                                            && (!self.dag.four_state || self.dag.as_const(inp.xz[0]) == Some(0))
                                    }
                                    ("AND", 1) => {
                                        let m = mask_u64((*width).min(64));
                                        self.dag.as_const(inp.val[0]) == Some(m)
                                            && (!self.dag.four_state || self.dag.as_const(inp.xz[0]) == Some(0))
                                    }
                                    _ => false,
                                };
                                if !is_id {
                                    acc = self.dag.bitwise_op(base_op, &acc, inp, *width)?;
                                }
                            }
                            if matches!(op.as_str(), "NAND" | "NOR" | "XNOR") {
                                acc = self.dag.unary_not(&acc, *width);
                            }
                            Ok(acc)
                        }
                    }
                    "MUXZ" => {
                        if inputs.len() < 3 {
                            return Err(format!("Malformed `.functor MUXZ` on `{lbl}`: expected >=3 inputs"));
                        }
                        // Empirically verified: MUXZ width, false_in(in0), true_in(in1), sel(in2), C4<>
                        let f = self.resolve_ref(&inputs[0])?;
                        let t = self.resolve_ref(&inputs[1])?;
                        let sel = self.resolve_ref(&inputs[2])?;
                        Ok(self.dag.mux_vec(&sel, &t, &f, *width))
                    }
                    "BUFIF1" | "BUFIF0" | "NOTIF1" | "NOTIF0" => {
                        if inputs.len() < 2 {
                            return Err(format!("Malformed `.functor {op}` on `{lbl}`: expected >=2 inputs"));
                        }
                        if !self.dag.four_state {
                            return Err(format!(
                                "Tri-state gate `.functor {op}` on `{lbl}` requires `--four-state` mode"
                            ));
                        }
                        let data = self.resolve_ref(&inputs[0])?;
                        let en = self.resolve_ref(&inputs[1])?;
                        let d = if op.starts_with("NOT") { self.dag.unary_not(&data, *width) } else { data };
                        let zv = self.dag.all_z(*width);
                        if op.ends_with('1') {
                            Ok(self.dag.mux_vec(&en, &d, &zv, *width))
                        } else {
                            Ok(self.dag.mux_vec(&en, &zv, &d, *width))
                        }
                    }
                    other => Err(format!(
                        "Unsupported `.functor` operator `{other}` on label `{lbl}` (width {width})"
                    )),
                },
                NodeKind::Concat { widths, inputs } => {
                    let mut resolved = Vec::new();
                    for (i, inp) in inputs.iter().enumerate() {
                        let w = *widths.get(i).unwrap_or(&0);
                        if w > 0 {
                            resolved.push((self.resolve_ref(inp)?, w));
                        }
                    }
                    let refs: Vec<(&WordVec, u32)> = resolved.iter().map(|(v, w)| (v, *w)).collect();
                    Ok(self.dag.concat(&refs))
                }
                NodeKind::Part { src, base, width } => {
                    let s = self.resolve_ref(src)?;
                    Ok(self.dag.part(&s, *base, *width))
                }
                NodeKind::PartPv { src, base, width, total } => {
                    let s = self.resolve_ref(src)?;
                    let p = self.dag.part(&s, 0, *width);
                    let base_v = self.dag.const_vec(*base as u64, 0, 32);
                    self.dag.shift_op("l", &p, &base_v, *total)
                }
                NodeKind::PartDyn { src, base, width, signed_base } => {
                    let s = self.resolve_ref(src)?;
                    let b = self.resolve_ref(base)?;
                    self.lower_part_dyn(&s, &b, *width, *signed_base)
                }
                NodeKind::Arith { op, width, a, b } => {
                    let va = self.resolve_ref(a)?;
                    let vb = self.resolve_ref(b)?;
                    self.dag.arith_op(op, &va, &vb, *width)
                }
                NodeKind::Cmp { op, width, a, b } => {
                    let va = self.resolve_ref(a)?;
                    let vb = self.resolve_ref(b)?;
                    self.dag.cmp_op(op, &va, &vb, *width)
                }
                NodeKind::Shift { op, width, a, b } => {
                    let va = self.resolve_ref(a)?;
                    let vb = self.resolve_ref(b)?;
                    self.dag.shift_op(op, &va, &vb, *width)
                }
                NodeKind::ExtendS { width, src } => {
                    let s = self.resolve_ref(src)?;
                    Ok(self.dag.resize_signed(&s, *width))
                }
                NodeKind::Reduce { op, src } => {
                    let s = self.resolve_ref(src)?;
                    self.dag.reduce_op(op, &s)
                }
                NodeKind::ArrayPort { array_id, addr } => {
                    let a_wv = self.resolve_ref(addr)?;
                    self.emit_array_read(array_id, &a_wv)
                }
                NodeKind::Resolv { kind, inputs } => {
                    self.lower_resolv(lbl, kind, inputs)
                }
                NodeKind::Dff { posedge, .. } => Err(format!(
                    "Unsupported structural `.dff/{}` node `{lbl}` (SVVP requires behavioral `always @(posedge clk)` registers)",
                    if *posedge { "p" } else { "n" }
                )),
                NodeKind::Ufunc { entry, width, args, params } => {
                    let mut arg_vals = Vec::with_capacity(args.len());
                    for a in args {
                        arg_vals.push(self.resolve_ref(a)?);
                    }
                    let func = self.prog.funcs.get(entry).cloned().ok_or_else(|| {
                        format!("Unresolved `.ufunc/vec4` function entry `{entry}` on `{lbl}`")
                    })?;
                    let mut init_locals = HashMap::new();
                    for (param_id, aval) in params.iter().zip(arg_vals.into_iter()) {
                        let pw = self.prog.vars.get(param_id).map(|v| v.width()).unwrap_or(aval.width);
                        init_locals.insert(param_id.clone(), self.dag.resize_unsigned(&aval, pw));
                    }
                    self.exec_thread_body(&func, ExecMode::Ufunc(*width), init_locals)?
                        .ok_or_else(|| format!("Function `{entry}` on `{lbl}` produced no return value"))
                }
            }
        } else {
            Err(format!("Unresolved VVP label `{lbl}`"))
        };

        self.visiting.remove(lbl);
        let result = result_res?;
        self.memo.insert(lbl.to_string(), result.clone());
        Ok(result)
    }

    fn lower_resolv(&mut self, lbl: &str, kind: &str, inputs: &[Ref]) -> Result<WordVec, String> {
        let valid_kind = matches!(kind, "tri" | "tri0" | "tri1" | "triand" | "wand" | "trior" | "wor");
        if !valid_kind {
            return Err(format!("Unsupported `.resolv` kind `{kind}` on label `{lbl}`"));
        }
        let mut width = 0u32;
        let mut drivers: Vec<WordVec> = Vec::new();
        for inp in inputs {
            if let Ref::Const(b) = inp {
                if b.width == 0 { continue; }
                width = width.max(b.width);
                if b.is_all_z() { continue; }
            }
            let v = self.resolve_ref(inp)?;
            width = width.max(v.width);
            drivers.push(v);
        }
        let w = width.max(1);

        if !self.dag.four_state {
            return match kind {
                "triand" | "wand" => {
                    if drivers.is_empty() {
                        Err(format!("Floating `.resolv {kind}` on `{lbl}` requires `--four-state` mode"))
                    } else {
                        let mut acc = self.dag.resize_unsigned(&drivers[0], w);
                        for d in &drivers[1..] {
                            acc = self.dag.bitwise_op("AND", &acc, d, w)?;
                        }
                        Ok(acc)
                    }
                }
                "trior" | "wor" => {
                    if drivers.is_empty() {
                        Err(format!("Floating `.resolv {kind}` on `{lbl}` requires `--four-state` mode"))
                    } else {
                        let mut acc = self.dag.resize_unsigned(&drivers[0], w);
                        for d in &drivers[1..] {
                            acc = self.dag.bitwise_op("OR", &acc, d, w)?;
                        }
                        Ok(acc)
                    }
                }
                "tri" | "tri0" | "tri1" => {
                    if drivers.len() > 1 {
                        Err(format!(
                            "Multi-driver `.resolv {kind}` on `{lbl}` ({} active drivers) requires `--four-state` mode",
                            drivers.len()
                        ))
                    } else if let Some(d) = drivers.into_iter().next() {
                        Ok(self.dag.resize_unsigned(&d, w))
                    } else if kind == "tri0" {
                        Ok(self.dag.const_vec(0, 0, w))
                    } else if kind == "tri1" {
                        let nl = num_limbs(w);
                        let val = (0..nl).map(|l| self.dag.const_u64(mask_u64(limb_width(w, l)))).collect();
                        Ok(WordVec { width: w, val, xz: Vec::new() })
                    } else {
                        Err(format!("Floating `.resolv tri` on `{lbl}` requires `--four-state` mode"))
                    }
                }
                _ => unreachable!(),
            };
        }

        // Exact IEEE-1364 4-state per-bit resolution!
        let mut acc = self.dag.all_z(w);
        for d in &drivers {
            let p = acc;
            let q = self.dag.resize_unsigned(d, w);
            let nl = num_limbs(w);
            let mut rv = Vec::with_capacity(nl);
            let mut rx = Vec::with_capacity(nl);
            for l in 0..nl {
                let lw = limb_width(w, l);
                let lm = self.dag.const_u64(mask_u64(lw));
                let pz = self.dag.emit(DagOp::And(p.val[l], p.xz[l]));
                let qz = self.dag.emit(DagOp::And(q.val[l], q.xz[l]));
                let p_known = self.dag.emit(DagOp::AndN(lm, p.xz[l]));
                let q_known = self.dag.emit(DagOp::AndN(lm, q.xz[l]));
                let (conf_v, conf_x) = match kind {
                    "triand" | "wand" => {
                        // Wired-AND of two non-Z drivers: 0 dominates; both 1 -> 1; else X.
                        let p0 = self.dag.emit(DagOp::AndN(p_known, p.val[l]));
                        let q0 = self.dag.emit(DagOp::AndN(q_known, q.val[l]));
                        let p1 = self.dag.emit(DagOp::And(p_known, p.val[l]));
                        let q1 = self.dag.emit(DagOp::And(q_known, q.val[l]));
                        let out0 = self.dag.emit(DagOp::Or(p0, q0));
                        let out1 = self.dag.emit(DagOp::And(p1, q1));
                        let known = self.dag.emit(DagOp::Or(out0, out1));
                        (out1, self.dag.emit(DagOp::AndN(lm, known)))
                    }
                    "trior" | "wor" => {
                        // Wired-OR of two non-Z drivers: 1 dominates; both 0 -> 0; else X.
                        let p0 = self.dag.emit(DagOp::AndN(p_known, p.val[l]));
                        let q0 = self.dag.emit(DagOp::AndN(q_known, q.val[l]));
                        let p1 = self.dag.emit(DagOp::And(p_known, p.val[l]));
                        let q1 = self.dag.emit(DagOp::And(q_known, q.val[l]));
                        let out1 = self.dag.emit(DagOp::Or(p1, q1));
                        let out0 = self.dag.emit(DagOp::And(p0, q0));
                        let known = self.dag.emit(DagOp::Or(out0, out1));
                        (out1, self.dag.emit(DagOp::AndN(lm, known)))
                    }
                    _ => {
                        // Standard tri/tri0/tri1: both known and equal -> keep; else X (0, 1).
                        let both_k = self.dag.emit(DagOp::And(p_known, q_known));
                        let xpq = self.dag.emit(DagOp::Xor(p.val[l], q.val[l]));
                        let eq_bits = self.dag.emit(DagOp::Not(xpq, lw));
                        let agree = self.dag.emit(DagOp::And(both_k, eq_bits));
                        (
                            self.dag.emit(DagOp::And(p.val[l], agree)),
                            self.dag.emit(DagOp::AndN(lm, agree)),
                        )
                    }
                };
                let non_pz_v = self.dag.emit(DagOp::BitMux(qz, p.val[l], conf_v));
                let non_pz_x = self.dag.emit(DagOp::BitMux(qz, p.xz[l], conf_x));
                rv.push(self.dag.emit(DagOp::BitMux(pz, q.val[l], non_pz_v)));
                rx.push(self.dag.emit(DagOp::BitMux(pz, q.xz[l], non_pz_x)));
            }
            acc = WordVec { width: w, val: rv, xz: rx };
        }

        // For `tri0` / `tri1`, pull any remaining Z bits to 0 / 1 respectively.
        if kind == "tri0" || kind == "tri1" {
            let nl = num_limbs(w);
            let mut rv = Vec::with_capacity(nl);
            let mut rx = Vec::with_capacity(nl);
            for l in 0..nl {
                let lw = limb_width(w, l);
                let lm = self.dag.const_u64(mask_u64(lw));
                let is_z = self.dag.emit(DagOp::And(acc.val[l], acc.xz[l]));
                let pull_v = if kind == "tri1" { lm } else { self.dag.c0 };
                rv.push(self.dag.emit(DagOp::BitMux(is_z, pull_v, acc.val[l])));
                rx.push(self.dag.emit(DagOp::BitMux(is_z, self.dag.c0, acc.xz[l])));
            }
            acc = WordVec { width: w, val: rv, xz: rx };
        }

        Ok(acc)
    }

    /// Reads the true backing value of an array element (`emit_array_read` for module arrays;
    /// `all_x` / `0` for function-local arrays).
    fn read_array_backing(&mut self, arr_id: &str, addr_wv: &WordVec) -> Result<WordVec, String> {
        let arr_decl = self.prog.arrays.get(arr_id)
            .ok_or_else(|| format!("unknown array `{arr_id}`"))?;
        let is_func_arr = self.prog.scopes.get(&arr_decl.scope)
            .map(|sc| is_function_scope(&sc.kind))
            .unwrap_or(false);
        if is_func_arr || !self.array_map.contains_key(arr_id) {
            Ok(if self.dag.four_state {
                self.dag.all_x(arr_decl.elem_width)
            } else {
                self.dag.const_vec(0, 0, arr_decl.elem_width)
            })
        } else {
            self.emit_array_read(arr_id, addr_wv)
        }
    }

    fn merge_states(&mut self, mut states: Vec<SymState>, cur_comb_th: Option<usize>) -> Result<SymState, String> {
        if states.len() == 1 {
            return Ok(states.pop().unwrap());
        }
        let mut cond = self.dag.c0;
        for s in &states {
            cond = self.dag.emit(DagOp::Or(cond, s.cond));
        }
        let mut iter = states.into_iter();
        let mut merged = iter.next().unwrap();
        merged.cond = cond;
        for s in iter {
            let c = s.cond;
            let slen = merged.stack.len().min(s.stack.len());
            for i in 0..slen {
                merged.stack[i] = self.dag.mux_cond(c, &s.stack[i], &merged.stack[i]);
            }
            for i in 0..16 {
                merged.flags[i] = self.dag.mux_cond(c, &s.flags[i], &merged.flags[i]);
            }
            for i in 0..8 {
                merged.ix[i] = self.dag.mux_cond(c, &s.ix[i], &merged.ix[i]);
            }
            // Symmetric bit-coverage intersection: a bit is guaranteed written iff written on EVERY path.
            merged.written_masks.retain(|k, mm| {
                if let Some(sm) = s.written_masks.get(k) {
                    for (a, &b) in mm.iter_mut().zip(sm.iter()) {
                        *a &= b;
                    }
                    mm.iter().any(|&w| w != 0)
                } else {
                    false
                }
            });
            let mut arr_keys: Vec<_> = merged.local_arrays.keys().chain(s.local_arrays.keys()).cloned().collect();
            arr_keys.sort_unstable_by_key(|(id, row)| (self.decl_order[id.as_str()], *row));
            arr_keys.dedup();
            for ak in arr_keys {
                let idx_wv = self.dag.const_vec(ak.1 as u64, 0, 64);
                let tv = match s.local_arrays.get(&ak).cloned() {
                    Some(v) => v,
                    None => self.read_array_backing(&ak.0, &idx_wv)?,
                };
                let fv = match merged.local_arrays.get(&ak).cloned() {
                    Some(v) => v,
                    None => self.read_array_backing(&ak.0, &idx_wv)?,
                };
                merged.local_arrays.insert(ak, self.dag.mux_cond(c, &tv, &fv));
            }
            // Preserve ordered dynamic blocking-array writes from both branches (each gated by its own cond!).
            for (aid, wc, awv, mo, uv) in s.dyn_arr_writes {
                let eff_wc = self.dag.emit(DagOp::And(c, wc));
                if self.dag.as_const(eff_wc) != Some(0) {
                    merged.dyn_arr_writes.push((aid, eff_wc, awv, mo, uv));
                }
            }
            let mut keys: Vec<_> = merged.locals.keys().chain(s.locals.keys()).cloned().collect();
            keys.sort_unstable_by_key(|id| self.decl_order[id.as_str()]);
            keys.dedup();
            for k in keys {
                let fallback = |ctx: &mut Self, key: &str| -> Result<WordVec, String> {
                    if let Some(cth) = cur_comb_th {
                        if ctx.comb_var_threads.get(key) == Some(&cth) {
                            let vw = ctx.prog.vars.get(key).map(|v| v.width()).unwrap_or(1);
                            return Ok(ctx.dag.const_vec(0, 0, vw));
                        }
                    }
                    ctx.resolve_label(key)
                };
                let tv = match s.locals.get(&k).cloned() {
                    Some(v) => v,
                    None => fallback(self, &k)?,
                };
                let fv = match merged.locals.get(&k).cloned() {
                    Some(v) => v,
                    None => fallback(self, &k)?,
                };
                merged.locals.insert(k, self.dag.mux_cond(c, &tv, &fv));
            }
        }
        Ok(merged)
    }

    /// Computes `(optional_bit_mask, shifted_val)` for a bit-slice update at `off_wv` (static or dynamic).
    fn slice_update_mask_and_val(
        &mut self,
        var_w: u32,
        off_wv: Option<&WordVec>,
        val: &WordVec,
        slice_w: u32,
    ) -> Result<(Option<WordVec>, WordVec), String> {
        let Some(off_wv) = off_wv else {
            if slice_w >= var_w {
                return Ok((None, self.dag.resize_unsigned(val, var_w)));
            }
            let ones_w = WordVec {
                width: slice_w,
                val: (0..num_limbs(slice_w))
                    .map(|l| self.dag.const_u64(mask_u64(limb_width(slice_w, l))))
                    .collect(),
                xz: if self.dag.four_state { vec![self.dag.c0; num_limbs(slice_w)] } else { Vec::new() },
            };
            let mask_v = self.dag.resize_unsigned(&ones_w, var_w);
            let trunc = self.dag.resize_unsigned(val, slice_w);
            let val_v = self.dag.resize_unsigned(&trunc, var_w);
            return Ok((Some(mask_v), val_v));
        };
        // Dynamic or constant offset in `off_wv`!
        let val_w = self.dag.resize_unsigned(val, slice_w);
        let ones_w = WordVec {
            width: slice_w,
            val: (0..num_limbs(slice_w))
                .map(|l| self.dag.const_u64(mask_u64(limb_width(slice_w, l))))
                .collect(),
            xz: if self.dag.four_state { vec![self.dag.c0; num_limbs(slice_w)] } else { Vec::new() },
        };
        let mut mask_v = self.dag.shift_op("l", &ones_w, off_wv, var_w)?;
        let val_v = self.dag.shift_op("l", &val_w, off_wv, var_w)?;
        if self.dag.four_state {
            // If offset has X/Z, mask off the slice update completely (IEEE-1364 no-op on X index).
            let bad_off = self.dag.any_xz(off_wv);
            let zero_w = self.dag.const_vec(0, 0, var_w);
            mask_v = self.dag.mux_cond(bad_off, &zero_w, &mask_v);
        }
        Ok((Some(mask_v), val_v))
    }

    fn apply_masked_update(&mut self, cond: NodeId, mask_opt: &Option<WordVec>, val: &WordVec, base: &WordVec) -> WordVec {
        let Some(mask_v) = mask_opt else {
            return self.dag.mux_cond(cond, val, base);
        };
        let w = base.width.max(val.width);
        let b = self.dag.resize_unsigned(base, w);
        let v = self.dag.resize_unsigned(val, w);
        let m = self.dag.resize_unsigned(mask_v, w);
        let nl = num_limbs(w);
        let mut rv = Vec::with_capacity(nl);
        let mut rx = Vec::with_capacity(if self.dag.four_state { nl } else { 0 });
        for l in 0..nl {
            let eff_m = self.dag.emit(DagOp::Mux(cond, m.val[l], self.dag.c0));
            rv.push(self.dag.emit(DagOp::BitMux(eff_m, v.val[l], b.val[l])));
            if self.dag.four_state {
                rx.push(self.dag.emit(DagOp::BitMux(eff_m, v.xz[l], b.xz[l])));
            }
        }
        WordVec { width: w, val: rv, xz: rx }
    }

    fn lower_thread(&mut self, th_idx: usize, is_seq: bool) -> Result<(), String> {
        let th = self.prog.threads[th_idx].clone();
        let mode = if is_seq { ExecMode::Seq(th_idx) } else { ExecMode::Comb(th_idx) };
        self.exec_thread_body(&th, mode, HashMap::new()).map(|_| ())
    }

    /// Symbolically lowers a `.thread` body (`always @*` / `always @(posedge clk)`)
    /// or pure `.ufunc/vec4` function body into pure branchless SSA DAG nodes,
    /// unrolling statically-bounded interior `for` loops and rejecting unbounded loops,
    /// delayed NBAs, inferred latches, and unknown ops.
    fn exec_thread_body(
        &mut self,
        th: &ThreadDef,
        mode: ExecMode,
        init_locals: HashMap<String, WordVec>,
    ) -> Result<Option<WordVec>, String> {
        let max_loop_iters: usize = if matches!(mode, ExecMode::Ufunc(_)) { 32768 } else { 256 };
        let is_seq = matches!(mode, ExecMode::Seq(_));
        let is_ufunc = matches!(mode, ExecMode::Ufunc(_));
        let cur_th_idx = match mode {
            ExecMode::Seq(ti) | ExecMode::Comb(ti) => ti,
            ExecMode::Ufunc(_) => usize::MAX,
        };
        let wait_positions: Vec<usize> = th.stmts.iter().enumerate()
            .filter_map(|(i, s)| if s.op == "%wait" { Some(i) } else { None })
            .collect();
        let (wait_pos, body_start) = if is_ufunc {
            if !wait_positions.is_empty() {
                return Err(format!(
                    "Unsupported `%wait` inside pure function `{}` (scope `{}`)",
                    th.entry_label, th.scope
                ));
            }
            (usize::MAX, 0usize)
        } else {
            if wait_positions.is_empty() {
                return Ok(None);
            }
            if wait_positions.len() > 1 {
                return Err(format!(
                    "Unsupported multi-wait procedural thread `{}` (scope `{}`): {} `%wait` statements found (SVVP requires single-cycle `always` blocks)",
                    th.entry_label, th.scope, wait_positions.len()
                ));
            }
            (wait_positions[0], wait_positions[0] + 1)
        };
        let n = th.stmts.len();
        if body_start >= n {
            return Ok(None);
        }

        // Keyed by `(iter_epoch, pc, stack_depth)` so statically-bounded interior `for` loops
        // unroll cleanly while forward diamonds within each epoch still merge!
        let mut pending: BTreeMap<(usize, usize, usize), Vec<SymState>> = BTreeMap::new();
        let zero1 = self.dag.const_vec(0, 0, 1);
        let zero64 = self.dag.const_vec(0, 0, 64);
        let init_state = SymState {
            cond: self.dag.c1,
            stack: Vec::new(),
            flags: std::array::from_fn(|_| zero1.clone()),
            ix: std::array::from_fn(|_| zero64.clone()),
            locals: init_locals,
            local_arrays: HashMap::new(),
            dyn_arr_writes: Vec::new(),
            alloc_frames: Vec::new(),
            written_masks: HashMap::new(),
        };
        pending.insert((0, body_start, 0), vec![init_state]);

        let mut comb_writes: HashMap<String, Vec<(NodeId, Option<WordVec>, WordVec)>> = HashMap::new();
        let mut ret_writes: Vec<(NodeId, Option<WordVec>, WordVec)> = Vec::new();
        let mut exit_written: Option<HashMap<String, Vec<u64>>> = None;
        let cur_comb_th = match mode {
            ExecMode::Comb(ti) => Some(ti),
            _ => None,
        };

        let record_exit = |st: &SymState, exit_written: &mut Option<HashMap<String, Vec<u64>>>| {
            match exit_written {
                None => *exit_written = Some(st.written_masks.clone()),
                Some(map) => map.retain(|k, mm| {
                    if let Some(sm) = st.written_masks.get(k) {
                        for (a, &b) in mm.iter_mut().zip(sm.iter()) {
                            *a &= b;
                        }
                        mm.iter().any(|&w| w != 0)
                    } else {
                        false
                    }
                }),
            }
        };

        while let Some(((epoch, pc, _depth), states)) = pending.pop_first() {
            if pc >= n {
                for s in &states {
                    if self.dag.as_const(s.cond) != Some(0) {
                        record_exit(s, &mut exit_written);
                    }
                }
                continue;
            }
            let mut st = self.merge_states(states, cur_comb_th)?;
            if self.dag.as_const(st.cond) == Some(0) {
                continue;
            }
            let insn = &th.stmts[pc];
            let next_pc = pc + 1;
            let err_ctx = |msg: &str| {
                format!(
                    "Thread `{}` (scope `{}`, line {}, op `{}`): {msg}",
                    th.entry_label, th.scope, insn.line, insn.op
                )
            };

            let schedule_jump = |tgt: usize,
                                 jump_st: SymState,
                                 epoch: usize,
                                 pending: &mut BTreeMap<(usize, usize, usize), Vec<SymState>>,
                                 exit_written: &mut Option<HashMap<String, Vec<u64>>>|
             -> Result<(), String> {
                if (!is_ufunc && tgt <= wait_pos) || tgt >= n {
                    // Loop back to `%wait` header (or past end) terminates this cycle cleanly.
                    record_exit(&jump_st, exit_written);
                    Ok(())
                } else if tgt > pc {
                    pending.entry((epoch, tgt, jump_st.stack.len())).or_default().push(jump_st);
                    Ok(())
                } else {
                    let next_epoch = epoch + 1;
                    if next_epoch > max_loop_iters {
                        return Err(err_ctx(&format!(
                            "unbounded or non-static procedural loop exceeded {max_loop_iters} unroll iterations"
                        )));
                    }
                    pending.entry((next_epoch, tgt, jump_st.stack.len())).or_default().push(jump_st);
                    Ok(())
                }
            };

            match insn.op.as_str() {
                "%end" | "%wait" => {
                    record_exit(&st, &mut exit_written);
                    continue;
                }
                "%jmp" => {
                    let lbl = insn.args.first().ok_or_else(|| err_ctx("missing jump target"))?;
                    let &tgt = th.labels.get(lbl)
                        .ok_or_else(|| err_ctx(&format!("unresolved jump label `{lbl}`")))?;
                    schedule_jump(tgt, st, epoch, &mut pending, &mut exit_written)?;
                    continue;
                }
                "%jmp/0" | "%jmp/1" | "%jmp/0xz" => {
                    let lbl = insn.args.first().ok_or_else(|| err_ctx("missing jump target"))?;
                    let &tgt = th.labels.get(lbl)
                        .ok_or_else(|| err_ctx(&format!("unresolved jump label `{lbl}`")))?;
                    let fidx = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))? & 15;
                    let fv = st.flags[fidx].clone();
                    let fval = self.dag.emit(DagOp::Part(fv.val[0], 0, 1));
                    let take_cond = if !self.dag.four_state {
                        match insn.op.as_str() {
                            "%jmp/1" => fval,
                            _ => self.dag.emit(DagOp::RedNor(fval)),
                        }
                    } else {
                        let fxz = self.dag.emit(DagOp::Part(fv.xz[0], 0, 1));
                        let is_1 = self.dag.emit(DagOp::AndN(fval, fxz));
                        let f_or_x = self.dag.emit(DagOp::Or(fval, fxz));
                        let is_0 = self.dag.emit(DagOp::RedNor(f_or_x));
                        match insn.op.as_str() {
                            "%jmp/1" => is_1,
                            "%jmp/0" => is_0,
                            _ => self.dag.emit(DagOp::RedNor(is_1)), // jmp/0xz: not known 1
                        }
                    };
                    let taken_c = self.dag.emit(DagOp::And(st.cond, take_cond));
                    let not_take = self.dag.emit(DagOp::RedNor(take_cond));
                    let fall_c = self.dag.emit(DagOp::And(st.cond, not_take));

                    let taken_live = self.dag.as_const(taken_c) != Some(0);
                    let fall_live = self.dag.as_const(fall_c) != Some(0);
                    if taken_live && fall_live {
                        let mut ts = st.clone();
                        ts.cond = taken_c;
                        schedule_jump(tgt, ts, epoch, &mut pending, &mut exit_written)?;
                        st.cond = fall_c;
                        if next_pc < n {
                            pending.entry((epoch, next_pc, st.stack.len())).or_default().push(st);
                        } else {
                            record_exit(&st, &mut exit_written);
                        }
                    } else if taken_live {
                        st.cond = taken_c;
                        schedule_jump(tgt, st, epoch, &mut pending, &mut exit_written)?;
                    } else if fall_live {
                        st.cond = fall_c;
                        if next_pc < n {
                            pending.entry((epoch, next_pc, st.stack.len())).or_default().push(st);
                        } else {
                            record_exit(&st, &mut exit_written);
                        }
                    }
                    continue;
                }
                "%load/vec4" => {
                    let id = insn.args.first().ok_or_else(|| err_ctx("missing var id"))?;
                    let v = if let Some(lv) = st.locals.get(id) {
                        lv.clone()
                    } else {
                        self.resolve_label(id)?
                    };
                    st.stack.push(v);
                }
                "%load/vec4a" => {
                    let arr_id = insn.args.first().ok_or_else(|| err_ctx("missing array id"))?;
                    let ix_r = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid index register"))? & 7;
                    let addr_wv = st.ix[ix_r].clone();
                    if self.prog.net_arrays.contains_key(arr_id) {
                        let val = self.emit_array_read(arr_id, &addr_wv)?;
                        st.stack.push(val);
                    } else {
                        let arr_decl = self.prog.arrays.get(arr_id)
                            .ok_or_else(|| err_ctx(&format!("unknown array `{arr_id}`")))?.clone();
                        let const_idx = if addr_wv.val.len() == 1
                            && (!self.dag.four_state || self.dag.as_const(addr_wv.xz[0]) == Some(0))
                        {
                            self.dag.as_const(addr_wv.val[0]).map(|v| v as usize)
                        } else {
                            None
                        };
                        let mut val = if let Some(ci) = const_idx {
                            if let Some(ev) = st.local_arrays.get(&(arr_id.clone(), ci)).cloned() {
                                ev
                            } else {
                                self.read_array_backing(arr_id, &addr_wv)?
                            }
                        } else {
                            let mut acc = self.read_array_backing(arr_id, &addr_wv)?;
                            for idx in 0..arr_decl.count {
                                if let Some(ev) = st.local_arrays.get(&(arr_id.clone(), idx)).cloned() {
                                    let idx_wv = self.dag.const_vec(idx as u64, 0, addr_wv.width);
                                    let eq = self.dag.cmp_op("eq", &addr_wv, &idx_wv, addr_wv.width)?;
                                    acc = self.dag.mux_cond(eq.val[0], &ev, &acc);
                                }
                            }
                            acc
                        };
                        // Apply ordered dynamic-index blocking writes for exact same-thread forwarding.
                        for (waid, wc, wawv, wmask, wval) in st.dyn_arr_writes.clone() {
                            if waid == *arr_id {
                                let cw = addr_wv.width.max(wawv.width);
                                let eq = self.dag.cmp_op("eq", &addr_wv, &wawv, cw)?;
                                let hit = self.dag.emit(DagOp::And(wc, eq.val[0]));
                                val = self.apply_masked_update(hit, &wmask, &wval, &val);
                            }
                        }
                        st.stack.push(val);
                    }
                }
                "%pushi/vec4" => {
                    let a_bits = insn.args.first().and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid value immediate"))?;
                    let b_bits = insn.args.get(1).and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid xz immediate"))?;
                    let w = insn.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    st.stack.push(self.dag.const_vvp_imm(a_bits, b_bits, w));
                }
                "%dup/vec4" => {
                    let top = st.stack.last().cloned().ok_or_else(|| err_ctx("stack underflow"))?;
                    st.stack.push(top);
                }
                "%pop/vec4" => {
                    let cnt = insn.args.first().and_then(|s| s.parse::<usize>().ok()).unwrap_or(1);
                    for _ in 0..cnt {
                        st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    }
                }
                "%pad/u" => {
                    let w = insn.args.first().and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let top = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    st.stack.push(self.dag.resize_unsigned(&top, w));
                }
                "%pad/s" => {
                    let w = insn.args.first().and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let top = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    st.stack.push(self.dag.resize_signed(&top, w));
                }
                "%parti/u" | "%parti/s" => {
                    let w = insn.args.first().and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let base = insn.args.get(1).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid base"))?;
                    let top = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    st.stack.push(self.dag.part(&top, base, w));
                }
                "%part/u" | "%part/s" => {
                    let w = insn.args.first().and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let base = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let src = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let res = self.lower_part_dyn(&src, &base, w, insn.op == "%part/s")?;
                    st.stack.push(res);
                }
                "%replicate" => {
                    let cnt = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid replicate count"))?;
                    let v = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    if cnt == 0 {
                        return Err(err_ctx("zero replicate count"));
                    }
                    let parts: Vec<(&WordVec, u32)> = vec![(&v, v.width); cnt];
                    st.stack.push(self.dag.concat(&parts));
                }
                "%concat/vec4" => {
                    // Stack has [..., msb, lsb]; pop lsb then msb -> {msb, lsb}
                    let lsb = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let msb = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let cat = self.dag.concat(&[(&lsb, lsb.width), (&msb, msb.width)]);
                    st.stack.push(cat);
                }
                "%concati/vec4" | "%concat/vec4i" => {
                    let a_bits = insn.args.first().and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid value immediate"))?;
                    let b_bits = insn.args.get(1).and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid xz immediate"))?;
                    let w = insn.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let msb = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let lsb = self.dag.const_vvp_imm(a_bits, b_bits, w);
                    let cat = self.dag.concat(&[(&lsb, w), (&msb, msb.width)]);
                    st.stack.push(cat);
                }
                "%blend" => {
                    let f = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let t = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    st.stack.push(self.dag.blend_vec(&t, &f));
                }
                "%and" | "%or" | "%xor" | "%nand" | "%nor" | "%xnor" => {
                    let b = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let w = a.width.max(b.width);
                    let g = insn.op[1..].to_ascii_uppercase();
                    st.stack.push(self.dag.bitwise_op(&g, &a, &b, w)?);
                }
                "%inv" => {
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    st.stack.push(self.dag.unary_not(&a, a.width));
                }
                "%nor/r" | "%or/r" | "%and/r" | "%nand/r" | "%xor/r" | "%xnor/r" => {
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let rop = insn.op.trim_start_matches('%').trim_end_matches("/r");
                    st.stack.push(self.dag.reduce_op(rop, &a)?);
                }
                "%add" | "%sub" | "%mul" => {
                    let b = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let w = a.width.max(b.width);
                    let aop = match insn.op.as_str() {
                        "%add" => "sum",
                        "%sub" => "sub",
                        _ => "mult",
                    };
                    st.stack.push(self.dag.arith_op(aop, &a, &b, w)?);
                }
                "%addi" | "%subi" | "%muli" => {
                    let a_bits = insn.args.first().and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid value immediate"))?;
                    let b_bits = insn.args.get(1).and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid xz immediate"))?;
                    let w = insn.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let imm_v = self.dag.const_vvp_imm(a_bits, b_bits, w);
                    let rw = a.width.max(w);
                    let aop = match insn.op.as_str() {
                        "%addi" => "sum",
                        "%subi" => "sub",
                        _ => "mult",
                    };
                    st.stack.push(self.dag.arith_op(aop, &a, &imm_v, rw)?);
                }
                "%shiftl" | "%shiftr" | "%shiftr/s" | "%shiftrs" => {
                    // Icarus `.vvp`: argument is index register number `ix[r]`!
                    let ix_r = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid index register"))? & 7;
                    let b = st.ix[ix_r].clone();
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let sop = match insn.op.as_str() {
                        "%shiftl" => "l",
                        "%shiftr" => "r",
                        _ => "rs",
                    };
                    st.stack.push(self.dag.shift_op(sop, &a, &b, a.width)?);
                }
                "%cmp/z" | "%cmp/x" => {
                    // Exact IEEE-1364 / Icarus `vthread.cc`:
                    // - `%cmp/z` (`casez`): ONLY `Z` (`val=1, xz=1`) on either side is wildcard;
                    //   on all non-wildcard bits BOTH `val` and `xz` rails must match identically!
                    // - `%cmp/x` (`casex`): BOTH `X` and `Z` (`xz=1`) on either side are wildcard;
                    //   on all non-wildcard bits `val` must match identically!
                    let b = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let w = a.width.max(b.width);
                    let a_r = self.dag.resize_unsigned(&a, w);
                    let b_r = self.dag.resize_unsigned(&b, w);
                    let nl = num_limbs(w);
                    let is_casez = insn.op == "%cmp/z";
                    let mut eq_acc = self.dag.c1;
                    for l in 0..nl {
                        let lw = limb_width(w, l);
                        let fm = self.dag.const_u64(mask_u64(lw));
                        let a_xz = a_r.xz.get(l).copied().unwrap_or(self.dag.c0);
                        let b_xz = b_r.xz.get(l).copied().unwrap_or(self.dag.c0);
                        let wild = if is_casez {
                            let a_z = self.dag.emit(DagOp::And(a_r.val[l], a_xz));
                            let b_z = self.dag.emit(DagOp::And(b_r.val[l], b_xz));
                            self.dag.emit(DagOp::Or(a_z, b_z))
                        } else {
                            self.dag.emit(DagOp::Or(a_xz, b_xz))
                        };
                        let care = self.dag.emit(DagOp::AndN(fm, wild));
                        let diff_v = self.dag.emit(DagOp::Xor(a_r.val[l], b_r.val[l]));
                        let diff = if is_casez {
                            let diff_x = self.dag.emit(DagOp::Xor(a_xz, b_xz));
                            self.dag.emit(DagOp::Or(diff_v, diff_x))
                        } else {
                            diff_v
                        };
                        let masked_diff = self.dag.emit(DagOp::And(diff, care));
                        let limb_eq = self.dag.emit(DagOp::RedNor(masked_diff));
                        eq_acc = self.dag.emit(DagOp::And(eq_acc, limb_eq));
                    }
                    st.flags[4] = WordVec {
                        width: 1,
                        val: vec![eq_acc],
                        xz: if self.dag.four_state { vec![self.dag.c0] } else { Vec::new() },
                    };
                }
                "%cmp/u" | "%cmp/s" | "%cmp/e" | "%cmp/ne" | "%cmp/we" | "%cmp/wne" => {
                    let b = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let w = a.width.max(b.width);
                    let is_wild = matches!(insn.op.as_str(), "%cmp/we" | "%cmp/wne");
                    let is_neg = matches!(insn.op.as_str(), "%cmp/ne" | "%cmp/wne");
                    let eq = self.dag.cmp_op(if is_wild { "weq" } else { "eq" }, &a, &b, w)?;
                    let ne = self.dag.cmp_op(if is_wild { "wne" } else { "ne" }, &a, &b, w)?;
                    let lt = if insn.op == "%cmp/s" {
                        self.dag.cmp_op("lt.s", &a, &b, w)?
                    } else {
                        self.dag.cmp_op("lt", &a, &b, w)?
                    };
                    let eeq = self.dag.cmp_op("eeq", &a, &b, w)?;
                    let nee = self.dag.cmp_op("ene", &a, &b, w)?;
                    st.flags[4] = if is_neg { ne.clone() } else { eq };
                    st.flags[5] = lt;
                    st.flags[6] = if is_neg { nee } else { eeq };
                    st.flags[7] = ne;
                }
                "%cmpi/u" | "%cmpi/s" | "%cmpi/e" | "%cmpi/ne" => {
                    let a_bits = insn.args.first().and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid value immediate"))?;
                    let b_bits = insn.args.get(1).and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid xz immediate"))?;
                    let w = insn.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let b = self.dag.const_vvp_imm(a_bits, b_bits, w);
                    let cw = a.width.max(w);
                    let eq = self.dag.cmp_op("eq", &a, &b, cw)?;
                    let lt = if insn.op == "%cmpi/s" {
                        self.dag.cmp_op("lt.s", &a, &b, cw)?
                    } else {
                        self.dag.cmp_op("lt", &a, &b, cw)?
                    };
                    let ne = self.dag.cmp_op("ne", &a, &b, cw)?;
                    let eeq = self.dag.cmp_op("eeq", &a, &b, cw)?;
                    let nee = self.dag.cmp_op("ene", &a, &b, cw)?;
                    let is_neg = insn.op == "%cmpi/ne";
                    st.flags[4] = if is_neg { ne.clone() } else { eq };
                    st.flags[5] = lt;
                    st.flags[6] = if is_neg { nee } else { eeq };
                    st.flags[7] = ne;
                }
                "%flag_set/vec4" => {
                    let f = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))? & 15;
                    let a = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    st.flags[f] = self.dag.part(&a, 0, 1);
                }
                "%flag_set/imm" => {
                    let f = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))? & 15;
                    let imm = insn.args.get(1).and_then(|s| s.parse::<u64>().ok())
                        .ok_or_else(|| err_ctx("invalid flag immediate"))?;
                    // VVP vvp_bit4_t: 0=0, 1=1, 2=X(0,1), 3=Z(1,1)
                    let (fv, fx) = match imm & 3 {
                        0 => (0u64, 0u64),
                        1 => (1u64, 0u64),
                        2 => (0u64, 1u64),
                        _ => (1u64, 1u64),
                    };
                    st.flags[f] = self.dag.const_vec(fv, fx, 1);
                }
                "%flag_get/vec4" => {
                    let f = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))? & 15;
                    st.stack.push(st.flags[f].clone());
                }
                "%flag_mov" => {
                    let dst = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid dst flag"))? & 15;
                    let src = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid src flag"))? & 15;
                    st.flags[dst] = st.flags[src].clone();
                }
                "%flag_or" => {
                    let dst = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid dst flag"))? & 15;
                    let src = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid src flag"))? & 15;
                    st.flags[dst] = self.dag.bitwise_op("OR", &st.flags[dst], &st.flags[src], 1)?;
                }
                "%flag_and" => {
                    let dst = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid dst flag"))? & 15;
                    let src = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid src flag"))? & 15;
                    st.flags[dst] = self.dag.bitwise_op("AND", &st.flags[dst], &st.flags[src], 1)?;
                }
                "%flag_inv" => {
                    let dst = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid flag index"))? & 15;
                    st.flags[dst] = self.dag.unary_not(&st.flags[dst], 1);
                }
                "%ix/load" => {
                    let r = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid ix register"))? & 7;
                    let lo = insn.args.get(1).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                    let hi = insn.args.get(2).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                    st.ix[r] = self.dag.const_vec(lo | (hi << 32), 0, 64);
                }
                "%ix/vec4" | "%ix/vec4/s" => {
                    let r = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid ix register"))? & 7;
                    let v = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    st.ix[r] = if insn.op == "%ix/vec4/s" {
                        self.dag.resize_signed(&v, 64)
                    } else {
                        self.dag.resize_unsigned(&v, 64)
                    };
                }
                "%ix/getv" | "%ix/getv/s" => {
                    let r = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid ix register"))? & 7;
                    let id = insn.args.get(1).ok_or_else(|| err_ctx("missing var id"))?;
                    let v = if let Some(lv) = st.locals.get(id) {
                        lv.clone()
                    } else {
                        self.resolve_label(id)?
                    };
                    st.ix[r] = if insn.op == "%ix/getv/s" {
                        self.dag.resize_signed(&v, 64)
                    } else {
                        self.dag.resize_unsigned(&v, 64)
                    };
                }
                "%ix/add" | "%ix/sub" | "%ix/mul" => {
                    let r = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid ix register"))? & 7;
                    let lo = insn.args.get(1).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                    let hi = insn.args.get(2).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                    let imm = self.dag.const_vec(lo | (hi << 32), 0, 64);
                    let aop = match insn.op.as_str() {
                        "%ix/add" => "sum",
                        "%ix/sub" => "sub",
                        _ => "mult",
                    };
                    st.ix[r] = self.dag.arith_op(aop, &st.ix[r], &imm, 64)?;
                }
                "%store/vec4" => {
                    // Icarus 12.0: `%store/vec4 <var>, <base_ix>, <width>;`
                    // `base_ix == 0` => literal offset 0; `base_ix > 0` => bit offset in `st.ix[base_ix]`.
                    let id = insn.args.first().ok_or_else(|| err_ctx("missing var id"))?.clone();
                    let base_ix = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid base index register"))?;
                    let w = insn.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid width"))?;
                    let val = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let var_decl = self.prog.vars.get(&id)
                        .ok_or_else(|| err_ctx(&format!("unknown target variable `{id}`")))?;
                    let var_w = var_decl.width();
                    let off_wv = if base_ix == 0 { None } else { Some(st.ix[base_ix & 7].clone()) };
                    let (mask_opt, upd_val) = self.slice_update_mask_and_val(var_w, off_wv.as_ref(), &val, w)?;
                    let new_v = if mask_opt.is_none() {
                        upd_val.clone()
                    } else {
                        let base_v = if let Some(lv) = st.locals.get(&id) {
                            lv.clone()
                        } else if (!is_seq && !is_ufunc && self.comb_var_threads.get(&id) == Some(&cur_th_idx)) || is_ufunc {
                            self.dag.const_vec(0, 0, var_w)
                        } else {
                            self.resolve_label(&id)?
                        };
                        self.apply_masked_update(self.dag.c1, &mask_opt, &upd_val, &base_v)
                    };
                    st.locals.insert(id.clone(), new_v.clone());
                    let nl = num_limbs(var_w);
                    if mask_opt.is_none() {
                        let full: Vec<u64> = (0..nl).map(|l| mask_u64(limb_width(var_w, l))).collect();
                        st.written_masks.insert(id.clone(), full);
                    } else if let Some(ref mv) = mask_opt {
                        let entry = st.written_masks.entry(id.clone()).or_insert_with(|| vec![0u64; nl]);
                        for l in 0..nl {
                            let xz_zero = !self.dag.four_state
                                || mv.xz.get(l).and_then(|&n| self.dag.as_const(n)) == Some(0);
                            if xz_zero {
                                if let Some(cm) = mv.val.get(l).and_then(|&n| self.dag.as_const(n)) {
                                    entry[l] |= cm & mask_u64(limb_width(var_w, l));
                                }
                            }
                        }
                    }
                    let is_func_var = self.prog.scopes.get(&var_decl.scope).map(|s| is_function_scope(&s.kind)).unwrap_or(false);
                    if is_ufunc || is_func_var {
                        // Function-local variable or call parameter assignment does not mutate module state.
                    } else if !is_seq {
                        comb_writes.entry(id).or_default().push((st.cond, mask_opt, upd_val));
                    } else {
                        if self.comb_var_threads.contains_key(&id) {
                            return Err(err_ctx(&format!(
                                "variable `{}` (`{id}`) written by both combinational and sequential threads",
                                var_decl.name
                            )));
                        }
                        if let Some(&prev_th) = self.seq_var_writer_thread.get(&id) {
                            if prev_th != cur_th_idx {
                                return Err(err_ctx(&format!(
                                    "ambiguous cross-thread sequential multi-driver write to `{}` (`{id}`)",
                                    var_decl.name
                                )));
                            }
                        } else {
                            self.seq_var_writer_thread.insert(id.clone(), cur_th_idx);
                        }
                        self.seq_var_writes.entry(id).or_default().push((st.cond, mask_opt, upd_val));
                    }
                }
                "%store/vec4a" => {
                    // Icarus 12.0: `%store/vec4a <arr_id>, <idx_ix>, <part_off_ix>;`
                    let arr_id = insn.args.first().ok_or_else(|| err_ctx("missing array id"))?.clone();
                    let ix_r = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid index register"))? & 7;
                    let part_off_ix = insn.args.get(2).and_then(|s| s.parse::<usize>().ok()).unwrap_or(0) & 7;
                    let val = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let arr_decl = self.prog.arrays.get(&arr_id)
                        .ok_or_else(|| err_ctx(&format!("unknown array `{arr_id}`")))?.clone();
                    let is_func_arr = self.prog.scopes.get(&arr_decl.scope)
                        .map(|s| is_function_scope(&s.kind))
                        .unwrap_or(false);
                    let ew = arr_decl.elem_width;
                    let addr_wv = st.ix[ix_r].clone();
                    let off_wv = if part_off_ix == 0 { None } else { Some(st.ix[part_off_ix].clone()) };
                    let (mask_opt, upd_val) = self.slice_update_mask_and_val(ew, off_wv.as_ref(), &val, val.width)?;
                    // Compute exact IEEE-1364 bounds & non-X address guard!
                    let eff_cond = if let Some(&aidx) = self.array_map.get(&arr_id) {
                        let layout = self.arrays[aidx].clone();
                        let (_a_masked, in_range) = self.array_addr_bounds(&addr_wv, &layout);
                        let addr_bad = self.dag.any_xz(&addr_wv);
                        let addr_ok = self.dag.emit(DagOp::RedNor(addr_bad));
                        let cond_ok = self.dag.emit(DagOp::And(st.cond, addr_ok));
                        self.dag.emit(DagOp::And(cond_ok, in_range))
                    } else {
                        let cnt_wv = self.dag.const_vec(arr_decl.count as u64, 0, addr_wv.width.max(32));
                        let in_range = self.dag.cmp_op("lt", &addr_wv, &cnt_wv, addr_wv.width.max(32))?.val[0];
                        let addr_bad = self.dag.any_xz(&addr_wv);
                        let addr_ok = self.dag.emit(DagOp::RedNor(addr_bad));
                        let cond_ok = self.dag.emit(DagOp::And(st.cond, addr_ok));
                        self.dag.emit(DagOp::And(cond_ok, in_range))
                    };
                    let const_idx = if addr_wv.val.len() == 1
                        && (!self.dag.four_state || self.dag.as_const(addr_wv.xz[0]) == Some(0))
                    {
                        self.dag.as_const(addr_wv.val[0]).map(|v| v as usize)
                    } else {
                        None
                    };
                    // Always record same-thread blocking forwarding overlay!
                    if let Some(ci) = const_idx {
                        if ci < arr_decl.count && st.dyn_arr_writes.iter().all(|(a, _, _, _, _)| a != &arr_id) {
                            let base = match st.local_arrays.get(&(arr_id.clone(), ci)).cloned() {
                                Some(v) => v,
                                None => self.read_array_backing(&arr_id, &addr_wv)?,
                            };
                            let nv = self.apply_masked_update(eff_cond, &mask_opt, &upd_val, &base);
                            st.local_arrays.insert((arr_id.clone(), ci), nv);
                        } else if ci < arr_decl.count {
                            st.dyn_arr_writes.push((arr_id.clone(), eff_cond, addr_wv.clone(), mask_opt.clone(), upd_val.clone()));
                        }
                    } else if arr_decl.count <= 64 && st.dyn_arr_writes.iter().all(|(a, _, _, _, _)| a != &arr_id) {
                        for idx in 0..arr_decl.count {
                            let idx_wv = self.dag.const_vec(idx as u64, 0, addr_wv.width);
                            let eq = self.dag.cmp_op("eq", &addr_wv, &idx_wv, addr_wv.width)?;
                            let hit = self.dag.emit(DagOp::And(eff_cond, eq.val[0]));
                            if self.dag.as_const(hit) != Some(0) {
                                let base = match st.local_arrays.get(&(arr_id.clone(), idx)).cloned() {
                                    Some(v) => v,
                                    None => self.read_array_backing(&arr_id, &idx_wv)?,
                                };
                                let nv = self.apply_masked_update(hit, &mask_opt, &upd_val, &base);
                                st.local_arrays.insert((arr_id.clone(), idx), nv);
                            }
                        }
                    } else {
                        st.dyn_arr_writes.push((arr_id.clone(), eff_cond, addr_wv.clone(), mask_opt.clone(), upd_val.clone()));
                    }
                    // For module arrays in sequential threads, emit the persistent state write
                    // (blocking writes apply before NBA writes at end-of-cycle!).
                    if is_seq && !is_ufunc && !is_func_arr {
                        self.pending_blocking_arr_writes.push((arr_id, eff_cond, addr_wv, mask_opt, upd_val));
                    }
                }
                "%alloc" => {
                    let scope_id = insn.args.first().ok_or_else(|| err_ctx("missing scope id"))?.clone();
                    let mut saved_vars = Vec::new();
                    for (vid, vdecl) in &self.prog.vars {
                        if vdecl.scope == scope_id {
                            saved_vars.push((vid.clone(), st.locals.remove(vid)));
                        }
                    }
                    let mut saved_arrs = Vec::new();
                    let arr_keys: Vec<(String, usize)> = st.local_arrays.keys()
                        .filter(|(aid, _)| self.prog.arrays.get(aid).map(|a| a.scope == scope_id).unwrap_or(false))
                        .cloned()
                        .collect();
                    for ak in arr_keys {
                        saved_arrs.push((ak.clone(), st.local_arrays.remove(&ak)));
                    }
                    st.alloc_frames.push((scope_id, saved_vars, saved_arrs));
                }
                "%free" => {
                    let scope_id = insn.args.first().ok_or_else(|| err_ctx("missing scope id"))?;
                    let Some((fscope, saved_vars, saved_arrs)) = st.alloc_frames.pop() else {
                        return Err(err_ctx(&format!("unmatched `%free {scope_id}`")));
                    };
                    if fscope != *scope_id {
                        return Err(err_ctx(&format!("mismatched `%free {scope_id}` (expected `{fscope}`)")));
                    }
                    for (vid, prev) in saved_vars {
                        if let Some(v) = prev {
                            st.locals.insert(vid, v);
                        } else {
                            st.locals.remove(&vid);
                        }
                    }
                    for (ak, prev) in saved_arrs {
                        if let Some(v) = prev {
                            st.local_arrays.insert(ak, v);
                        } else {
                            st.local_arrays.remove(&ak);
                        }
                    }
                }
                "%callf/vec4" => {
                    // Icarus 12.0: `%callf/vec4 <entry_label>, <func_scope>;`
                    let entry = insn.args.first().ok_or_else(|| err_ctx("missing function entry"))?;
                    let func_scope = insn.args.get(1).map(|s| s.as_str()).unwrap_or("");
                    let func = self.prog.funcs.get(entry).cloned()
                        .ok_or_else(|| err_ctx(&format!("unresolved function `{entry}`")))?;
                    let ret_w = self.prog.scopes.get(func_scope)
                        .and_then(|sc| function_scope_ret_width(&sc.kind))
                        .or_else(|| {
                            func.stmts.iter().find_map(|s| {
                                if s.op == "%ret/vec4" {
                                    s.args.get(2).and_then(|w| w.parse::<u32>().ok())
                                } else {
                                    None
                                }
                            })
                        })
                        .ok_or_else(|| err_ctx(&format!("cannot determine declared return width for function `{entry}` (scope `{func_scope}`)")))?;
                    let mut func_locals = HashMap::new();
                    for (vid, wv) in &st.locals {
                        if self.prog.vars.get(vid).map(|v| v.scope.as_str()) == Some(func_scope) {
                            func_locals.insert(vid.clone(), wv.clone());
                        }
                    }
                    let rv = self.exec_thread_body(&func, ExecMode::Ufunc(ret_w), func_locals)?
                        .ok_or_else(|| err_ctx(&format!("function `{entry}` returned no value")))?;
                    st.stack.push(rv);
                }
                "%ret/vec4" => {
                    let ExecMode::Ufunc(ret_w) = mode else {
                        return Err(err_ctx("`%ret/vec4` encountered outside function body"));
                    };
                    let level = insn.args.first().and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid `%ret/vec4` lexical level"))?;
                    if level != 0 {
                        return Err(err_ctx(&format!("unsupported non-zero `%ret/vec4` level {level}")));
                    }
                    let base_ix = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid `%ret/vec4` base index register"))?;
                    let w = insn.args.get(2).and_then(|s| s.parse::<u32>().ok())
                        .ok_or_else(|| err_ctx("invalid `%ret/vec4` width"))?;
                    let val = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let off_wv = if base_ix == 0 { None } else { Some(st.ix[base_ix & 7].clone()) };
                    let (mask_opt, upd_val) = self.slice_update_mask_and_val(ret_w, off_wv.as_ref(), &val, w)?;
                    ret_writes.push((st.cond, mask_opt, upd_val));
                }
                "%assign/vec4" | "%assign/vec4/d" | "%assign/vec4/off/d" => {
                    if !is_seq {
                        return Err(err_ctx("non-blocking assignment (`<=`) inside combinational/function thread is not supported"));
                    }
                    let id = insn.args.first().ok_or_else(|| err_ctx("missing var id"))?.clone();
                    let var_decl = self.prog.vars.get(&id)
                        .ok_or_else(|| err_ctx(&format!("unknown target variable `{id}`")))?;
                    let var_w = var_decl.width();
                    if self.comb_var_threads.contains_key(&id) {
                        return Err(err_ctx(&format!(
                            "variable `{}` (`{id}`) written by both combinational and sequential threads",
                            var_decl.name
                        )));
                    }
                    if let Some(&prev_th) = self.seq_var_writer_thread.get(&id) {
                        if prev_th != cur_th_idx {
                            return Err(err_ctx(&format!(
                                "ambiguous cross-thread sequential multi-driver write to `{}` (`{id}`)",
                                var_decl.name
                            )));
                        }
                    } else {
                        self.seq_var_writer_thread.insert(id.clone(), cur_th_idx);
                    }
                    let val = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let (mask_opt, upd_val) = match insn.op.as_str() {
                        "%assign/vec4" => {
                            let delay = insn.args.get(1).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
                            if delay != 0 {
                                return Err(err_ctx(&format!(
                                    "delayed non-blocking assignment (`<= #{delay}`) to `{}` is not supported",
                                    var_decl.name
                                )));
                            }
                            (None, self.dag.resize_unsigned(&val, var_w))
                        }
                        "%assign/vec4/d" => {
                            let d_ix = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                                .ok_or_else(|| err_ctx("invalid delay index register"))? & 7;
                            let d_is_zero = self.dag.as_const(st.ix[d_ix].val[0]) == Some(0)
                                && (!self.dag.four_state || self.dag.as_const(st.ix[d_ix].xz[0]) == Some(0));
                            if !d_is_zero {
                                return Err(err_ctx(&format!(
                                    "non-zero or dynamic delayed NBA to `{}` is not supported",
                                    var_decl.name
                                )));
                            }
                            (None, self.dag.resize_unsigned(&val, var_w))
                        }
                        "%assign/vec4/off/d" => {
                            let off_ix = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                                .ok_or_else(|| err_ctx("invalid offset index register"))?;
                            let d_ix = insn.args.get(2).and_then(|s| s.parse::<usize>().ok())
                                .ok_or_else(|| err_ctx("invalid delay index register"))? & 7;
                            let d_is_zero = self.dag.as_const(st.ix[d_ix].val[0]) == Some(0)
                                && (!self.dag.four_state || self.dag.as_const(st.ix[d_ix].xz[0]) == Some(0));
                            if !d_is_zero {
                                return Err(err_ctx(&format!(
                                    "non-zero or dynamic delayed partial NBA to `{}` is not supported",
                                    var_decl.name
                                )));
                            }
                            let off_wv = if off_ix == 0 { None } else { Some(st.ix[off_ix & 7].clone()) };
                            self.slice_update_mask_and_val(var_w, off_wv.as_ref(), &val, val.width)?
                        }
                        _ => unreachable!(),
                    };
                    self.seq_var_writes.entry(id).or_default().push((st.cond, mask_opt, upd_val));
                }
                "%assign/vec4/a/d" => {
                    if !is_seq {
                        return Err(err_ctx("array non-blocking assignment inside combinational `always @*` thread is not supported"));
                    }
                    // Icarus: `%assign/vec4/a/d <arr_id>, <part_off_ix>, <delay_ix>;`
                    // Address is in ix[3] (set by `%ix/vec4 3;`), data is on top of stack!
                    let arr_id = insn.args.first().ok_or_else(|| err_ctx("missing array id"))?;
                    let part_off_ix = insn.args.get(1).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid part_off index register"))?;
                    let delay_ix = insn.args.get(2).and_then(|s| s.parse::<usize>().ok())
                        .ok_or_else(|| err_ctx("invalid delay index register"))? & 7;
                    let d_is_zero = self.dag.as_const(st.ix[delay_ix].val[0]) == Some(0)
                        && (!self.dag.four_state || self.dag.as_const(st.ix[delay_ix].xz[0]) == Some(0));
                    if !d_is_zero {
                        return Err(err_ctx("delayed array non-blocking assignment is not supported"));
                    }
                    let val = st.stack.pop().ok_or_else(|| err_ctx("stack underflow"))?;
                    let &idx = self.array_map.get(arr_id)
                        .ok_or_else(|| err_ctx(&format!("unknown array `{arr_id}`")))?;
                    let layout = self.arrays[idx].clone();
                    let off_wv = if part_off_ix == 0 { None } else { Some(st.ix[part_off_ix & 7].clone()) };
                    let (mask_opt, upd_val) = self.slice_update_mask_and_val(layout.elem_width, off_wv.as_ref(), &val, val.width)?;
                    let (_a_masked, in_range) = self.array_addr_bounds(&st.ix[3], &layout);
                    let addr_bad = self.dag.any_xz(&st.ix[3]);
                    let addr_ok = self.dag.emit(DagOp::RedNor(addr_bad));
                    let cond_ok = self.dag.emit(DagOp::And(st.cond, addr_ok));
                    let eff_cond = self.dag.emit(DagOp::And(cond_ok, in_range));
                    self.pending_arr_writes.push((arr_id.clone(), eff_cond, st.ix[3].clone(), mask_opt, upd_val));
                }
                "%vpi_call/w" | "%vpi_call" => {
                    if is_ufunc {
                        return Err(err_ctx("VPI system task call inside pure function is not supported"));
                    }
                    if insn.args.iter().any(|a| a.contains("$fatal")) {
                        let code = (self.traps.len() as u32) + 1;
                        self.traps.push((st.cond, code));
                        // Pop vec4 arguments indicated by trailing `{vec4_pops real_pops str_pops}`!
                        if let Some(last) = insn.args.last() {
                            if let Some(brace_idx) = last.rfind('{') {
                                let inside = last[brace_idx + 1..].trim_end_matches('}').trim();
                                if let Some(n_pop) = inside.split_whitespace().next().and_then(|s| s.parse::<usize>().ok()) {
                                    for _ in 0..n_pop {
                                        let _ = st.stack.pop();
                                    }
                                }
                            }
                        }
                    } else {
                        let task = insn.args.first().map(|s| s.as_str()).unwrap_or("<unknown>");
                        return Err(err_ctx(&format!(
                            "unsupported VPI system task call `{task}` (only `$fatal` is supported in RTL)"
                        )));
                    }
                }
                other => {
                    return Err(err_ctx(&format!("unsupported procedural VVP instruction `{other}`")));
                }
            }

            if next_pc < n {
                pending.entry((epoch, next_pc, st.stack.len())).or_default().push(st);
            } else {
                record_exit(&st, &mut exit_written);
            }
        }

        if let ExecMode::Ufunc(ret_w) = mode {
            if ret_writes.is_empty() {
                return Err(format!(
                    "Function `{}` (scope `{}`) did not assign a return value",
                    th.entry_label, th.scope
                ));
            }
            let mut acc = if self.dag.four_state {
                self.dag.all_x(ret_w)
            } else {
                self.dag.const_vec(0, 0, ret_w)
            };
            for (c, mask_opt, v) in ret_writes {
                acc = self.apply_masked_update(c, &mask_opt, &v, &acc);
            }
            return Ok(Some(self.dag.resize_unsigned(&acc, ret_w)));
        }
        if !is_seq {
            let guaranteed = exit_written.unwrap_or_default();
            let mut comb_writes: Vec<_> = comb_writes.into_iter().collect();
            comb_writes.sort_unstable_by_key(|(id, _)| self.decl_order[id.as_str()]);
            for (var_id, writes) in comb_writes {
                let var_name = self.prog.vars.get(&var_id).map(|v| v.name.as_str()).unwrap_or(&var_id);
                let var_w = self.prog.vars.get(&var_id).map(|v| v.width()).unwrap_or(1);
                let nl = num_limbs(var_w);
                let fully_covered = guaranteed.get(&var_id).map(|m| {
                    m.len() >= nl && (0..nl).all(|l| (m[l] & mask_u64(limb_width(var_w, l))) == mask_u64(limb_width(var_w, l)))
                }).unwrap_or(false);
                if !fully_covered {
                    return Err(format!(
                        "Inferred latch / incomplete combinational assignment to `{var_name}` (`{var_id}`) in `always @*` thread `{}` (scope `{}`)",
                        th.entry_label, th.scope
                    ));
                }
                let mut acc = self.dag.const_vec(0, 0, var_w);
                for (c, mask_opt, v) in writes {
                    acc = self.apply_masked_update(c, &mask_opt, &v, &acc);
                }
                self.comb_var_vals.insert(var_id, acc);
            }
        }
        Ok(None)
    }
}

/// Dead-code elimination + topological renumbering of the lowered DAG.
fn compact_dag(design: &mut LoweredDesign) {
    let n = design.nodes.len();
    let mut live = vec![false; n];
    let mut stack = Vec::new();
    let mark = |id: NodeId, live: &mut [bool], stack: &mut Vec<NodeId>| {
        if !live[id] {
            live[id] = true;
            stack.push(id);
        }
    };

    for r in &design.regs {
        mark(r.next, &mut live, &mut stack);
    }
    for aw in &design.arr_writes {
        mark(aw.cond, &mut live, &mut stack);
        mark(aw.addr, &mut live, &mut stack);
        mark(aw.data, &mut live, &mut stack);
    }
    for inp in &design.inputs {
        for &id in &inp.val_nodes { mark(id, &mut live, &mut stack); }
        for &id in &inp.xz_nodes { mark(id, &mut live, &mut stack); }
    }
    for out in &design.outputs {
        for &id in &out.val_nodes { mark(id, &mut live, &mut stack); }
        for &id in &out.xz_nodes { mark(id, &mut live, &mut stack); }
    }
    for &(cond, _) in &design.traps {
        mark(cond, &mut live, &mut stack);
    }

    while let Some(u) = stack.pop() {
        match design.nodes[u] {
            DagOp::Const(_) | DagOp::RegRead(_) | DagOp::IoIn(_) => {}
            DagOp::Mov(a) | DagOp::Not(a, _) | DagOp::Part(a, _, _) | DagOp::Sext(a, _, _)
            | DagOp::ShlImm(a, _) | DagOp::LsrImm(a, _) | DagOp::AsrImm(a, _)
            | DagOp::RedOr(a) | DagOp::RedNor(a) | DagOp::RedXor(a) | DagOp::ArrLd { addr: a, .. } => {
                mark(a, &mut live, &mut stack);
            }
            DagOp::And(a, b) | DagOp::Or(a, b) | DagOp::Xor(a, b) | DagOp::AndN(a, b)
            | DagOp::Concat(a, b, _) | DagOp::Shl(a, b) | DagOp::Lsr(a, b) | DagOp::Asr(a, b)
            | DagOp::Add(a, b, _) | DagOp::Sub(a, b, _) | DagOp::Mul(a, b)
            | DagOp::Eq(a, b) | DagOp::Ne(a, b) | DagOp::Ltu(a, b) | DagOp::Lts(a, b)
            | DagOp::Leu(a, b) | DagOp::Les(a, b) => {
                mark(a, &mut live, &mut stack);
                mark(b, &mut live, &mut stack);
            }
            DagOp::Mux(c, a, b) | DagOp::BitMux(c, a, b) => {
                mark(c, &mut live, &mut stack);
                mark(a, &mut live, &mut stack);
                mark(b, &mut live, &mut stack);
            }
        }
    }

    let mut remap = vec![usize::MAX; n];
    let mut new_nodes = Vec::new();
    for i in 0..n {
        if !live[i] { continue; }
        let remapped = match design.nodes[i] {
            DagOp::Const(v) => DagOp::Const(v),
            DagOp::RegRead(r) => DagOp::RegRead(r),
            DagOp::IoIn(k) => DagOp::IoIn(k),
            DagOp::Mov(a) => DagOp::Mov(remap[a]),
            DagOp::And(a, b) => DagOp::And(remap[a], remap[b]),
            DagOp::Or(a, b) => DagOp::Or(remap[a], remap[b]),
            DagOp::Xor(a, b) => DagOp::Xor(remap[a], remap[b]),
            DagOp::Not(a, w) => DagOp::Not(remap[a], w),
            DagOp::AndN(a, b) => DagOp::AndN(remap[a], remap[b]),
            DagOp::Part(a, o, w) => DagOp::Part(remap[a], o, w),
            DagOp::Sext(a, sw, dw) => DagOp::Sext(remap[a], sw, dw),
            DagOp::Concat(a, b, lw) => DagOp::Concat(remap[a], remap[b], lw),
            DagOp::Shl(a, b) => DagOp::Shl(remap[a], remap[b]),
            DagOp::ShlImm(a, s) => DagOp::ShlImm(remap[a], s),
            DagOp::Lsr(a, b) => DagOp::Lsr(remap[a], remap[b]),
            DagOp::LsrImm(a, s) => DagOp::LsrImm(remap[a], s),
            DagOp::Asr(a, b) => DagOp::Asr(remap[a], remap[b]),
            DagOp::AsrImm(a, s) => DagOp::AsrImm(remap[a], s),
            DagOp::RedOr(a) => DagOp::RedOr(remap[a]),
            DagOp::RedNor(a) => DagOp::RedNor(remap[a]),
            DagOp::RedXor(a) => DagOp::RedXor(remap[a]),
            DagOp::Add(a, b, w) => DagOp::Add(remap[a], remap[b], w),
            DagOp::Sub(a, b, w) => DagOp::Sub(remap[a], remap[b], w),
            DagOp::Mul(a, b) => DagOp::Mul(remap[a], remap[b]),
            DagOp::Eq(a, b) => DagOp::Eq(remap[a], remap[b]),
            DagOp::Ne(a, b) => DagOp::Ne(remap[a], remap[b]),
            DagOp::Ltu(a, b) => DagOp::Ltu(remap[a], remap[b]),
            DagOp::Lts(a, b) => DagOp::Lts(remap[a], remap[b]),
            DagOp::Leu(a, b) => DagOp::Leu(remap[a], remap[b]),
            DagOp::Les(a, b) => DagOp::Les(remap[a], remap[b]),
            DagOp::Mux(c, a, b) => DagOp::Mux(remap[c], remap[a], remap[b]),
            DagOp::BitMux(c, a, b) => DagOp::BitMux(remap[c], remap[a], remap[b]),
            DagOp::ArrLd { base, mask, addr } => DagOp::ArrLd { base, mask, addr: remap[addr] },
        };
        remap[i] = new_nodes.len();
        new_nodes.push(remapped);
    }

    design.nodes = new_nodes;
    for r in &mut design.regs { r.next = remap[r.next]; }
    for aw in &mut design.arr_writes {
        aw.cond = remap[aw.cond];
        aw.addr = remap[aw.addr];
        aw.data = remap[aw.data];
    }
    for inp in &mut design.inputs {
        for id in &mut inp.val_nodes { *id = remap[*id]; }
        for id in &mut inp.xz_nodes { *id = remap[*id]; }
    }
    for out in &mut design.outputs {
        for id in &mut out.val_nodes { *id = remap[*id]; }
        for id in &mut out.xz_nodes { *id = remap[*id]; }
    }
    for (cond, _) in &mut design.traps { *cond = remap[*cond]; }
}

pub fn lower_vvp(
    prog: &VvpProgram,
    top_override: Option<&str>,
    clk_override: Option<&str>,
    four_state: bool,
) -> Result<LoweredDesign, String> {
    // 1. Identify top module scope.
    let top_scope = prog
        .scope_order
        .iter()
        .find(|sid| {
            let sc = &prog.scopes[*sid];
            if let Some(req) = top_override {
                sc.kind == "module" && (sc.inst_name == req || sc.type_name == req)
            } else {
                sc.kind == "module" && sc.parent.is_none()
            }
        })
        .cloned()
        .ok_or_else(|| "No top-level module scope found in .vvp".to_string())?;
    let top_module = prog.scopes[&top_scope].type_name.clone();

    // 2. Identify single clock signal and aliases.
    let (clk_name, clk_ids) = collect_clock_aliases(prog, &top_scope, clk_override)?;

    // 3. Evaluate `initial` threads at compile time.
    let mut init_vars: HashMap<String, Bits4> = HashMap::new();
    let mut init_arrays: HashMap<String, Vec<Bits4>> = HashMap::new();
    for aid in &prog.array_order {
        let a = &prog.arrays[aid];
        let def = if four_state {
            Bits4::all_x(a.elem_width)
        } else {
            Bits4::from_u64(0, a.elem_width)
        };
        init_arrays.insert(aid.clone(), vec![def; a.count]);
    }
    eval_init_threads(prog, &mut init_vars, &mut init_arrays, four_state)?;

    // 4. Layout shadow arrays into linear address space (val banks + optional xz banks in 4-state mode).
    let mut arrays = Vec::new();
    let mut array_map = HashMap::new();
    let mut shmem_cursor = 0u32;
    for aid in &prog.array_order {
        let a = &prog.arrays[aid];
        if prog.scopes.get(&a.scope).map(|s| is_function_scope(&s.kind)).unwrap_or(false) {
            continue;
        }
        let pow2 = a.count.next_power_of_two().max(1);
        let nl = num_limbs(a.elem_width);
        let total_banks = if four_state { nl * 2 } else { nl };
        let init_elems = &init_arrays[aid];
        let mut init_words = vec![0u64; pow2 * total_banks];
        for (eidx, b) in init_elems.iter().enumerate() {
            for l in 0..nl {
                let lw = limb_width(a.elem_width, l);
                let m = mask_u64(lw);
                init_words[l * pow2 + eidx] = b.val_limb(l) & m;
                if four_state {
                    init_words[(nl + l) * pow2 + eidx] = b.xz_limb(l) & m;
                }
            }
        }
        let idx = arrays.len();
        array_map.insert(aid.clone(), idx);
        arrays.push(ArrayLayout {
            array_id: aid.clone(),
            name: a.name.clone(),
            count: a.count,
            elem_width: a.elem_width,
            limbs_per_elem: nl,
            base_addr: shmem_cursor,
            addr_mask: (pow2 - 1) as u32,
            init_words,
        });
        shmem_cursor += (pow2 * total_banks) as u32;
    }

    // 5. Classify threads strictly: combinational (`always @*`) vs sequential (`always @(posedge clk)`).
    let mut comb_var_threads: HashMap<String, usize> = HashMap::new();
    let mut comb_thread_indices: Vec<usize> = Vec::new();
    let mut seq_thread_indices: Vec<usize> = Vec::new();
    for (ti, th) in prog.threads.iter().enumerate() {
        let wait_stmts: Vec<&ThreadStmt> = th.stmts.iter().filter(|s| s.op == "%wait").collect();
        if wait_stmts.is_empty() {
            continue;
        }
        if wait_stmts.len() > 1 {
            return Err(format!(
                "Unsupported multi-wait thread `{}` (scope `{}`): {} `%wait` statements",
                th.entry_label, th.scope, wait_stmts.len()
            ));
        }
        let ev_id = wait_stmts[0].args.first().map(|s| s.as_str()).unwrap_or("");
        match classify_thread_event(prog, ev_id, &clk_ids, &clk_name, false)? {
            ThreadKind::SeqPosedgeClk => {
                seq_thread_indices.push(ti);
            }
            ThreadKind::Comb => {
                comb_thread_indices.push(ti);
                for s in &th.stmts {
                    if s.op == "%store/vec4" {
                        if let Some(vid) = s.args.first() {
                            let is_fvar = prog.vars.get(vid)
                                .and_then(|v| prog.scopes.get(&v.scope))
                                .map(|sc| is_function_scope(&sc.kind))
                                .unwrap_or(false);
                            if is_fvar {
                                continue;
                            }
                            if let Some(&prev_ti) = comb_var_threads.get(vid) {
                                if prev_ti != ti {
                                    let vname = prog.vars.get(vid).map(|v| v.name.as_str()).unwrap_or(vid);
                                    return Err(format!(
                                        "Multiple `always @*` threads (`{}` and `{}`) write combinational variable `{vname}` (`{vid}`)",
                                        prog.threads[prev_ti].entry_label, th.entry_label
                                    ));
                                }
                            } else {
                                comb_var_threads.insert(vid.clone(), ti);
                            }
                        }
                    }
                }
            }
        }
    }

    // 6. Create DagBuilder + primary input bindings + sequential register slots.
    let mut dag = DagBuilder::new(four_state);
    let mut input_label_map = HashMap::new();
    let mut input_vecs = Vec::new();
    let mut inputs = Vec::new();
    let mut io_in_cursor = 0usize;

    let mut top_ports: Vec<PortInfo> = prog
        .ports
        .iter()
        .filter(|p| p.scope == top_scope)
        .cloned()
        .collect();
    top_ports.sort_by_key(|p| p.index);

    for p in &top_ports {
        if p.dir == PortDir::Inout {
            return Err(format!(
                "Unsupported top-level `inout` port `{}` in module `{top_module}`",
                p.name
            ));
        }
        if p.dir != PortDir::Input { continue; }
        if clk_name.as_deref() == Some(p.name.as_str()) { continue; }
        let nl = num_limbs(p.width);
        let mut val_nodes = Vec::with_capacity(nl);
        let mut xz_nodes = Vec::with_capacity(if four_state { nl } else { 0 });
        for _ in 0..nl {
            val_nodes.push(dag.emit(DagOp::IoIn(io_in_cursor)));
            io_in_cursor += 1;
            if four_state {
                xz_nodes.push(dag.emit(DagOp::IoIn(io_in_cursor)));
                io_in_cursor += 1;
            }
        }
        let binding_idx = input_vecs.len();
        input_vecs.push(WordVec {
            width: p.width,
            val: val_nodes.clone(),
            xz: xz_nodes.clone(),
        });
        inputs.push(PortBinding {
            name: p.name.clone(),
            width: p.width,
            val_nodes,
            xz_nodes,
        });

        // Map top-scope net and its HiZ driver label `o0x...` to this primary input!
        for net in prog.nets.values() {
            if net.scope == top_scope && net.name == p.name {
                input_label_map.insert(net.id.clone(), binding_idx);
                if let Ref::Label(ref dl) = net.driver {
                    input_label_map.insert(dl.clone(), binding_idx);
                }
            }
        }
    }

    // Create register read slots for all non-combinational `.var`s!
    let mut regs = Vec::new();
    let mut var_cur = HashMap::new();
    let mut var_reg_slots: HashMap<String, Vec<(usize, Option<usize>)>> = HashMap::new();

    for vid in &prog.var_order {
        if comb_var_threads.contains_key(vid) {
            continue;
        }
        let v = &prog.vars[vid];
        // Skip simulation-only index vars like `power_up_index` if never written sequentially
        let init = init_vars.get(vid).cloned().unwrap_or_else(|| {
            if four_state {
                Bits4::all_x(v.width())
            } else {
                Bits4::from_u64(0, v.width())
            }
        });
        let nl = num_limbs(v.width());
        let mut val_ids = Vec::with_capacity(nl);
        let mut xz_ids = Vec::with_capacity(if four_state { nl } else { 0 });
        let mut slot_pairs = Vec::with_capacity(nl);
        for l in 0..nl {
            let lw = limb_width(v.width(), l);
            let m = mask_u64(lw);
            let init_v = init.val_limb(l) & m;
            let r_idx = regs.len();
            let rd = dag.emit(DagOp::RegRead(r_idx));
            regs.push(RegSlot {
                name: v.name.clone(),
                var_id: vid.clone(),
                limb: l,
                is_xz: false,
                init: init_v,
                next: rd, // default: hold current value
            });
            val_ids.push(rd);

            let xz_r_idx = if four_state {
                let init_x = init.xz_limb(l) & m;
                let x_idx = regs.len();
                let x_rd = dag.emit(DagOp::RegRead(x_idx));
                regs.push(RegSlot {
                    name: format!("{}_xz", v.name),
                    var_id: vid.clone(),
                    limb: l,
                    is_xz: true,
                    init: init_x,
                    next: x_rd,
                });
                xz_ids.push(x_rd);
                Some(x_idx)
            } else {
                None
            };
            slot_pairs.push((r_idx, xz_r_idx));
        }
        var_cur.insert(vid.clone(), WordVec { width: v.width(), val: val_ids, xz: xz_ids });
        var_reg_slots.insert(vid.clone(), slot_pairs);
    }

    let mut ctx = LowerCtx {
        prog,
        decl_order: prog.var_order.iter().chain(&prog.array_order)
            .enumerate().map(|(i, id)| (id.as_str(), i)).collect(),
        dag,
        clk_ids,
        input_label_map,
        input_vecs,
        var_cur,
        comb_var_threads,
        comb_threads_done: HashSet::new(),
        visiting_comb_threads: HashSet::new(),
        comb_var_vals: HashMap::new(),
        array_map,
        arrays,
        shmem_cursor,
        const_rom_cache: HashMap::new(),
        memo: HashMap::new(),
        visiting: HashSet::new(),
        seq_var_writes: HashMap::new(),
        seq_var_writer_thread: HashMap::new(),
        seq_arr_writes: Vec::new(),
        pending_blocking_arr_writes: Vec::new(),
        pending_arr_writes: Vec::new(),
        traps: Vec::new(),
    };

    // 7. Lower all sequential threads and ensure all combinational threads are validated/lowered!
    for ti in seq_thread_indices {
        ctx.lower_thread(ti, true)?;
    }
    for ti in comb_thread_indices {
        if !ctx.comb_threads_done.contains(&ti) {
            ctx.visiting_comb_threads.insert(ti);
            let res = ctx.lower_thread(ti, false);
            ctx.visiting_comb_threads.remove(&ti);
            res?;
            ctx.comb_threads_done.insert(ti);
        }
    }

    // 8. Wire next-state expressions for every sequential register.
    for vid in &prog.var_order {
        let Some(writes) = ctx.seq_var_writes.remove(vid) else { continue };
        if let Some(slot_pairs) = var_reg_slots.get(vid) {
            let mut next_wv = ctx.var_cur[vid].clone();
            for (c, mask_opt, v) in writes {
                next_wv = ctx.apply_masked_update(c, &mask_opt, &v, &next_wv);
            }
            for (l, &(r_idx, xz_opt)) in slot_pairs.iter().enumerate() {
                regs[r_idx].next = next_wv.val[l];
                if let Some(x_idx) = xz_opt {
                    regs[x_idx].next = next_wv.xz[l];
                }
            }
        }
    }

    // 8b. Lower pending sequential array writes: blocking writes FIRST, then NBA writes (IEEE-1364!).
    let mut pending_aw = std::mem::take(&mut ctx.pending_blocking_arr_writes);
    pending_aw.extend(std::mem::take(&mut ctx.pending_arr_writes));
    let mut aw_by_arr: HashMap<String, Vec<(NodeId, WordVec, Option<WordVec>, WordVec)>> = HashMap::new();
    let mut aw_arr_order: Vec<String> = Vec::new();
    for (aid, cond, addr_wv, mask_opt, val_wv) in pending_aw {
        if !aw_by_arr.contains_key(&aid) {
            aw_arr_order.push(aid.clone());
        }
        aw_by_arr.entry(aid).or_default().push((cond, addr_wv, mask_opt, val_wv));
    }
    for aid in aw_arr_order {
        let writes = aw_by_arr.remove(&aid).unwrap();
        let idx = ctx.array_map[&aid];
        let layout = ctx.arrays[idx].clone();
        let nl = layout.limbs_per_elem;
        let pow2 = layout.count.next_power_of_two() as u32;
        let has_partial = writes.iter().any(|(_, _, m, _)| m.is_some());
        let emit_full = |ctx: &mut LowerCtx<'_>, eff_cond: NodeId, a_masked: NodeId, wv: &WordVec| {
            for l in 0..nl {
                let slot_base = layout.base_addr + (l as u32) * pow2;
                ctx.seq_arr_writes.push(ArrWrite {
                    base: slot_base,
                    mask: layout.addr_mask,
                    cond: eff_cond,
                    addr: a_masked,
                    data: wv.val[l],
                });
                if ctx.dag.four_state {
                    let xz_base = layout.base_addr + ((nl + l) as u32) * pow2;
                    ctx.seq_arr_writes.push(ArrWrite {
                        base: xz_base,
                        mask: layout.addr_mask,
                        cond: eff_cond,
                        addr: a_masked,
                        data: wv.xz[l],
                    });
                }
            }
        };
        if !has_partial {
            for (eff_cond, addr_wv, _, val_wv) in writes {
                let (a_masked, in_range) = ctx.array_addr_bounds(&addr_wv, &layout);
                let addr_bad = ctx.dag.any_xz(&addr_wv);
                let addr_ok = ctx.dag.emit(DagOp::RedNor(addr_bad));
                let c1 = ctx.dag.emit(DagOp::And(eff_cond, addr_ok));
                let guarded_cond = ctx.dag.emit(DagOp::And(c1, in_range));
                emit_full(&mut ctx, guarded_cond, a_masked, &val_wv);
            }
            continue;
        }
        // Check if every write targets a compile-time constant word index (e.g. per-lane gen_row RAM!).
        let const_addrs: Option<Vec<u64>> = writes
            .iter()
            .map(|(_, addr_wv, _, _)| {
                let hi_z = addr_wv.val.iter().skip(1).all(|&h| ctx.dag.as_const(h) == Some(0));
                if hi_z { ctx.dag.as_const(addr_wv.val[0]) } else { None }
            })
            .collect();
        if let Some(caddrs) = const_addrs {
            let mut by_row: BTreeMap<u64, Vec<(NodeId, Option<WordVec>, WordVec)>> = BTreeMap::new();
            for ((eff_cond, _, mask_opt, val_wv), row) in writes.into_iter().zip(caddrs.into_iter()) {
                if (row as usize) < layout.count {
                    by_row.entry(row).or_default().push((eff_cond, mask_opt, val_wv));
                }
            }
            for (row, rwrites) in by_row {
                let row_wv = ctx.dag.const_vec(row, 0, 64);
                let mut cur = ctx.emit_array_read(&aid, &row_wv)?;
                let mut any_cond = ctx.dag.c0;
                for (c, mask_opt, v) in rwrites {
                    any_cond = ctx.dag.emit(DagOp::Or(any_cond, c));
                    cur = ctx.apply_masked_update(c, &mask_opt, &v, &cur);
                }
                let a_masked = ctx.dag.const_u64(row & (layout.addr_mask as u64));
                emit_full(&mut ctx, any_cond, a_masked, &cur);
            }
        } else {
            if writes.len() > 32 {
                return Err(format!(
                    "Unsupported dynamic-address partial-element array write fan-in ({} writes > 32) on `{}`",
                    writes.len(), layout.name
                ));
            }
            let mut prev: Vec<(NodeId, NodeId, Option<WordVec>, WordVec)> = Vec::new();
            for (eff_cond, addr_wv, mask_opt, val_wv) in writes {
                let (a_masked, _) = ctx.array_addr_bounds(&addr_wv, &layout);
                let new_wv = if mask_opt.is_none() {
                    val_wv.clone()
                } else {
                    let mut cur = ctx.emit_array_read(&aid, &addr_wv)?;
                    for (pc, pa, pm, pv) in &prev {
                        let same_a = ctx.dag.emit(DagOp::Eq(*pa, a_masked));
                        let fwd_c = ctx.dag.emit(DagOp::And(*pc, same_a));
                        cur = ctx.apply_masked_update(fwd_c, pm, pv, &cur);
                    }
                    ctx.apply_masked_update(eff_cond, &mask_opt, &val_wv, &cur)
                };
                emit_full(&mut ctx, eff_cond, a_masked, &new_wv);
                prev.push((eff_cond, a_masked, mask_opt, val_wv));
            }
        }
    }

    // 9. Resolve all primary output ports!
    let mut outputs = Vec::new();
    for p in &top_ports {
        if p.dir != PortDir::Output { continue; }
        // Find matching net or var in top_scope
        let resolved = if let Some(net) = prog.nets.values().find(|n| n.scope == top_scope && n.name == p.name) {
            let lid = net.id.clone();
            ctx.resolve_label(&lid)?
        } else if let Some(var) = prog.vars.values().find(|v| v.scope == top_scope && v.name == p.name) {
            let vid = var.id.clone();
            ctx.resolve_label(&vid)?
        } else {
            return Err(format!(
                "Unresolved top-level output port `{}` in module `{top_module}`",
                p.name
            ));
        };
        let resized = ctx.dag.resize_unsigned(&resolved, p.width);
        outputs.push(PortBinding {
            name: p.name.clone(),
            width: p.width,
            val_nodes: resized.val,
            xz_nodes: resized.xz,
        });
    }

    // Remove unused registers (e.g., power_up_index that never gets read or written sequentially)
    let mut used_regs = vec![false; regs.len()];
    let mut design = LoweredDesign {
        top_module,
        clk_name,
        four_state,
        nodes: ctx.dag.nodes,
        regs,
        arrays: ctx.arrays,
        arr_writes: ctx.seq_arr_writes,
        inputs,
        outputs,
        traps: ctx.traps,
    };

    // Prune registers whose `next == RegRead(self)` and are never read by any live node!
    compact_dag(&mut design);
    for op in &design.nodes {
        if let DagOp::RegRead(r) = *op {
            used_regs[r] = true;
        }
    }
    let mut reg_remap = vec![usize::MAX; design.regs.len()];
    let mut kept_regs = Vec::new();
    for (i, r) in design.regs.into_iter().enumerate() {
        let is_self_hold = matches!(design.nodes.get(r.next), Some(DagOp::RegRead(x)) if *x == i);
        if used_regs[i] || !is_self_hold {
            reg_remap[i] = kept_regs.len();
            kept_regs.push(r);
        }
    }
    for op in &mut design.nodes {
        if let DagOp::RegRead(r) = op {
            *r = reg_remap[*r];
        }
    }
    design.regs = kept_regs;
    compact_dag(&mut design);

    Ok(design)
}
