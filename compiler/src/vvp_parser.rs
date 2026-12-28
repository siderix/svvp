//! Real Icarus Verilog 12.0 (`.vvp`) parser.
#![allow(dead_code)]
//!
//! Ingests `.vvp` assembly/bytecode emitted by `iverilog -g2012 -t vvp` and
//! extracts scopes, top-level ports, nets, vars, arrays, structural combinational
//! functors/arithmetic/cmp/shift/part/concat/reduce/array-port nodes, events,
//! and behavioral `.thread` bytecode blocks.

use std::collections::HashMap;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Bits4 {
    pub width: u32,
    /// Arbitrary-width 64-bit limbs (IEEE 1364 / Icarus vvp encoding:
    /// 0 => (0,0), 1 => (1,0), x => (0,1), z => (1,1)).
    pub val: Vec<u64>,
    pub xz: Vec<u64>,
}

#[inline]
fn b4_limb_mask(width: u32, l: usize) -> u64 {
    let rem = width.saturating_sub((l as u32) * 64);
    if rem >= 64 {
        u64::MAX
    } else if rem == 0 {
        0
    } else {
        (1u64 << rem) - 1
    }
}

#[inline]
fn b4_num_limbs(width: u32) -> usize {
    if width == 0 { 0 } else { (width as usize).div_ceil(64) }
}

impl Bits4 {
    pub fn from_u64(val: u64, width: u32) -> Self {
        Self::from_val_xz(val, 0, width)
    }

    pub fn from_val_xz(val: u64, xz: u64, width: u32) -> Self {
        let nl = b4_num_limbs(width);
        let mut v = vec![0u64; nl];
        let mut x = vec![0u64; nl];
        if nl > 0 {
            let m = b4_limb_mask(width, 0);
            v[0] = val & m;
            x[0] = xz & m;
        }
        Self { width, val: v, xz: x }
    }

    /// Decodes an Icarus Verilog 12 VVP immediate pair `(a_bits, b_bits)` into SVVP's
    /// internal `(val, xz)` encoding (`0=(0,0), 1=(1,0), X=(0,1), Z=(1,1)`).
    /// In Icarus VVP (`vvp_net.h`), `X` is `(a=1, b=1)` and `Z` is `(a=0, b=1)`, so `val = a ^ b, xz = b`.
    #[inline]
    pub fn from_vvp_imm(a_bits: u64, b_bits: u64, width: u32) -> Self {
        Self::from_val_xz(a_bits ^ b_bits, b_bits, width)
    }

    pub fn all_x(width: u32) -> Self {
        let nl = b4_num_limbs(width);
        let val = vec![0u64; nl];
        let xz = (0..nl).map(|l| b4_limb_mask(width, l)).collect();
        Self { width, val, xz }
    }

    pub fn all_z(width: u32) -> Self {
        let nl = b4_num_limbs(width);
        let limbs: Vec<u64> = (0..nl).map(|l| b4_limb_mask(width, l)).collect();
        Self { width, val: limbs.clone(), xz: limbs }
    }

    #[inline]
    pub fn val_limb(&self, l: usize) -> u64 {
        self.val.get(l).copied().unwrap_or(0)
    }

    #[inline]
    pub fn xz_limb(&self, l: usize) -> u64 {
        self.xz.get(l).copied().unwrap_or(0)
    }

    pub fn concat_msb_lsb(msb: &Bits4, lsb: &Bits4) -> Self {
        let total = msb.width.saturating_add(lsb.width);
        let nl = b4_num_limbs(total);
        let mut val = vec![0u64; nl];
        let mut xz = vec![0u64; nl];
        let lsb_nl = b4_num_limbs(lsb.width);
        for l in 0..lsb_nl {
            let m = b4_limb_mask(lsb.width, l);
            val[l] = lsb.val_limb(l) & m;
            xz[l] = lsb.xz_limb(l) & m;
        }
        let off = lsb.width as usize;
        let word_off = off / 64;
        let bit_off = off % 64;
        let msb_nl = b4_num_limbs(msb.width);
        for l in 0..msb_nl {
            let m = b4_limb_mask(msb.width, l);
            let mv = msb.val_limb(l) & m;
            let mx = msb.xz_limb(l) & m;
            let dst = word_off + l;
            if bit_off == 0 {
                if dst < nl {
                    val[dst] |= mv;
                    xz[dst] |= mx;
                }
            } else {
                if dst < nl {
                    val[dst] |= mv << bit_off;
                    xz[dst] |= mx << bit_off;
                }
                if dst + 1 < nl {
                    val[dst + 1] |= mv >> (64 - bit_off);
                    xz[dst + 1] |= mx >> (64 - bit_off);
                }
            }
        }
        Self { width: total, val, xz }
    }

    pub fn from_c4_str(s: &str) -> Self {
        // Icarus C4<...> is MSB-first.
        let w = s.len() as u32;
        let nl = b4_num_limbs(w);
        let mut val = vec![0u64; nl];
        let mut xz = vec![0u64; nl];
        for (idx_from_msb, ch) in s.chars().enumerate() {
            let bit = (w as usize) - 1 - idx_from_msb;
            let (vb, xb) = match ch {
                '0' => (0u64, 0u64),
                '1' => (1u64, 0u64),
                'x' | 'X' => (0u64, 1u64),
                'z' | 'Z' => (1u64, 1u64),
                _ => (0u64, 1u64),
            };
            val[bit / 64] |= vb << (bit % 64);
            xz[bit / 64] |= xb << (bit % 64);
        }
        Self { width: w, val, xz }
    }

    pub fn is_all_z(&self) -> bool {
        if self.width == 0 {
            return false;
        }
        let nl = b4_num_limbs(self.width);
        for l in 0..nl {
            let m = b4_limb_mask(self.width, l);
            if (self.val_limb(l) & m) != m || (self.xz_limb(l) & m) != m {
                return false;
            }
        }
        true
    }
}

#[derive(Clone, Debug)]
pub enum Ref {
    Label(String),
    Const(Bits4),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortDir {
    Input,
    Output,
    Inout,
}

#[derive(Clone, Debug)]
pub struct PortInfo {
    pub index: usize,
    pub dir: PortDir,
    pub width: u32,
    pub name: String,
    pub scope: String,
}

#[derive(Clone, Debug)]
pub struct Scope {
    pub id: String,
    pub kind: String,
    pub inst_name: String,
    pub type_name: String,
    pub parent: Option<String>,
}

#[derive(Clone, Debug)]
pub struct NetDecl {
    pub id: String,
    pub scope: String,
    pub name: String,
    pub msb: i32,
    pub lsb: i32,
    pub signed: bool,
    pub driver: Ref,
    pub zero_drivers: bool,
}

impl NetDecl {
    pub fn width(&self) -> u32 {
        (self.msb - self.lsb).unsigned_abs() + 1
    }
}

#[derive(Clone, Debug)]
pub struct VarDecl {
    pub id: String,
    pub scope: String,
    pub name: String,
    pub msb: i32,
    pub lsb: i32,
    pub signed: bool,
}

impl VarDecl {
    pub fn width(&self) -> u32 {
        (self.msb - self.lsb).unsigned_abs() + 1
    }
}

#[derive(Clone, Debug)]
pub struct ArrayDecl {
    pub id: String,
    pub scope: String,
    pub name: String,
    pub count: usize,
    pub elem_width: u32,
}

#[derive(Clone, Debug)]
pub struct NetArrayDecl {
    pub id: String,
    pub scope: String,
    pub name: String,
    pub count: usize,
    pub elem_width: u32,
    pub elems: Vec<Option<Ref>>,
}

#[derive(Clone, Debug)]
pub enum NodeKind {
    Functor { op: String, width: u32, inputs: Vec<Ref> },
    Concat { widths: Vec<u32>, inputs: Vec<Ref> },
    Part { src: Ref, base: u32, width: u32 },
    PartPv { src: Ref, base: u32, width: u32, total: u32 },
    PartDyn { src: Ref, base: Ref, width: u32, signed_base: bool },
    Arith { op: String, width: u32, a: Ref, b: Ref },
    Cmp { op: String, width: u32, a: Ref, b: Ref },
    Shift { op: String, width: u32, a: Ref, b: Ref },
    ExtendS { width: u32, src: Ref },
    Reduce { op: String, src: Ref },
    ArrayPort { array_id: String, addr: Ref },
    Resolv { kind: String, inputs: Vec<Ref> },
    Dff { posedge: bool, data: Ref, clk: Ref, ce: Ref, clr: Ref },
    Ufunc { entry: String, width: u32, args: Vec<Ref>, params: Vec<String> },
}

#[derive(Clone, Debug)]
pub enum EventKind {
    Edge { kind: String, signals: Vec<String> },
    Or { events: Vec<String> },
}

#[derive(Clone, Debug)]
pub struct ThreadStmt {
    pub line: usize,
    pub op: String,
    pub args: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct ThreadDef {
    pub entry_label: String,
    pub is_init: bool,
    pub scope: String,
    pub stmts: Vec<ThreadStmt>,
    pub labels: HashMap<String, usize>,
}

#[derive(Default, Debug)]
pub struct VvpProgram {
    pub scopes: HashMap<String, Scope>,
    pub scope_order: Vec<String>,
    pub ports: Vec<PortInfo>,
    pub nets: HashMap<String, NetDecl>,
    pub net_order: Vec<String>,
    pub vars: HashMap<String, VarDecl>,
    pub var_order: Vec<String>,
    pub arrays: HashMap<String, ArrayDecl>,
    pub array_order: Vec<String>,
    /// Combinational wire arrays (`wire [W-1:0] slot [0:N-1];`) whose elements are `.net`s.
    pub net_arrays: HashMap<String, NetArrayDecl>,
    pub nodes: HashMap<String, NodeKind>,
    pub events: HashMap<String, EventKind>,
    pub threads: Vec<ThreadDef>,
    /// Function bytecode bodies (`TD_...`) referenced by `.ufunc/vec4` nodes.
    pub funcs: HashMap<String, ThreadDef>,
    /// Maps a label (e.g. `o0x...` or `L_0x...`) to the net IDs driven by it.
    pub driver_to_nets: HashMap<String, Vec<String>>,
}

fn parse_ref(tok: &str) -> Ref {
    let t = tok.trim();
    if let Some(rest) = t.strip_prefix("C4<") {
        let bits = rest.strip_suffix('>').unwrap_or(rest);
        Ref::Const(Bits4::from_c4_str(bits))
    } else if let Some(rest) = t.strip_prefix("C8<") {
        // Strength literal: strip strength prefixes if ever encountered
        let bits = rest.strip_suffix('>').unwrap_or(rest);
        let cleaned: String = bits
            .chars()
            .filter(|c| matches!(c, '0' | '1' | 'x' | 'X' | 'z' | 'Z'))
            .collect();
        Ref::Const(Bits4::from_c4_str(&cleaned))
    } else {
        Ref::Label(t.to_string())
    }
}

fn strip_comment(line: &str) -> &str {
    // Comments in .vvp start with `;` (end of directive) or `#` at line start.
    // Inside quoted strings, ignore `;`.
    let bytes = line.as_bytes();
    let mut in_str = false;
    let mut esc = false;
    for (i, &b) in bytes.iter().enumerate() {
        if esc {
            esc = false;
            continue;
        }
        if b == b'\\' && in_str {
            esc = true;
            continue;
        }
        if b == b'"' {
            in_str = !in_str;
            continue;
        }
        if !in_str && b == b';' {
            return &line[..i];
        }
    }
    line
}

fn split_csv(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut in_str = false;
    let mut depth_bracket = 0i32;
    let mut depth_angle = 0i32;
    for ch in s.chars() {
        match ch {
            '"' => {
                in_str = !in_str;
                cur.push(ch);
            }
            '[' if !in_str => {
                depth_bracket += 1;
                cur.push(ch);
            }
            ']' if !in_str => {
                depth_bracket -= 1;
                cur.push(ch);
            }
            '<' if !in_str => {
                depth_angle += 1;
                cur.push(ch);
            }
            '>' if !in_str => {
                depth_angle -= 1;
                cur.push(ch);
            }
            ',' if !in_str && depth_bracket == 0 && depth_angle == 0 => {
                out.push(cur.trim().to_string());
                cur.clear();
            }
            _ => cur.push(ch),
        }
    }
    if !cur.trim().is_empty() {
        out.push(cur.trim().to_string());
    }
    out
}

fn unquote(s: &str) -> String {
    let t = s.trim();
    let t = t.strip_prefix('*').unwrap_or(t).trim();
    t.trim_matches('"').to_string()
}

pub fn parse_vvp(text: &str) -> Result<VvpProgram, String> {
    let mut prog = VvpProgram::default();
    let mut cur_scope = String::new();

    // Thread code collection: we accumulate statements/labels until `.thread` or `:file_names`.
    let mut code_stmts: Vec<ThreadStmt> = Vec::new();
    let mut code_labels: HashMap<String, usize> = HashMap::new();
    let mut label_scopes: HashMap<String, String> = HashMap::new();
    let mut pending_threads: Vec<(String, bool, String)> = Vec::new();

    let mut in_file_names = false;
    for (line_idx, raw_line) in text.lines().enumerate() {
        let line_no = line_idx + 1;
        let trimmed = raw_line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        if trimmed.starts_with(':') {
            let hdr = trimmed.split_whitespace().next().unwrap_or("");
            match hdr {
                ":ivl_version"
                | ":ivl_delay_selection"
                | ":vpi_time_precision"
                | ":vpi_module"
                | ":file_names" => {
                    in_file_names = hdr == ":file_names";
                    continue;
                }
                other => {
                    return Err(format!(
                        "Unsupported VVP header directive `{other}` at line {line_no}: `{trimmed}`"
                    ));
                }
            }
        }
        if in_file_names && trimmed.starts_with('"') {
            continue;
        }
        in_file_names = false;
        let zero_drivers = raw_line.contains("0 drivers");
        let stmt = strip_comment(trimmed).trim();
        if stmt.is_empty() {
            continue;
        }

        // Thread bytecode instruction `%...`
        if stmt.starts_with('%') {
            let mut parts = stmt.splitn(2, char::is_whitespace);
            let op = parts.next().unwrap().to_string();
            let args = match parts.next() {
                Some(rest) if !rest.trim().is_empty() => split_csv(rest),
                _ => Vec::new(),
            };
            code_stmts.push(ThreadStmt { line: line_no, op, args });
            continue;
        }

        // Unlabeled directives: `.timescale`, `.port_info`, `.scope S_xxx`, `.thread T_x`
        if stmt.starts_with('.') {
            let mut parts = stmt.splitn(2, char::is_whitespace);
            let dir = parts.next().unwrap();
            let rest = parts.next().unwrap_or("").trim();
            match dir {
                ".scope" => {
                    // Scope switch before thread code: `.scope S_0x...`
                    cur_scope = rest.to_string();
                }
                ".port_info" => {
                    // `.port_info 0 /INPUT 1 "clk"`
                    let toks: Vec<&str> = rest.split_whitespace().collect();
                    if toks.len() < 4 {
                        return Err(format!("Malformed `.port_info` at line {line_no} in scope `{cur_scope}`: `{stmt}`"));
                    }
                    let index = toks[0].parse::<usize>().map_err(|_| format!("Invalid port index at line {line_no}: `{}`", toks[0]))?;
                    let dir = match toks[1] {
                        "/INPUT" => PortDir::Input,
                        "/OUTPUT" => PortDir::Output,
                        "/INOUT" => PortDir::Inout,
                        other => return Err(format!("Unsupported `.port_info` direction `{other}` at line {line_no}")),
                    };
                    let width = toks[2].parse::<u32>().map_err(|_| format!("Invalid port width at line {line_no}: `{}`", toks[2]))?;
                    let name = unquote(toks[3]);
                    prog.ports.push(PortInfo {
                        index,
                        dir,
                        width,
                        name,
                        scope: cur_scope.clone(),
                    });
                }
                ".thread" => {
                    let fields = split_csv(rest);
                    if fields.is_empty() {
                        return Err(format!("Malformed `.thread` directive at line {line_no} in scope `{cur_scope}`"));
                    }
                    let entry = fields[0].clone();
                    let is_init = fields.get(1).map(|s| s == "$init").unwrap_or(false);
                    pending_threads.push((entry, is_init, cur_scope.clone()));
                }
                ".timescale" | ".vpi_module" => {}
                other => {
                    return Err(format!(
                        "Unsupported VVP unlabeled directive `{other}` at line {line_no} (scope `{cur_scope}`): `{stmt}`"
                    ));
                }
            }
            continue;
        }

        // Labeled statement: `<label> <directive> ...` or thread code label `T_0 ;`
        let mut parts = stmt.splitn(2, char::is_whitespace);
        let label = parts.next().unwrap().to_string();
        let rest = parts.next().unwrap_or("").trim();

        if rest.is_empty() {
            // Thread jump/entry label (e.g. `T_0 ;` or `T_2.1 ;`)
            code_labels.insert(label.clone(), code_stmts.len());
            label_scopes.insert(label, cur_scope.clone());
            continue;
        }

        if !rest.starts_with('.') {
            return Err(format!(
                "Unsupported VVP statement on label `{label}` at line {line_no} (scope `{cur_scope}`): `{stmt}`"
            ));
        }
        let mut dparts = rest.splitn(2, char::is_whitespace);
        let dir = dparts.next().unwrap();
        let dargs = dparts.next().unwrap_or("").trim();

        match dir {
            ".scope" => {
                // `S_0x... .scope module, "inst" "type" 3 1995 [, ..., S_parent]`
                let fields = split_csv(dargs);
                let kind = fields.first().cloned().unwrap_or_default();
                let mut inst_name = String::new();
                let mut type_name = String::new();
                if let Some(f1) = fields.get(1) {
                    // Extract first two quoted strings
                    let mut quoted = Vec::new();
                    let mut in_q = false;
                    let mut cur = String::new();
                    for ch in f1.chars() {
                        if ch == '"' {
                            if in_q {
                                quoted.push(std::mem::take(&mut cur));
                            }
                            in_q = !in_q;
                        } else if in_q {
                            cur.push(ch);
                        }
                    }
                    if let Some(a) = quoted.first() {
                        inst_name = a.clone();
                    }
                    if let Some(b) = quoted.get(1) {
                        type_name = b.clone();
                    }
                }
                let parent = fields.last().and_then(|f| {
                    let t = f.trim();
                    if t.starts_with("S_") { Some(t.to_string()) } else { None }
                });
                cur_scope = label.clone();
                prog.scope_order.push(label.clone());
                prog.scopes.insert(
                    label.clone(),
                    Scope { id: label, kind, inst_name, type_name, parent },
                );
            }
            ".net" | ".net/2u" | ".net/2s" | ".net/s" | ".net/u" | ".net8" => {
                let fields = split_csv(dargs);
                if fields.len() < 3 {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no} (scope `{cur_scope}`)"));
                }
                let raw_name = fields[0].trim();
                let dims: Vec<i32> = fields[1]
                    .split_whitespace()
                    .filter_map(|x| x.parse::<i32>().ok())
                    .collect();
                if dims.len() < 2 {
                    return Err(format!("Malformed `{dir}` range on `{label}` at line {line_no}: `{}`", fields[1]));
                }
                let (msb, lsb) = (dims[0], dims[1]);
                let driver = parse_ref(&fields[2]);
                if !raw_name.starts_with('"') {
                    let mut nparts = raw_name.split_whitespace();
                    if let (Some(arr_id), Some(idx_s)) = (nparts.next(), nparts.next()) {
                        if let (Some(na), Ok(idx)) = (prog.net_arrays.get_mut(arr_id), idx_s.parse::<usize>()) {
                            if idx < na.elems.len() {
                                na.elems[idx] = Some(driver.clone());
                                na.elem_width = na.elem_width.max((msb - lsb).unsigned_abs() + 1);
                            }
                        }
                    }
                }
                let name = unquote(raw_name);
                if let Ref::Label(ref dl) = driver {
                    prog.driver_to_nets.entry(dl.clone()).or_default().push(label.clone());
                }
                let signed = dir.ends_with('s');
                prog.net_order.push(label.clone());
                prog.nets.insert(
                    label.clone(),
                    NetDecl {
                        id: label,
                        scope: cur_scope.clone(),
                        name,
                        msb,
                        lsb,
                        signed,
                        driver,
                        zero_drivers,
                    },
                );
            }
            ".var" | ".var/i" | ".var/s" | ".var/2u" | ".var/2s" => {
                let fields = split_csv(dargs);
                if fields.len() < 2 {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no} (scope `{cur_scope}`)"));
                }
                let name = unquote(&fields[0]);
                let dims: Vec<i32> = fields[1]
                    .split_whitespace()
                    .filter_map(|x| x.parse::<i32>().ok())
                    .collect();
                if dims.len() < 2 {
                    return Err(format!("Malformed `{dir}` range on `{label}` at line {line_no}: `{}`", fields[1]));
                }
                let (msb, lsb) = (dims[0], dims[1]);
                let signed = dir == ".var/i" || dir.ends_with('s');
                prog.var_order.push(label.clone());
                prog.vars.insert(
                    label.clone(),
                    VarDecl { id: label, scope: cur_scope.clone(), name, msb, lsb, signed },
                );
            }
            ".array" | ".array/s" | ".array/2u" => {
                // Reg memory array: `v0x... .array "mem", 15 0, 7 0;` (3 fields)
                // Net array header: `v0x... .array "data", 0 0;` (2 fields; elements are separate `.net`s)
                let fields = split_csv(dargs);
                if fields.len() == 2 {
                    let name = unquote(&fields[0]);
                    let arr_dims: Vec<i32> = fields[1]
                        .split_whitespace()
                        .filter_map(|x| x.parse::<i32>().ok())
                        .collect();
                    if arr_dims.len() < 2 {
                        return Err(format!("Malformed net `{dir}` dimensions on `{label}` at line {line_no}"));
                    }
                    let count = ((arr_dims[0] - arr_dims[1]).unsigned_abs() + 1) as usize;
                    prog.net_arrays.insert(
                        label.clone(),
                        NetArrayDecl {
                            id: label,
                            scope: cur_scope.clone(),
                            name,
                            count,
                            elem_width: 0,
                            elems: vec![None; count],
                        },
                    );
                    continue;
                }
                if fields.len() < 3 {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no} (scope `{cur_scope}`)"));
                }
                let name = unquote(&fields[0]);
                let arr_dims: Vec<i32> = fields[1]
                    .split_whitespace()
                    .filter_map(|x| x.parse::<i32>().ok())
                    .collect();
                let elem_dims: Vec<i32> = fields[2]
                    .split_whitespace()
                    .filter_map(|x| x.parse::<i32>().ok())
                    .collect();
                if arr_dims.len() < 2 || elem_dims.len() < 2 {
                    return Err(format!("Malformed `{dir}` dimensions on `{label}` at line {line_no}"));
                }
                let count = ((arr_dims[0] - arr_dims[1]).unsigned_abs() + 1) as usize;
                let elem_width = (elem_dims[0] - elem_dims[1]).unsigned_abs() + 1;
                prog.array_order.push(label.clone());
                prog.arrays.insert(
                    label.clone(),
                    ArrayDecl { id: label, scope: cur_scope.clone(), name, count, elem_width },
                );
            }
            ".functor" => {
                let fields = split_csv(dargs);
                let head: Vec<&str> = fields.first().map(|s| s.split_whitespace().collect()).unwrap_or_default();
                if fields.len() < 2 || head.len() < 2 {
                    return Err(format!("Malformed `.functor` on `{label}` at line {line_no} (scope `{cur_scope}`)"));
                }
                let op = head[0].to_string();
                let width = head[1].parse::<u32>().map_err(|_| {
                    format!("Invalid `.functor` width `{}` on `{label}` at line {line_no}", head[1])
                })?;
                let inputs = fields[1..].iter().map(|s| parse_ref(s)).collect();
                prog.nodes.insert(label, NodeKind::Functor { op, width, inputs });
            }
            ".concat" | ".concat8" => {
                let fields = split_csv(dargs);
                if fields.is_empty() {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no}"));
                }
                let w_str = fields[0].trim().trim_start_matches('[').trim_end_matches(']');
                let widths: Vec<u32> = w_str
                    .split_whitespace()
                    .map(|x| x.parse::<u32>())
                    .collect::<Result<Vec<_>, _>>()
                    .map_err(|_| format!("Invalid `{dir}` widths `{}` on `{label}` at line {line_no}", fields[0]))?;
                let inputs = fields[1..].iter().map(|s| parse_ref(s)).collect();
                prog.nodes.insert(label, NodeKind::Concat { widths, inputs });
            }
            ".part" => {
                let fields = split_csv(dargs);
                if fields.len() < 3 {
                    return Err(format!("Malformed `.part` on `{label}` at line {line_no}"));
                }
                let src = parse_ref(&fields[0]);
                let base = fields[1].parse::<u32>().map_err(|_| format!("Invalid `.part` base at line {line_no}"))?;
                let width = fields[2].parse::<u32>().map_err(|_| format!("Invalid `.part` width at line {line_no}"))?;
                prog.nodes.insert(label, NodeKind::Part { src, base, width });
            }
            ".part/pv" => {
                let fields = split_csv(dargs);
                if fields.len() < 4 {
                    return Err(format!("Malformed `.part/pv` on `{label}` at line {line_no}"));
                }
                let src = parse_ref(&fields[0]);
                let base = fields[1].parse::<u32>().map_err(|_| format!("Invalid `.part/pv` base at line {line_no}"))?;
                let width = fields[2].parse::<u32>().map_err(|_| format!("Invalid `.part/pv` width at line {line_no}"))?;
                let total = fields[3].parse::<u32>().map_err(|_| format!("Invalid `.part/pv` total at line {line_no}"))?;
                prog.nodes.insert(label, NodeKind::PartPv { src, base, width, total });
            }
            ".part/v" | ".part/v.s" => {
                let fields = split_csv(dargs);
                if fields.len() < 3 {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no}"));
                }
                let src = parse_ref(&fields[0]);
                let base = parse_ref(&fields[1]);
                let width = fields[2].parse::<u32>().map_err(|_| format!("Invalid `{dir}` width at line {line_no}"))?;
                prog.nodes.insert(label, NodeKind::PartDyn { src, base, width, signed_base: dir == ".part/v.s" });
            }
            d if d.starts_with(".arith/") => {
                let op = d.strip_prefix(".arith/").unwrap().to_string();
                let fields = split_csv(dargs);
                if fields.len() < 3 {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no}"));
                }
                let width = fields[0].parse::<u32>().map_err(|_| format!("Invalid `{dir}` width at line {line_no}"))?;
                let a = parse_ref(&fields[1]);
                let b = parse_ref(&fields[2]);
                prog.nodes.insert(label, NodeKind::Arith { op, width, a, b });
            }
            d if d.starts_with(".cmp/") => {
                let op = d.strip_prefix(".cmp/").unwrap().to_string();
                let fields = split_csv(dargs);
                if fields.len() < 3 {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no}"));
                }
                let width = fields[0].parse::<u32>().map_err(|_| format!("Invalid `{dir}` width at line {line_no}"))?;
                let a = parse_ref(&fields[1]);
                let b = parse_ref(&fields[2]);
                prog.nodes.insert(label, NodeKind::Cmp { op, width, a, b });
            }
            d if d.starts_with(".shift/") => {
                let op = d.strip_prefix(".shift/").unwrap().to_string();
                let fields = split_csv(dargs);
                if fields.len() < 3 {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no}"));
                }
                let width = fields[0].parse::<u32>().map_err(|_| format!("Invalid `{dir}` width at line {line_no}"))?;
                let a = parse_ref(&fields[1]);
                let b = parse_ref(&fields[2]);
                prog.nodes.insert(label, NodeKind::Shift { op, width, a, b });
            }
            ".extend/s" => {
                let fields = split_csv(dargs);
                if fields.len() < 2 {
                    return Err(format!("Malformed `.extend/s` on `{label}` at line {line_no}"));
                }
                let width = fields[0].parse::<u32>().map_err(|_| format!("Invalid `.extend/s` width at line {line_no}"))?;
                let src = parse_ref(&fields[1]);
                prog.nodes.insert(label, NodeKind::ExtendS { width, src });
            }
            d if d.starts_with(".reduce/") => {
                let op = d.strip_prefix(".reduce/").unwrap().to_string();
                if dargs.is_empty() {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no}"));
                }
                let src = parse_ref(dargs);
                prog.nodes.insert(label, NodeKind::Reduce { op, src });
            }
            ".array/port" => {
                let fields = split_csv(dargs);
                if fields.len() < 2 {
                    return Err(format!("Malformed `.array/port` on `{label}` at line {line_no}"));
                }
                let addr = if let Ok(imm) = fields[1].trim().parse::<u64>() {
                    Ref::Const(Bits4::from_u64(imm, 64))
                } else {
                    parse_ref(&fields[1])
                };
                prog.nodes.insert(
                    label,
                    NodeKind::ArrayPort {
                        array_id: fields[0].clone(),
                        addr,
                    },
                );
            }
            ".resolv" => {
                let fields = split_csv(dargs);
                if fields.len() < 2 {
                    return Err(format!("Malformed `.resolv` on `{label}` at line {line_no}"));
                }
                let kind = fields[0].clone();
                let inputs = fields[1..].iter().map(|s| parse_ref(s)).collect();
                prog.nodes.insert(label, NodeKind::Resolv { kind, inputs });
            }
            ".dff/p" | ".dff/n" => {
                let fields = split_csv(dargs);
                if fields.len() < 4 {
                    return Err(format!("Malformed `{dir}` on `{label}` at line {line_no}"));
                }
                prog.nodes.insert(
                    label,
                    NodeKind::Dff {
                        posedge: dir == ".dff/p",
                        data: parse_ref(&fields[0]),
                        clk: parse_ref(&fields[1]),
                        ce: parse_ref(&fields[2]),
                        clr: parse_ref(&fields[3]),
                    },
                );
            }
            ".event" => {
                let fields = split_csv(dargs);
                if fields.is_empty() {
                    return Err(format!("Malformed `.event` on `{label}` at line {line_no}"));
                }
                let kind = fields[0].clone();
                let signals = fields[1..].to_vec();
                prog.events.insert(label, EventKind::Edge { kind, signals });
            }
            ".event/or" => {
                let events = split_csv(dargs);
                if events.is_empty() {
                    return Err(format!("Malformed `.event/or` on `{label}` at line {line_no}"));
                }
                prog.events.insert(label, EventKind::Or { events });
            }
            ".ufunc/vec4" => {
                // `L_0x... .ufunc/vec4 TD_func, <ret_w>[, arg0, ...] ([param0, ...]) S_scope;`
                let (Some(lp), Some(rp)) = (dargs.find('('), dargs.rfind(')')) else {
                    return Err(format!("Malformed `.ufunc/vec4` on `{label}` at line {line_no}: missing `(...)`"));
                };
                if rp < lp {
                    return Err(format!("Malformed `.ufunc/vec4` on `{label}` at line {line_no}"));
                }
                let head_fields = split_csv(&dargs[..lp]);
                if head_fields.len() < 2 {
                    return Err(format!("Malformed `.ufunc/vec4` on `{label}` at line {line_no}"));
                }
                let entry = head_fields[0].clone();
                let width = head_fields[1].parse::<u32>()
                    .map_err(|_| format!("Invalid `.ufunc/vec4` width on `{label}` at line {line_no}"))?;
                let args: Vec<Ref> = head_fields[2..].iter().map(|s| parse_ref(s)).collect();
                let params: Vec<String> = split_csv(&dargs[lp + 1..rp]);
                if args.len() != params.len() {
                    return Err(format!(
                        "Malformed `.ufunc/vec4` on `{label}` at line {line_no}: {} args != {} params",
                        args.len(), params.len()
                    ));
                }
                prog.nodes.insert(label, NodeKind::Ufunc { entry, width, args, params });
            }
            ".param/l" | ".param/str" | ".param/real" | ".local" => {
                // Compile-time parameter debug metadata (no runtime behavior).
            }
            other => {
                return Err(format!(
                    "Unsupported VVP directive `{other}` on label `{label}` at line {line_no} (scope `{cur_scope}`): `{stmt}`"
                ));
            }
        }
    }

    // Slice thread & `TD_*` function code ranges cleanly (reject undefined entry labels!).
    // Kinds: `is_func = false` for `.thread`, `is_func = true` for `TD_*` function bodies.
    let mut all_starts: Vec<(usize, String, bool, bool, String)> = Vec::new();
    for (entry, is_init, sc) in pending_threads {
        let Some(&start) = code_labels.get(&entry) else {
            return Err(format!("Unresolved `.thread` entry label `{entry}` in scope `{sc}`"));
        };
        let scope = label_scopes.get(&entry).cloned().unwrap_or(sc);
        all_starts.push((start, entry, is_init, false, scope));
    }
    for (lbl, &start) in &code_labels {
        if lbl.starts_with("TD_") {
            let scope = label_scopes.get(lbl).cloned().unwrap_or_default();
            all_starts.push((start, lbl.clone(), false, true, scope));
        }
    }
    all_starts.sort_by_key(|x| x.0);

    for i in 0..all_starts.len() {
        let (start, ref entry, is_init, is_func, ref scope) = all_starts[i];
        let end = if i + 1 < all_starts.len() {
            all_starts[i + 1].0
        } else {
            code_stmts.len()
        };
        let stmts = code_stmts[start..end].to_vec();
        let mut labels = HashMap::new();
        for (lbl, &pos) in &code_labels {
            if pos >= start && pos <= end {
                if is_func {
                    if pos < end || lbl == entry {
                        labels.insert(lbl.clone(), pos - start);
                    }
                } else if lbl == entry || lbl.starts_with(&format!("{entry}.")) {
                    labels.insert(lbl.clone(), pos - start);
                }
            }
        }
        let td = ThreadDef {
            entry_label: entry.clone(),
            is_init,
            scope: scope.clone(),
            stmts,
            labels,
        };
        if is_func {
            prog.funcs.insert(entry.clone(), td);
        } else {
            prog.threads.push(td);
        }
    }

    Ok(prog)
}
