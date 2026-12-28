//! Single-source SVVP ("Siderix VVP") 72-bit ISA:
//! - 32-bit datapath with 72-bit instruction format (`lo64` + `hi8`, natively fitting
//!   UltraRAM288 `4K×72` and RAMB36E1/E2 `512×72` / `4K×8`!).
//! - Programmable 32-bit 4-input `OP_LUT4` super-instruction (`16`-bit arbitrary truth table,
//!   4 independent 10-bit RF operands `a, b, c, d`; completely subsumes `OP_LUT3` at `op = 1`
//!   with ZERO extra ALU mux level!).
//! - Bufferless Bidirectional 2D Torus static-BSP direct-write `OP_SEND` (`E/W/S/N` on RFSoC,
//!   `E/S/N` reversing the 4-row dimension on PYNQ-Z2 `2×4`!).
//! - Single-source versioned `TargetDescriptor` consumed by compiler, simulator, RTL, and host.

#![no_std]

/// Single-source ISA version constant shared between hardware, compiler, and host manifest.
pub const ISA_VERSION: u32 = 5;

/// 72-bit SVVP instruction (`lo: u64` + `hi: u8`):
///   `lo[63:59]` op    (5 bits, 0..31)
///   `lo[58:49]` dst   (10 bits, 0..1023; `RF_DISCARD` = RF_DEPTH-1)
///   `lo[48:39]` src_a (10 bits, 0..1023)
///   `lo[38:29]` src_b (10 bits, 0..1023)
///   `lo[28:19]` src_c (10 bits, 0..1023)
///   `lo[18:0]`  imm   (19 bits, 0..524287)
///
/// For `OP_LUT4` (`op == 1`):
///   - `lo[15:0]`  = 16-bit arbitrary 4-input Boolean truth table (`idx = (d<<3)|(c<<2)|(b<<1)|a`)
///   - `src_d`     = full 10-bit RF index `((hi as u16 & 0x7f) << 3) | ((lo >> 16) as u16 & 0x7)`
///   - All 3-input `LUT3(tt8, a, b, c)` instructions encode cleanly as `tt16 = tt8 | (tt8 << 8), src_d = 0`.
///
/// For `OP_SEND` (`op == 17`, bufferless bidirectional 2D Torus direct-write packet):
///   - `src_a`     : local 32-bit RF slot to transmit
///   - `dst`       : destination RF slot on receiver core (`0..1023`)
///   - `imm[3:0]`  : `dx_mag` (X hops `0..15`)
///   - `imm[4]`    : `dx_neg` (`0 = East (+X)`, `1 = West (-X)`)
///   - `imm[8:5]`  : `dy_mag` (Y hops `0..15`)
///   - `imm[9]`    : `dy_neg` (`0 = South (+Y)`, `1 = North (-Y)`)
///   Packet travels `dx_mag` hops along X (East or West), then `dy_mag` hops along Y (South or North)
///   at `TORUS_HOP_LAT` cycles/hop, writing directly into receiver RF slot `dst` with ZERO contention!
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Insn72 {
    pub lo: u64,
    pub hi: u8,
}

impl Insn72 {
    pub const NOP: Self = Self { lo: 0, hi: 0 };
}

pub const OP_NOP: u8 = 0;
/// 32-bit programmable 4-input Boolean super-instruction (`y[i] = (tt16 >> {d[i],c[i],b[i],a[i]}) & 1`).
/// Completely subsumes `OP_LUT3` (`tt16 = tt8 | (tt8 << 8)`) at `op == 1` with zero extra ALU mux depth!
pub const OP_LUT4: u8 = 1;
/// Compatibility alias: 3-input Boolean op encoded into `OP_LUT4` with duplicated `tt8`.
pub const OP_LUT3: u8 = OP_LUT4;
/// Zero-extended 19-bit immediate (`imm[18:0]`), or upper-shifted (`imm[15:0] << 16`) if `imm[18]==1`.
pub const OP_MOVI: u8 = 2;
/// Bit-field extract: `(a >> imm[4:0]) & mask(imm[10:5])` (`w==0|32 => full 32b`).
pub const OP_PART: u8 = 3;
/// Sign-extend bit `(imm[4:0] - 1)` to width `imm[10:5]`.
pub const OP_SEXT: u8 = 4;
/// `(a & mask(imm[4:0])) | (b << imm[4:0])` (32-bit concat).
pub const OP_CONCAT: u8 = 5;
/// `a << (imm[18] ? imm[4:0] : (b & 31))` (returns 0 if shift >= 32 when dynamic).
pub const OP_SHL: u8 = 6;
/// `a >> (imm[18] ? imm[4:0] : (b & 31))`.
pub const OP_LSR: u8 = 7;
/// `((a as i32) >> sh) as u32`.
pub const OP_ASR: u8 = 8;
/// Reductions (`imm[1:0]`): `0 = RED_OR`, `1 = RED_NOR`, `2 = RED_XOR`.
pub const OP_RED: u8 = 9;
/// 32-bit addition with optional carry-in (`imm[7]==1 => cin = c & 1`) & width mask `imm[5:0]`;
/// if `imm[8]==1`, returns carry-out bit (`0` or `1`) instead of masked sum.
pub const OP_ADD: u8 = 10;
/// 32-bit subtraction with optional borrow-in (`imm[7]==1 => bin = c & 1`) & width mask `imm[5:0]`;
/// if `imm[8]==1`, returns borrow-out bit (`0` or `1`) instead of masked difference.
pub const OP_SUB: u8 = 11;
/// Comparisons (`imm[2:0]`): `0=EQ, 1=NE, 2=LTU, 3=LTS, 4=LEU, 5=LES`.
pub const OP_CMP: u8 = 12;
/// Branchless 32-bit word ternary: `if (c & 1) != 0 { a } else { b }`.
pub const OP_MUX: u8 = 13;
/// Pipelined 32x32->32 DSP48 multiply (`imm[0]==0 => low 32b`, `imm[0]==1 => high 32b unsigned`).
pub const OP_MUL: u8 = 14;
/// Shadow-RAM load: `dst = shmem[(imm[9:0] + a[9:0]) & SHMEM_MASK]`.
pub const OP_ARR_LD: u8 = 15;
/// Predicated shadow-RAM store: `if (c & 1) != 0 { shmem[(imm[9:0] + a[9:0]) & SHMEM_MASK] = b }`.
pub const OP_ARR_ST: u8 = 16;
/// Bidirectional 2D Torus direct-write packet send.
pub const OP_SEND: u8 = 17;
/// Core 0 pops 1 32-bit word from `stim_buf` -> writes `dst` (unless discard).
pub const OP_IO_IN: u8 = 18;
/// Core 0 captures 32-bit `a` to `trace_buf`.
pub const OP_IO_OUT: u8 = 19;
/// Core 0: if `(a & 1) != 0 && trap == 0`, latches `trap_code = imm[15:0] | 1`.
pub const OP_TRAP: u8 = 20;
/// Core 0 DDR DUT Memory Portal: enqueue DDR word read at `word_addr = a.wrapping_add(imm)`.
pub const OP_DDR_RD_REQ: u8 = 21;
/// Core 0 DDR DUT Memory Portal: pop pre-fetched 32-bit DDR read value -> `dst`.
pub const OP_DDR_RD_VAL: u8 = 22;
/// Core 0 DDR DUT Memory Portal: if `(c & 1) != 0`, enqueue DDR word write `(a.wrapping_add(imm), b)`.
pub const OP_DDR_WR_REQ: u8 = 23;

/// Canonical 8-bit `LUT3` truth-table constants (`idx = (c<<2)|(b<<1)|a`).
pub const LUT3_MOV_A: u32 = 0xAA;
pub const LUT3_NOT_A: u32 = 0x55;
pub const LUT3_AND_AB: u32 = 0x88;
pub const LUT3_OR_AB: u32 = 0xEE;
pub const LUT3_XOR_AB: u32 = 0x66;
pub const LUT3_ANDN_AB: u32 = 0x22;      // a & !b
pub const LUT3_NOT_A_MASK_B: u32 = 0x44; // (!a) & b
pub const LUT3_BITMUX: u32 = 0xAC;       // (a & c) | (b & !c)

/// Sub-opcodes for `OP_RED` (`imm[1:0]`).
pub const RED_OR: u32 = 0;
pub const RED_NOR: u32 = 1;
pub const RED_XOR: u32 = 2;

/// Sub-opcodes for `OP_CMP` (`imm[2:0]`).
pub const CMP_EQ: u32 = 0;
pub const CMP_NE: u32 = 1;
pub const CMP_LTU: u32 = 2;
pub const CMP_LTS: u32 = 3;
pub const CMP_LEU: u32 = 4;
pub const CMP_LES: u32 = 5;

/// Single-source architectural pipeline hazard latencies (`II = 1`, zero extra pipeline stages).
pub const H_ALU_DEFAULT: usize = 2;
pub const WB_COMMIT_LAT: usize = 4;
pub const H_ARR_LD_DEFAULT: usize = 5;
pub const H_MUL_DEFAULT: usize = 8;
pub const H_ARR_ST_TO_LD: usize = 2;
pub const PIPE_DRAIN_CYCLES: usize = 8;
/// Core 0 stimulus/trace batch buffer capacity.
pub const IO_BATCH_CAP: usize = 2048;
pub const IO_USABLE_WORDS: usize = IO_BATCH_CAP - 1;
/// Core 0 DDR DUT Memory Portal per-cycle request/response buffer capacity.
pub const DDR_PORTAL_CAP: usize = 64;
pub const DDR_PORTAL_USABLE: usize = DDR_PORTAL_CAP - 1;
/// Core 0 DDR request word 0 flags (byte addresses are word aligned, so bits 1:0 are free).
pub const DDR_REQ_WRITE: u32 = 1;
/// A fence: answered once every earlier write has its completion status, with the error bits.
pub const DDR_REQ_FENCE: u32 = 2;
/// Board on-chip resident IMEM capacities (`PAGE_LEN = IMEM_N / 2` in Mode 1 paged streaming).
pub const IMEM_DEPTH_ARTIX7: usize = 1024;
pub const IMEM_DEPTH_PYNQ_Z2: usize = 4096;
pub const IMEM_DEPTH_RFSOC: usize = 4096;
pub const IMEM_DEPTH_RFSOC_8K: usize = 8192;
/// Static 2D Torus link pipeline latency.
pub const TORUS_HOP_LAT: usize = 4;
pub const TORUS_HOP_LAT_RFSOC: usize = 5;

/// Single-source versioned hardware target descriptor shared across compiler, simulator, RTL, and host!
/// Eliminates implicit IMEM-depth-to-hop-latency inference and fixed-diameter warmup bugs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TargetDescriptor {
    pub name: &'static str,
    pub isa_version: u32,
    pub insn_bits: u32,
    pub grid_x: usize,
    pub grid_y: usize,
    pub bidir_x: bool,
    pub bidir_y: bool,
    pub imem_depth: usize,
    pub hop_lat: usize,
    pub cmd_channels: usize,
    pub h_alu: usize,
    pub h_arr_ld: usize,
    pub h_mul: usize,
}

impl TargetDescriptor {
    #[inline]
    pub const fn num_lanes(&self) -> usize {
        self.grid_x * self.grid_y
    }

    #[inline]
    pub const fn max_hops_x(&self) -> usize {
        if self.grid_x <= 1 {
            0
        } else if self.bidir_x {
            self.grid_x / 2
        } else {
            self.grid_x - 1
        }
    }

    #[inline]
    pub const fn max_hops_y(&self) -> usize {
        if self.grid_y <= 1 {
            0
        } else if self.bidir_y {
            self.grid_y / 2
        } else {
            self.grid_y - 1
        }
    }

    /// Exact leading `OP_NOP` warmup steps guaranteeing every core in the torus reaches
    /// unstalled `II = 1` synchronization before `PC = 0` issues (even on `8×10` / `8×12` grids!).
    #[inline]
    pub const fn warmup_steps(&self) -> usize {
        compute_warmup_steps(self.grid_x, self.grid_y, self.bidir_x, self.bidir_y, self.hop_lat)
    }
}

/// Computes exact leading `OP_NOP` warmup steps from torus geometry & link latency.
#[inline]
pub const fn compute_warmup_steps(
    gx: usize,
    gy: usize,
    bidir_x: bool,
    bidir_y: bool,
    hop_lat: usize,
) -> usize {
    let dx = if gx <= 1 { 0 } else if bidir_x { gx / 2 } else { gx - 1 };
    let dy = if gy <= 1 { 0 } else if bidir_y { gy / 2 } else { gy - 1 };
    let raw = (dx + dy) * hop_lat + 16;
    // Round up to multiple of 8 for clean alignment (minimum 24 steps).
    let aligned = ((raw + 7) / 8) * 8;
    if aligned < 24 { 24 } else { aligned }
}

pub const TARGET_RFSOC4X2: TargetDescriptor = TargetDescriptor {
    name: "rfsoc4x2",
    isa_version: ISA_VERSION,
    insn_bits: 72,
    grid_x: 8,
    grid_y: 8,
    bidir_x: true,
    bidir_y: true,
    imem_depth: IMEM_DEPTH_RFSOC,
    hop_lat: TORUS_HOP_LAT_RFSOC,
    cmd_channels: 4,
    h_alu: H_ALU_DEFAULT,
    h_arr_ld: H_ARR_LD_DEFAULT,
    h_mul: H_MUL_DEFAULT,
};

pub const TARGET_RFSOC4X2_8K: TargetDescriptor = TargetDescriptor {
    name: "rfsoc4x2_8k",
    isa_version: ISA_VERSION,
    insn_bits: 72,
    grid_x: 8,
    grid_y: 8,
    bidir_x: true,
    bidir_y: true,
    imem_depth: IMEM_DEPTH_RFSOC_8K,
    hop_lat: TORUS_HOP_LAT_RFSOC,
    cmd_channels: 4,
    h_alu: H_ALU_DEFAULT,
    h_arr_ld: H_ARR_LD_DEFAULT,
    h_mul: H_MUL_DEFAULT,
};

pub const TARGET_RFSOC4X2_80C: TargetDescriptor = TargetDescriptor {
    name: "rfsoc4x2_80c",
    isa_version: ISA_VERSION,
    insn_bits: 72,
    grid_x: 8,
    grid_y: 10,
    bidir_x: true,
    bidir_y: true,
    imem_depth: IMEM_DEPTH_RFSOC,
    hop_lat: TORUS_HOP_LAT_RFSOC,
    cmd_channels: 4,
    h_alu: H_ALU_DEFAULT,
    h_arr_ld: H_ARR_LD_DEFAULT,
    h_mul: H_MUL_DEFAULT,
};

pub const TARGET_PYNQ_Z2: TargetDescriptor = TargetDescriptor {
    name: "pynq_z2",
    isa_version: ISA_VERSION,
    insn_bits: 72,
    grid_x: 2,
    grid_y: 4,
    bidir_x: false, // 2 columns: East == West
    bidir_y: true,  // 4 rows: South (+Y) & North (-Y) cuts max hops 4 -> 3!
    imem_depth: IMEM_DEPTH_PYNQ_Z2,
    hop_lat: TORUS_HOP_LAT,
    cmd_channels: 4,
    h_alu: H_ALU_DEFAULT,
    h_arr_ld: H_ARR_LD_DEFAULT,
    h_mul: H_MUL_DEFAULT,
};

pub const TARGET_ARTIX7: TargetDescriptor = TargetDescriptor {
    name: "artix7",
    isa_version: ISA_VERSION,
    insn_bits: 72,
    grid_x: 2,
    grid_y: 2,
    bidir_x: false,
    bidir_y: false,
    imem_depth: IMEM_DEPTH_ARTIX7,
    hop_lat: TORUS_HOP_LAT,
    cmd_channels: 1,
    h_alu: H_ALU_DEFAULT,
    h_arr_ld: H_ARR_LD_DEFAULT,
    h_mul: H_MUL_DEFAULT,
};

/// Lookup built-in board target descriptor by name.
pub fn target_by_name(name: &str) -> Option<TargetDescriptor> {
    match name {
        "rfsoc4x2" | "rfsoc" => Some(TARGET_RFSOC4X2),
        "rfsoc4x2_8k" => Some(TARGET_RFSOC4X2_8K),
        "rfsoc4x2_80c" => Some(TARGET_RFSOC4X2_80C),
        "pynq_z2" | "pynq-z2" | "z2" => Some(TARGET_PYNQ_Z2),
        "artix7" | "7s" => Some(TARGET_ARTIX7),
        _ => None,
    }
}

/// Legacy compatibility warmup constants (prefer `compute_warmup_steps`).
pub const BATCH_WARMUP_STEPS: usize = 64;
pub const BATCH_WARMUP_STEPS_RFSOC: usize = 80;

/// Single-source non-nilpotent 64-bit ARX rolling trace hash step.
#[inline(always)]
pub const fn trace_hash_step(hash_lo: u32, hash_hi: u32, w: u32, idx: u32) -> (u32, u32) {
    let nh_lo = hash_lo.rotate_left(7).wrapping_add(hash_hi ^ w ^ idx);
    let nh_hi = hash_hi.rotate_left(13).wrapping_add(hash_lo ^ w.rotate_left(17));
    (nh_lo, nh_hi)
}

/// Host command opcodes over unified 128-bit command port (`s_axis_cmd`).
/// For `CMD_WRITE_IMEM`: `w0_lo[15:0] = imem_addr`, `w0_lo[23:16] = insn.hi`, `w0_hi[15:0] = lane`,
/// `w0_hi[31:24] = CMD_WRITE_IMEM`, `w1 = insn.lo`.
pub const CMD_WRITE_IMEM: u64 = 1;
pub const CMD_WRITE_RF: u64 = 2;
pub const CMD_WRITE_SHMEM: u64 = 3;
pub const CMD_WRITE_STIM: u64 = 4;
pub const CMD_READ_RF: u64 = 5;
pub const CMD_READ_SHMEM: u64 = 6;
pub const CMD_READ_TRACE: u64 = 7;
pub const CMD_RUN: u64 = 8;
pub const CMD_PING: u64 = 9;
pub const CMD_SET_DDR_BASE: u64 = 10;
pub const CMD_RUN_PAGE: u64 = 11;

/// `CMD_RUN_PAGE` control flags (`w0_hi[15:0]`).
pub const PAGE_FLAG_BANK: u32 = 1 << 0;
pub const PAGE_FLAG_FIRST: u32 = 1 << 1;
pub const PAGE_FLAG_LAST: u32 = 1 << 2;
pub const PAGE_FLAG_RESET_HASH: u32 = 1 << 3;
pub const PAGE_FLAG_FINAL: u32 = 1 << 4;
pub const PAGE_FLAG_DDR_RD: u32 = 1 << 5;
pub const PAGE_FLAG_DDR_WR: u32 = 1 << 6;
/// Set on every page of the run's final DUT cycle (or final batch): its last trace word ends the run.
pub const PAGE_FLAG_FINAL_CYCLE: u32 = 1 << 7;

/// Response tags.
pub const RSP_RF: u64 = 1;
pub const RSP_SHMEM: u64 = 2;
pub const RSP_TRACE: u64 = 3;
pub const RSP_DONE: u64 = 4;
pub const RSP_PONG: u64 = 9;

/// Sticky hardware DDR DataMover error bit OR'd into `RSP_DONE` `trap_code[15]`.
pub const TRAP_DDR_ERR: u16 = 0x8000;

pub const LANE_BROADCAST: u16 = 0xFFFF;

/// Encode a standard (non-4-input) SVVP instruction (`hi = 0`).
/// Note: if `op == OP_LUT3` (`1`) and `imm <= 0xff`, automatically duplicates `tt8` into `tt16`
/// so 3-input LUTs execute identically on the unified `OP_LUT4` datapath!
#[inline(always)]
pub const fn encode(op: u8, dst: u16, src_a: u16, src_b: u16, src_c: u16, imm: u32) -> Insn72 {
    let eff_imm = if op == OP_LUT4 && imm <= 0xff {
        imm | (imm << 8)
    } else {
        imm
    };
    let lo = (((op as u64) & 0x1f) << 59)
        | (((dst as u64) & 0x3ff) << 49)
        | (((src_a as u64) & 0x3ff) << 39)
        | (((src_b as u64) & 0x3ff) << 29)
        | (((src_c as u64) & 0x3ff) << 19)
        | ((eff_imm as u64) & 0x7_ffff);
    Insn72 { lo, hi: 0 }
}

/// Encode a full 4-input `OP_LUT4` instruction (`tt16` in `lo[15:0]`, `src_d` in `{hi[6:0], lo[18:16]}`).
#[inline(always)]
pub const fn encode_lut4(
    dst: u16,
    src_a: u16,
    src_b: u16,
    src_c: u16,
    src_d: u16,
    tt16: u16,
) -> Insn72 {
    let d_lo3 = (src_d & 0x7) as u64;
    let d_hi7 = ((src_d >> 3) & 0x7f) as u8;
    let imm19 = (tt16 as u64) | (d_lo3 << 16);
    let lo = (((OP_LUT4 as u64) & 0x1f) << 59)
        | (((dst as u64) & 0x3ff) << 49)
        | (((src_a as u64) & 0x3ff) << 39)
        | (((src_b as u64) & 0x3ff) << 29)
        | (((src_c as u64) & 0x3ff) << 19)
        | (imm19 & 0x7_ffff);
    Insn72 { lo, hi: d_hi7 }
}

/// Encode bidirectional `OP_SEND` immediate:
/// `imm[3:0] = dx_mag`, `imm[4] = dx_neg (West)`, `imm[8:5] = dy_mag`, `imm[9] = dy_neg (North)`.
#[inline(always)]
pub const fn encode_send_imm(dx_mag: u32, dx_neg: bool, dy_mag: u32, dy_neg: bool) -> u32 {
    assert!(dx_mag <= 0xf && dy_mag <= 0xf, "OP_SEND torus displacement exceeds 4-bit field (max 15 hops)");
    (dx_mag & 0xf)
        | ((dx_neg as u32) << 4)
        | ((dy_mag & 0xf) << 5)
        | ((dy_neg as u32) << 9)
}

#[inline(always)]
pub const fn decode_send_imm(imm: u32) -> (u32, bool, u32, bool) {
    let dx_mag = imm & 0xf;
    let dx_neg = ((imm >> 4) & 1) != 0;
    let dy_mag = (imm >> 5) & 0xf;
    let dy_neg = ((imm >> 9) & 1) != 0;
    (dx_mag, dx_neg, dy_mag, dy_neg)
}

#[inline(always)]
pub const fn encode_send(
    dst: u16,
    src_a: u16,
    dx_mag: u32,
    dx_neg: bool,
    dy_mag: u32,
    dy_neg: bool,
) -> Insn72 {
    encode(OP_SEND, dst, src_a, 0, 0, encode_send_imm(dx_mag, dx_neg, dy_mag, dy_neg))
}

#[inline(always)]
pub const fn decode_op(insn: Insn72) -> u8 {
    ((insn.lo >> 59) & 0x1f) as u8
}

#[inline(always)]
pub const fn decode_dst(insn: Insn72) -> u16 {
    ((insn.lo >> 49) & 0x3ff) as u16
}

#[inline(always)]
pub const fn decode_a(insn: Insn72) -> u16 {
    ((insn.lo >> 39) & 0x3ff) as u16
}

#[inline(always)]
pub const fn decode_b(insn: Insn72) -> u16 {
    ((insn.lo >> 29) & 0x3ff) as u16
}

#[inline(always)]
pub const fn decode_c(insn: Insn72) -> u16 {
    ((insn.lo >> 19) & 0x3ff) as u16
}

#[inline(always)]
pub const fn decode_d(insn: Insn72) -> u16 {
    ((((insn.hi as u16) & 0x7f) << 3) | (((insn.lo >> 16) as u16) & 0x7)) & 0x3ff
}

#[inline(always)]
pub const fn decode_imm(insn: Insn72) -> u32 {
    (insn.lo & 0x7_ffff) as u32
}

#[inline(always)]
pub const fn op_writes_rf(op: u8) -> bool {
    matches!(
        op,
        OP_LUT4
            | OP_MOVI
            | OP_PART
            | OP_SEXT
            | OP_CONCAT
            | OP_SHL
            | OP_LSR
            | OP_ASR
            | OP_RED
            | OP_ADD
            | OP_SUB
            | OP_CMP
            | OP_MUX
            | OP_MUL
            | OP_ARR_LD
            | OP_IO_IN
            | OP_DDR_RD_VAL
    )
}

#[inline(always)]
pub const fn pack_cmd(op: u64, addr: u32, payload: u64) -> (u64, u64) {
    (((op & 0xff) << 56) | ((addr as u64) & 0xffff), payload)
}

#[inline(always)]
pub const fn width_mask32(w: u32) -> u32 {
    if w == 0 || w >= 32 {
        u32::MAX
    } else {
        (1u32 << w) - 1
    }
}

#[inline(always)]
pub fn eval_lut3_32(lut8: u32, a: u32, b: u32, c: u32) -> u32 {
    let b0 = 0u32.wrapping_sub((lut8 >> 0) & 1);
    let b1 = 0u32.wrapping_sub((lut8 >> 1) & 1);
    let b2 = 0u32.wrapping_sub((lut8 >> 2) & 1);
    let b3 = 0u32.wrapping_sub((lut8 >> 3) & 1);
    let b4 = 0u32.wrapping_sub((lut8 >> 4) & 1);
    let b5 = 0u32.wrapping_sub((lut8 >> 5) & 1);
    let b6 = 0u32.wrapping_sub((lut8 >> 6) & 1);
    let b7 = 0u32.wrapping_sub((lut8 >> 7) & 1);
    let m01 = (a & b1) | ((!a) & b0);
    let m23 = (a & b3) | ((!a) & b2);
    let m45 = (a & b5) | ((!a) & b4);
    let m67 = (a & b7) | ((!a) & b6);
    let m03 = (b & m23) | ((!b) & m01);
    let m47 = (b & m67) | ((!b) & m45);
    (c & m47) | ((!c) & m03)
}

/// Bit-parallel 32-bit programmable 4-input LUT (`idx = (d<<3)|(c<<2)|(b<<1)|a`).
/// Keeps `lut16` pair-XORs strictly 1-bit (`16` bits total instead of `16×32 = 512` pipeline FFs!)
/// so Xilinx Vivado packs each `(a,b)` quartet into 1× LUT6/bit (`128` LUT6) and the final `(c,d)`
/// 4:1 mux into 1× LUT6/bit (`32` LUT6) = `160` LUT6 total with zero carry chains!
#[inline(always)]
pub fn eval_lut4_32(lut16: u32, a: u32, b: u32, c: u32, d: u32) -> u32 {
    #[inline(always)]
    fn lut1_32(lut16: u32, idx: u32, a: u32) -> u32 {
        let k0 = ((lut16 >> idx) & 1) != 0;
        let k1 = ((lut16 >> (idx + 1)) & 1) != 0;
        let a_or_0 = if k0 ^ k1 { a } else { 0 };
        if k0 { !a_or_0 } else { a_or_0 }
    }
    let m01 = lut1_32(lut16, 0, a);
    let m23 = lut1_32(lut16, 2, a);
    let m45 = lut1_32(lut16, 4, a);
    let m67 = lut1_32(lut16, 6, a);
    let m89 = lut1_32(lut16, 8, a);
    let mab = lut1_32(lut16, 10, a);
    let mcd = lut1_32(lut16, 12, a);
    let mef = lut1_32(lut16, 14, a);

    let nb = !b;
    let nc = !c;
    let nd = !d;

    let n03 = (nb & m01) | (b & m23);
    let n47 = (nb & m45) | (b & m67);
    let n8b = (nb & m89) | (b & mab);
    let ncf = (nb & mcd) | (b & mef);

    let p07 = (nc & n03) | (c & n47);
    let p8f = (nc & n8b) | (c & ncf);

    (nd & p07) | (d & p8f)
}

/// Pure 32-bit+Carry (`33-bit` packed into `u64`: `[31:0] = val`, `[32] = carry`) fast ALU reference.
#[inline(always)]
pub fn eval_fast_alu33(op: u8, a33: u64, b33: u64, c33: u64, d33: u64, imm: u32) -> u64 {
    let a = a33 as u32;
    let b = b33 as u32;
    let c = c33 as u32;
    let d = d33 as u32;
    let a_cy = ((a33 >> 32) & 1) as u32;
    let b_cy = ((b33 >> 32) & 1) as u32;
    let _c_cy = ((c33 >> 32) & 1) as u32;

    let o5 = imm & 31;
    let w6 = (imm >> 5) & 63;
    let is_imm_sh = (imm & (1 << 18)) != 0;
    let sh_raw = if is_imm_sh { imm & 63 } else { b & 63 };
    let sh5 = sh_raw & 31;
    let sh_ge32 = sh_raw >= 32;

    let is_concat = op == OP_CONCAT;
    let is_part = op == OP_PART;
    let is_sext = op == OP_SEXT;

    let lsh_in = if is_concat { b } else { a };
    let lsh_amt = if is_concat { o5 } else { sh5 };
    let lsh_raw = lsh_in << lsh_amt;
    let lsh_out = if !is_concat && sh_ge32 { 0 } else { lsh_raw };

    let rsh_amt = if is_part {
        o5
    } else if is_sext {
        o5.wrapping_sub(1) & 31
    } else {
        sh5
    };
    let lsr_raw = a >> rsh_amt;
    let lsr_out = if !is_part && sh_ge32 { 0 } else { lsr_raw };
    let asr_raw = ((a as i32) >> rsh_amt) as u32;
    let asr_out = if sh_ge32 {
        if (a as i32) < 0 { u32::MAX } else { 0 }
    } else {
        asr_raw
    };

    let mask_w = if is_part || is_sext {
        w6
    } else if is_concat {
        o5
    } else {
        imm & 63
    };
    let wmask = width_mask32(mask_w);

    let sign_is_neg = (lsr_raw & 1) != 0;
    let lo_sext_mask = width_mask32(o5);
    let sext_out = (if sign_is_neg { a | (!lo_sext_mask) } else { a & lo_sext_mask }) & wmask;

    let lut_out = eval_lut4_32(imm & 0xffff, a, b, c, d);
    let movi_out = if (imm & (1 << 18)) != 0 {
        (imm & 0xffff) << 16
    } else {
        imm & 0x3_ffff
    };
    let part_out = lsr_raw & wmask;
    let concat_out = (a & wmask) | lsh_raw;

    let use_cin = (imm & (1 << 7)) != 0;
    let ret_cy = (imm & (1 << 8)) != 0;
    let cin = if use_cin { (c & 1) as u64 } else { 0 };
    let add_wide = (a as u64) + (b as u64) + cin;
    let add_val = (add_wide as u32) & wmask;
    let add_cy = ((add_wide >> 32) & 1) as u32;

    let sub_wide = (a as u64).wrapping_sub((b as u64) + cin);
    let sub_val = (sub_wide as u32) & wmask;
    let sub_cy = if (a as u64) < (b as u64) + cin { 1u32 } else { 0u32 };

    let p1 = a ^ (a >> 16);
    let p2 = p1 ^ (p1 >> 8);
    let p3 = p2 ^ (p2 >> 4);
    let p4 = p3 ^ (p3 >> 2);
    let red_xor = (p4 ^ (p4 >> 1)) & 1;
    let red_out = match imm & 3 {
        0 => (a != 0) as u32,
        1 => (a == 0) as u32,
        _ => red_xor,
    };

    let eq = a == b;
    let ltu = a < b;
    let lts = (a as i32) < (b as i32);
    let cmp_out = match imm & 7 {
        0 => eq as u32,
        1 => (!eq) as u32,
        2 => ltu as u32,
        3 => lts as u32,
        4 => (ltu | eq) as u32,
        5 => (lts | eq) as u32,
        _ => 0,
    };

    let mux_sel = (c & 1) != 0;
    let mux_val = if mux_sel { a } else { b };
    let _mux_cy = if mux_sel { a_cy } else { b_cy } as u64;

    match op {
        OP_LUT4 => lut_out as u64,
        OP_MOVI => movi_out as u64,
        OP_PART => part_out as u64,
        OP_SEXT => sext_out as u64,
        OP_CONCAT => concat_out as u64,
        OP_SHL => lsh_out as u64,
        OP_LSR => lsr_out as u64,
        OP_ASR => asr_out as u64,
        OP_RED => red_out as u64,
        OP_ADD => if ret_cy { add_cy as u64 } else { add_val as u64 },
        OP_SUB => if ret_cy { sub_cy as u64 } else { sub_val as u64 },
        OP_CMP => cmp_out as u64,
        OP_MUX => mux_val as u64,
        _ => 0,
    }
}
