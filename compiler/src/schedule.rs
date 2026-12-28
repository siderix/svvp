//! Parendi/RepCut Fiber Partitioner, Static Conflict-Free 2D Torus XY Router,
//! Automatic `SHMEM` Spill/Reload Register Allocator, and `II = 1` Hazard-Aware
//! Multi-Core Scheduler (`svvp-cc` v3 backend).
//!
//! Targets the 100% Siderix-compiled stateful `vvp_core` (`II = 1`, `D = 4`
//! Read-Before-Write BRAM RF with `wb4` bypass, decoupled `OP_ARR_LD` & `OP_MUL`,
//! and 1-hop/cycle bufferless unidirectional 2D Torus XY router).
//!
//! ZERO `BARRIER` instructions, ZERO `RECV` instructions, ZERO runtime stalls:
//! computation and inter-core `OP_SEND` traffic overlap fully on a single unified
//! lock-step cycle timeline!

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, HashSet};

use svvp_isa::*;

use crate::opt32::{Design32, Op32, OptStats, lut3_uses_a, lut3_uses_b, lut3_uses_c, lut4_uses_k, op32_preds};

pub const RF_CAP: usize = 1024;
pub const RF_DISCARD_SLOT: u16 = 1023;
pub const RF_USABLE_SLOTS: usize = 1023;
pub const SHMEM_CAP: usize = 1024;
pub const SHMEM_DISCARD_ADDR: u16 = 1023;
pub const SHMEM_USABLE_ADDRS: usize = 1023;

#[derive(Clone, Copy, Debug)]
pub struct SchedConfig {
    pub grid_x: usize,
    pub grid_y: usize,
    /// Enable bidirectional East/West (+X/-X) torus links (false when `grid_x <= 2`).
    pub bidir_x: bool,
    /// Enable bidirectional South/North (+Y/-Y) torus links (false when `grid_y <= 2`).
    pub bidir_y: bool,
    /// Optional override for ablation study (default `H_ALU_DEFAULT = 2`).
    pub hazard_alu: usize,
    /// Per-hop 2D torus link latency (`4` on 7-Series `tx_stage=2`, `5` on RFSoC `URAM288 OREG` `tx_stage=3`).
    pub torus_hop_lat: usize,
    /// Enable SVVP intra-fiber heavy-cone splitting + RepCut cheap-node duplication.
    pub enable_cone_split: bool,
    /// Enable SVVP 2D torus wavefront + 2-opt coordinate placement.
    pub enable_torus_opt: bool,
    /// Optional Mode 1 IMEM page length (`IMEM_N / 2`).
    pub page_len: Option<usize>,
}

impl SchedConfig {
    pub fn for_lanes(p: usize) -> Self {
        let (gx, gy) = default_grid_dims(p);
        Self {
            grid_x: gx,
            grid_y: gy,
            bidir_x: gx > 2,
            bidir_y: gy > 2,
            hazard_alu: H_ALU_DEFAULT,
            torus_hop_lat: TORUS_HOP_LAT,
            enable_cone_split: true,
            enable_torus_opt: true,
            page_len: None,
        }
    }

    pub fn from_target(td: &TargetDescriptor) -> Self {
        Self {
            grid_x: td.grid_x,
            grid_y: td.grid_y,
            bidir_x: td.bidir_x && td.grid_x > 2,
            bidir_y: td.bidir_y && td.grid_y > 2,
            hazard_alu: td.h_alu,
            torus_hop_lat: td.hop_lat,
            enable_cone_split: true,
            enable_torus_opt: true,
            page_len: None,
        }
    }

    #[allow(dead_code)]
    pub fn num_lanes(&self) -> usize {
        self.grid_x * self.grid_y
    }
}

pub fn default_grid_dims(p: usize) -> (usize, usize) {
    match p {
        0 | 1 => (1, 1),
        2 => (2, 1),
        3 => (3, 1),
        4 => (2, 2),
        6 => (2, 3),
        8 => (2, 4),
        9 => (3, 3),
        12 => (3, 4),
        16 => (4, 4),
        24 => (4, 6),
        32 => (4, 8),
        48 => (6, 8),
        64 => (8, 8),
        80 => (8, 10),
        96 => (8, 12),
        100 => (10, 10),
        128 => (8, 16),
        n => {
            let mut best = (n, 1);
            let mut d = 1usize;
            while d * d <= n {
                if n % d == 0 {
                    let q = n / d;
                    if d <= 16 && q <= 16 {
                        best = (d, q);
                    }
                }
                d += 1;
            }
            best
        }
    }
}

#[derive(Clone, Debug)]
#[allow(dead_code)]
pub struct LaneProgram {
    pub lane_id: usize,
    pub x: usize,
    pub y: usize,
    pub insns: Vec<Insn72>,
    pub init_rf: Vec<(u16, u32)>,
    pub init_shmem: Vec<(u16, u32)>,
    pub num_const_slots: usize,
    pub num_reg_slots: usize,
    pub peak_rf_slots: usize,
    pub spill_count: usize,
    pub active_ops: usize,
    pub nop_ops: usize,
    pub send_ops: usize,
}

#[derive(Clone, Debug)]
#[allow(dead_code)]
pub struct CompiledProgram {
    pub top_module: String,
    pub four_state: bool,
    pub instances: usize,
    pub grid_x: usize,
    pub grid_y: usize,
    pub bidir_x: bool,
    pub bidir_y: bool,
    pub num_lanes: usize,
    pub prog_len: usize,
    pub hazard_alu: usize,
    pub torus_hop_lat: usize,
    pub warmup_steps: usize,
    pub page_len: Option<usize>,
    pub total_sends: usize,
    pub total_hops: usize,
    pub total_spills: usize,
    pub opt_stats: OptStats,
    pub lanes: Vec<LaneProgram>,
    /// Ordered 32-bit primary input words: `(port_name, limb32_idx, is_xz, bit_width_of_limb)`.
    pub io_in_map: Vec<(String, usize, bool, u32)>,
    /// Ordered 32-bit primary output words captured by Core 0's `OP_IO_OUT`.
    pub io_out_map: Vec<(String, usize, bool, u32)>,
    /// Maps `(reg32_idx)` -> `(lane_id, rf_slot)` for readback inspection.
    pub reg_locations: Vec<(usize, u16)>,
    /// Initial word image for DDR-backed DUT memory arrays (empty if all arrays fit in SHMEM).
    pub ddr_init_words: Vec<u32>,
    /// Number of `OP_DDR_RD_REQ` / `OP_DDR_RD_VAL` portal transactions per DUT cycle.
    pub ddr_rd_cnt: usize,
    /// Number of `OP_DDR_WR_REQ` portal transactions per DUT cycle.
    pub ddr_wr_cnt: usize,
    /// Sub-phase 1 boundary (`pc` where `OP_DDR_RD_VAL` + Phase 2 starts) when `ddr_rd_cnt > 0`.
    pub ddr_phase1_len: usize,
}

/// Static 2D Bidirectional Torus DOR resource reservation table (zero runtime contention!).
struct TorusTable {
    gx: usize,
    gy: usize,
    bidir_x: bool,
    bidir_y: bool,
    hop_lat: usize,
    page_len: Option<usize>,
    /// Outgoing link occupancy `[cycle][y * gx + x]` for E (+X), W (-X), S (+Y), N (-Y).
    east_busy: Vec<Vec<bool>>,
    west_busy: Vec<Vec<bool>>,
    south_busy: Vec<Vec<bool>>,
    north_busy: Vec<Vec<bool>>,
    /// `deliver_busy[c][y * gx + x]` = Local torus delivery at `(x, y)` occupied at cycle `c`.
    deliver_busy: Vec<Vec<bool>>,
    /// `wb4_busy[c][lane]` = Unified `wb4` commit slot on `lane` occupied at cycle `c`.
    wb4_busy: Vec<Vec<bool>>,
    /// `issue_busy[c][lane]` = Issue slot (PC `c`) on `lane` occupied.
    issue_busy: Vec<Vec<bool>>,
}

impl TorusTable {
    fn new(gx: usize, gy: usize, bidir_x: bool, bidir_y: bool, hop_lat: usize, page_len: Option<usize>) -> Self {
        Self {
            gx,
            gy,
            bidir_x: bidir_x && gx > 2,
            bidir_y: bidir_y && gy > 2,
            hop_lat: hop_lat.max(1),
            page_len,
            east_busy: Vec::new(),
            west_busy: Vec::new(),
            south_busy: Vec::new(),
            north_busy: Vec::new(),
            deliver_busy: Vec::new(),
            wb4_busy: Vec::new(),
            issue_busy: Vec::new(),
        }
    }

    #[inline]
    fn crosses_page(&self, issue_c: usize, commit_c: usize) -> bool {
        match self.page_len {
            Some(pl) if pl > 0 => (issue_c / pl) != (commit_c / pl),
            _ => false,
        }
    }

    #[inline]
    fn next_page_start(&self, c: usize) -> usize {
        match self.page_len {
            Some(pl) if pl > 0 => ((c / pl) + 1) * pl,
            _ => c + 1,
        }
    }

    fn next_local_slot(&self, lane: usize, min_c: usize, commit_lat: Option<usize>) -> usize {
        let mut c = min_c;
        loop {
            if let Some(lat) = commit_lat {
                if self.crosses_page(c, c + lat) {
                    c = self.next_page_start(c);
                    continue;
                }
                if self.is_issue_free(lane, c) && self.is_wb4_free(lane, c + lat) {
                    return c;
                }
            } else if self.is_issue_free(lane, c) {
                return c;
            }
            c += 1;
        }
    }

    fn ensure(&mut self, c: usize) {
        let p = self.gx * self.gy;
        while self.east_busy.len() <= c {
            self.east_busy.push(vec![false; p]);
            self.west_busy.push(vec![false; p]);
            self.south_busy.push(vec![false; p]);
            self.north_busy.push(vec![false; p]);
            self.deliver_busy.push(vec![false; p]);
            self.wb4_busy.push(vec![false; p]);
            self.issue_busy.push(vec![false; p]);
        }
    }

    #[inline]
    fn xy(&self, lane: usize) -> (usize, usize) {
        (lane % self.gx, lane / self.gx)
    }

    #[inline]
    fn idx(&self, x: usize, y: usize) -> usize {
        y * self.gx + x
    }

    /// Deterministic shortest-path bidirectional DOR step counts `(dx_mag, dx_neg, dy_mag, dy_neg)`.
    /// Uses checkerboard antipodal tie-breaking so E/W and S/N rings balance traffic evenly!
    #[inline]
    fn route_steps(&self, src: usize, dst: usize) -> (usize, bool, usize, bool) {
        let (sx, sy) = self.xy(src);
        let (tx, ty) = self.xy(dst);
        let dx_e = (tx + self.gx - sx) % self.gx;
        let dx_w = (sx + self.gx - tx) % self.gx;
        let (dx_mag, dx_neg) = if !self.bidir_x || dx_e < dx_w {
            (dx_e, false)
        } else if dx_w < dx_e {
            (dx_w, true)
        } else if dx_e == 0 {
            (0, false)
        } else {
            // Antipodal tie-break: balance E/W rings deterministically by parity
            (dx_e, ((sx + sy) & 1) == 1)
        };
        let dy_s = (ty + self.gy - sy) % self.gy;
        let dy_n = (sy + self.gy - ty) % self.gy;
        let (dy_mag, dy_neg) = if !self.bidir_y || dy_s < dy_n {
            (dy_s, false)
        } else if dy_n < dy_s {
            (dy_n, true)
        } else if dy_s == 0 {
            (0, false)
        } else {
            (dy_s, ((tx + sy) & 1) == 1)
        };
        (dx_mag, dx_neg, dy_mag, dy_neg)
    }

    #[inline]
    fn hops(&self, src: usize, dst: usize) -> (usize, usize) {
        let (dx, _, dy, _) = self.route_steps(src, dst);
        (dx, dy)
    }

    fn is_issue_free(&self, lane: usize, c: usize) -> bool {
        c >= self.issue_busy.len() || !self.issue_busy[c][lane]
    }

    fn is_wb4_free(&self, lane: usize, c: usize) -> bool {
        c >= self.wb4_busy.len() || !self.wb4_busy[c][lane]
    }

    fn reserve_local_op(&mut self, lane: usize, issue_c: usize, wb4_c: Option<usize>) {
        self.ensure(issue_c.max(wb4_c.unwrap_or(issue_c)) + 1);
        assert!(!self.issue_busy[issue_c][lane]);
        self.issue_busy[issue_c][lane] = true;
        if let Some(wc) = wb4_c {
            assert!(!self.wb4_busy[wc][lane]);
            self.wb4_busy[wc][lane] = true;
        }
    }

    /// Read-only search for the earliest cycle `>= min_c` where `src` can issue `OP_SEND` to `dst`
    /// along the deterministic bidirectional DOR path with ZERO link, delivery, or `wb4` collision.
    fn find_send(&mut self, src: usize, dst: usize, min_c: usize) -> (usize, usize, usize, bool, usize, bool) {
        let (sx, sy) = self.xy(src);
        let (tx, _ty) = self.xy(dst);
        let (dx, dx_neg, dy, dy_neg) = self.route_steps(src, dst);
        debug_assert!(dx + dy >= 1);

        let mut c = min_c;
        loop {
            let deliv_c = c + (dx + dy) * self.hop_lat;
            let wb4_c = deliv_c + 1;
            if self.crosses_page(c, wb4_c) {
                c = self.next_page_start(c);
                continue;
            }
            self.ensure(wb4_c + 1);

            let mut ok = !self.issue_busy[c][src]
                && !self.deliver_busy[deliv_c][dst]
                && !self.wb4_busy[wb4_c][dst];
            if ok {
                for i in 0..dx {
                    let nx = if dx_neg { (sx + self.gx - (i % self.gx)) % self.gx } else { (sx + i) % self.gx };
                    let busy = if dx_neg {
                        self.west_busy[c + i * self.hop_lat][self.idx(nx, sy)]
                    } else {
                        self.east_busy[c + i * self.hop_lat][self.idx(nx, sy)]
                    };
                    if busy {
                        ok = false;
                        break;
                    }
                }
            }
            if ok {
                for j in 0..dy {
                    let ny = if dy_neg { (sy + self.gy - (j % self.gy)) % self.gy } else { (sy + j) % self.gy };
                    let busy = if dy_neg {
                        self.north_busy[c + (dx + j) * self.hop_lat][self.idx(tx, ny)]
                    } else {
                        self.south_busy[c + (dx + j) * self.hop_lat][self.idx(tx, ny)]
                    };
                    if busy {
                        ok = false;
                        break;
                    }
                }
            }
            if ok {
                return (c, wb4_c, dx, dx_neg, dy, dy_neg);
            }
            c += 1;
        }
    }

    fn reserve_send(&mut self, src: usize, dst: usize, c: usize) -> (usize, usize, bool, usize, bool) {
        let (sx, sy) = self.xy(src);
        let (tx, _ty) = self.xy(dst);
        let (dx, dx_neg, dy, dy_neg) = self.route_steps(src, dst);
        let deliv_c = c + (dx + dy) * self.hop_lat;
        let wb4_c = deliv_c + 1;
        self.ensure(wb4_c + 1);
        assert!(!self.issue_busy[c][src]);
        assert!(!self.deliver_busy[deliv_c][dst]);
        assert!(!self.wb4_busy[wb4_c][dst]);
        self.issue_busy[c][src] = true;
        for i in 0..dx {
            let nx = if dx_neg { (sx + self.gx - (i % self.gx)) % self.gx } else { (sx + i) % self.gx };
            let idx = self.idx(nx, sy);
            if dx_neg {
                assert!(!self.west_busy[c + i * self.hop_lat][idx]);
                self.west_busy[c + i * self.hop_lat][idx] = true;
            } else {
                assert!(!self.east_busy[c + i * self.hop_lat][idx]);
                self.east_busy[c + i * self.hop_lat][idx] = true;
            }
        }
        for j in 0..dy {
            let ny = if dy_neg { (sy + self.gy - (j % self.gy)) % self.gy } else { (sy + j) % self.gy };
            let idx = self.idx(tx, ny);
            if dy_neg {
                assert!(!self.north_busy[c + (dx + j) * self.hop_lat][idx]);
                self.north_busy[c + (dx + j) * self.hop_lat][idx] = true;
            } else {
                assert!(!self.south_busy[c + (dx + j) * self.hop_lat][idx]);
                self.south_busy[c + (dx + j) * self.hop_lat][idx] = true;
            }
        }
        self.deliver_busy[deliv_c][dst] = true;
        self.wb4_busy[wb4_c][dst] = true;
        (wb4_c, dx, dx_neg, dy, dy_neg)
    }
}

/// Per-lane register-file allocator with liveness-based slot recycling AND automatic
/// `SHMEM` spill/reload when a lane's live set exceeds `RF_USABLE_SLOTS = 1023`.
struct LaneStateAlloc {
    lane_id: usize,
    const_slots: HashMap<u32, u16>,
    init_rf: Vec<(u16, u32)>,
    init_shmem: Vec<(u16, u32)>,
    next_perm: u16,
    temp_base: u16,
    /// `slot_free_at[i]` = earliest cycle at which temp slot `temp_base + i` may be written again.
    slot_free_at: Vec<usize>,
    /// `slot_last_read[i]` = latest PC at which temp slot `temp_base + i` is read (or written).
    slot_last_read: Vec<usize>,
    /// Currently resident node -> RF slot.
    node_slot: HashMap<usize, u16>,
    /// Earliest cycle at which node value is readable (via `wb4` bypass or RF).
    node_ready: HashMap<usize, usize>,
    /// Nodes spilled to `SHMEM`: `node -> shmem_addr`.
    /// Spilled nodes -> `(shmem_addr, valid_from_cycle)` where `valid_from_cycle = store_issue + H_ARR_ST_TO_LD`.
    spilled_addr: HashMap<usize, (u16, usize)>,
    next_spill_sh: u16,
    /// Map `temp_slot -> currently held node` (for Belady spill victim selection).
    slot_owner: BTreeMap<u16, usize>,
    /// Permanent constants & `RegRead` slots that must NEVER be evicted.
    pinned_slots: HashSet<u16>,
    /// Scheduled 72-bit instructions by PC (`insns[pc]`).
    insns: Vec<Insn72>,
    peak_rf: usize,
    spill_count: usize,
    active_ops: usize,
    send_ops: usize,
}

impl LaneStateAlloc {
    fn new(lane_id: usize, shmem_spill_base: u16) -> Self {
        Self {
            lane_id,
            const_slots: HashMap::new(),
            init_rf: Vec::new(),
            init_shmem: Vec::new(),
            next_perm: 0,
            temp_base: 0,
            slot_free_at: Vec::new(),
            slot_last_read: Vec::new(),
            node_slot: HashMap::new(),
            node_ready: HashMap::new(),
            spilled_addr: HashMap::new(),
            next_spill_sh: shmem_spill_base,
            slot_owner: BTreeMap::new(),
            pinned_slots: HashSet::new(),
            insns: Vec::new(),
            peak_rf: 0,
            spill_count: 0,
            active_ops: 0,
            send_ops: 0,
        }
    }

    fn alloc_const(&mut self, val: u32) -> Result<u16, String> {
        if let Some(&s) = self.const_slots.get(&val) {
            return Ok(s);
        }
        let s = self.next_perm;
        if (s as usize) >= RF_USABLE_SLOTS {
            return Err(format!("Lane {}: exceeded RF capacity allocating constants", self.lane_id));
        }
        self.next_perm += 1;
        self.const_slots.insert(val, s);
        self.init_rf.push((s, val));
        self.pinned_slots.insert(s);
        self.peak_rf = self.peak_rf.max(self.next_perm as usize);
        Ok(s)
    }

    fn alloc_perm_slot(&mut self, init_val: u32) -> Result<u16, String> {
        let s = self.next_perm;
        if (s as usize) >= RF_USABLE_SLOTS {
            return Err(format!("Lane {}: exceeded RF capacity allocating permanent registers", self.lane_id));
        }
        self.next_perm += 1;
        self.init_rf.push((s, init_val));
        self.pinned_slots.insert(s);
        self.peak_rf = self.peak_rf.max(self.next_perm as usize);
        Ok(s)
    }

    fn seal_permanent(&mut self) {
        self.temp_base = self.next_perm;
    }

    fn set_insn(&mut self, pc: usize, word: Insn72) {
        if self.insns.len() <= pc {
            self.insns.resize(pc + 1, encode(OP_NOP, RF_DISCARD_SLOT, 0, 0, 0, 0));
        }
        self.insns[pc] = word;
    }

    /// Allocates a free temporary RF slot cleanly with multi-tap forwarding (`wb2 > wb3 > wb4`):
    /// - Old value's `slot_last_read` is initialized to `old_commit_c` (`wb4` RF write cycle)
    ///   and updated on every read, so `free_at = max(old_commit_c, old_last_read) + 1`.
    /// - Requiring `ready_c >= free_at` guarantees BOTH:
    ///   (1) new op's earliest bypass (`ready_c`) never shadows any read of the old value, and
    ///   (2) new op's RF write (`commit_c >= ready_c`) occurs strictly after `old_commit_c`.
    fn try_alloc_temp(&mut self, ready_c: usize, commit_c: usize) -> Option<u16> {
        for (i, &free_at) in self.slot_free_at.iter().enumerate() {
            if ready_c >= free_at && commit_c >= free_at {
                self.slot_free_at[i] = usize::MAX;
                self.slot_last_read[i] = commit_c;
                let s = self.temp_base + (i as u16);
                self.slot_owner.remove(&s);
                return Some(s);
            }
        }
        let s = self.temp_base + (self.slot_free_at.len() as u16);
        if (s as usize) < RF_USABLE_SLOTS {
            self.slot_free_at.push(usize::MAX);
            self.slot_last_read.push(commit_c);
            self.peak_rf = self.peak_rf.max((s as usize) + 1);
            return Some(s);
        }
        None
    }

    fn record_read(&mut self, slot: u16, read_c: usize) {
        if slot >= self.temp_base && !self.pinned_slots.contains(&slot) {
            let idx = (slot - self.temp_base) as usize;
            if idx < self.slot_last_read.len() {
                self.slot_last_read[idx] = self.slot_last_read[idx].max(read_c);
            }
        }
    }

    fn release_temp(&mut self, slot: u16, read_c: usize) {
        if slot >= self.temp_base && !self.pinned_slots.contains(&slot) {
            let idx = (slot - self.temp_base) as usize;
            if idx < self.slot_free_at.len() {
                self.slot_last_read[idx] = self.slot_last_read[idx].max(read_c);
                self.slot_free_at[idx] = self.slot_last_read[idx] + 1;
                self.slot_owner.remove(&slot);
            }
        }
    }
}

/// Computes `OP_MOVI` encoding (1 or 2 instructions for full 32-bit immediate if needed,
/// or constant RF slot). Constants always live in permanent RF slots when `<= 350` unique constants,
/// and for huge constant tables, `OP_MOVI` materializes 18-bit constants inline without burning RF slots!
#[inline]
fn fits_movi18(v: u32) -> bool {
    v <= 0x3_ffff
}

/// Helper: collect combinational cone of a root node (stopping at `Const`, `RegRead`, `IoIn`, `ArrLd`, `DdrLd`).
fn collect_cone(design: &Design32, root: usize, stop_at_arr_ld: bool) -> Vec<usize> {
    let mut visited = HashSet::new();
    let mut stack = vec![root];
    let mut order = Vec::new();
    while let Some(u) = stack.pop() {
        if !visited.insert(u) { continue; }
        match design.nodes[u] {
            Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) => {}
            Op32::ArrLd { .. } | Op32::DdrLd { .. } if stop_at_arr_ld => {}
            _ => {
                order.push(u);
                for p in op32_preds(&design.nodes[u]) {
                    if !visited.contains(&p) {
                        stack.push(p);
                    }
                }
            }
        }
    }
    order
}

/// Partition the `gx x gy` torus into `instances` disjoint rectangular sub-grids (or stripes)
/// for zero-RTL-change spatial multi-instance packing (`--instances K`).
fn build_instance_lanes(gx: usize, gy: usize, instances: usize) -> Result<Vec<Vec<usize>>, String> {
    let p_count = gx * gy;
    if instances <= 1 {
        return Ok(vec![(0..p_count).collect()]);
    }
    if instances > p_count {
        return Err(format!(
            "--instances {instances} exceeds available torus cores P={p_count} ({gx}x{gy})"
        ));
    }
    let mut best_rect: Option<(usize, usize, usize)> = None;
    for kx in 1..=instances {
        if instances % kx == 0 {
            let ky = instances / kx;
            if gx % kx == 0 && gy % ky == 0 {
                let sgx = gx / kx;
                let sgy = gy / ky;
                let aspect = sgx.abs_diff(sgy);
                if best_rect.map_or(true, |b| aspect < b.0) {
                    best_rect = Some((aspect, kx, ky));
                }
            }
        }
    }
    if let Some((_, kx, ky)) = best_rect {
        let sgx = gx / kx;
        let sgy = gy / ky;
        let mut out = Vec::with_capacity(instances);
        for iy in 0..ky {
            for ix in 0..kx {
                let mut lanes = Vec::with_capacity(sgx * sgy);
                for dy in 0..sgy {
                    for dx in 0..sgx {
                        lanes.push((iy * sgy + dy) * gx + (ix * sgx + dx));
                    }
                }
                out.push(lanes);
            }
        }
        return Ok(out);
    }
    // Fallback: contiguous chunks when `instances` does not divide `(gx, gy)` evenly
    let mut out = vec![Vec::new(); instances];
    for l in 0..p_count {
        out[(l * instances) / p_count].push(l);
    }
    Ok(out)
}

/// Parendi (ASPLOS '25) / RepCut (ASPLOS '23) Fiber-Level Partitioning +
/// Unidirectional 2D Torus Coordinate Placement + Static Conflict-Free XY Scheduler.
pub fn schedule_torus(design: &Design32, cfg: SchedConfig) -> Result<CompiledProgram, String> {
    let gx = cfg.grid_x.max(1);
    let gy = cfg.grid_y.max(1);
    let p_count = gx * gy;
    let h_alu = cfg.hazard_alu.max(1);
    let wb_alu = WB_COMMIT_LAT.max(h_alu);
    let h_arr = h_alu.max(H_ARR_LD_DEFAULT);
    let h_mul = h_alu.max(H_MUL_DEFAULT);
    let instances = design.instances.max(1);
    let inst_lanes = build_instance_lanes(gx, gy, instances)?;
    let mut lane_inst = vec![0usize; p_count];
    let mut inst_anchor = vec![0usize; instances];
    for (k, ls) in inst_lanes.iter().enumerate() {
        inst_anchor[k] = ls[0];
        for &l in ls {
            lane_inst[l] = k;
        }
    }

    // 0. Collect DDR DUT Memory Portal metadata (Core 0 owns all DDR portal reads & writes!)
    let ddr_ld_nodes: Vec<usize> = design
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(ni, op)| matches!(op, Op32::DdrLd { .. }).then_some(ni))
        .collect();
    let ddr_rd_cnt = ddr_ld_nodes.len();
    let ddr_wr_cnt = design.ddr_writes.len();
    if ddr_rd_cnt > DDR_PORTAL_USABLE {
        return Err(format!(
            "Design requires {ddr_rd_cnt} DDR portal reads/cycle (hardware cap {DDR_PORTAL_USABLE})"
        ));
    }
    if ddr_wr_cnt > DDR_PORTAL_USABLE {
        return Err(format!(
            "Design requires {ddr_wr_cnt} DDR portal writes/cycle (hardware cap {DDR_PORTAL_USABLE})"
        ));
    }
    let mut ddr_init_words: Vec<u32> = Vec::new();
    for da in &design.ddr_arrays {
        let base = da.base_word as usize;
        let end = base + da.init_words.len();
        if ddr_init_words.len() < end {
            ddr_init_words.resize(end, 0);
        }
        ddr_init_words[base..end].copy_from_slice(&da.init_words);
    }

    // 1. Assign DUT shadow arrays using largest-first least-loaded bin-packing within each instance sub-grid!
    let mut arr_owner: HashMap<u32, usize> = HashMap::new();
    let mut arr_local_base: HashMap<u32, u32> = HashMap::new();
    let mut lane_sh_top: Vec<u16> = vec![0; p_count];
    let mut lane_sh_init: Vec<Vec<(u16, u32)>> = vec![Vec::new(); p_count];
    let mut arr_order: Vec<usize> = (0..design.arrays.len()).collect();
    arr_order.sort_by(|&a, &b| {
        design.arrays[b]
            .init_words
            .len()
            .cmp(&design.arrays[a].init_words.len())
            .then_with(|| a.cmp(&b))
    });
    for ai in arr_order {
        let arr = &design.arrays[ai];
        let cnt = arr.init_words.len().max(1);
        let allowed = &inst_lanes[arr.instance.min(instances - 1)];
        let owner = *allowed
            .iter()
            .min_by_key(|&&l| (lane_sh_top[l], l))
            .unwrap_or(&0);
        let local_base = lane_sh_top[owner];
        if (local_base as usize) + cnt > SHMEM_USABLE_ADDRS {
            return Err(format!(
                "DUT array '{}' ({} words) exceeds lane {} SHMEM ({SHMEM_USABLE_ADDRS} words)",
                arr.name, cnt, owner
            ));
        }
        arr_owner.insert(arr.base_addr, owner);
        arr_local_base.insert(arr.base_addr, local_base as u32);
        for (wi, &val) in arr.init_words.iter().enumerate() {
            lane_sh_init[owner].push((local_base + (wi as u16), val));
        }
        lane_sh_top[owner] = local_base + (cnt as u16);
    }

    // 2. Parendi / RepCut Fiber Decomposition & Load-Balanced Placement
    //    // !HEURISTIC!: Load-balanced critical-first fiber placement with overload penalty to
    //    prevent piling overlapping huge cones onto one lane; physical torus coordinates are
    //    optimized globally in Pass 3c via wavefront + 2-opt swap refinement.
    let mut reg_owner: Vec<usize> = vec![0; design.regs.len()];
    let mut lane_node_sets: Vec<HashSet<usize>> = vec![HashSet::new(); p_count];
    let mut lane_work: Vec<usize> = vec![0; p_count];

    // Assign output & trap cones to each instance's anchor lane (`0` for single-instance)
    let out_per_inst = if instances > 1 && design.outputs.len() >= instances {
        design.outputs.len() / instances
    } else {
        design.outputs.len().max(1)
    };
    let trap_per_inst = if instances > 1 && design.traps.len() >= instances {
        design.traps.len() / instances
    } else {
        design.traps.len().max(1)
    };
    for (oi, out) in design.outputs.iter().enumerate() {
        let anchor = if instances > 1 {
            inst_anchor[(oi / out_per_inst).min(instances - 1)]
        } else {
            0
        };
        for &n in out.val_nodes.iter().chain(out.xz_nodes.iter()) {
            for u in collect_cone(design, n, true) {
                if lane_node_sets[anchor].insert(u) { lane_work[anchor] += 1; }
            }
        }
    }
    for (ti, &(c, _)) in design.traps.iter().enumerate() {
        let anchor = if instances > 1 {
            inst_anchor[(ti / trap_per_inst).min(instances - 1)]
        } else {
            0
        };
        for u in collect_cone(design, c, true) {
            if lane_node_sets[anchor].insert(u) { lane_work[anchor] += 1; }
        }
    }
    // Array owners own their `ArrLd` address cones and `ArrWrite` cones; Core 0 owns all `DdrLd`/`DdrWrite`
    let mut ddr_phase1_protected: HashSet<usize> = HashSet::new();
    for (ni, op) in design.nodes.iter().enumerate() {
        match *op {
            Op32::ArrLd { base, addr, .. } => {
                let own = *arr_owner.get(&base).unwrap_or(&0);
                if lane_node_sets[own].insert(ni) { lane_work[own] += 1; }
                for u in collect_cone(design, addr, true) {
                    if lane_node_sets[own].insert(u) { lane_work[own] += 1; }
                }
            }
            Op32::DdrLd { addr, .. } => {
                if lane_node_sets[0].insert(ni) { lane_work[0] += 1; }
                ddr_phase1_protected.insert(ni);
                for u in collect_cone(design, addr, true) {
                    if lane_node_sets[0].insert(u) { lane_work[0] += 1; }
                    ddr_phase1_protected.insert(u);
                }
            }
            _ => {}
        }
    }
    for aw in &design.arr_writes {
        let own = *arr_owner.get(&aw.base).unwrap_or(&0);
        for &root in &[aw.cond, aw.addr, aw.data] {
            for u in collect_cone(design, root, true) {
                if lane_node_sets[own].insert(u) { lane_work[own] += 1; }
            }
        }
    }
    for dw in &design.ddr_writes {
        for &root in &[dw.cond, dw.addr, dw.data] {
            for u in collect_cone(design, root, true) {
                if lane_node_sets[0].insert(u) { lane_work[0] += 1; }
            }
        }
    }

    // Build register fibers sorted by descending cone size (heaviest fibers placed first!)
    let mut reg_fibers: Vec<(usize, Vec<usize>, HashSet<usize>)> = design
        .regs
        .iter()
        .enumerate()
        .map(|(ri, r)| {
            let cone = collect_cone(design, r.next, true);
            let mut dep_regs = HashSet::new();
            for &u in &cone {
                for p in op32_preds(&design.nodes[u]) {
                    if let Op32::RegRead(rr) = design.nodes[p] { dep_regs.insert(rr); }
                }
            }
            if let Op32::RegRead(rr) = design.nodes[r.next] { dep_regs.insert(rr); }
            (ri, cone, dep_regs)
        })
        .collect();
    reg_fibers.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then_with(|| a.0.cmp(&b.0)));

    let mut reg_placed = vec![false; design.regs.len()];
    let mut reg_count_per_lane = vec![0usize; p_count];
    // !HEURISTIC!: Critical-path work floor + overload penalty keeps small designs compact while
    // spreading huge overlapping cones across idle lanes instead of piling them on one core.
    let crit_floor = (design.stats.crit_depth_after * h_alu)
        .min(design.stats.after_lut3_pack / 2);
    let balance_cap = ((design.stats.after_lut3_pack / p_count.max(1)) * 5 / 4)
        .max(crit_floor)
        .max(96);
    for (ri, cone, dep_regs) in &reg_fibers {
        let allowed = &inst_lanes[design.regs[*ri].instance.min(instances - 1)];
        let mut best_lane = allowed[0];
        let mut best_score = usize::MAX;
        let placed_deps = dep_regs.iter().filter(|&&dr| reg_placed[dr]).count();
        for &l in allowed {
            if reg_count_per_lane[l] >= RF_USABLE_SLOTS.saturating_sub(192) {
                continue;
            }
            let marginal = cone.iter().filter(|u| !lane_node_sets[l].contains(u)).count();
            let same_lane_deps = dep_regs
                .iter()
                .filter(|&&dr| reg_placed[dr] && reg_owner[dr] == l)
                .count();
            let remote_deps = placed_deps.saturating_sub(same_lane_deps);
            let new_work = lane_work[l] + marginal;
            let eff_work = new_work.max(crit_floor);
            let overload = new_work.saturating_sub(balance_cap);
            let score = eff_work * 4
                + overload * 10
                + marginal * 2
                + remote_deps * 3
                + reg_count_per_lane[l];
            if score < best_score {
                best_score = score;
                best_lane = l;
            }
        }
        reg_owner[*ri] = best_lane;
        reg_placed[*ri] = true;
        reg_count_per_lane[best_lane] += 1;
        for &u in cone {
            if lane_node_sets[best_lane].insert(u) {
                lane_work[best_lane] += 1;
            }
        }
    }

    // 3. Collect exact per-lane required local cones AND cross-lane transfers (`RegRead`, `IoIn`, `ArrLd`, `DdrLd`)!
    let mut lane_roots: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); p_count];
    for (ri, r) in design.regs.iter().enumerate() {
        lane_roots[reg_owner[ri]].insert(r.next);
    }
    let mut anchored_out_xfers: Vec<(usize, usize)> = Vec::new();
    for (oi, out) in design.outputs.iter().enumerate() {
        let anchor = if instances > 1 {
            inst_anchor[(oi / out_per_inst).min(instances - 1)]
        } else {
            0
        };
        for &n in out.val_nodes.iter().chain(out.xz_nodes.iter()) {
            lane_roots[anchor].insert(n);
            if anchor != 0 {
                anchored_out_xfers.push((anchor, n));
            }
        }
    }
    for (ti, &(c, _)) in design.traps.iter().enumerate() {
        let anchor = if instances > 1 {
            inst_anchor[(ti / trap_per_inst).min(instances - 1)]
        } else {
            0
        };
        lane_roots[anchor].insert(c);
        if anchor != 0 {
            anchored_out_xfers.push((anchor, c));
        }
    }
    for aw in &design.arr_writes {
        let own = *arr_owner.get(&aw.base).unwrap_or(&0);
        lane_roots[own].insert(aw.cond);
        lane_roots[own].insert(aw.addr);
        lane_roots[own].insert(aw.data);
    }
    for dw in &design.ddr_writes {
        lane_roots[0].insert(dw.cond);
        lane_roots[0].insert(dw.addr);
        lane_roots[0].insert(dw.data);
    }
    for (ni, op) in design.nodes.iter().enumerate() {
        match *op {
            Op32::ArrLd { base, addr, .. } => {
                let own = *arr_owner.get(&base).unwrap_or(&0);
                lane_roots[own].insert(ni);
                lane_roots[own].insert(addr);
            }
            Op32::DdrLd { addr, .. } => {
                lane_roots[0].insert(ni);
                lane_roots[0].insert(addr);
            }
            _ => {}
        }
    }

    // Build exact per-lane local computation DAG & cross-lane transfer list `(src_lane, dst_lane, node_id)`
    let mut lane_local_nodes: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); p_count];
    let mut cross_xfers: BTreeSet<(usize, usize, usize)> = BTreeSet::new(); // (src_lane, dst_lane, node_id)

    for l in 0..p_count {
        let mut visited = HashSet::new();
        let mut stack: Vec<usize> = lane_roots[l].iter().copied().collect();
        while let Some(u) = stack.pop() {
            if !visited.insert(u) { continue; }
            match design.nodes[u] {
                Op32::Const(_) => {
                    lane_local_nodes[l].insert(u);
                }
                Op32::RegRead(ri) => {
                    let owner = reg_owner[ri];
                    if owner != l {
                        cross_xfers.insert((owner, l, u));
                    }
                    lane_local_nodes[l].insert(u);
                }
                Op32::IoIn(_) => {
                    if l != 0 {
                        cross_xfers.insert((0, l, u));
                    }
                    lane_local_nodes[l].insert(u);
                }
                Op32::ArrLd { base, addr, .. } => {
                    let owner = *arr_owner.get(&base).unwrap_or(&0);
                    if owner != l {
                        cross_xfers.insert((owner, l, u));
                        lane_local_nodes[owner].insert(u);
                        lane_roots[owner].insert(u);
                    } else {
                        lane_local_nodes[l].insert(u);
                        if !visited.contains(&addr) { stack.push(addr); }
                    }
                }
                Op32::DdrLd { addr, .. } => {
                    if l != 0 {
                        cross_xfers.insert((0, l, u));
                        lane_local_nodes[0].insert(u);
                        lane_roots[0].insert(u);
                    } else {
                        lane_local_nodes[0].insert(u);
                        if !visited.contains(&addr) { stack.push(addr); }
                    }
                }
                _ => {
                    lane_local_nodes[l].insert(u);
                    for p in op32_preds(&design.nodes[u]) {
                        if !visited.contains(&p) { stack.push(p); }
                    }
                }
            }
        }
    }
    // Multi-instance: deliver non-zero instance outputs/traps from their sub-grid anchor -> Core 0!
    for (anchor, n) in anchored_out_xfers {
        lane_roots[0].insert(n);
        lane_local_nodes[0].insert(n);
        match design.nodes[n] {
            Op32::Const(_) | Op32::IoIn(_) | Op32::DdrLd { .. } => {}
            Op32::RegRead(ri) => {
                let own = reg_owner[ri];
                if own != 0 {
                    cross_xfers.insert((own, 0, n));
                }
            }
            Op32::ArrLd { base, .. } => {
                let own = *arr_owner.get(&base).unwrap_or(&0);
                if own != 0 {
                    cross_xfers.insert((own, 0, n));
                }
            }
            _ => {
                cross_xfers.insert((anchor, 0, n));
            }
        }
    }
    // Ensure any newly-added `ArrLd`/`DdrLd` on `owner` also pulled its `addr` cone onto `owner`
    for l in 0..p_count {
        let mut stack: Vec<usize> = lane_local_nodes[l].iter().copied().collect();
        let mut visited: HashSet<usize> = lane_local_nodes[l].iter().copied().collect();
        while let Some(u) = stack.pop() {
            if let Op32::ArrLd { base, addr, .. } = design.nodes[u] {
                if *arr_owner.get(&base).unwrap_or(&0) == l && visited.insert(addr) {
                    lane_local_nodes[l].insert(addr);
                    stack.push(addr);
                }
                continue;
            }
            if let Op32::DdrLd { addr, .. } = design.nodes[u] {
                if l == 0 && visited.insert(addr) {
                    lane_local_nodes[0].insert(addr);
                    stack.push(addr);
                }
                continue;
            }
            if matches!(design.nodes[u], Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_)) {
                continue;
            }
            // Skip remote nodes already received via `cross_xfers` (e.g. multi-instance outputs on Core 0)
            if cross_xfers.iter().any(|&(_s, d, nid)| d == l && nid == u) {
                continue;
            }
            for p in op32_preds(&design.nodes[u]) {
                if visited.insert(p) {
                    match design.nodes[p] {
                        Op32::RegRead(ri) if reg_owner[ri] != l => {
                            cross_xfers.insert((reg_owner[ri], l, p));
                            lane_local_nodes[l].insert(p);
                        }
                        Op32::IoIn(_) if l != 0 => {
                            cross_xfers.insert((0, l, p));
                            lane_local_nodes[l].insert(p);
                        }
                        Op32::ArrLd { base, .. } if *arr_owner.get(&base).unwrap_or(&0) != l => {
                            let own = *arr_owner.get(&base).unwrap_or(&0);
                            cross_xfers.insert((own, l, p));
                            lane_local_nodes[l].insert(p);
                        }
                        Op32::DdrLd { .. } if l != 0 => {
                            cross_xfers.insert((0, l, p));
                            lane_local_nodes[l].insert(p);
                        }
                        _ => {
                            lane_local_nodes[l].insert(p);
                            stack.push(p);
                        }
                    }
                }
            }
        }
    }

    // 3b. SVVP v3 Unified Shared-Cone Factoring + Exact-Bitset Vertical Branch Splitting!
    //     Two mathematically exact passes break the P = 32 -> 64 plateau cleanly:
    //       (1) Shared-Cone Factoring (Global De-Replication): when a large (>=32-op) shared
    //           combinational sub-cone is redundantly duplicated across multiple heavy lanes,
    //           compute it ONCE on one lane and multicast its boundary wire(s) over the torus.
    //           Small shared cones (<32 ops) remain replicated per RepCut to avoid hop latency.
    //       (2) Exact-Bitset Vertical Parallel Branch Splitting: computes exact `bwd_bits` &
    //           `fwd_bits` on the heaviest lane and offloads single-wire or multi-branch cuts
    //           with small `|FWD(F_B)|` to a low-load upstream neighbor ONLY when exact parallel
    //           wall-clock time strictly improves (never makes serial horizontal cuts!).
    let mut remote_rx: Vec<HashSet<usize>> = vec![HashSet::new(); p_count];
    let mut remote_src: Vec<HashMap<usize, usize>> = vec![HashMap::new(); p_count];
    for &(src, dst, nid) in &cross_xfers {
        remote_rx[dst].insert(nid);
        remote_src[dst].insert(nid, src);
    }

    if cfg.enable_cone_split && p_count > 1 {
        let is_comb_op = |u: usize| -> bool {
            !matches!(
                design.nodes[u],
                Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) | Op32::ArrLd { .. } | Op32::DdrLd { .. }
            )
        };
        let is_local_comb = |l: usize, u: usize, rx: &[HashSet<usize>]| -> bool {
            !rx[l].contains(&u) && is_comb_op(u)
        };

        let bidir_x = cfg.bidir_x && gx > 2;
        let bidir_y = cfg.bidir_y && gy > 2;
        let hops_between = |src: usize, dst: usize| -> usize {
            let dxe = ((dst % gx) + gx - (src % gx)) % gx;
            let dx = if bidir_x { dxe.min(gx - dxe) } else { dxe };
            let dys = ((dst / gx) + gy - (src / gx)) % gy;
            let dy = if bidir_y { dys.min(gy - dys) } else { dys };
            dx + dy
        };

        // Global topological potential `Phi(lane, nid) = (nid, remote_rx[lane].contains(nid))`
        // strictly increases on EVERY local edge (`p < u`) AND every cross-lane transfer
        // (`(src, u, 0) -> (dst, u, 1)`), so ANY partition where each `cross_xfers` producer
        // computes `nid` locally (`!remote_rx[src].contains(nid)`) is mathematically guaranteed
        // cycle-free — even with bidirectional / all-to-all multi-round exchange across all lanes!

        let mut comb_cnt: Vec<usize> = (0..p_count)
            .map(|l| {
                lane_local_nodes[l]
                    .iter()
                    .filter(|&&u| is_local_comb(l, u, &remote_rx))
                    .count()
            })
            .collect();

        // Exact dead-node & dead-`remote_rx` pruner for lane `l`
        let prune_lane = |l: usize,
                          lane_roots: &[BTreeSet<usize>],
                          lane_local_nodes: &mut [BTreeSet<usize>],
                          remote_rx: &mut [HashSet<usize>],
                          remote_src: &mut [HashMap<usize, usize>],
                          cross_xfers: &mut BTreeSet<(usize, usize, usize)>,
                          comb_cnt: &mut [usize]| {
            let mut live: BTreeSet<usize> = BTreeSet::new();
            let mut stk: Vec<usize> = lane_roots[l].iter().copied().collect();
            for &(src, _dst, nid) in cross_xfers.iter() {
                if src == l {
                    stk.push(nid);
                }
            }
            while let Some(u) = stk.pop() {
                if !live.insert(u) {
                    continue;
                }
                if remote_rx[l].contains(&u) {
                    continue;
                }
                match design.nodes[u] {
                    Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) => {}
                    Op32::ArrLd { base, addr, .. } => {
                        if *arr_owner.get(&base).unwrap_or(&0) == l && !live.contains(&addr) {
                            stk.push(addr);
                        }
                    }
                    Op32::DdrLd { addr, .. } => {
                        if l == 0 && !live.contains(&addr) {
                            stk.push(addr);
                        }
                    }
                    _ => {
                        for p in op32_preds(&design.nodes[u]) {
                            if !live.contains(&p) {
                                stk.push(p);
                            }
                        }
                    }
                }
            }
            let dead_rx: Vec<usize> = remote_rx[l]
                .iter()
                .copied()
                .filter(|nid| !live.contains(nid))
                .collect();
            for nid in dead_rx {
                remote_rx[l].remove(&nid);
                if let Some(src_l) = remote_src[l].remove(&nid) {
                    cross_xfers.remove(&(src_l, l, nid));
                }
            }
            lane_local_nodes[l] = live;
            comb_cnt[l] = lane_local_nodes[l]
                .iter()
                .filter(|&&v| is_local_comb(l, v, remote_rx))
                .count();
        };

        // Helper: install downward-closed local comb cone `cone` (from `src_lane`) onto `dst_lane`
        let install_cone_on_lane = |dst_lane: usize,
                                    src_lane: usize,
                                    cone: &HashSet<usize>,
                                    lane_roots: &mut [BTreeSet<usize>],
                                    lane_local_nodes: &mut [BTreeSet<usize>],
                                    remote_rx: &mut [HashSet<usize>],
                                    remote_src: &mut [HashMap<usize, usize>],
                                    cross_xfers: &mut BTreeSet<(usize, usize, usize)>| {
            for &nid in cone {
                lane_local_nodes[dst_lane].insert(nid);
            }
            let mut ext_leaves: BTreeSet<usize> = BTreeSet::new();
            for &nid in cone {
                for p in op32_preds(&design.nodes[nid]) {
                    if !cone.contains(&p) {
                        ext_leaves.insert(p);
                    }
                }
            }
            for &p in &ext_leaves {
                if lane_local_nodes[dst_lane].contains(&p) {
                    continue;
                }
                match design.nodes[p] {
                    Op32::Const(_) => {
                        lane_local_nodes[dst_lane].insert(p);
                    }
                    Op32::RegRead(ri) => {
                        lane_local_nodes[dst_lane].insert(p);
                        let own = reg_owner[ri];
                        if own != dst_lane {
                            remote_rx[dst_lane].insert(p);
                            remote_src[dst_lane].insert(p, own);
                            cross_xfers.insert((own, dst_lane, p));
                        }
                    }
                    Op32::IoIn(_) => {
                        lane_local_nodes[dst_lane].insert(p);
                        if dst_lane != 0 {
                            remote_rx[dst_lane].insert(p);
                            remote_src[dst_lane].insert(p, 0);
                            cross_xfers.insert((0, dst_lane, p));
                        }
                    }
                    Op32::ArrLd { base, .. } => {
                        lane_local_nodes[dst_lane].insert(p);
                        let own = *arr_owner.get(&base).unwrap_or(&0);
                        if own != dst_lane {
                            remote_rx[dst_lane].insert(p);
                            remote_src[dst_lane].insert(p, own);
                            cross_xfers.insert((own, dst_lane, p));
                        }
                    }
                    Op32::DdrLd { .. } => {
                        lane_local_nodes[dst_lane].insert(p);
                        if dst_lane != 0 {
                            remote_rx[dst_lane].insert(p);
                            remote_src[dst_lane].insert(p, 0);
                            cross_xfers.insert((0, dst_lane, p));
                        }
                    }
                    _ if remote_rx[src_lane].contains(&p) => {
                        lane_local_nodes[dst_lane].insert(p);
                        if let Some(&orig_src) = remote_src[src_lane].get(&p) {
                            if orig_src != dst_lane {
                                remote_rx[dst_lane].insert(p);
                                remote_src[dst_lane].insert(p, orig_src);
                                cross_xfers.insert((orig_src, dst_lane, p));
                                lane_roots[orig_src].insert(p);
                            }
                        }
                    }
                    _ => unreachable!("Downward-closed cone cannot depend on uncaptured local node"),
                }
            }
        };

        // Precompute exact `O(V)` static ASAP depth & reverse height (in clock cycles) so Shared-DAG
        // Min-Cut Partitioning never stretches critical-path-bound circuits while aggressively
        // deduplicating compute-bound circuits!
        let n_nodes = design.nodes.len();
        let mut g_succs: Vec<Vec<usize>> = vec![Vec::new(); n_nodes];
        let mut asap_d: Vec<usize> = vec![0usize; n_nodes];
        for (i, op) in design.nodes.iter().enumerate() {
            let mut max_p = 0usize;
            for p in op32_preds(op) {
                g_succs[p].push(i);
                max_p = max_p.max(asap_d[p]);
            }
            let lat = match *op {
                Op32::MulLo(_, _) | Op32::MulHi(_, _) => h_mul,
                Op32::ArrLd { .. } => h_arr,
                Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) | Op32::DdrLd { .. } => 0,
                _ => h_alu,
            };
            asap_d[i] = max_p + lat;
        }
        let mut rem_h: Vec<usize> = vec![0usize; n_nodes];
        for i in (0..n_nodes).rev() {
            let mut max_s = 0usize;
            for &s in &g_succs[i] {
                let lat = match design.nodes[s] {
                    Op32::MulLo(_, _) | Op32::MulHi(_, _) => h_mul,
                    Op32::ArrLd { .. } => h_arr,
                    Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) | Op32::DdrLd { .. } => 0,
                    _ => h_alu,
                };
                max_s = max_s.max(rem_h[s] + lat);
            }
            rem_h[i] = max_s;
        }

        // !HEURISTIC!: Only split/factor when lanes exceed the critical-path floor or carry significant
        // cross-lane duplication, guaranteeing zero overhead on small/critical-path-bound DUTs.
        let total_unique_ops = design.stats.after_lut3_pack.max(1);
        let target_work = ((total_unique_ops / p_count) * 21 / 20)
            .max(design.stats.crit_depth_after * h_alu)
            .max(96);

        // Two-round Unified Shared-DAG Min-Cut (`Dedup -> Vertical Split -> Dedup`):
        // Round 0 eliminates initial cross-fiber duplication, then Pass 3b-2 splits heavy cones onto
        // light/empty lanes; Round 1 immediately deduplicates any shared sub-cones exposed or cloned
        // across split lanes by Pass 3b-2!
        for dedup_round in 0..2 {
        // ---- Pass 3b-1: Global Fanout-Aware Shared-DAG Min-Cut Partitioning ----
        // Eliminates symmetric & asymmetric cone duplication across up to 128 lanes:
        // picks the lightest acyclic owner (zero added compute when already a sharer!) and converts
        // all other sharers into torus multicast consumers whenever `(k-1)*shared_ops` beats
        // logarithmic multicast overhead AND critical-path slack (`asap_d + mcast_lat + rem_h <= max_comb`) holds.
        if p_count <= 128 {
            let mut factored_nodes: HashSet<usize> = HashSet::new();
            let mut cone_stamp: Vec<u32> = vec![0u32; n_nodes];
            let mut cur_stamp: u32 = 0;
            let mut share_mask: Vec<u128> = vec![0u128; n_nodes];
            let mut rx_mask: Vec<u128> = vec![0u128; n_nodes];
            let mut send_out_cnt: Vec<usize> = vec![0usize; p_count];
            for l in 0..p_count {
                let bit = 1u128 << l;
                for &u in &lane_local_nodes[l] {
                    if is_local_comb(l, u, &remote_rx) {
                        share_mask[u] |= bit;
                    }
                }
                for &u in &remote_rx[l] {
                    rx_mask[u] |= bit;
                }
            }
            // Compact active-shared list (`share_mask[v].count_ones() >= 2`): shrinks monotonically
            // as shared cones are deduplicated, making large-SoC factoring `5x-10x` faster!
            let mut shared_pool: Vec<usize> = (0..n_nodes)
                .filter(|&v| share_mask[v].count_ones() >= 2)
                .collect();
            let mut in_pool: Vec<bool> = (0..n_nodes)
                .map(|v| share_mask[v].count_ones() >= 2)
                .collect();
            let max_factor_iters = (p_count * 32).clamp(512, 2048);
            let mut cone_vec: Vec<usize> = Vec::new();
            let mut stk: Vec<usize> = Vec::new();
            for _f_iter in 0..max_factor_iters {
                let max_comb = comb_cnt.iter().copied().max().unwrap_or(0);
                if max_comb <= target_work
                    || (dedup_round > 0 && max_comb <= design.stats.crit_depth_after * h_alu * 2)
                {
                    break;
                }
                let total_comb: usize = comb_cnt.iter().sum();
                let dup_x100 = total_comb * 100 / total_unique_ops;
                let mut heavy_mask = 0u128;
                for l in 0..p_count {
                    if comb_cnt[l] > target_work || (dup_x100 > 104 && comb_cnt[l] * 5 >= max_comb * 3) {
                        heavy_mask |= 1u128 << l;
                    }
                }
                if heavy_mask == 0 {
                    break;
                }
                shared_pool.retain(|&v| {
                    let keep = share_mask[v].count_ones() >= 2 && !factored_nodes.contains(&v);
                    if !keep {
                        in_pool[v] = false;
                    }
                    keep
                });
                let mut cands: Vec<(usize, u128, u32, u32)> = Vec::new();
                for &v in &shared_pool {
                    let m = share_mask[v];
                    let k_all = m.count_ones();
                    if k_all < 2
                        || (m & heavy_mask) == 0
                        || ddr_phase1_protected.contains(&v)
                    {
                        continue;
                    }
                    let is_boundary = g_succs[v].iter().all(|&w| share_mask[w] != m);
                    if is_boundary {
                        cands.push((v, m, (m & heavy_mask).count_ones(), k_all));
                    }
                }
                if cands.is_empty() {
                    break;
                }
                let sorted_inst_lanes: Vec<Vec<usize>> = inst_lanes
                    .iter()
                    .map(|ls| {
                        let mut v = ls.clone();
                        v.sort_by_key(|&l| (comb_cnt[l], send_out_cnt[l], l));
                        v
                    })
                    .collect();
                let mut best_factor: Option<(isize, usize, usize, usize, Vec<usize>, Vec<usize>)> = None;
                cands.sort_by(|a, b| b.2.cmp(&a.2).then_with(|| b.3.cmp(&a.3)).then_with(|| b.0.cmp(&a.0)));
                let slack_budget = max_comb.max(target_work);
                for &(v, m, _, _) in cands.iter().take(128) {
                    let sharers: Vec<usize> = (0..p_count).filter(|&l| (m >> l) & 1 != 0).collect();
                    let ref_l = *sharers.iter().min_by_key(|&&l| (comb_cnt[l], send_out_cnt[l], l)).unwrap();
                    let inst_k = lane_inst[ref_l];
                    if sharers.iter().any(|&l| lane_inst[l] != inst_k) {
                        continue;
                    }
                    let ref_bit = 1u128 << ref_l;
                    cur_stamp = cur_stamp.wrapping_add(1);
                    if cur_stamp == 0 {
                        cone_stamp.fill(0);
                        cur_stamp = 1;
                    }
                    cone_vec.clear();
                    stk.clear();
                    stk.push(v);
                    let mut has_protected = false;
                    let mut cone_rx_union = 0u128;
                    let mut shared_ops = 0usize;
                    while let Some(x) = stk.pop() {
                        if (share_mask[x] & ref_bit) == 0 || cone_stamp[x] == cur_stamp {
                            continue;
                        }
                        cone_stamp[x] = cur_stamp;
                        cone_vec.push(x);
                        cone_rx_union |= rx_mask[x];
                        if (share_mask[x] & m).count_ones() >= 2 {
                            shared_ops += 1;
                        }
                        if ddr_phase1_protected.contains(&x) {
                            has_protected = true;
                        }
                        for p in op32_preds(&design.nodes[x]) {
                            if (share_mask[p] & ref_bit) != 0 && cone_stamp[p] != cur_stamp {
                                stk.push(p);
                            }
                        }
                    }
                    let csz = cone_vec.len();
                    if has_protected || csz < 4 {
                        continue;
                    }
                    // Every lane in `sharers` ALREADY computes `v` locally: neither choosing an owner
                    // in `sharers` nor pruning `v`'s cone off a consumer in `sharers` calls
                    // `install_cone_on_lane`, so `cone_rx_union` ONLY restricts external non-sharer owners!
                    let mut eligible: Vec<usize> = sharers.clone();
                    // !HEURISTIC!: When compute work dominates critical depth (`max_comb > 3 * crit_depth * h_alu`),
                    // torus transit is 100% hidden so `OP_SEND` costs only 1 issue slot (`min_csz = 3..4`);
                    // on depth-constrained DUTs, require larger cones to protect critical-path latency.
                    let compute_bound = max_comb > design.stats.crit_depth_after * h_alu * 3;
                    let min_csz = if compute_bound {
                        if eligible.len() >= 3 { 3 } else { 4 }
                    } else {
                        24
                    };
                    if shared_ops < min_csz {
                        continue;
                    }
                    // Evaluate owner candidates: check lightest sharers (`add_c == 0`!) first, plus
                    // significantly lighter external lanes in the same instance sub-grid!
                    let mut best_owner: Option<(usize, usize, usize, usize)> = None; // (score, lane, new_work, add_c)
                    for &cand_l in &sharers {
                        let nw = comb_cnt[cand_l];
                        let avg_h = eligible
                            .iter()
                            .filter(|&&hl| hl != cand_l)
                            .map(|&hl| hops_between(cand_l, hl))
                            .sum::<usize>()
                            / (eligible.len() - 1).max(1);
                        let score = nw * 2 + send_out_cnt[cand_l] * 3 + avg_h * cfg.torus_hop_lat;
                        if best_owner.map_or(true, |bo| score < bo.0) {
                            best_owner = Some((score, cand_l, nw, 0));
                        }
                    }
                    let best_sharer_nw = best_owner.map(|bo| bo.2).unwrap_or(max_comb);
                    for &cand_l in &sorted_inst_lanes[inst_k] {
                        if comb_cnt[cand_l] + 8 >= best_sharer_nw {
                            break;
                        }
                        if ((m >> cand_l) & 1) != 0 || ((cone_rx_union >> cand_l) & 1) != 0 {
                            continue;
                        }
                        let cand_bit = 1u128 << cand_l;
                        let add_c = cone_vec
                            .iter()
                            .filter(|&&u| (share_mask[u] & cand_bit) == 0)
                            .count();
                        let nw = comb_cnt[cand_l] + add_c;
                        if nw + 8 >= max_comb {
                            continue;
                        }
                        let avg_h = eligible
                            .iter()
                            .filter(|&&hl| hl != cand_l)
                            .map(|&hl| hops_between(cand_l, hl))
                            .sum::<usize>()
                            / eligible.len().max(1);
                        let score = nw * 2 + add_c + send_out_cnt[cand_l] * 3 + avg_h * cfg.torus_hop_lat;
                        if best_owner.map_or(true, |bo| score < bo.0) {
                            best_owner = Some((score, cand_l, nw, add_c));
                        }
                    }
                    let Some((_, owner, owner_new_work, owner_add_c)) = best_owner else {
                        continue;
                    };
                    if owner_new_work > max_comb {
                        continue;
                    }
                    eligible.retain(|&l| l != owner && ((heavy_mask >> l) & 1) != 0);
                    if eligible.is_empty() {
                        continue;
                    }
                    // Critical-path slack check: logarithmic torus multicast must fit inside `slack_budget`!
                    let max_h = eligible
                        .iter()
                        .map(|&hl| hops_between(owner, hl))
                        .max()
                        .unwrap_or(1)
                        .max(1);
                    let mcast_stages = (eligible.len().ilog2() as usize).min(3);
                    let mcast_lat = (max_h.min((gx / 2 + gy / 2).max(1)) + mcast_stages) * cfg.torus_hop_lat + 2;
                    if asap_d[v] + mcast_lat + rem_h[v] > slack_budget {
                        continue;
                    }
                    let gain = (shared_ops * eligible.len()) as isize - (owner_add_c * 2) as isize - (eligible.len() as isize);
                    if gain <= 0 {
                        continue;
                    }
                    if best_factor.as_ref().map_or(true, |bf| gain > bf.0) {
                        best_factor = Some((gain, v, owner, ref_l, eligible, cone_vec.clone()));
                    }
                }
                let Some((_, v, owner, ref_l, consumers, cone_items)) = best_factor else {
                    break;
                };
                let cone: HashSet<usize> = cone_items.into_iter().collect();
                factored_nodes.insert(v);

                let mut touched_lanes: Vec<usize> = Vec::with_capacity(consumers.len() + 1);
                // Clear old mask bits for `owner` and `consumers` before mutation
                let clear_lane_masks = |l: usize,
                                        lane_local_nodes: &[BTreeSet<usize>],
                                        remote_rx: &[HashSet<usize>],
                                        share_mask: &mut [u128],
                                        rx_mask: &mut [u128]| {
                    let clr = !(1u128 << l);
                    for &u in &lane_local_nodes[l] {
                        share_mask[u] &= clr;
                    }
                    for &u in &remote_rx[l] {
                        rx_mask[u] &= clr;
                    }
                };
                let set_lane_masks = |l: usize,
                                      lane_local_nodes: &[BTreeSet<usize>],
                                      remote_rx: &[HashSet<usize>],
                                      share_mask: &mut [u128],
                                      rx_mask: &mut [u128]| {
                    let bit = 1u128 << l;
                    for &u in &lane_local_nodes[l] {
                        if is_local_comb(l, u, remote_rx) {
                            share_mask[u] |= bit;
                        }
                    }
                    for &u in &remote_rx[l] {
                        rx_mask[u] |= bit;
                    }
                };

                if !lane_local_nodes[owner].contains(&v) || !is_local_comb(owner, v, &remote_rx) {
                    clear_lane_masks(owner, &lane_local_nodes, &remote_rx, &mut share_mask, &mut rx_mask);
                    install_cone_on_lane(
                        owner,
                        ref_l,
                        &cone,
                        &mut lane_roots,
                        &mut lane_local_nodes,
                        &mut remote_rx,
                        &mut remote_src,
                        &mut cross_xfers,
                    );
                    comb_cnt[owner] = lane_local_nodes[owner]
                        .iter()
                        .filter(|&&x| is_local_comb(owner, x, &remote_rx))
                        .count();
                    touched_lanes.push(owner);
                }
                lane_roots[owner].insert(v);
                send_out_cnt[owner] += 1;
                for l in consumers {
                    clear_lane_masks(l, &lane_local_nodes, &remote_rx, &mut share_mask, &mut rx_mask);
                    lane_local_nodes[l].insert(v);
                    remote_rx[l].insert(v);
                    remote_src[l].insert(v, owner);
                    cross_xfers.insert((owner, l, v));
                    let old_out: Vec<usize> = cross_xfers
                        .iter()
                        .filter(|&&(s, _d, nid)| s == l && nid == v)
                        .map(|&(_s, d, _nid)| d)
                        .collect();
                    for z in old_out {
                        cross_xfers.remove(&(l, z, v));
                        if z == owner {
                            remote_rx[owner].remove(&v);
                            remote_src[owner].remove(&v);
                            if !touched_lanes.contains(&owner) {
                                clear_lane_masks(owner, &lane_local_nodes, &remote_rx, &mut share_mask, &mut rx_mask);
                                touched_lanes.push(owner);
                            }
                        } else {
                            cross_xfers.insert((owner, z, v));
                            remote_src[z].insert(v, owner);
                        }
                    }
                    prune_lane(
                        l,
                        &lane_roots,
                        &mut lane_local_nodes,
                        &mut remote_rx,
                        &mut remote_src,
                        &mut cross_xfers,
                        &mut comb_cnt,
                    );
                    touched_lanes.push(l);
                }
                for l in touched_lanes {
                    set_lane_masks(l, &lane_local_nodes, &remote_rx, &mut share_mask, &mut rx_mask);
                    for &u in &lane_local_nodes[l] {
                        if !in_pool[u] && share_mask[u].count_ones() >= 2 && !factored_nodes.contains(&u) {
                            in_pool[u] = true;
                            shared_pool.push(u);
                        }
                    }
                }
            }
        }

        // ---- Pass 3b-2: Fast Vertical Parallel Branch Splitting ----
        // For small lanes (`m <= 768`), uses exact `O(m^2/64)` bitsets; for large lanes (`m > 768`),
        // uses fast `O(m)` fractional cone/fwd estimators + linear DFS on shortlisted cuts (`>100x` faster!).
        // !HEURISTIC!: Bounded split budget & top-10 target lane scan on large DAGs.
        let max_splits = if dedup_round == 0 {
            (p_count * 6).min(384)
        } else {
            (p_count * 3).min(192)
        };
        let mut unsplit_lanes: HashSet<usize> = HashSet::new();
        let mut n_offload_ops: Vec<usize> = vec![0usize; p_count];
        for _split_iter in 0..max_splits {
            let Some((heavy_l, heavy_ops)) = comb_cnt
                .iter()
                .enumerate()
                .filter(|&(l, _)| !unsplit_lanes.contains(&l))
                .max_by_key(|&(_, &cnt)| cnt)
                .map(|(l, &c)| (l, c))
            else {
                break;
            };
            if heavy_ops <= target_work || heavy_ops < 160 {
                break;
            }

            // Collect exact local combinational nodes of `heavy_l` in topological order (`0..m`)
            let local_vec: Vec<usize> = lane_local_nodes[heavy_l]
                .iter()
                .copied()
                .filter(|&u| is_local_comb(heavy_l, u, &remote_rx))
                .collect();
            let m = local_vec.len();
            if m < 160 {
                unsplit_lanes.insert(heavy_l);
                continue;
            }
            let mut nid_to_idx: HashMap<usize, usize> = HashMap::with_capacity(m * 2);
            for (i, &nid) in local_vec.iter().enumerate() {
                nid_to_idx.insert(nid, i);
            }

            // Collect sinks on `heavy_l`
            let mut sinks: BTreeSet<usize> = BTreeSet::new();
            for &r in &lane_roots[heavy_l] {
                if nid_to_idx.contains_key(&r) {
                    sinks.insert(r);
                }
            }
            for &(src, _dst, nid) in &cross_xfers {
                if src == heavy_l && nid_to_idx.contains_key(&nid) {
                    sinks.insert(nid);
                }
            }
            for &u in &lane_local_nodes[heavy_l] {
                match design.nodes[u] {
                    Op32::ArrLd { base, addr, .. } => {
                        if *arr_owner.get(&base).unwrap_or(&0) == heavy_l && nid_to_idx.contains_key(&addr) {
                            sinks.insert(addr);
                        }
                    }
                    Op32::DdrLd { addr, .. } => {
                        if heavy_l == 0 && nid_to_idx.contains_key(&addr) {
                            sinks.insert(addr);
                        }
                    }
                    _ => {}
                }
            }
            if sinks.is_empty() {
                unsplit_lanes.insert(heavy_l);
                continue;
            }

            // Build local adjacency and topological order in `O(m)`
            let mut l_preds: Vec<Vec<usize>> = vec![Vec::new(); m];
            let mut l_succs: Vec<Vec<usize>> = vec![Vec::new(); m];
            for (i, &nid) in local_vec.iter().enumerate() {
                for p in op32_preds(&design.nodes[nid]) {
                    if let Some(&pi) = nid_to_idx.get(&p) {
                        l_preds[i].push(pi);
                        l_succs[pi].push(i);
                    }
                }
            }
            let mut indeg = vec![0usize; m];
            for i in 0..m {
                indeg[i] = l_preds[i].len();
            }
            let mut topo = Vec::with_capacity(m);
            let mut q: std::collections::VecDeque<usize> = (0..m).filter(|&i| indeg[i] == 0).collect();
            while let Some(i) = q.pop_front() {
                topo.push(i);
                for &s in &l_succs[i] {
                    indeg[s] -= 1;
                    if indeg[s] == 0 {
                        q.push_back(s);
                    }
                }
            }

            // Always compute exact `O(m)` `depth_dn` and `depth_up`
            let mut depth_dn: Vec<usize> = vec![0; m];
            for &i in &topo {
                let lat = match design.nodes[local_vec[i]] {
                    Op32::MulLo(_, _) | Op32::MulHi(_, _) => h_mul,
                    _ => h_alu,
                };
                let mut d = 0usize;
                for &pi in &l_preds[i] {
                    d = d.max(depth_dn[pi]);
                }
                depth_dn[i] = d + lat;
            }
            let mut depth_up: Vec<usize> = vec![0; m];
            for &i in topo.iter().rev() {
                let mut d = 0usize;
                for &si in &l_succs[i] {
                    let s_lat = match design.nodes[local_vec[si]] {
                        Op32::MulLo(_, _) | Op32::MulHi(_, _) => h_mul,
                        _ => h_alu,
                    };
                    d = d.max(depth_up[si] + s_lat);
                }
                depth_up[i] = d;
            }

            // Pre-rank top 10 lightest valid target lanes once per split iteration (avoids scanning all 64!)
            let inst_k = lane_inst[heavy_l];
            let mut target_lanes: Vec<usize> = inst_lanes[inst_k]
                .iter()
                .copied()
                .filter(|&nl| nl != heavy_l)
                .collect();
            target_lanes.sort_by_key(|&nl| (comb_cnt[nl], hops_between(nl, heavy_l), nl));
            if target_lanes.len() > 10 {
                target_lanes.truncate(10);
            }
            let min_target_w = target_lanes.first().map(|&nl| comb_cnt[nl]).unwrap_or(m);
            if min_target_w + 32 >= m {
                unsplit_lanes.insert(heavy_l);
                continue;
            }
            // Exact load-balancing target cut size (`(heavy - lightest) / 2`) so cuts actually fit
            // inside the lightest lane's headroom instead of only testing oversized `m/2` cuts!
            let goal_sz = ((m - min_target_w) / 2).clamp(24, m * 55 / 100);

            let mut cand_cuts: Vec<Vec<usize>> = Vec::new();
            let use_exact_bitsets = m <= 768;
            let mut bwd_bits: Vec<Vec<u64>> = Vec::new();
            let mut fwd_bits: Vec<Vec<u64>> = Vec::new();
            let words = (m + 63) / 64;

            if use_exact_bitsets {
                bwd_bits = vec![vec![0u64; words]; m];
                for &i in &topo {
                    bwd_bits[i][i / 64] |= 1u64 << (i % 64);
                    for &pi in &l_preds[i] {
                        let (dst_b, src_b) = if i > pi {
                            let (a, b) = bwd_bits.split_at_mut(i);
                            (&mut b[0], &a[pi])
                        } else {
                            let (a, b) = bwd_bits.split_at_mut(pi);
                            (&mut a[i], &b[0])
                        };
                        for w in 0..words {
                            dst_b[w] |= src_b[w];
                        }
                    }
                }
                fwd_bits = vec![vec![0u64; words]; m];
                for &i in topo.iter().rev() {
                    fwd_bits[i][i / 64] |= 1u64 << (i % 64);
                    for &si in &l_succs[i] {
                        let (dst_f, src_f) = if i > si {
                            let (a, b) = fwd_bits.split_at_mut(i);
                            (&mut b[0], &a[si])
                        } else {
                            let (a, b) = fwd_bits.split_at_mut(si);
                            (&mut a[i], &b[0])
                        };
                        for w in 0..words {
                            dst_f[w] |= src_f[w];
                        }
                    }
                }
                let popcnt = |bs: &[u64]| -> usize { bs.iter().map(|w| w.count_ones() as usize).sum() };
                let cone_sz: Vec<usize> = bwd_bits.iter().map(|b| popcnt(b)).collect();
                let fwd_sz: Vec<usize> = fwd_bits.iter().map(|f| popcnt(f)).collect();

                let mut single_cands: Vec<(isize, usize)> = Vec::new();
                for i in 0..m {
                    if cone_sz[i] >= 24 && cone_sz[i] <= goal_sz * 3 / 2 + 32 && fwd_sz[i] * 10 <= m * 7 {
                        let sc = (goal_sz as isize) * 2 - (cone_sz[i].abs_diff(goal_sz) as isize) * 2 - (fwd_sz[i] as isize);
                        single_cands.push((sc, i));
                    }
                }
                single_cands.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
                for &(_, i) in single_cands.iter().take(24) {
                    cand_cuts.push(vec![i]);
                }

                let mut cur_cb = vec![0u64; words];
                let mut cur_fwd = vec![0u64; words];
                let mut cur_fb: Vec<usize> = Vec::new();
                let mut cur_cb_cnt = 0usize;
                let mut cur_fwd_cnt = 0usize;
                for _step in 0..16 {
                    let mut best_next: Option<(usize, usize, usize, usize)> = None;
                    for i in 0..m {
                        if (cur_cb[i / 64] >> (i % 64)) & 1 != 0 { continue; }
                        if cone_sz[i] < 8 || fwd_sz[i] * 10 > m * 5 { continue; }
                        if cur_cb_cnt + cone_sz[i] > goal_sz * 3 / 2 + 32 && cur_cb_cnt >= goal_sz * 3 / 4 { continue; }
                        let mut add_b = 0usize;
                        let mut add_f = 0usize;
                        for w in 0..words {
                            add_b += (bwd_bits[i][w] & !cur_cb[w]).count_ones() as usize;
                            add_f += (fwd_bits[i][w] & !cur_fwd[w]).count_ones() as usize;
                        }
                        if add_b < 8 || cur_cb_cnt + add_b > (goal_sz * 3 / 2 + 32).min(m * 60 / 100) { continue; }
                        if cur_fwd_cnt + add_f > m * 50 / 100 { continue; }
                        let metric = (add_b * 100) / (1 + add_f * 2 + depth_up[i] / 2);
                        if best_next.as_ref().map_or(true, |bn| metric > bn.0) {
                            best_next = Some((metric, i, add_b, add_f));
                        }
                    }
                    let Some((_, best_i, add_b, add_f)) = best_next else { break; };
                    for w in 0..words {
                        cur_cb[w] |= bwd_bits[best_i][w];
                        cur_fwd[w] |= fwd_bits[best_i][w];
                    }
                    cur_cb_cnt += add_b;
                    cur_fwd_cnt += add_f;
                    cur_fb.push(best_i);
                    if cur_cb_cnt >= 24 {
                        cand_cuts.push(cur_fb.clone());
                    }
                    if cur_cb_cnt >= goal_sz { break; }
                }
            } else {
                // Fast `O(m)` fractional area-flow estimator (zero `O(m^2)` bitsets!)
                let mut est_cone = vec![1.0f32; m];
                for &i in &topo {
                    let mut sum = 1.0f32;
                    for &pi in &l_preds[i] {
                        let od = l_succs[pi].len().max(1) as f32;
                        sum += est_cone[pi] / od;
                    }
                    est_cone[i] = sum.min(m as f32);
                }
                let mut est_fwd = vec![1.0f32; m];
                for &i in topo.iter().rev() {
                    let mut sum = 1.0f32;
                    for &si in &l_succs[i] {
                        let id = l_preds[si].len().max(1) as f32;
                        sum += est_fwd[si] / id;
                    }
                    est_fwd[i] = sum.min(m as f32);
                }
                let mut single_cands: Vec<(isize, usize)> = Vec::new();
                for i in 0..m {
                    let cs = est_cone[i] as usize;
                    let fs = est_fwd[i] as usize;
                    if cs >= 24 && cs <= goal_sz * 2 + 48 && fs * 10 <= m * 7 {
                        let sc = (goal_sz as isize) * 2 - (cs.abs_diff(goal_sz) as isize) * 2 - (fs as isize);
                        single_cands.push((sc, i));
                    }
                }
                single_cands.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
                for &(_, i) in single_cands.iter().take(20) {
                    cand_cuts.push(vec![i]);
                }
                // Also shortlist individual sinks (`fwd_after == 0`!) whose cone fits in headroom!
                let mut sink_cands: Vec<(isize, usize)> = sinks
                    .iter()
                    .filter_map(|&snid| nid_to_idx.get(&snid).copied())
                    .filter(|&i| {
                        let cs = est_cone[i] as usize;
                        cs >= 24 && cs <= goal_sz * 2 + 64
                    })
                    .map(|i| (-((est_cone[i] as usize).abs_diff(goal_sz) as isize), i))
                    .collect();
                sink_cands.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
                for &(_, i) in sink_cands.iter().take(8) {
                    cand_cuts.push(vec![i]);
                }
                // Multi-branch greedy cut from top shallow-forward nodes (covers wide parallel trees!)
                let mut branch_cands: Vec<(usize, usize)> = (0..m)
                    .filter(|&i| (est_cone[i] as usize) >= 16 && (est_cone[i] as usize) <= goal_sz && (est_fwd[i] as usize) * 10 <= m * 4)
                    .map(|i| {
                        let score = ((est_cone[i] as usize) * 100) / (1 + (est_fwd[i] as usize) * 2 + depth_up[i] / 2);
                        (score, i)
                    })
                    .collect();
                branch_cands.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
                let mut picked = Vec::new();
                let mut acc_est = 0usize;
                for &(_, bi) in branch_cands.iter().take(48) {
                    picked.push(bi);
                    acc_est += est_cone[bi] as usize;
                    if picked.len() == 2 || picked.len() == 4 || picked.len() == 8 || picked.len() == 16 {
                        cand_cuts.push(picked.clone());
                    }
                    if acc_est >= goal_sz * 3 / 2 || picked.len() >= 16 {
                        break;
                    }
                }
            }

            // Evaluate candidate cuts with exact linear `O(m)` DFS!
            let mut best_split: Option<(usize, usize, Vec<usize>, HashSet<usize>, HashSet<usize>)> = None;
            let mut in_cb = vec![false; m];
            let mut in_fwd = vec![false; m];
            let mut retain_a = vec![false; m];
            let mut dfs_stk: Vec<usize> = Vec::with_capacity(256);

            for cut_idxs in cand_cuts {
                in_cb.fill(false);
                in_fwd.fill(false);
                let mut max_d_dn = 0usize;
                let mut max_d_up = 0usize;
                for &ci in &cut_idxs {
                    max_d_dn = max_d_dn.max(depth_dn[ci]);
                    max_d_up = max_d_up.max(depth_up[ci]);
                }
                if use_exact_bitsets {
                    for &ci in &cut_idxs {
                        for i in 0..m {
                            if (bwd_bits[ci][i / 64] >> (i % 64)) & 1 != 0 { in_cb[i] = true; }
                            if (fwd_bits[ci][i / 64] >> (i % 64)) & 1 != 0 { in_fwd[i] = true; }
                        }
                    }
                } else {
                    dfs_stk.clear();
                    for &ci in &cut_idxs {
                        if !in_cb[ci] { in_cb[ci] = true; dfs_stk.push(ci); }
                    }
                    while let Some(u) = dfs_stk.pop() {
                        for &pi in &l_preds[u] {
                            if !in_cb[pi] { in_cb[pi] = true; dfs_stk.push(pi); }
                        }
                    }
                    dfs_stk.clear();
                    for &ci in &cut_idxs {
                        if !in_fwd[ci] { in_fwd[ci] = true; dfs_stk.push(ci); }
                    }
                    while let Some(u) = dfs_stk.pop() {
                        for &si in &l_succs[u] {
                            if !in_fwd[si] { in_fwd[si] = true; dfs_stk.push(si); }
                        }
                    }
                }
                // Keep maximal non-dominated roots in `cut_idxs`
                let mut is_cut_root = vec![false; m];
                let mut fb_nids: Vec<usize> = Vec::with_capacity(cut_idxs.len());
                for &ci in &cut_idxs {
                    let dominated = l_succs[ci].iter().any(|&si| in_cb[si]);
                    if !dominated && !is_cut_root[ci] {
                        is_cut_root[ci] = true;
                        fb_nids.push(local_vec[ci]);
                    }
                }
                if fb_nids.is_empty() || fb_nids.len() > 28 {
                    continue;
                }

                // Exact `retain_a`: backward cone of `sinks` stopping at `is_cut_root`
                retain_a.fill(false);
                dfs_stk.clear();
                for &snid in &sinks {
                    if let Some(&si) = nid_to_idx.get(&snid) {
                        if !is_cut_root[si] && !retain_a[si] {
                            retain_a[si] = true;
                            dfs_stk.push(si);
                        }
                    }
                }
                while let Some(i) = dfs_stk.pop() {
                    for &pi in &l_preds[i] {
                        if !retain_a[pi] && !is_cut_root[pi] {
                            retain_a[pi] = true;
                            dfs_stk.push(pi);
                        }
                    }
                }

                let mut cb_cnt = 0usize;
                let mut rem_cnt = 0usize;
                let mut fwd_after = 0usize;
                let mut has_ddr_prot = false;
                for i in 0..m {
                    if in_cb[i] {
                        cb_cnt += 1;
                        if !retain_a[i] { rem_cnt += 1; }
                        if heavy_l == 0 && ddr_phase1_protected.contains(&local_vec[i]) {
                            has_ddr_prot = true;
                            break;
                        }
                    }
                    if retain_a[i] && in_fwd[i] {
                        fwd_after += 1;
                    }
                }
                if has_ddr_prot || rem_cnt < 24 {
                    continue;
                }
                let shared_cnt = cb_cnt - rem_cnt;
                // Never undo Pass 3b-1 deduplication by re-cloning large shared prefixes!
                if shared_cnt * 3 > rem_cnt {
                    continue;
                }
                let new_heavy = m - rem_cnt;

                // Materialize `c_b` & `remove_set` only after passing fast filters!
                let mut c_b: HashSet<usize> = HashSet::with_capacity(cb_cnt * 2);
                let mut remove_set: HashSet<usize> = HashSet::with_capacity(rem_cnt * 2);
                for i in 0..m {
                    if in_cb[i] {
                        let nid = local_vec[i];
                        c_b.insert(nid);
                        if !retain_a[i] { remove_set.insert(nid); }
                    }
                }

                for &n_lane in &target_lanes {
                    if c_b.iter().any(|u| remote_rx[n_lane].contains(u)) {
                        continue;
                    }
                    let add_n = c_b.iter().filter(|&&nid| !lane_local_nodes[n_lane].contains(&nid)).count();
                    let new_n_work = (comb_cnt[n_lane] + add_n).max(max_d_dn);
                    let ret_hops = hops_between(n_lane, heavy_l);
                    let ret_lat = ret_hops * cfg.torus_hop_lat + fb_nids.len();
                    // `xfer_height_boost` schedules offloaded cones FIRST at `pc = 0` on `n_lane`,
                    // so `f_b` arrives at `heavy_l` by `n_early_fin + ret_lat` while `n_lane`'s
                    // remaining unrelated work overlaps in parallel!
                    let n_early_fin = (n_offload_ops[n_lane] + add_n).max(max_d_dn);
                    let est_after = new_heavy
                        .max(new_n_work + ret_lat)
                        .max(n_early_fin + ret_lat + fwd_after.max(max_d_up));
                    if est_after + 16 < m {
                        let score = est_after * 4 + ret_lat + fb_nids.len() * 2 + shared_cnt / 2;
                        if best_split.as_ref().map_or(true, |bs| score < bs.0) {
                            best_split = Some((score, n_lane, fb_nids.clone(), c_b.clone(), remove_set.clone()));
                        }
                    }
                }
            }

            let Some((_, n_lane, f_b, c_b, remove_set)) = best_split else {
                unsplit_lanes.insert(heavy_l);
                continue;
            };

            // Commit the vertical split onto `n_lane`!
            install_cone_on_lane(
                n_lane,
                heavy_l,
                &c_b,
                &mut lane_roots,
                &mut lane_local_nodes,
                &mut remote_rx,
                &mut remote_src,
                &mut cross_xfers,
            );
            for &u in &f_b {
                if !remove_set.contains(&u) {
                    continue;
                }
                lane_roots[n_lane].insert(u);
                lane_local_nodes[heavy_l].insert(u);
                remote_rx[heavy_l].insert(u);
                remote_src[heavy_l].insert(u, n_lane);
                cross_xfers.insert((n_lane, heavy_l, u));

                let old_out: Vec<usize> = cross_xfers
                    .iter()
                    .filter(|&&(s, _d, nid)| s == heavy_l && nid == u)
                    .map(|&(_s, d, _nid)| d)
                    .collect();
                for dst_z in old_out {
                    cross_xfers.remove(&(heavy_l, dst_z, u));
                    if dst_z == n_lane {
                        remote_rx[n_lane].remove(&u);
                        remote_src[n_lane].remove(&u);
                    } else {
                        cross_xfers.insert((n_lane, dst_z, u));
                        remote_src[dst_z].insert(u, n_lane);
                    }
                }
            }
            prune_lane(
                heavy_l,
                &lane_roots,
                &mut lane_local_nodes,
                &mut remote_rx,
                &mut remote_src,
                &mut cross_xfers,
                &mut comb_cnt,
            );
            let old_n_cnt = comb_cnt[n_lane];
            comb_cnt[n_lane] = lane_local_nodes[n_lane]
                .iter()
                .filter(|&&v| is_local_comb(n_lane, v, &remote_rx))
                .count();
            n_offload_ops[n_lane] += comb_cnt[n_lane].saturating_sub(old_n_cnt);
        }
        } // end dedup_round
    }

    // 3c. 2D Torus Coordinate Placement (Wavefront + 2-Opt Swap Refinement)
    //     Eliminates backward wrap-around hops (`(x_dst - x_src) mod GX` on `8x8` = 28 cycles!)
    //     that caused P=48 -> P=64 regressions when consumers landed upstream of their producers.
    //     // !HEURISTIC!: Evaluates exact directed weighted hop cost on both identity and wavefront
    //     initial placements, refines via steepest-descent pairwise 2-opt swaps (keeping lane 0
    //     and multi-instance sub-grid boundaries fixed), and commits the lowest-cost bijection.
    if cfg.enable_torus_opt && p_count > 1 && !cross_xfers.is_empty() {
        let lane_comb_w: Vec<usize> = (0..p_count)
            .map(|l| {
                lane_local_nodes[l]
                    .iter()
                    .filter(|&&u| {
                        !remote_rx[l].contains(&u)
                            && !matches!(
                                design.nodes[u],
                                Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) | Op32::ArrLd { .. } | Op32::DdrLd { .. }
                            )
                    })
                    .count()
            })
            .collect();
        let max_cw = lane_comb_w.iter().copied().max().unwrap_or(1).max(1);

        let bidir_x = cfg.bidir_x && gx > 2;
        let bidir_y = cfg.bidir_y && gy > 2;
        // Aggregate criticality-weighted directed edges `(src, dst) -> weight`
        let mut edge_w: HashMap<(usize, usize), usize> = HashMap::new();
        for &(s, d, nid) in &cross_xfers {
            if s == d { continue; }
            let crit_mult = if lane_comb_w[s] * 4 >= max_cw * 3 || lane_comb_w[d] * 4 >= max_cw * 3 { 2 } else { 1 };
            let base_w = match design.nodes[nid] {
                Op32::RegRead(_) => crit_mult,
                Op32::IoIn(_) => 2 * crit_mult,
                Op32::ArrLd { .. } | Op32::DdrLd { .. } => 5 * crit_mult,
                _ => 6 * crit_mult,
            };
            *edge_w.entry((s, d)).or_insert(0) += base_w;
        }
        let mut adj_out: Vec<Vec<(usize, usize)>> = vec![Vec::new(); p_count];
        let mut adj_in: Vec<Vec<(usize, usize)>> = vec![Vec::new(); p_count];
        for (&(s, d), &w) in &edge_w {
            adj_out[s].push((d, w));
            adj_in[d].push((s, w));
        }

        let hop_weight = cfg.torus_hop_lat.max(1);
        let hop_cost = |pu: usize, pv: usize| -> usize {
            let ux = pu % gx;
            let uy = pu / gx;
            let vx = pv % gx;
            let vy = pv / gx;
            let dxe = (vx + gx - ux) % gx;
            let dx = if bidir_x { dxe.min(gx - dxe) } else { dxe };
            let dys = (vy + gy - uy) % gy;
            let dy = if bidir_y { dys.min(gy - dys) } else { dys };
            (dx + dy) * hop_weight + if dx > 0 && dy > 0 { 1 } else { 0 }
        };

        let eval_total = |perm: &[usize]| -> usize {
            let mut tot = 0usize;
            for (&(s, d), &w) in &edge_w {
                tot += w * hop_cost(perm[s], perm[d]);
            }
            tot
        };

        // Evaluate exact cost of every directed edge incident to `u` or `v` under `perm`
        // (counts `u->v` once in `adj_out[u]` and `v->u` once in `adj_out[v]`).
        let eval_pair = |perm: &[usize], u: usize, v: usize| -> usize {
            let mut s = 0usize;
            for &(d, w) in &adj_out[u] {
                s += w * hop_cost(perm[u], perm[d]);
            }
            for &(src, w) in &adj_in[u] {
                if src != v {
                    s += w * hop_cost(perm[src], perm[u]);
                }
            }
            for &(d, w) in &adj_out[v] {
                s += w * hop_cost(perm[v], perm[d]);
            }
            for &(src, w) in &adj_in[v] {
                if src != u {
                    s += w * hop_cost(perm[src], perm[v]);
                }
            }
            s
        };

        // Swappable lane groups (never move lane 0; preserve multi-instance sub-grid membership!)
        let swap_groups: Vec<Vec<usize>> = inst_lanes
            .iter()
            .map(|ls| ls.iter().copied().filter(|&l| l != 0).collect())
            .collect();

        let refine_2opt = |init_perm: Vec<usize>| -> (usize, Vec<usize>) {
            let mut perm = init_perm;
            for _round in 0..24 {
                let mut improved = false;
                for grp in &swap_groups {
                    if grp.len() < 2 { continue; }
                    for i in 0..grp.len() {
                        let u = grp[i];
                        for j in (i + 1)..grp.len() {
                            let v = grp[j];
                            let before = eval_pair(&perm, u, v);
                            perm.swap(u, v);
                            let after = eval_pair(&perm, u, v);
                            if after < before {
                                improved = true;
                            } else {
                                perm.swap(u, v);
                            }
                        }
                    }
                }
                if !improved {
                    break;
                }
            }
            (eval_total(&perm), perm)
        };

        // Candidate 1: Identity seed + 2-opt
        let id_perm: Vec<usize> = (0..p_count).collect();
        let (c1, p1) = refine_2opt(id_perm);

        // Candidate 2: Topological wavefront seed (producers near upstream `(x+y)`, consumers downstream) + 2-opt
        let mut wf_perm: Vec<usize> = (0..p_count).collect();
        for grp in &swap_groups {
            if grp.len() < 2 { continue; }
            let mut log_sorted = grp.clone();
            log_sorted.sort_by_key(|&l| {
                let out_w: isize = adj_out[l].iter().map(|&(_, w)| w as isize).sum();
                let in_w: isize = adj_in[l].iter().map(|&(_, w)| w as isize).sum();
                let from0: isize = adj_in[l].iter().filter(|&&(s, _)| s == 0).map(|&(_, w)| w as isize).sum();
                // Higher `from0` and `out_w - in_w` -> placed earlier along `+X/+Y` wavefront!
                (-(from0 * 3 + (out_w - in_w)), l)
            });
            let mut phys_sorted = grp.clone();
            phys_sorted.sort_by_key(|&pl| ((pl % gx) + (pl / gx), pl / gx, pl % gx));
            for (&log_l, &phys_l) in log_sorted.iter().zip(phys_sorted.iter()) {
                wf_perm[log_l] = phys_l;
            }
        }
        let (c2, p2) = refine_2opt(wf_perm);

        let best_perm = if c2 < c1 { p2 } else { p1 };
        if best_perm.iter().enumerate().any(|(i, &p)| i != p) {
            for r in &mut reg_owner {
                *r = best_perm[*r];
            }
            for own in arr_owner.values_mut() {
                *own = best_perm[*own];
            }
            let mut new_sh_top = vec![0u16; p_count];
            let mut new_sh_init = vec![Vec::new(); p_count];
            let mut new_local = vec![BTreeSet::new(); p_count];
            let mut new_rx = vec![HashSet::new(); p_count];
            let mut new_rsrc = vec![HashMap::new(); p_count];
            let mut new_reg_cnt = vec![0usize; p_count];
            for old_l in 0..p_count {
                let nl = best_perm[old_l];
                new_sh_top[nl] = lane_sh_top[old_l];
                new_sh_init[nl] = std::mem::take(&mut lane_sh_init[old_l]);
                new_local[nl] = std::mem::take(&mut lane_local_nodes[old_l]);
                new_rx[nl] = std::mem::take(&mut remote_rx[old_l]);
                for (nid, old_s) in std::mem::take(&mut remote_src[old_l]) {
                    new_rsrc[nl].insert(nid, best_perm[old_s]);
                }
                new_reg_cnt[nl] = reg_count_per_lane[old_l];
            }
            lane_sh_top = new_sh_top;
            lane_sh_init = new_sh_init;
            lane_local_nodes = new_local;
            remote_rx = new_rx;
            remote_src = new_rsrc;
            reg_count_per_lane = new_reg_cnt;
            cross_xfers = cross_xfers
                .into_iter()
                .map(|(s, d, nid)| (best_perm[s], best_perm[d], nid))
                .collect();
        }
    }

    // Structural soundness assertion for Sections 3b/3c: every remote_rx leaf has a valid producer in cross_xfers,
    // and every non-local leaf (`RegRead`/`IoIn`/`ArrLd`/`DdrLd`) in `lane_local_nodes[l]` is in `remote_rx[l]`.
    for l in 0..p_count {
        for &u in &lane_local_nodes[l] {
            match design.nodes[u] {
                Op32::Const(_) => {}
                Op32::RegRead(ri) if reg_owner[ri] == l => {}
                Op32::IoIn(_) if l == 0 => {}
                Op32::ArrLd { base, .. } if *arr_owner.get(&base).unwrap_or(&0) == l => {}
                Op32::DdrLd { .. } if l == 0 => {}
                Op32::RegRead(_) | Op32::IoIn(_) | Op32::ArrLd { .. } | Op32::DdrLd { .. } => {
                    assert!(
                        remote_rx[l].contains(&u),
                        "Lane {l}: remote leaf {u} ({:?}) missing from remote_rx",
                        design.nodes[u]
                    );
                }
                _ => {
                    if !remote_rx[l].contains(&u) {
                        for p in op32_preds(&design.nodes[u]) {
                            assert!(
                                lane_local_nodes[l].contains(&p),
                                "Lane {l}: local node {u} missing pred {p} ({:?})",
                                design.nodes[p]
                            );
                        }
                    }
                }
            }
        }
        for &u in &remote_rx[l] {
            let src = *remote_src[l].get(&u).unwrap_or_else(|| {
                panic!("Lane {l}: remote_rx {u} missing remote_src");
            });
            assert!(
                cross_xfers.contains(&(src, l, u)),
                "Lane {l}: remote_rx {u} missing cross_xfers ({src}->{l})"
            );
            let is_perm_owned = match design.nodes[u] {
                Op32::RegRead(ri) => reg_owner[ri] == src,
                Op32::IoIn(_) => src == 0,
                _ => false,
            };
            assert!(
                is_perm_owned || (lane_local_nodes[src].contains(&u) && !remote_rx[src].contains(&u)),
                "Lane {l}: remote_rx {u} producer lane {src} does not compute {u} locally (in_local={}, is_rx={})",
                lane_local_nodes[src].contains(&u),
                remote_rx[src].contains(&u)
            );
        }
    }

    // 4. Initialize per-lane allocators (permanent slots: constants 0/1 + owned regs + frequent constants)
    let mut allocs: Vec<LaneStateAlloc> = (0..p_count)
        .map(|l| {
            let mut a = LaneStateAlloc::new(l, lane_sh_top[l]);
            a.init_shmem = lane_sh_init[l].clone();
            a
        })
        .collect();

    // Always reserve slot 0 = const 0, slot 1 = const 1 on every lane!
    let mut zero_slot = vec![0u16; p_count];
    for l in 0..p_count {
        zero_slot[l] = allocs[l].alloc_const(0)?;
        let _ = allocs[l].alloc_const(1)?;
    }

    // Allocate permanent RF slots for owned sequential registers
    let mut reg_locations: Vec<(usize, u16)> = vec![(0, 0); design.regs.len()];
    let mut reg_node_id: Vec<Option<usize>> = vec![None; design.regs.len()];
    for (ni, op) in design.nodes.iter().enumerate() {
        if let Op32::RegRead(ri) = *op {
            reg_node_id[ri] = Some(ni);
        }
    }
    for (ri, r) in design.regs.iter().enumerate() {
        let own = reg_owner[ri];
        let slot = allocs[own].alloc_perm_slot(r.init)?;
        reg_locations[ri] = (own, slot);
        if let Some(nid) = reg_node_id[ri] {
            allocs[own].node_slot.insert(nid, slot);
            allocs[own].node_ready.insert(nid, 0);
        }
    }

    // Allocate permanent RF slots for constants used on each lane (capped if huge; remaining use OP_MOVI!)
    let mut const_inline: Vec<HashSet<usize>> = vec![HashSet::new(); p_count];
    for l in 0..p_count {
        let mut consts: Vec<(usize, u32)> = Vec::new();
        for &u in &lane_local_nodes[l] {
            if let Op32::Const(v) = design.nodes[u] {
                consts.push((u, v));
            }
        }
        // Sort by value for determinism; keep enough headroom for temps (leave >= 256 temp slots)
        consts.sort_by_key(|&(_, v)| v);
        for (u, v) in consts {
            if let Some(&s) = allocs[l].const_slots.get(&v) {
                allocs[l].node_slot.insert(u, s);
                allocs[l].node_ready.insert(u, 0);
            } else if (allocs[l].next_perm as usize) < RF_USABLE_SLOTS.saturating_sub(256) || !fits_movi18(v) {
                let s = allocs[l].alloc_const(v)?;
                allocs[l].node_slot.insert(u, s);
                allocs[l].node_ready.insert(u, 0);
            } else {
                const_inline[l].insert(u);
            }
        }
        allocs[l].seal_permanent();
    }

    // 5. Build ordered `io_in_map` & `io_out_map` (32-bit words!)
    let mut io_in_map = Vec::new();
    let mut io_in_nodes_ordered: Vec<usize> = Vec::new();
    for inp in &design.inputs {
        let n32 = inp.val_nodes.len();
        for l32 in 0..n32 {
            let lw = inp.width.saturating_sub((l32 as u32) * 32).min(32);
            io_in_map.push((inp.name.clone(), l32, false, lw));
            io_in_nodes_ordered.push(inp.val_nodes[l32]);
            if design.four_state && l32 < inp.xz_nodes.len() {
                io_in_map.push((inp.name.clone(), l32, true, lw));
                io_in_nodes_ordered.push(inp.xz_nodes[l32]);
            }
        }
    }
    let mut io_out_map = Vec::new();
    let mut io_out_nodes_ordered: Vec<usize> = Vec::new();
    for out in &design.outputs {
        let n32 = out.val_nodes.len();
        for l32 in 0..n32 {
            let lw = out.width.saturating_sub((l32 as u32) * 32).min(32);
            io_out_map.push((out.name.clone(), l32, false, lw));
            io_out_nodes_ordered.push(out.val_nodes[l32]);
            if design.four_state && l32 < out.xz_nodes.len() {
                io_out_map.push((out.name.clone(), l32, true, lw));
                io_out_nodes_ordered.push(out.xz_nodes[l32]);
            }
        }
    }

    // 6. Global lock-step static 2D Torus scheduler!
    let hop_lat = cfg.torus_hop_lat.max(1);
    let bidir_x = cfg.bidir_x && gx > 2;
    let bidir_y = cfg.bidir_y && gy > 2;
    let mut torus = TorusTable::new(gx, gy, bidir_x, bidir_y, hop_lat, cfg.page_len);
    let mut total_sends = 0usize;
    let mut total_hops = 0usize;

    // Precompute Phase-1 backward cones `(lane, nid)` of all `DdrLd.addr` when `ddr_rd_cnt > 0`
    let mut phase1_nodes: Vec<HashSet<usize>> = vec![HashSet::new(); p_count];
    if ddr_rd_cnt > 0 {
        let mut stk: Vec<(usize, usize)> = Vec::new();
        for &dnid in &ddr_ld_nodes {
            if let Op32::DdrLd { addr, .. } = design.nodes[dnid] {
                stk.push((0, addr));
            }
        }
        while let Some((l, u)) = stk.pop() {
            if matches!(design.nodes[u], Op32::DdrLd { .. }) {
                return Err(
                    "Chained indirect DDR load (DDR address depends on another DDR load) is unsupported in single-split DDR portal".into()
                );
            }
            if !phase1_nodes[l].insert(u) {
                continue;
            }
            if remote_rx[l].contains(&u) {
                if let Some(&src) = remote_src[l].get(&u) {
                    if !matches!(design.nodes[u], Op32::RegRead(_) | Op32::IoIn(_)) {
                        stk.push((src, u));
                    }
                }
                continue;
            }
            match design.nodes[u] {
                Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) => {}
                _ => {
                    for p in op32_preds(&design.nodes[u]) {
                        stk.push((l, p));
                    }
                }
            }
        }
    }

    // Track per-lane remaining local use counts (for liveness-based temp recycling + spill safety)
    let mut rem_uses: Vec<HashMap<usize, usize>> = vec![HashMap::new(); p_count];
    for l in 0..p_count {
        for &u in &lane_local_nodes[l] {
            let is_remote_leaf = remote_rx[l].contains(&u)
                || match design.nodes[u] {
                    Op32::Const(_) => !const_inline[l].contains(&u),
                    Op32::RegRead(_) | Op32::IoIn(_) => true,
                    Op32::ArrLd { base, .. } => *arr_owner.get(&base).unwrap_or(&0) != l,
                    Op32::DdrLd { .. } => l != 0,
                    _ => false,
                };
            if !is_remote_leaf {
                for p in op32_preds(&design.nodes[u]) {
                    *rem_uses[l].entry(p).or_insert(0) += 1;
                }
            }
        }
        // Outgoing cross-lane transfers also read `u` on `src_lane`!
        for &(src, _dst, u) in &cross_xfers {
            if src == l {
                *rem_uses[l].entry(u).or_insert(0) += 1;
            }
        }
        // Register next-state commits read `r.next` on owner lane
        for (ri, r) in design.regs.iter().enumerate() {
            if reg_owner[ri] == l {
                *rem_uses[l].entry(r.next).or_insert(0) += 1;
            }
        }
        // Array writes read `cond`, `addr`, `data`
        for aw in &design.arr_writes {
            if *arr_owner.get(&aw.base).unwrap_or(&0) == l {
                *rem_uses[l].entry(aw.cond).or_insert(0) += 1;
                *rem_uses[l].entry(aw.addr).or_insert(0) += 1;
                *rem_uses[l].entry(aw.data).or_insert(0) += 1;
            }
        }
    }
    for dw in &design.ddr_writes {
        *rem_uses[0].entry(dw.cond).or_insert(0) += 1;
        *rem_uses[0].entry(dw.addr).or_insert(0) += 1;
        *rem_uses[0].entry(dw.data).or_insert(0) += 1;
    }
    for &u in &io_out_nodes_ordered {
        *rem_uses[0].entry(u).or_insert(0) += 1;
    }
    for &(c, _) in &design.traps {
        *rem_uses[0].entry(c).or_insert(0) += 1;
    }

    // Map `(lane, nid) -> unique reg index` for direct register-commit coalescing (skips MOV_A!)
    let mut reg_next_unique: HashMap<(usize, usize), Option<usize>> = HashMap::new();
    for (ri, r) in design.regs.iter().enumerate() {
        let own = reg_owner[ri];
        if !remote_rx[own].contains(&r.next)
            && !phase1_nodes[own].contains(&r.next)
            && !matches!(
                design.nodes[r.next],
                Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) | Op32::DdrLd { .. }
            )
        {
            reg_next_unique
                .entry((own, r.next))
                .and_modify(|e| *e = None)
                .or_insert(Some(ri));
        }
    }

    // Helper: allocate a temp RF slot on lane `l`, automatically spilling a Belady victim to `SHMEM`
    // if all 1023 RF slots are full!
    let alloc_temp_or_spill = |l: usize,
                               allocs: &mut [LaneStateAlloc],
                               torus: &mut TorusTable,
                               min_issue_c: usize,
                               ready_c: usize,
                               commit_c: usize,
                               protected: &[usize],
                               rem_uses: &[HashMap<usize, usize>]|
     -> Result<(u16, usize), String> {
        if let Some(s) = allocs[l].try_alloc_temp(ready_c, commit_c) {
            return Ok((s, min_issue_c));
        }
        // Choose a spill victim: an unpinned temp slot currently holding a node not in `protected`
        // that is already ready (not in flight) and has remaining uses > 0.
        let mut victim: Option<(u16, usize, usize)> = None;
        // !HEURISTIC!: Break ties among already-spilled or equal-use victims by lowest RF slot.
        for (&slot, &nid) in &allocs[l].slot_owner {
            if allocs[l].pinned_slots.contains(&slot) || protected.contains(&nid) {
                continue;
            }
            if allocs[l].spilled_addr.contains_key(&nid) {
                let last_rd = if slot >= allocs[l].temp_base {
                    allocs[l].slot_last_read[(slot - allocs[l].temp_base) as usize]
                } else {
                    usize::MAX
                };
                if last_rd < ready_c {
                    // Already spilled earlier! Just evict directly!
                    victim = Some((slot, nid, usize::MAX));
                    break;
                }
            }
            let ready = *allocs[l].node_ready.get(&nid).unwrap_or(&usize::MAX);
            let uses = *rem_uses[l].get(&nid).unwrap_or(&0);
            let last_rd = if slot >= allocs[l].temp_base {
                allocs[l].slot_last_read[(slot - allocs[l].temp_base) as usize]
            } else {
                usize::MAX
            };
            if ready <= min_issue_c && last_rd < ready_c && uses > 0 {
                // Prefer node with lowest remaining uses (furthest/rarest)
                if victim.is_none() || uses < victim.unwrap().2 {
                    victim = Some((slot, nid, uses));
                }
            }
        }
        let (v_slot, v_nid, _) = victim.ok_or_else(|| {
            format!("Lane {l}: RF exhausted and no spillable victim found (increase P)")
        })?;
        let mut next_issue = min_issue_c;
        if !allocs[l].spilled_addr.contains_key(&v_nid) {
            let sh_addr = allocs[l].next_spill_sh;
            if (sh_addr as usize) >= SHMEM_USABLE_ADDRS {
                return Err(format!("Lane {l}: SHMEM spill space exhausted ({SHMEM_USABLE_ADDRS} words)"));
            }
            allocs[l].next_spill_sh += 1;
            // Emit `OP_ARR_ST` storing `v_slot` into `shmem[sh_addr]` (cond = const 1 at slot 1, addr = const 0 at slot 0, imm = sh_addr)
            let mut sc = next_issue.max(*allocs[l].node_ready.get(&v_nid).unwrap_or(&0));
            while !torus.is_issue_free(l, sc) { sc += 1; }
            torus.reserve_local_op(l, sc, None);
            let insn = encode(OP_ARR_ST, RF_DISCARD_SLOT, 0, v_slot, 1, sh_addr as u32);
            allocs[l].set_insn(sc, insn);
            allocs[l].active_ops += 1;
            allocs[l].spill_count += 1;
            allocs[l].spilled_addr.insert(v_nid, (sh_addr, sc + H_ARR_ST_TO_LD));
            next_issue = sc + 1;
        }
        allocs[l].node_slot.remove(&v_nid);
        allocs[l].slot_owner.remove(&v_slot);
        if v_slot >= allocs[l].temp_base {
            let idx = (v_slot - allocs[l].temp_base) as usize;
            allocs[l].slot_last_read[idx] = commit_c.max(next_issue);
        }
        // Mark slot free for immediate reuse after spill store read at `next_issue - 1`
        Ok((v_slot, next_issue))
    };

    // Helper: ensure operand `nid` is resident in RF on lane `l` (reloading from `SHMEM` if spilled!)
    let ensure_resident = |l: usize,
                           nid: usize,
                           allocs: &mut [LaneStateAlloc],
                           torus: &mut TorusTable,
                           min_c: usize,
                           protected: &[usize],
                           rem_uses: &[HashMap<usize, usize>]|
     -> Result<(u16, usize), String> {
        if let Some(&s) = allocs[l].node_slot.get(&nid) {
            let rdy = *allocs[l].node_ready.get(&nid).unwrap_or(&0);
            return Ok((s, rdy));
        }
        if let Some(&(sh_addr, valid_from)) = allocs[l].spilled_addr.get(&nid) {
            let floor_c = min_c.max(valid_from);
            let lc = torus.next_local_slot(l, floor_c, Some(h_arr));
            let (dst_slot, lc2) = alloc_temp_or_spill(l, allocs, torus, lc, lc + h_arr, lc + h_arr, protected, rem_uses)?;
            let fc = torus.next_local_slot(l, lc2.max(valid_from), Some(h_arr));
            torus.reserve_local_op(l, fc, Some(fc + h_arr));
            let insn = encode(OP_ARR_LD, dst_slot, 0, 0, 0, sh_addr as u32);
            allocs[l].set_insn(fc, insn);
            allocs[l].active_ops += 1;
            allocs[l].node_slot.insert(nid, dst_slot);
            allocs[l].node_ready.insert(nid, fc + h_arr);
            allocs[l].slot_owner.insert(dst_slot, nid);
            allocs[l].record_read(dst_slot, fc + h_arr);
            return Ok((dst_slot, fc + h_arr));
        }
        Err(format!("Lane {l}: operand node {nid} missing from RF and SHMEM"))
    };

    // 6a. Schedule Core 0 `OP_IO_IN` instructions immediately starting at `pc = 0`!
    let mut io_in_pc_cursor = 0usize;
    for &io_nid in &io_in_nodes_ordered {
        let uses = *rem_uses[0].get(&io_nid).unwrap_or(&0);
        io_in_pc_cursor = torus.next_local_slot(0, io_in_pc_cursor, if uses > 0 { Some(wb_alu) } else { None });
        let dst = if uses > 0 {
            let (s, c2) = alloc_temp_or_spill(
                0,
                &mut allocs,
                &mut torus,
                io_in_pc_cursor,
                io_in_pc_cursor + h_alu,
                io_in_pc_cursor + wb_alu,
                &[],
                &rem_uses,
            )?;
            io_in_pc_cursor = torus.next_local_slot(0, c2, Some(wb_alu));
            s
        } else {
            RF_DISCARD_SLOT
        };
        torus.reserve_local_op(0, io_in_pc_cursor, if dst != RF_DISCARD_SLOT { Some(io_in_pc_cursor + wb_alu) } else { None });
        allocs[0].set_insn(io_in_pc_cursor, encode(OP_IO_IN, dst, 0, 0, 0, 0));
        allocs[0].active_ops += 1;
        if dst != RF_DISCARD_SLOT {
            allocs[0].node_slot.insert(io_nid, dst);
            allocs[0].node_ready.insert(io_nid, io_in_pc_cursor + h_alu);
            allocs[0].slot_owner.insert(dst, io_nid);
            allocs[0].record_read(dst, io_in_pc_cursor + wb_alu);
        }
        io_in_pc_cursor += 1;
    }

    // 6b. Schedule cross-lane `OP_SEND` for all `RegRead` (ready at `pc = 0`!) and `IoIn` (ready at `io_pc + h_alu`!)
    //     using a **Logarithmic 2D Torus Multicast Tree** (`O(log P)` broadcast instead of `O(P)` serial fanout!)
    //     onto the conflict-free 2D Torus! All other transfers (`ArrLd` & offloaded sub-cones) go to `deferred_node_xfers`.
    let mut deferred_node_xfers: Vec<(usize, usize, usize)> = Vec::new();
    let mut early_groups_map: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for &(src, dst, nid) in &cross_xfers {
        match design.nodes[nid] {
            Op32::RegRead(_) | Op32::IoIn(_) => {
                early_groups_map.entry((src, nid)).or_default().push(dst);
            }
            _ => deferred_node_xfers.push((src, dst, nid)),
        }
    }
    // Sort multicast groups by descending fanout (global broadcasts first, while torus links are wide open!)
    let mut early_groups: Vec<(usize, usize, Vec<usize>)> = early_groups_map
        .into_iter()
        .map(|((src, nid), mut dsts)| {
            dsts.sort_unstable();
            (src, nid, dsts)
        })
        .collect();
    early_groups.sort_by(|a, b| b.2.len().cmp(&a.2.len()).then_with(|| a.0.cmp(&b.0)).then_with(|| a.1.cmp(&b.1)));

    // Track last read PC of each owned `RegRead` (so next-state commit never clobbers early!)
    let mut reg_last_read: Vec<usize> = vec![0; design.regs.len()];
    let mut lane_send_load: Vec<usize> = vec![0; p_count];
    // Per-lane compute load estimate so binomial torus multicast trees relay through lighter cores!
    let lane_comb_est: Vec<usize> = (0..p_count)
        .map(|l| {
            lane_local_nodes[l]
                .iter()
                .filter(|&&u| {
                    !remote_rx[l].contains(&u)
                        && !matches!(
                            design.nodes[u],
                            Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) | Op32::ArrLd { .. } | Op32::DdrLd { .. }
                        )
                })
                .count()
        })
        .collect();

    for (orig_src, nid, mut remaining) in early_groups {
        let orig_fanout = remaining.len();
        let orig_slot = *allocs[orig_src].node_slot.get(&nid).ok_or_else(|| {
            format!("Early xfer node {nid} missing on src lane {orig_src}")
        })?;
        let orig_rdy = *allocs[orig_src].node_ready.get(&nid).unwrap_or(&0);
        // Active holders of `nid`: `(lane, rf_slot, ready_pc, relay_deg)`
        let mut holders: Vec<(usize, u16, usize, usize)> = vec![(orig_src, orig_slot, orig_rdy, 0)];
        let mut orig_last_send_c = orig_rdy;

        while !remaining.is_empty() {
            // Greedy load-aware binomial torus multicast tree: minimizes arrival time + relay load!
            // !HEURISTIC!: Balances arrival latency, per-holder relay degree, and compute load on relay lanes.
            let mut best_hi = 0usize;
            let mut best_di = 0usize;
            let mut best_cost = usize::MAX;
            for (hi, &(hl, _, hrdy, hdeg)) in holders.iter().enumerate() {
                let load_pen = lane_send_load[hl] + (lane_comb_est[hl] / 64) + hdeg * 4;
                for (di, &dl) in remaining.iter().enumerate() {
                    let (dx, dy) = torus.hops(hl, dl);
                    let turn_pen = if dx > 0 && dy > 0 { 1 } else { 0 };
                    let cost = hrdy + (dx + dy) * hop_lat + load_pen + turn_pen;
                    if cost < best_cost {
                        best_cost = cost;
                        best_hi = hi;
                        best_di = di;
                    }
                }
            }
            let (u_lane, u_slot, u_rdy, _) = holders[best_hi];
            holders[best_hi].3 += 1;
            let v_lane = remaining.remove(best_di);

            let (mut send_c, mut wb4_c, mut dx, mut dx_neg, mut dy, mut dy_neg) =
                torus.find_send(u_lane, v_lane, u_rdy);
            let (dst_slot, min_wb4_after_spill) =
                alloc_temp_or_spill(v_lane, &mut allocs, &mut torus, send_c, wb4_c, wb4_c, &[], &rem_uses)?;
            if wb4_c < min_wb4_after_spill {
                let bump = min_wb4_after_spill - wb4_c;
                let (sc2, wc2, dx2, dxn2, dy2, dyn2) = torus.find_send(u_lane, v_lane, send_c + bump);
                send_c = sc2;
                wb4_c = wc2;
                dx = dx2;
                dx_neg = dxn2;
                dy = dy2;
                dy_neg = dyn2;
            }
            torus.reserve_send(u_lane, v_lane, send_c);
            allocs[u_lane].set_insn(send_c, encode_send(dst_slot, u_slot, dx as u32, dx_neg, dy as u32, dy_neg));
            allocs[u_lane].active_ops += 1;
            allocs[u_lane].send_ops += 1;
            allocs[u_lane].record_read(u_slot, send_c);
            lane_send_load[u_lane] += 1;
            total_sends += 1;
            total_hops += dx + dy;

            if u_lane == orig_src {
                orig_last_send_c = orig_last_send_c.max(send_c);
                if let Op32::RegRead(ri) = design.nodes[nid] {
                    reg_last_read[ri] = reg_last_read[ri].max(send_c);
                }
            }

            allocs[v_lane].node_slot.insert(nid, dst_slot);
            allocs[v_lane].node_ready.insert(nid, wb4_c);
            allocs[v_lane].slot_owner.insert(dst_slot, nid);
            allocs[v_lane].record_read(dst_slot, wb4_c);
            holders.push((v_lane, dst_slot, wb4_c, 0));
        }

        if let Some(u) = rem_uses[orig_src].get_mut(&nid) {
            *u = u.saturating_sub(orig_fanout);
            if *u == 0 {
                allocs[orig_src].release_temp(orig_slot, orig_last_send_c);
            }
        }
    }

    // 6c. Classic Cycle-by-Cycle Critical-Path-First List Scheduler (`O(V log V)`)
    //     interleaved dynamically with deferred cross-lane transfers (`ArrLd` & offloaded cones)!
    //     Boosts `height` proportionally to multicast fanout so owners compute & launch shared
    //     cones FIRST at `pc = 0` without stalling downstream consumers!
    let mut succs: Vec<Vec<usize>> = vec![Vec::new(); design.nodes.len()];
    for (i, op) in design.nodes.iter().enumerate() {
        for p in op32_preds(op) {
            succs[p].push(i);
        }
    }
    let mut xfer_fanout: HashMap<usize, usize> = HashMap::new();
    for &(_src, _dst, nid) in &deferred_node_xfers {
        *xfer_fanout.entry(nid).or_insert(0) += 1;
    }
    let mut height = vec![0usize; design.nodes.len()];
    for i in (0..design.nodes.len()).rev() {
        let op_lat = match design.nodes[i] {
            Op32::MulLo(_, _) | Op32::MulHi(_, _) => h_mul,
            Op32::ArrLd { .. } => h_arr,
            Op32::Const(_) | Op32::RegRead(_) | Op32::IoIn(_) | Op32::DdrLd { .. } => 0,
            _ => h_alu,
        };
        let max_s = succs[i].iter().map(|&s| height[s]).max().unwrap_or(0);
        let xfer_bonus = if let Some(&fo) = xfer_fanout.get(&i) {
            (4 + (fo.ilog2() as usize).min(4)) * hop_lat + 32
        } else {
            0
        };
        height[i] = max_s + op_lat + xfer_bonus;
    }

    let mut lane_done: Vec<HashSet<usize>> = (0..p_count)
        .map(|l| allocs[l].node_slot.keys().copied().collect())
        .collect();
    let mut last_arr_ld_pc: HashMap<u32, usize> = HashMap::new();

    // Schedule helper for one node `nid` on lane `l`
    let schedule_one_node = |l: usize,
                             nid: usize,
                             min_pc_floor: usize,
                             allocs: &mut [LaneStateAlloc],
                             torus: &mut TorusTable,
                             rem_uses: &mut [HashMap<usize, usize>],
                             reg_last_read: &mut [usize],
                             last_arr_ld_pc: &mut HashMap<u32, usize>,
                             lane_done: &mut [HashSet<usize>]|
     -> Result<(), String> {
        let op = &design.nodes[nid];
        let preds = op32_preds(op);
        let mut earliest = min_pc_floor;
        for &p in &preds {
            if let Some(&rdy) = allocs[l].node_ready.get(&p) {
                earliest = earliest.max(rdy);
            }
        }
        // Ensure all operand predecessors are resident in RF (reload if spilled!)
        let mut p_slots = Vec::with_capacity(preds.len());
        for &p in &preds {
            let (ps, rdy) = ensure_resident(l, p, allocs, torus, earliest, &preds, rem_uses)?;
            earliest = earliest.max(rdy);
            p_slots.push((p, ps));
        }

        let (op_ready, op_commit) = match *op {
            Op32::MulLo(_, _) | Op32::MulHi(_, _) => (h_mul, h_mul),
            Op32::ArrLd { .. } => (h_arr, h_arr),
            _ => (h_alu, wb_alu),
        };

        // Direct register-commit coalescing: if `nid` is the unique `r.next` of owned reg `ri`,
        // and all other reads of `RegRead(ri)` on lane `l` are already scheduled, write `nid`
        // directly into `perm_slot` to skip the trailing `MOV_A` instruction + `h_alu` cycles!
        let mut coalesce_slot: Option<u16> = None;
        if let Some(&Some(ri)) = reg_next_unique.get(&(l, nid)) {
            let rnid_opt = reg_node_id[ri];
            let self_reads = rnid_opt
                .map(|rn| preds.iter().filter(|&&p| p == rn).count())
                .unwrap_or(0);
            let rem_old = rnid_opt
                .map(|rn| *rem_uses[l].get(&rn).unwrap_or(&0))
                .unwrap_or(0);
            if rem_old == self_reads {
                let min_war = (reg_last_read[ri] + 1).saturating_sub(op_ready);
                if min_war <= earliest {
                    coalesce_slot = Some(reg_locations[ri].1);
                }
            }
        }

        let mut c = torus.next_local_slot(l, earliest, Some(op_commit));
        let dst_slot = if let Some(ps) = coalesce_slot {
            ps
        } else {
            let (s, c2) = alloc_temp_or_spill(l, allocs, torus, c, c + op_ready, c + op_commit, &preds, rem_uses)?;
            c = torus.next_local_slot(l, c2, Some(op_commit));
            s
        };

        // Re-fetch operand slots in case spill ran (protected `&preds` stayed resident!)
        let slot_of = |p: usize, a: &[LaneStateAlloc]| -> u16 { a[l].node_slot[&p] };
        let zs = zero_slot[l];

        let insn = match *op {
            Op32::Const(v) => {
                // Inline 18-bit immediate via OP_MOVI
                encode(OP_MOVI, dst_slot, zs, zs, zs, v & 0x3_ffff)
            }
            Op32::Lut3(imm, a, b, cc) => {
                let sa = if lut3_uses_a(imm) { slot_of(a, allocs) } else { zs };
                let sb = if lut3_uses_b(imm) { slot_of(b, allocs) } else { zs };
                let sc = if lut3_uses_c(imm) { slot_of(cc, allocs) } else { zs };
                encode(OP_LUT3, dst_slot, sa, sb, sc, imm as u32)
            }
            Op32::Lut4(imm, a, b, cc, dd) => {
                let sa = if lut4_uses_k(imm, 0) { slot_of(a, allocs) } else { zs };
                let sb = if lut4_uses_k(imm, 1) { slot_of(b, allocs) } else { zs };
                let sc = if lut4_uses_k(imm, 2) { slot_of(cc, allocs) } else { zs };
                let sd = if lut4_uses_k(imm, 3) { slot_of(dd, allocs) } else { zs };
                encode_lut4(dst_slot, sa, sb, sc, sd, imm)
            }
            Op32::Part(a, off, w) => {
                let sa = slot_of(a, allocs);
                let imm = (off & 31) | (((w & 63) as u32) << 5);
                encode(OP_PART, dst_slot, sa, zs, zs, imm)
            }
            Op32::Sext(a, sw, dw) => {
                let sa = slot_of(a, allocs);
                let imm = (sw & 31) | (((dw & 63) as u32) << 5);
                encode(OP_SEXT, dst_slot, sa, zs, zs, imm)
            }
            Op32::Concat(lo, hi, lw) => {
                let sa = slot_of(lo, allocs);
                let sb = slot_of(hi, allocs);
                encode(OP_CONCAT, dst_slot, sa, sb, zs, lw & 31)
            }
            Op32::Shl(a, b) => encode(OP_SHL, dst_slot, slot_of(a, allocs), slot_of(b, allocs), zs, 0),
            Op32::ShlImm(a, s) => encode(OP_SHL, dst_slot, slot_of(a, allocs), zs, zs, (1 << 18) | (s & 63)),
            Op32::Lsr(a, b) => encode(OP_LSR, dst_slot, slot_of(a, allocs), slot_of(b, allocs), zs, 0),
            Op32::LsrImm(a, s) => encode(OP_LSR, dst_slot, slot_of(a, allocs), zs, zs, (1 << 18) | (s & 63)),
            Op32::Asr(a, b) => encode(OP_ASR, dst_slot, slot_of(a, allocs), slot_of(b, allocs), zs, 0),
            Op32::AsrImm(a, s) => encode(OP_ASR, dst_slot, slot_of(a, allocs), zs, zs, (1 << 18) | (s & 63)),
            Op32::Red(kind, a) => encode(OP_RED, dst_slot, slot_of(a, allocs), zs, zs, kind & 3),
            Op32::Add { a, b, c: cin, w, ret_cy } => {
                let sa = slot_of(a, allocs);
                let sb = slot_of(b, allocs);
                let sc = cin.map(|x| slot_of(x, allocs)).unwrap_or(zs);
                let imm = (w & 63) | if cin.is_some() { 1 << 7 } else { 0 } | if ret_cy { 1 << 8 } else { 0 };
                encode(OP_ADD, dst_slot, sa, sb, sc, imm)
            }
            Op32::Sub { a, b, c: cin, w, ret_cy } => {
                let sa = slot_of(a, allocs);
                let sb = slot_of(b, allocs);
                let sc = cin.map(|x| slot_of(x, allocs)).unwrap_or(zs);
                let imm = (w & 63) | if cin.is_some() { 1 << 7 } else { 0 } | if ret_cy { 1 << 8 } else { 0 };
                encode(OP_SUB, dst_slot, sa, sb, sc, imm)
            }
            Op32::Cmp(kind, a, b) => encode(OP_CMP, dst_slot, slot_of(a, allocs), slot_of(b, allocs), zs, kind & 7),
            Op32::Mux(cond, t, f) => encode(OP_MUX, dst_slot, slot_of(t, allocs), slot_of(f, allocs), slot_of(cond, allocs), 0),
            Op32::MulLo(a, b) => encode(OP_MUL, dst_slot, slot_of(a, allocs), slot_of(b, allocs), zs, 0),
            Op32::MulHi(a, b) => encode(OP_MUL, dst_slot, slot_of(a, allocs), slot_of(b, allocs), zs, 1),
            Op32::ArrLd { base, addr, .. } => {
                let lbase = *arr_local_base.get(&base).unwrap_or(&base);
                let e = last_arr_ld_pc.entry(base).or_insert(0);
                *e = (*e).max(c);
                encode(OP_ARR_LD, dst_slot, slot_of(addr, allocs), zs, zs, lbase & 0x3ff)
            }
            Op32::RegRead(_) | Op32::IoIn(_) | Op32::DdrLd { .. } => unreachable!(),
        };

        torus.reserve_local_op(l, c, Some(c + op_commit));
        allocs[l].set_insn(c, insn);
        allocs[l].active_ops += 1;
        allocs[l].node_slot.insert(nid, dst_slot);
        allocs[l].node_ready.insert(nid, c + op_ready);
        if coalesce_slot.is_none() {
            allocs[l].slot_owner.insert(dst_slot, nid);
            allocs[l].record_read(dst_slot, c + op_commit);
        }
        lane_done[l].insert(nid);

        for (p, ps) in p_slots {
            allocs[l].record_read(ps, c);
            if let Op32::RegRead(ri) = design.nodes[p] {
                if reg_owner[ri] == l {
                    reg_last_read[ri] = reg_last_read[ri].max(c);
                }
            }
            if let Some(u) = rem_uses[l].get_mut(&p) {
                *u = u.saturating_sub(1);
                if *u == 0 {
                    allocs[l].release_temp(ps, c);
                }
            }
        }
        Ok(())
    };

    // Build per-lane deferred transfer lookup `(src, nid) -> dsts`
    let mut xfer_by_src: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (src, dst, nid) in deferred_node_xfers {
        xfer_by_src.entry((src, nid)).or_default().push(dst);
    }
    for dsts in xfer_by_src.values_mut() {
        dsts.sort_unstable();
        dsts.dedup();
    }

    // Two-phase DDR-aware chronological list scheduler (`phase_idx = 0` for DDR read-address cones
    // when `ddr_rd_cnt > 0`, followed by `OP_DDR_RD_REQ` -> barrier `ddr_phase1_len` -> `OP_DDR_RD_VAL`,
    // then `phase_idx = 1` for the remaining combinational DAG).
    let mut ddr_phase1_len: usize = 0;
    let start_phase = if ddr_rd_cnt > 0 { 0usize } else { 1usize };

    for phase_idx in start_phase..2 {
        let min_pc_floor = if phase_idx == 0 { 0 } else { ddr_phase1_len };
        let mut local_succs: Vec<HashMap<usize, Vec<usize>>> = vec![HashMap::new(); p_count];
        let mut unmet_preds: Vec<HashMap<usize, usize>> = vec![HashMap::new(); p_count];
        let mut ready_now: Vec<BinaryHeap<(usize, Reverse<usize>)>> = vec![BinaryHeap::new(); p_count];
        let mut future_ready: Vec<BinaryHeap<Reverse<(usize, usize)>>> = vec![BinaryHeap::new(); p_count];

        for l in 0..p_count {
            for &u in &lane_local_nodes[l] {
                if lane_done[l].contains(&u) || remote_rx[l].contains(&u) {
                    continue;
                }
                if phase_idx == 0 && !phase1_nodes[l].contains(&u) {
                    continue;
                }
                if let Op32::ArrLd { base, .. } = design.nodes[u] {
                    if *arr_owner.get(&base).unwrap_or(&0) != l {
                        continue;
                    }
                }
                if matches!(design.nodes[u], Op32::RegRead(_) | Op32::IoIn(_) | Op32::DdrLd { .. }) {
                    continue;
                }
                let mut unmet = 0usize;
                let mut max_rdy = min_pc_floor;
                let mut seen_p = [usize::MAX; 4];
                let mut seen_n = 0usize;
                for p in op32_preds(&design.nodes[u]) {
                    if seen_p[..seen_n].contains(&p) {
                        continue;
                    }
                    if seen_n < 4 {
                        seen_p[seen_n] = p;
                        seen_n += 1;
                    }
                    if lane_done[l].contains(&p) {
                        max_rdy = max_rdy.max(*allocs[l].node_ready.get(&p).unwrap_or(&0));
                    } else {
                        unmet += 1;
                        local_succs[l].entry(p).or_default().push(u);
                    }
                }
                unmet_preds[l].insert(u, unmet);
                if unmet == 0 {
                    future_ready[l].push(Reverse((max_rdy, u)));
                }
            }
        }

        let unlock_succs = |l: usize,
                            nid: usize,
                            min_floor: usize,
                            allocs: &[LaneStateAlloc],
                            local_succs: &[HashMap<usize, Vec<usize>>],
                            unmet_preds: &mut [HashMap<usize, usize>],
                            future_ready: &mut [BinaryHeap<Reverse<(usize, usize)>>]| {
            if let Some(sc_list) = local_succs[l].get(&nid) {
                for &s in sc_list {
                    if let Some(cnt) = unmet_preds[l].get_mut(&s) {
                        *cnt = cnt.saturating_sub(1);
                        if *cnt == 0 {
                            let rdy = op32_preds(&design.nodes[s])
                                .iter()
                                .map(|p| *allocs[l].node_ready.get(p).unwrap_or(&0))
                                .max()
                                .unwrap_or(0)
                                .max(min_floor);
                            future_ready[l].push(Reverse((rdy, s)));
                        }
                    }
                }
            }
        };

        // Dispatch any transfers eligible for this phase whose producer is already done
        let mut ready_xfers: Vec<(usize, usize, Vec<usize>)> = Vec::new();
        let initial_done_keys: Vec<(usize, usize)> = xfer_by_src
            .keys()
            .copied()
            .filter(|&(src, nid)| {
                lane_done[src].contains(&nid)
                    && (phase_idx == 1 || phase1_nodes[src].contains(&nid))
            })
            .collect();
        for k in initial_done_keys {
            if let Some(dsts) = xfer_by_src.remove(&k) {
                ready_xfers.push((k.0, k.1, dsts));
            }
        }

        let mut cur_pc = min_pc_floor;
        loop {
            if !ready_xfers.is_empty() {
                ready_xfers.sort_by(|a, b| {
                    height[b.1]
                        .cmp(&height[a.1])
                        .then_with(|| b.2.len().cmp(&a.2.len()))
                        .then_with(|| a.0.cmp(&b.0))
                        .then_with(|| a.1.cmp(&b.1))
                });
                for (orig_src, nid, mut remaining) in ready_xfers.drain(..) {
                    let orig_fanout = remaining.len();
                    let (orig_slot, orig_rdy_raw) =
                        ensure_resident(orig_src, nid, &mut allocs, &mut torus, min_pc_floor, &[], &rem_uses)?;
                    let orig_rdy = orig_rdy_raw.max(min_pc_floor);
                    let mut holders: Vec<(usize, u16, usize, usize)> = vec![(orig_src, orig_slot, orig_rdy, 0)];
                    let mut orig_last_send_c = orig_rdy;
                    while !remaining.is_empty() {
                        let mut best_hi = 0usize;
                        let mut best_di = 0usize;
                        let mut best_cost = usize::MAX;
                        for (hi, &(hl, _, hrdy, hdeg)) in holders.iter().enumerate() {
                            let load_pen = lane_send_load[hl] + (lane_comb_est[hl] / 64) + hdeg * 4;
                            for (di, &dl) in remaining.iter().enumerate() {
                                let (dx, dy) = torus.hops(hl, dl);
                                let turn_pen = if dx > 0 && dy > 0 { 1 } else { 0 };
                                let cost = hrdy + (dx + dy) * hop_lat + load_pen + turn_pen;
                                if cost < best_cost {
                                    best_cost = cost;
                                    best_hi = hi;
                                    best_di = di;
                                }
                            }
                        }
                        let (u_lane, u_slot, u_rdy, _) = holders[best_hi];
                        holders[best_hi].3 += 1;
                        let v_lane = remaining.remove(best_di);

                        let (mut send_c, mut wb4_c, mut dx, mut dx_neg, mut dy, mut dy_neg) =
                            torus.find_send(u_lane, v_lane, u_rdy.max(min_pc_floor));
                        let (dst_slot, min_wb4_after_spill) = alloc_temp_or_spill(
                            v_lane, &mut allocs, &mut torus, send_c, wb4_c, wb4_c, &[], &rem_uses,
                        )?;
                        if wb4_c < min_wb4_after_spill {
                            let bump = min_wb4_after_spill - wb4_c;
                            let (sc2, wc2, dx2, dxn2, dy2, dyn2) = torus.find_send(u_lane, v_lane, send_c + bump);
                            send_c = sc2;
                            wb4_c = wc2;
                            dx = dx2;
                            dx_neg = dxn2;
                            dy = dy2;
                            dy_neg = dyn2;
                        }
                        torus.reserve_send(u_lane, v_lane, send_c);
                        allocs[u_lane].set_insn(send_c, encode_send(dst_slot, u_slot, dx as u32, dx_neg, dy as u32, dy_neg));
                        allocs[u_lane].active_ops += 1;
                        allocs[u_lane].send_ops += 1;
                        allocs[u_lane].record_read(u_slot, send_c);
                        lane_send_load[u_lane] += 1;
                        total_sends += 1;
                        total_hops += dx + dy;
                        if u_lane == orig_src {
                            orig_last_send_c = orig_last_send_c.max(send_c);
                        }

                        allocs[v_lane].node_slot.insert(nid, dst_slot);
                        allocs[v_lane].node_ready.insert(nid, wb4_c);
                        allocs[v_lane].slot_owner.insert(dst_slot, nid);
                        allocs[v_lane].record_read(dst_slot, wb4_c);
                        lane_done[v_lane].insert(nid);
                        unlock_succs(
                            v_lane,
                            nid,
                            min_pc_floor,
                            &allocs,
                            &local_succs,
                            &mut unmet_preds,
                            &mut future_ready,
                        );
                        holders.push((v_lane, dst_slot, wb4_c, 0));
                    }
                    if let Some(u) = rem_uses[orig_src].get_mut(&nid) {
                        *u = u.saturating_sub(orig_fanout);
                        if *u == 0 {
                            allocs[orig_src].release_temp(orig_slot, orig_last_send_c);
                        }
                    }
                }
            }

            let mut any_ready_now = false;
            let mut next_future = usize::MAX;
            for l in 0..p_count {
                while let Some(&Reverse((rdy, nid))) = future_ready[l].peek() {
                    if rdy <= cur_pc {
                        future_ready[l].pop();
                        ready_now[l].push((height[nid], Reverse(nid)));
                    } else {
                        next_future = next_future.min(rdy);
                        break;
                    }
                }
                if !ready_now[l].is_empty() {
                    any_ready_now = true;
                }
            }

            if !any_ready_now {
                if next_future == usize::MAX {
                    break;
                }
                cur_pc = next_future;
                continue;
            }

            let mut deferred_buf: Vec<(usize, Reverse<usize>)> = Vec::new();
            for l in 0..p_count {
                if ready_now[l].is_empty() {
                    continue;
                }
                while torus.is_issue_free(l, cur_pc) {
                    let mut issued_any = false;
                    deferred_buf.clear();
                    while let Some(item @ (_h, Reverse(nid))) = ready_now[l].pop() {
                        let op_commit = match design.nodes[nid] {
                            Op32::MulLo(_, _) | Op32::MulHi(_, _) => h_mul,
                            Op32::ArrLd { .. } => h_arr,
                            _ => wb_alu,
                        };
                        if torus.crosses_page(cur_pc, cur_pc + op_commit)
                            || !torus.is_wb4_free(l, cur_pc + op_commit)
                        {
                            deferred_buf.push(item);
                            continue;
                        }
                        schedule_one_node(
                            l,
                            nid,
                            min_pc_floor,
                            &mut allocs,
                            &mut torus,
                            &mut rem_uses,
                            &mut reg_last_read,
                            &mut last_arr_ld_pc,
                            &mut lane_done,
                        )?;
                        unlock_succs(
                            l,
                            nid,
                            min_pc_floor,
                            &allocs,
                            &local_succs,
                            &mut unmet_preds,
                            &mut future_ready,
                        );
                        if let Some(dsts) = xfer_by_src.remove(&(l, nid)) {
                            ready_xfers.push((l, nid, dsts));
                        }
                        issued_any = true;
                        break;
                    }
                    for item in deferred_buf.drain(..) {
                        ready_now[l].push(item);
                    }
                    if !issued_any {
                        break;
                    }
                }
            }

            cur_pc += 1;
        }
        // Exhaustive liveness assertion: topological potential `Phi(lane, nid)` guarantees ZERO deadlocks!
        for l in 0..p_count {
            for (&nid, &cnt) in &unmet_preds[l] {
                assert!(cnt == 0, "Scheduler deadlock on lane {l} node {nid} ({:?}), unmet={cnt}", design.nodes[nid]);
            }
        }

        // Between Phase 1 and Phase 2: emit `OP_DDR_RD_REQ`s, close `ddr_phase1_len`, then emit `OP_DDR_RD_VAL`s!
        if phase_idx == 0 {
            let mut req_min_c = 0usize;
            for &dnid in &ddr_ld_nodes {
                let Op32::DdrLd { base, addr, .. } = design.nodes[dnid] else { unreachable!() };
                if base > 0x7_ffff {
                    return Err(format!("DDR array base address 0x{base:x} exceeds 19-bit immediate"));
                }
                let (sa_slot, rdy) = ensure_resident(0, addr, &mut allocs, &mut torus, req_min_c, &[addr], &rem_uses)?;
                let c = torus.next_local_slot(0, req_min_c.max(rdy), None);
                torus.reserve_local_op(0, c, None);
                allocs[0].set_insn(c, encode(OP_DDR_RD_REQ, RF_DISCARD_SLOT, sa_slot, 0, 0, base & 0x7_ffff));
                allocs[0].active_ops += 1;
                allocs[0].record_read(sa_slot, c);
                if let Op32::RegRead(ri) = design.nodes[addr] {
                    if reg_owner[ri] == 0 {
                        reg_last_read[ri] = reg_last_read[ri].max(c);
                    }
                }
                if let Some(u) = rem_uses[0].get_mut(&addr) {
                    *u = u.saturating_sub(1);
                    if *u == 0 {
                        allocs[0].release_temp(sa_slot, c);
                    }
                }
                req_min_c = c + 1;
            }
            // Compute clean Phase-1 boundary: strictly past all Phase-1 issues and `wb4` commits!
            let mut p1_end = req_min_c.max(1);
            for l in 0..p_count {
                p1_end = p1_end.max(allocs[l].insns.len());
            }
            for (c, row) in torus.wb4_busy.iter().enumerate() {
                if row.iter().any(|&b| b) {
                    p1_end = p1_end.max(c + 1);
                }
            }
            if let Some(pl) = cfg.page_len {
                if pl > 0 {
                    p1_end = ((p1_end + pl - 1) / pl) * pl;
                }
            }
            ddr_phase1_len = p1_end;

            // Emit ordered `OP_DDR_RD_VAL` instructions on Core 0 at start of Phase 2!
            let mut val_cursor = ddr_phase1_len;
            for &dnid in &ddr_ld_nodes {
                let uses = *rem_uses[0].get(&dnid).unwrap_or(&0);
                val_cursor = torus.next_local_slot(0, val_cursor, if uses > 0 { Some(wb_alu) } else { None });
                let dst = if uses > 0 {
                    let (s, c2) = alloc_temp_or_spill(
                        0,
                        &mut allocs,
                        &mut torus,
                        val_cursor,
                        val_cursor + h_alu,
                        val_cursor + wb_alu,
                        &[],
                        &rem_uses,
                    )?;
                    val_cursor = torus.next_local_slot(0, c2, Some(wb_alu));
                    s
                } else {
                    RF_DISCARD_SLOT
                };
                torus.reserve_local_op(
                    0,
                    val_cursor,
                    if dst != RF_DISCARD_SLOT { Some(val_cursor + wb_alu) } else { None },
                );
                allocs[0].set_insn(val_cursor, encode(OP_DDR_RD_VAL, dst, 0, 0, 0, 0));
                allocs[0].active_ops += 1;
                if dst != RF_DISCARD_SLOT {
                    allocs[0].node_slot.insert(dnid, dst);
                    allocs[0].node_ready.insert(dnid, val_cursor + h_alu);
                    allocs[0].slot_owner.insert(dst, dnid);
                    allocs[0].record_read(dst, val_cursor + wb_alu);
                }
                lane_done[0].insert(dnid);
                val_cursor += 1;
            }
        }
    }

    // Verify all local nodes scheduled!
    for l in 0..p_count {
        for &u in &lane_local_nodes[l] {
            if !lane_done[l].contains(&u) {
                return Err(format!("Lane {l}: unscheduled DAG node {u}: {:?}", design.nodes[u]));
            }
        }
    }

    // 6d. Schedule synchronous DUT array writes (`OP_ARR_ST` & `OP_DDR_WR_REQ`) strictly AFTER loads
    //     and strictly serialized in source order per memory bank (`last_arr_st_pc`) so conflicting
    //     same-address SHMEM writes preserve deterministic Verilog last-write-wins semantics!
    let mut max_sh_commit_pc = ddr_phase1_len;
    let mut last_arr_st_pc: HashMap<u32, usize> = HashMap::new();
    for aw in &design.arr_writes {
        let own = *arr_owner.get(&aw.base).unwrap_or(&0);
        let lbase = *arr_local_base.get(&aw.base).unwrap_or(&aw.base);
        let prot = [aw.cond, aw.addr, aw.data];
        let mut earliest = last_arr_ld_pc.get(&aw.base).map(|&c| c + 1).unwrap_or(0)
            .max(last_arr_st_pc.get(&aw.base).map(|&c| c + 1).unwrap_or(0))
            .max(ddr_phase1_len);
        let (sc_slot, r1) = ensure_resident(own, aw.cond, &mut allocs, &mut torus, earliest, &prot, &rem_uses)?;
        let (sa_slot, r2) = ensure_resident(own, aw.addr, &mut allocs, &mut torus, earliest, &prot, &rem_uses)?;
        let (sb_slot, r3) = ensure_resident(own, aw.data, &mut allocs, &mut torus, earliest, &prot, &rem_uses)?;
        earliest = earliest.max(r1).max(r2).max(r3);
        let c = torus.next_local_slot(own, earliest, None);
        torus.reserve_local_op(own, c, None);
        allocs[own].set_insn(c, encode(OP_ARR_ST, RF_DISCARD_SLOT, sa_slot, sb_slot, sc_slot, lbase & 0x3ff));
        allocs[own].active_ops += 1;
        allocs[own].record_read(sa_slot, c);
        allocs[own].record_read(sb_slot, c);
        allocs[own].record_read(sc_slot, c);
        last_arr_st_pc.insert(aw.base, c);
        max_sh_commit_pc = max_sh_commit_pc.max(c + H_ARR_ST_TO_LD);
        for &p in &prot {
            if let Op32::RegRead(ri) = design.nodes[p] {
                if reg_owner[ri] == own { reg_last_read[ri] = reg_last_read[ri].max(c); }
            }
        }
    }
    let mut ddr_wr_min_c = ddr_phase1_len;
    for dw in &design.ddr_writes {
        if dw.base > 0x7_ffff {
            return Err(format!("DDR write array base 0x{:x} exceeds 19-bit immediate", dw.base));
        }
        let prot = [dw.cond, dw.addr, dw.data];
        let (sc_slot, r1) = ensure_resident(0, dw.cond, &mut allocs, &mut torus, ddr_wr_min_c, &prot, &rem_uses)?;
        let (sa_slot, r2) = ensure_resident(0, dw.addr, &mut allocs, &mut torus, ddr_wr_min_c, &prot, &rem_uses)?;
        let (sb_slot, r3) = ensure_resident(0, dw.data, &mut allocs, &mut torus, ddr_wr_min_c, &prot, &rem_uses)?;
        let earliest = ddr_wr_min_c.max(r1).max(r2).max(r3);
        let c = torus.next_local_slot(0, earliest, None);
        torus.reserve_local_op(0, c, None);
        allocs[0].set_insn(c, encode(OP_DDR_WR_REQ, RF_DISCARD_SLOT, sa_slot, sb_slot, sc_slot, dw.base & 0x7_ffff));
        allocs[0].active_ops += 1;
        allocs[0].record_read(sa_slot, c);
        allocs[0].record_read(sb_slot, c);
        allocs[0].record_read(sc_slot, c);
        for &p in &prot {
            if let Op32::RegRead(ri) = design.nodes[p] {
                if reg_owner[ri] == 0 { reg_last_read[ri] = reg_last_read[ri].max(c); }
            }
        }
        ddr_wr_min_c = c + 1;
    }

    // 6e. Schedule Core 0 primary output captures (`OP_IO_OUT`) in EXACT `io_out_map` order & `OP_TRAP`!
    let mut io_out_min_c = ddr_phase1_len;
    for (idx, &out_nid) in io_out_nodes_ordered.iter().enumerate() {
        let (sa_slot, rdy) = ensure_resident(0, out_nid, &mut allocs, &mut torus, io_out_min_c, &[out_nid], &rem_uses)?;
        let c = torus.next_local_slot(0, io_out_min_c.max(rdy), None);
        torus.reserve_local_op(0, c, None);
        allocs[0].set_insn(c, encode(OP_IO_OUT, RF_DISCARD_SLOT, sa_slot, 0, 0, (idx as u32) & 0xffff));
        allocs[0].active_ops += 1;
        allocs[0].record_read(sa_slot, c);
        if let Op32::RegRead(ri) = design.nodes[out_nid] {
            if reg_owner[ri] == 0 { reg_last_read[ri] = reg_last_read[ri].max(c); }
        }
        io_out_min_c = c + 1;
    }
    for &(trap_nid, code) in &design.traps {
        let (sa_slot, rdy) = ensure_resident(0, trap_nid, &mut allocs, &mut torus, ddr_phase1_len, &[trap_nid], &rem_uses)?;
        let c = torus.next_local_slot(0, rdy.max(ddr_phase1_len), None);
        torus.reserve_local_op(0, c, None);
        allocs[0].set_insn(c, encode(OP_TRAP, RF_DISCARD_SLOT, sa_slot, 0, 0, code & 0xffff));
        allocs[0].active_ops += 1;
        allocs[0].record_read(sa_slot, c);
        if let Op32::RegRead(ri) = design.nodes[trap_nid] {
            if reg_owner[ri] == 0 { reg_last_read[ri] = reg_last_read[ri].max(c); }
        }
    }

    // 6f. Commit every sequential register's next-state value into its permanent RF slot!
    //     First snapshot any direct same-lane `RegRead(other)` -> `Reg(ri)` shift-register copy
    //     into a temp slot BEFORE any permanent register slot is overwritten (prevents WAR hazards
    //     on arbitrary LFSR / shift-register / swap cycles!).
    let mut reg_src_override: HashMap<usize, (u16, usize)> = HashMap::new();
    for (ri, r) in design.regs.iter().enumerate() {
        let own = reg_owner[ri];
        if let Op32::RegRead(other) = design.nodes[r.next] {
            if other != ri && reg_owner[other] == own {
                let perm_other = reg_locations[other].1;
                let mut c = torus.next_local_slot(own, ddr_phase1_len, Some(wb_alu));
                let (tmp, c2) = alloc_temp_or_spill(own, &mut allocs, &mut torus, c, c + h_alu, c + wb_alu, &[r.next], &rem_uses)?;
                c = torus.next_local_slot(own, c2, Some(wb_alu));
                torus.reserve_local_op(own, c, Some(c + wb_alu));
                allocs[own].set_insn(c, encode(OP_LUT3, tmp, perm_other, zero_slot[own], zero_slot[own], LUT3_MOV_A));
                allocs[own].active_ops += 1;
                allocs[own].record_read(tmp, c + wb_alu);
                reg_last_read[other] = reg_last_read[other].max(c);
                reg_src_override.insert(ri, (tmp, c + h_alu));
            }
        }
    }

    let mut max_commit_pc = max_sh_commit_pc;
    for (ri, r) in design.regs.iter().enumerate() {
        let own = reg_owner[ri];
        let perm_slot = reg_locations[ri].1;
        // Skip self-hold register (`next == RegRead(ri)`)!
        if matches!(design.nodes[r.next], Op32::RegRead(x) if x == ri) {
            continue;
        }
        let (src_slot, rdy) = if let Some(&ov) = reg_src_override.get(&ri) {
            ov
        } else {
            ensure_resident(own, r.next, &mut allocs, &mut torus, ddr_phase1_len, &[r.next], &rem_uses)?
        };
        if src_slot == perm_slot {
            continue;
        }
        let min_for_war = (reg_last_read[ri] + 1).saturating_sub(h_alu);
        let c = torus.next_local_slot(own, rdy.max(min_for_war).max(ddr_phase1_len), Some(wb_alu));
        torus.reserve_local_op(own, c, Some(c + wb_alu));
        // `OP_LUT3(LUT3_MOV_A, src_slot, 0, 0)` copies `src_slot -> perm_slot` in 1 cycle!
        allocs[own].set_insn(c, encode(OP_LUT3, perm_slot, src_slot, zero_slot[own], zero_slot[own], LUT3_MOV_A));
        allocs[own].active_ops += 1;
        allocs[own].record_read(src_slot, c);
        max_commit_pc = max_commit_pc.max(c + wb_alu);
    }

    // 7. Compute uniform lock-step `prog_len` across all `P` cores!
    //    Every issued instruction AND every `wb4` commit AND every `sh_d1` commit finishes by `prog_len - 1`,
    //    so cycle `c + 1` starts at `pc = 0` with 100% of next-state regs & arrays committed in RF/SHMEM!
    let mut prog_len = max_commit_pc + 1;
    for l in 0..p_count {
        prog_len = prog_len.max(allocs[l].insns.len());
    }
    for (c, row) in torus.wb4_busy.iter().enumerate() {
        if row.iter().any(|&b| b) {
            prog_len = prog_len.max(c + 1);
        }
    }
    prog_len = prog_len.max(1);

    let mut lanes = Vec::with_capacity(p_count);
    let mut total_spills = 0usize;
    for (l, mut a) in allocs.into_iter().enumerate() {
        a.insns.resize(prog_len, encode(OP_NOP, RF_DISCARD_SLOT, 0, 0, 0, 0));
        let nop_ops = prog_len.saturating_sub(a.active_ops);
        total_spills += a.spill_count;
        lanes.push(LaneProgram {
            lane_id: l,
            x: l % gx,
            y: l / gx,
            insns: a.insns,
            init_rf: a.init_rf,
            init_shmem: a.init_shmem,
            num_const_slots: a.const_slots.len(),
            num_reg_slots: reg_count_per_lane[l],
            peak_rf_slots: a.peak_rf,
            spill_count: a.spill_count,
            active_ops: a.active_ops,
            nop_ops,
            send_ops: a.send_ops,
        });
    }

    Ok(CompiledProgram {
        top_module: design.top_module.clone(),
        four_state: design.four_state,
        instances,
        grid_x: gx,
        grid_y: gy,
        bidir_x,
        bidir_y,
        num_lanes: p_count,
        prog_len,
        hazard_alu: h_alu,
        torus_hop_lat: hop_lat,
        warmup_steps: compute_warmup_steps(gx, gy, bidir_x, bidir_y, hop_lat),
        page_len: cfg.page_len,
        total_sends,
        total_hops,
        total_spills,
        opt_stats: design.stats.clone(),
        lanes,
        io_in_map,
        io_out_map,
        reg_locations,
        ddr_init_words,
        ddr_rd_cnt,
        ddr_wr_cnt,
        ddr_phase1_len,
    })
}
