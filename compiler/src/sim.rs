//! Cycle-exact software model of the Siderix-compiled `svvp_mesh` FPGA hardware.
//!
//! Mirrors the SVVP RTL core specification:
//! - Read-Before-Write `1024x32` RF with `D = 4` delayed writeback + 3-tap `wb2 > wb3 > wb4` bypass (`H_ALU = 2`)
//! - Decoupled `OP_ARR_LD` (`ld1..ld4 -> wb4`, `H_ARR_LD = 5`) and 3-stage `OP_MUL` (`m1..m7 -> wb4`, `H_MUL = 8`)
//! - Read-Before-Write `1024x32` `shmem` with `D = 1` delayed store (`sh_d1`)
//! - Core 0 DDR DUT Memory Portal (`OP_DDR_RD_REQ`, `OP_DDR_RD_VAL`, `OP_DDR_WR_REQ`)
//! - Mode 0 Resident (`CMD_RUN`) and Mode 1 Paged (`CMD_RUN_PAGE`) IMEM execution
//! - Bufferless unidirectional 2D Torus XY router (`east`/`south` links)
//! - Multi-batch continuous AXI-HP DMA streaming (`IO_BATCH_CAP = 2048` words)

#![allow(dead_code)]

use std::collections::VecDeque;

use svvp_isa::*;

use crate::schedule::{CompiledProgram, RF_CAP, RF_DISCARD_SLOT, SHMEM_CAP, SHMEM_DISCARD_ADDR};

#[inline(always)]
fn eval_alu32_exact(op: u8, imm: u32, a: u32, b: u32, c: u32, d: u32) -> u32 {
    eval_fast_alu33(op, a as u64, b as u64, c as u64, d as u64, imm) as u32
}

#[inline(always)]
fn eval_mul32_exact(a: u32, b: u32, hi: bool) -> u32 {
    let prod = (a as u64) * (b as u64);
    if hi { (prod >> 32) as u32 } else { prod as u32 }
}

/// Exact deterministic bidirectional 2D Torus DOR router (`E/W/S/N`, zero runtime crossbar!).
/// Packet header `[31]=valid, [25:16]=dst, [9]=dy_neg, [8:5]=dy_mag, [4]=dx_neg, [3:0]=dx_mag`.
#[inline(always)]
fn route_torus_xy_bidir_sim(
    e_in: [u32; 2],
    w_in: [u32; 2],
    s_in: [u32; 2],
    n_in: [u32; 2],
    loc_v: bool,
    loc_dst: u32,
    loc_imm: u32,
    loc_pay: u32,
) -> ([u32; 2], [u32; 2], [u32; 2], [u32; 2], bool, u32, u32) {
    let e_v = (e_in[0] >> 31) != 0;
    let e_dst = (e_in[0] >> 16) & 0x3ff;
    let (e_dx, _, e_dy, e_dyn) = decode_send_imm(e_in[0]);

    let w_v = (w_in[0] >> 31) != 0;
    let w_dst = (w_in[0] >> 16) & 0x3ff;
    let (w_dx, _, w_dy, w_dyn) = decode_send_imm(w_in[0]);

    let s_v = (s_in[0] >> 31) != 0;
    let s_dst = (s_in[0] >> 16) & 0x3ff;
    let (_, _, s_dy, _) = decode_send_imm(s_in[0]);

    let n_v = (n_in[0] >> 31) != 0;
    let n_dst = (n_in[0] >> 16) & 0x3ff;
    let (_, _, n_dy, _) = decode_send_imm(n_in[0]);

    let (l_dx, l_dxn, l_dy, l_dyn) = decode_send_imm(loc_imm);

    let e_fwd_e = e_v && e_dx != 0;
    let e_turn_s = e_v && e_dx == 0 && e_dy != 0 && !e_dyn;
    let e_turn_n = e_v && e_dx == 0 && e_dy != 0 && e_dyn;
    let e_deliv = e_v && e_dx == 0 && e_dy == 0;

    let w_fwd_w = w_v && w_dx != 0;
    let w_turn_s = w_v && w_dx == 0 && w_dy != 0 && !w_dyn;
    let w_turn_n = w_v && w_dx == 0 && w_dy != 0 && w_dyn;
    let w_deliv = w_v && w_dx == 0 && w_dy == 0;

    let s_fwd_s = s_v && s_dy != 0;
    let s_deliv = s_v && s_dy == 0;

    let n_fwd_n = n_v && n_dy != 0;
    let n_deliv = n_v && n_dy == 0;

    let l_inj_e = loc_v && l_dx != 0 && !l_dxn;
    let l_inj_w = loc_v && l_dx != 0 && l_dxn;
    let l_inj_s = loc_v && l_dx == 0 && l_dy != 0 && !l_dyn;
    let l_inj_n = loc_v && l_dx == 0 && l_dy != 0 && l_dyn;

    assert!((e_fwd_e as u8) + (l_inj_e as u8) <= 1, "2D Torus East link contention!");
    assert!((w_fwd_w as u8) + (l_inj_w as u8) <= 1, "2D Torus West link contention!");
    assert!(
        (s_fwd_s as u8) + (e_turn_s as u8) + (w_turn_s as u8) + (l_inj_s as u8) <= 1,
        "2D Torus South link contention!"
    );
    assert!(
        (n_fwd_n as u8) + (e_turn_n as u8) + (w_turn_n as u8) + (l_inj_n as u8) <= 1,
        "2D Torus North link contention!"
    );
    assert!(
        (e_deliv as u8) + (w_deliv as u8) + (s_deliv as u8) + (n_deliv as u8) <= 1,
        "2D Torus local delivery contention!"
    );

    let mk_hdr = |dst: u32, dx: u32, dxn: bool, dy: u32, dyn_: bool| -> u32 {
        (1u32 << 31) | ((dst & 0x3ff) << 16) | encode_send_imm(dx, dxn, dy, dyn_)
    };

    let e_out = if e_fwd_e {
        [mk_hdr(e_dst, e_dx - 1, false, e_dy, e_dyn), e_in[1]]
    } else if l_inj_e {
        [mk_hdr(loc_dst, l_dx - 1, false, l_dy, l_dyn), loc_pay]
    } else {
        [0, 0]
    };

    let w_out = if w_fwd_w {
        [mk_hdr(w_dst, w_dx - 1, true, w_dy, w_dyn), w_in[1]]
    } else if l_inj_w {
        [mk_hdr(loc_dst, l_dx - 1, true, l_dy, l_dyn), loc_pay]
    } else {
        [0, 0]
    };

    let s_out = if s_fwd_s {
        [mk_hdr(s_dst, 0, false, s_dy - 1, false), s_in[1]]
    } else if e_turn_s {
        [mk_hdr(e_dst, 0, false, e_dy - 1, false), e_in[1]]
    } else if w_turn_s {
        [mk_hdr(w_dst, 0, false, w_dy - 1, false), w_in[1]]
    } else if l_inj_s {
        [mk_hdr(loc_dst, 0, false, l_dy - 1, false), loc_pay]
    } else {
        [0, 0]
    };

    let n_out = if n_fwd_n {
        [mk_hdr(n_dst, 0, false, n_dy - 1, true), n_in[1]]
    } else if e_turn_n {
        [mk_hdr(e_dst, 0, false, e_dy - 1, true), e_in[1]]
    } else if w_turn_n {
        [mk_hdr(w_dst, 0, false, w_dy - 1, true), w_in[1]]
    } else if l_inj_n {
        [mk_hdr(loc_dst, 0, false, l_dy - 1, true), loc_pay]
    } else {
        [0, 0]
    };

    let rx_we = e_deliv || w_deliv || s_deliv || n_deliv;
    let (rx_dst, rx_pay) = if e_deliv {
        (e_dst, e_in[1])
    } else if w_deliv {
        (w_dst, w_in[1])
    } else if s_deliv {
        (s_dst, s_in[1])
    } else {
        (n_dst, n_in[1])
    };

    (e_out, w_out, s_out, n_out, rx_we, rx_dst, rx_pay)
}

#[derive(Clone)]
struct CoreSim {
    imem: Vec<Insn72>,
    rf: Vec<u32>,
    shmem: Vec<u32>,
    stim_buf: Vec<u32>,
    trace_buf: Vec<u32>,
    ddr_req_addr: Vec<u32>,
    ddr_rsp_val: Vec<u32>,
    ddr_wr_addr: Vec<u32>,
    ddr_wr_data: Vec<u32>,

    pc: usize,
    stim_ptr: usize,
    tr_ptr: usize,
    ddr_rq_ptr: usize,
    ddr_rv_ptr: usize,
    ddr_wr_ptr: usize,

    wb: [(bool, u32, u32); 4],
    ld: [(bool, u32, u32); 4],
    mul: [(bool, u32, u32); 7],
    sh_d1: (bool, u32, u32),
}

impl CoreSim {
    fn new(insns: &[Insn72], init_rf: &[(u16, u32)], init_shmem: &[(u16, u32)]) -> Self {
        let mut rf = vec![0u32; RF_CAP];
        for &(slot, v) in init_rf {
            rf[(slot as usize) & (RF_CAP - 1)] = v;
        }
        let mut shmem = vec![0u32; SHMEM_CAP];
        for &(addr, v) in init_shmem {
            shmem[(addr as usize) & (SHMEM_CAP - 1)] = v;
        }
        Self {
            imem: insns.to_vec(),
            rf,
            shmem,
            stim_buf: vec![0u32; IO_BATCH_CAP],
            trace_buf: vec![0u32; IO_BATCH_CAP],
            ddr_req_addr: vec![0u32; DDR_PORTAL_CAP],
            ddr_rsp_val: vec![0u32; DDR_PORTAL_CAP],
            ddr_wr_addr: vec![0u32; DDR_PORTAL_CAP],
            ddr_wr_data: vec![0u32; DDR_PORTAL_CAP],
            pc: 0,
            stim_ptr: 0,
            tr_ptr: 0,
            ddr_rq_ptr: 0,
            ddr_rv_ptr: 0,
            ddr_wr_ptr: 0,
            wb: [(false, RF_DISCARD_SLOT as u32, 0); 4],
            ld: [(false, RF_DISCARD_SLOT as u32, 0); 4],
            mul: [(false, RF_DISCARD_SLOT as u32, 0); 7],
            sh_d1: (false, SHMEM_DISCARD_ADDR as u32, 0),
        }
    }

    fn reset_pass_pipe(&mut self, reset_io_ptrs: bool) {
        self.pc = 0;
        if reset_io_ptrs {
            self.stim_ptr = 0;
            self.tr_ptr = 0;
            self.ddr_rq_ptr = 0;
            self.ddr_rv_ptr = 0;
            self.ddr_wr_ptr = 0;
        }
        self.wb = [(false, RF_DISCARD_SLOT as u32, 0); 4];
        self.ld = [(false, RF_DISCARD_SLOT as u32, 0); 4];
        self.mul = [(false, RF_DISCARD_SLOT as u32, 0); 7];
        self.sh_d1 = (false, SHMEM_DISCARD_ADDR as u32, 0);
    }
}

#[derive(Debug, Clone)]
pub struct ExecutionPlan {
    pub total_cycles: usize,
    pub is_paged: bool,
    pub page_len: usize,
    pub num_pages: usize,
    pub has_ddr_mem: bool,
    pub ddr_requires_single_cycle_batch: bool,
    pub paged_requires_single_cycle_batch: bool,
    pub max_cycles_per_batch: usize,
    pub full_batch_cycles: usize,
    pub full_batches: usize,
    pub tail_cycles: usize,
    pub total_batches: usize,
    pub stim_words_per_cycle: usize,
    pub trace_words_per_cycle: usize,
    pub expected_stim_words: usize,
    pub expected_trace_words: usize,
}

/// Single authoritative execution planner shared between `ExecSim`, `emit_hw_artifacts`,
/// and `program.json`. Rejects capacity/field overflows cleanly and NEVER truncates cycles!
pub fn plan_execution(
    prog: &CompiledProgram,
    requested_cycles: usize,
    imem_depth: usize,
) -> Result<ExecutionPlan, String> {
    if requested_cycles == 0 {
        return Err("Requested cycle count must be >= 1".to_string());
    }
    let stim_w = prog.io_in_map.len();
    let trace_w = prog.io_out_map.len();
    if stim_w > IO_USABLE_WORDS {
        return Err(format!(
            "Single-cycle stimulus width ({stim_w} words) exceeds Core 0 IO buffer capacity ({IO_USABLE_WORDS} words)"
        ));
    }
    if trace_w > IO_USABLE_WORDS {
        return Err(format!(
            "Single-cycle trace width ({trace_w} words) exceeds Core 0 IO buffer capacity ({IO_USABLE_WORDS} words)"
        ));
    }
    if imem_depth < 2 || imem_depth > (u16::MAX as usize) {
        return Err(format!("Invalid imem_depth {imem_depth} (must be in 2..={})", u16::MAX));
    }

    let prog_len = prog.prog_len.max(1);
    let is_paged = prog.page_len.is_some();
    let page_len = prog.page_len.unwrap_or(imem_depth / 2);
    if is_paged {
        if page_len == 0 || page_len > imem_depth / 2 {
            return Err(format!(
                "Invalid paged imem page_len {page_len} for imem_depth {imem_depth} (max {})",
                imem_depth / 2
            ));
        }
    } else if prog_len > imem_depth || prog_len > (u16::MAX as usize) {
        return Err(format!(
            "Resident prog_len {prog_len} exceeds imem_depth {imem_depth} or 16-bit CMD_RUN field"
        ));
    }
    let num_pages = if is_paged {
        (prog_len + page_len - 1) / page_len
    } else {
        1
    };

    let has_ddr_mem = prog.ddr_rd_cnt > 0 || prog.ddr_wr_cnt > 0;
    if has_ddr_mem {
        if prog.ddr_rd_cnt > 255 || prog.ddr_wr_cnt > 255 {
            return Err(format!(
                "DDR portal transaction count exceeds 8-bit CMD_SET_DDR_BASE limit (rd={}, wr={})",
                prog.ddr_rd_cnt, prog.ddr_wr_cnt
            ));
        }
        if prog.ddr_phase1_len > (u16::MAX as usize) {
            return Err(format!(
                "DDR phase1_len {} exceeds 16-bit CMD_SET_DDR_BASE limit",
                prog.ddr_phase1_len
            ));
        }
        if !is_paged && requested_cycles > (u16::MAX as usize) {
            return Err(format!(
                "Resident DDR-portal single CMD_RUN supports at most {} cycles (got {requested_cycles})",
                u16::MAX
            ));
        }
    }

    let ddr_requires_single_cycle_batch = has_ddr_mem;
    let paged_requires_single_cycle_batch = is_paged;
    let max_cycles_per_batch = if is_paged || has_ddr_mem {
        1
    } else {
        let max_in = if stim_w == 0 { usize::MAX } else { IO_USABLE_WORDS / stim_w };
        let max_out = if trace_w == 0 { usize::MAX } else { IO_USABLE_WORDS / trace_w };
        let max_steps_cyc = (u32::MAX as usize) / prog_len;
        max_in.min(max_out).min(max_steps_cyc).max(1)
    };

    let full_batch_cycles = requested_cycles.min(max_cycles_per_batch);
    let full_batches = requested_cycles / full_batch_cycles;
    let tail_cycles = requested_cycles % full_batch_cycles;
    let total_batches = full_batches + usize::from(tail_cycles > 0);
    assert_eq!(full_batches * full_batch_cycles + tail_cycles, requested_cycles);

    // Checked command-field bounds for both full batches and optional tail batch!
    let check_batch = |b_cyc: usize| -> Result<(), String> {
        let b_stim = b_cyc.checked_mul(stim_w).ok_or_else(|| "Batch stimulus word count overflow".to_string())?;
        let b_trace = b_cyc.checked_mul(trace_w).ok_or_else(|| "Batch trace word count overflow".to_string())?;
        let b_steps = b_cyc.checked_mul(prog_len).ok_or_else(|| "Batch step count overflow".to_string())?;
        if b_stim > IO_USABLE_WORDS || b_stim > (u16::MAX as usize) {
            return Err(format!("Batch stimulus words {b_stim} exceed IO/command limit"));
        }
        if b_trace > IO_USABLE_WORDS || b_trace > (u16::MAX as usize) {
            return Err(format!("Batch trace words {b_trace} exceed IO/command limit"));
        }
        if b_steps > (u32::MAX as usize) {
            return Err(format!("Batch step count {b_steps} exceeds 32-bit command field"));
        }
        Ok(())
    };
    check_batch(full_batch_cycles)?;
    if tail_cycles > 0 {
        check_batch(tail_cycles)?;
    }

    let expected_stim_words = requested_cycles
        .checked_mul(stim_w)
        .ok_or_else(|| "Total stimulus word count overflow".to_string())?;
    let expected_trace_words = requested_cycles
        .checked_mul(trace_w)
        .ok_or_else(|| "Total trace word count overflow".to_string())?;

    Ok(ExecutionPlan {
        total_cycles: requested_cycles,
        is_paged,
        page_len,
        num_pages,
        has_ddr_mem,
        ddr_requires_single_cycle_batch,
        paged_requires_single_cycle_batch,
        max_cycles_per_batch,
        full_batch_cycles,
        full_batches,
        tail_cycles,
        total_batches,
        stim_words_per_cycle: stim_w,
        trace_words_per_cycle: trace_w,
        expected_stim_words,
        expected_trace_words,
    })
}

#[derive(Debug, Clone)]
pub struct RunResult {
    pub cycles: usize,
    pub num_batches: usize,
    pub batch_cycles: usize,
    pub tail_cycles: usize,
    pub hw_steps: usize,
    /// Per-cycle captured 32-bit outputs on Core 0: `outputs[cycle][io_out_idx]`.
    pub outputs: Vec<Vec<u32>>,
    pub lane0_trace_hash: u64,
    pub lane0_trap_code: u32,
}

pub struct ExecSim {
    pub prog: CompiledProgram,
    cores: Vec<CoreSim>,
    ddr_mem: Vec<u32>,
}

impl ExecSim {
    pub fn new(prog: CompiledProgram) -> Self {
        let cores = prog
            .lanes
            .iter()
            .map(|lp| CoreSim::new(&lp.insns, &lp.init_rf, &lp.init_shmem))
            .collect();
        let ddr_mem = prog.ddr_init_words.clone();
        Self { prog, cores, ddr_mem }
    }

    fn exec_phase_b_slice(
        &mut self,
        sub_pc_base: usize,
        sub_len: usize,
        sub_steps: usize,
        reset_io_ptrs: bool,
        trap_code: &mut u32,
    ) -> usize {
        let gx = self.prog.grid_x;
        let gy = self.prog.grid_y;
        let p_count = self.prog.num_lanes;
        let ddr_mask = DDR_PORTAL_CAP - 1;
        let ddr_discard = DDR_PORTAL_USABLE;

        for core in &mut self.cores {
            core.reset_pass_pipe(reset_io_ptrs);
        }
        let hop_lat = self.prog.torus_hop_lat.max(1);
        let warmup_steps = self.prog.warmup_steps;
        let mut east_q: Vec<VecDeque<[u32; 2]>> = (0..p_count)
            .map(|_| VecDeque::from(vec![[0, 0]; hop_lat]))
            .collect();
        let mut west_q: Vec<VecDeque<[u32; 2]>> = (0..p_count)
            .map(|_| VecDeque::from(vec![[0, 0]; hop_lat]))
            .collect();
        let mut south_q: Vec<VecDeque<[u32; 2]>> = (0..p_count)
            .map(|_| VecDeque::from(vec![[0, 0]; hop_lat]))
            .collect();
        let mut north_q: Vec<VecDeque<[u32; 2]>> = (0..p_count)
            .map(|_| VecDeque::from(vec![[0, 0]; hop_lat]))
            .collect();

        let active_end = warmup_steps + sub_steps;
        let total_steps = active_end + PIPE_DRAIN_CYCLES;

        for step in 0..total_steps {
            let active = step >= warmup_steps && step < active_end;
            let mut next_east_push = vec![[0u32; 2]; p_count];
            let mut next_west_push = vec![[0u32; 2]; p_count];
            let mut next_south_push = vec![[0u32; 2]; p_count];
            let mut next_north_push = vec![[0u32; 2]; p_count];

            for lane in 0..p_count {
                let is_io = lane == 0;
                let core = &mut self.cores[lane];
                let eff_pc = (sub_pc_base + core.pc) % core.imem.len();
                let insn = core.imem[eff_pc];
                let op = if active { decode_op(insn) } else { OP_NOP };
                let dst = decode_dst(insn) as u32;
                let sa = decode_a(insn) as u32;
                let sb = decode_b(insn) as u32;
                let sc = decode_c(insn) as u32;
                let sd = decode_d(insn) as u32;
                let imm = decode_imm(insn);

                // 1. Read-Before-Write on RF (4 independent read ports a, b, c, d for OP_LUT4)!
                let raw_a = core.rf[(sa as usize) & (RF_CAP - 1)];
                let raw_b = core.rf[(sb as usize) & (RF_CAP - 1)];
                let raw_c = core.rf[(sc as usize) & (RF_CAP - 1)];
                let raw_d = core.rf[(sd as usize) & (RF_CAP - 1)];

                let (wb2_we, wb2_dst, wb2_val) = core.wb[1];
                let (wb3_we, wb3_dst, wb3_val) = core.wb[2];
                let (wb4_we, wb4_dst, wb4_val) = core.wb[3];
                let eff_wb = if wb4_we { wb4_dst } else { RF_DISCARD_SLOT as u32 };
                core.rf[(eff_wb as usize) & (RF_CAP - 1)] = wb4_val;

                // 2. 3-tap forwarding bypass: wb2 > wb3 > wb4 > RF (`H_ALU = 2`!)
                let bypass = |src: u32, raw: u32| -> u32 {
                    if wb2_we && wb2_dst == src {
                        wb2_val
                    } else if wb3_we && wb3_dst == src {
                        wb3_val
                    } else if wb4_we && wb4_dst == src {
                        wb4_val
                    } else {
                        raw
                    }
                };
                let a = bypass(sa, raw_a);
                let b = bypass(sb, raw_b);
                let c = bypass(sc, raw_c);
                let d = bypass(sd, raw_d);

                // 3. ALU (including OP_LUT4) + MUL
                let alu_val = eval_alu32_exact(op, imm, a, b, c, d);
                let mul_val = eval_mul32_exact(a, b, (imm & 1) != 0);

                // 4. Read-Before-Write on shmem!
                let sh_addr = imm.wrapping_add(a) & ((SHMEM_CAP - 1) as u32);
                let sh_val = core.shmem[sh_addr as usize];
                let (sh_we_d1, sh_addr_d1, sh_val_d1) = core.sh_d1;
                let eff_sh = if sh_we_d1 { sh_addr_d1 } else { SHMEM_DISCARD_ADDR as u32 };
                core.shmem[(eff_sh as usize) & (SHMEM_CAP - 1)] = sh_val_d1;
                core.sh_d1 = ((op == OP_ARR_ST) && ((c & 1) != 0), sh_addr, b);

                // 5. Core 0 I/O + DDR DUT Memory Portal + TRAP
                let is_io_in = op == OP_IO_IN;
                let is_ddr_rd_val = op == OP_DDR_RD_VAL;
                let io_in_val = if is_io {
                    let v = core.stim_buf[core.stim_ptr & (IO_BATCH_CAP - 1)];
                    if is_io_in { core.stim_ptr += 1; }
                    v
                } else {
                    0
                };
                let ddr_rd_v = if is_io {
                    let v = core.ddr_rsp_val[core.ddr_rv_ptr & ddr_mask];
                    if is_ddr_rd_val { core.ddr_rv_ptr += 1; }
                    v
                } else {
                    0
                };
                if is_io {
                    let is_io_out = op == OP_IO_OUT;
                    let eff_tr = if is_io_out {
                        core.tr_ptr & (IO_BATCH_CAP - 1)
                    } else {
                        IO_USABLE_WORDS
                    };
                    core.trace_buf[eff_tr] = a;
                    if is_io_out { core.tr_ptr += 1; }

                    let is_ddr_rd_req = op == OP_DDR_RD_REQ;
                    let eff_dr = if is_ddr_rd_req {
                        core.ddr_rq_ptr & ddr_mask
                    } else {
                        ddr_discard
                    };
                    core.ddr_req_addr[eff_dr] = a.wrapping_add(imm);
                    if is_ddr_rd_req { core.ddr_rq_ptr += 1; }

                    let is_ddr_wr_req = op == OP_DDR_WR_REQ;
                    let eff_dw = if is_ddr_wr_req {
                        core.ddr_wr_ptr & ddr_mask
                    } else {
                        ddr_discard
                    };
                    core.ddr_wr_addr[eff_dw] = (a.wrapping_add(imm) & 0x7fff_ffff) | ((c & 1) << 31);
                    core.ddr_wr_data[eff_dw] = b;
                    if is_ddr_wr_req { core.ddr_wr_ptr += 1; }

                    if op == OP_TRAP && (a & 1) != 0 && *trap_code == 0 {
                        *trap_code = (imm & 0xffff) | 1;
                    }
                }

                // 6. Bidirectional 2D Torus DOR router (`E/W/S/N`)!
                let x = lane % gx;
                let y = lane / gx;
                let prev_x = if x == 0 { gx - 1 } else { x - 1 };
                let next_x = if x + 1 == gx { 0 } else { x + 1 };
                let prev_y = if y == 0 { gy - 1 } else { y - 1 };
                let next_y = if y + 1 == gy { 0 } else { y + 1 };
                let e_in = east_q[y * gx + prev_x].pop_front().unwrap();
                let w_in = west_q[y * gx + next_x].pop_front().unwrap();
                let s_in = south_q[prev_y * gx + x].pop_front().unwrap();
                let n_in = north_q[next_y * gx + x].pop_front().unwrap();
                let (e_out, w_out, s_out, n_out, rx_we, rx_dst, rx_pay) =
                    route_torus_xy_bidir_sim(e_in, w_in, s_in, n_in, op == OP_SEND, dst, imm, a);
                next_east_push[lane] = e_out;
                next_west_push[lane] = w_out;
                next_south_push[lane] = s_out;
                next_north_push[lane] = n_out;

                // 7. Advance unified D=4 writeback pipe & assert disjoint wb4 merge!
                let (m7_we, m7_dst, m7_val) = core.mul[6];
                let (ld4_we, ld4_dst, ld4_val) = core.ld[3];
                let (wb3_we, wb3_dst, wb3_val) = core.wb[2];
                let wb_writers = (rx_we as u8) + (m7_we as u8) + (ld4_we as u8) + (wb3_we as u8);
                assert!(
                    wb_writers <= 1,
                    "Lane {lane} step {step} (pc={eff_pc}): wb4 writeback collision (rx={rx_we} m7={m7_we} ld4={ld4_we} wb3={wb3_we})!"
                );

                let wb4_next = if rx_we {
                    (true, rx_dst, rx_pay)
                } else if m7_we {
                    (true, m7_dst, m7_val)
                } else if ld4_we {
                    (true, ld4_dst, ld4_val)
                } else {
                    (wb3_we, wb3_dst, wb3_val)
                };

                let rf_disc = RF_DISCARD_SLOT as u32;
                let is_mul = op == OP_MUL && dst != rf_disc;
                let is_ld = op == OP_ARR_LD && dst != rf_disc;
                let is_fast = op_writes_rf(op) && op != OP_MUL && op != OP_ARR_LD && dst != rf_disc;
                let fast_val = if is_io && is_io_in {
                    io_in_val
                } else if is_io && is_ddr_rd_val {
                    ddr_rd_v
                } else {
                    alu_val
                };

                core.wb[3] = wb4_next;
                core.wb[2] = core.wb[1];
                core.wb[1] = core.wb[0];
                core.wb[0] = (is_fast, dst, fast_val);

                core.ld[3] = core.ld[2];
                core.ld[2] = core.ld[1];
                core.ld[1] = core.ld[0];
                core.ld[0] = (is_ld, dst, sh_val);

                core.mul[6] = core.mul[5];
                core.mul[5] = core.mul[4];
                core.mul[4] = core.mul[3];
                core.mul[3] = core.mul[2];
                core.mul[2] = core.mul[1];
                core.mul[1] = core.mul[0];
                core.mul[0] = (is_mul, dst, mul_val);

                core.pc = if active {
                    if core.pc + 1 >= sub_len { 0 } else { core.pc + 1 }
                } else {
                    0
                };
            }

            for lane in 0..p_count {
                east_q[lane].push_back(next_east_push[lane]);
                west_q[lane].push_back(next_west_push[lane]);
                south_q[lane].push_back(next_south_push[lane]);
                north_q[lane].push_back(next_north_push[lane]);
            }
        }
        total_steps
    }

    fn service_ddr_reads(&mut self) {
        let ddr_mask = DDR_PORTAL_CAP - 1;
        for di in 0..self.prog.ddr_rd_cnt {
            let waddr = self.cores[0].ddr_req_addr[di & ddr_mask] as usize;
            let val = self.ddr_mem.get(waddr).copied().unwrap_or(0);
            self.cores[0].ddr_rsp_val[di & ddr_mask] = val;
        }
    }

    fn service_ddr_writes(&mut self) {
        let ddr_mask = DDR_PORTAL_CAP - 1;
        for di in 0..self.prog.ddr_wr_cnt {
            let wword = self.cores[0].ddr_wr_addr[di & ddr_mask];
            let wdata = self.cores[0].ddr_wr_data[di & ddr_mask];
            if (wword >> 31) != 0 {
                let waddr = (wword & 0x7fff_ffff) as usize;
                if waddr >= self.ddr_mem.len() {
                    self.ddr_mem.resize(waddr + 1, 0);
                }
                self.ddr_mem[waddr] = wdata;
            }
        }
    }

    /// Runs `plan.total_cycles` DUT cycles in lock-step matching `run_svvp_core` bit-exactly
    /// (supporting Mode 0 resident + exact tail batch, Mode 0 DDR-portal split, and Mode 1 paged IMEM!).
    pub fn run_cycles_planned(
        &mut self,
        cycle_inputs: &[Vec<u32>],
        plan: &ExecutionPlan,
    ) -> Result<RunResult, String> {
        if cycle_inputs.len() != plan.total_cycles {
            return Err(format!(
                "Stimulus cycle count ({}) does not match ExecutionPlan total_cycles ({})",
                cycle_inputs.len(),
                plan.total_cycles
            ));
        }
        let total_cycles = plan.total_cycles;
        let prog_len = self.prog.prog_len.max(1);
        let out_per_cyc = plan.trace_words_per_cycle;

        let mut all_outputs: Vec<Vec<u32>> = Vec::with_capacity(total_cycles);
        let mut total_hw_steps = 0usize;

        let mut trap_code: u32 = 0;
        let mut total_trace_cnt: u32 = 0;
        let mut hash_lo: u32 = 0x8422_2325;
        let mut hash_hi: u32 = 0xcbf2_9ce4;

        let use_paged = plan.is_paged;
        let page_len = plan.page_len;
        let use_split_ddr = (!use_paged) && self.prog.ddr_rd_cnt > 0 && self.prog.ddr_phase1_len > 0;

        let mut batch_sizes: Vec<usize> = vec![plan.full_batch_cycles; plan.full_batches];
        if plan.tail_cycles > 0 {
            batch_sizes.push(plan.tail_cycles);
        }

        let mut cyc_off = 0usize;
        for b_cyc in batch_sizes {
            // Phase A (Core 0): Load batch stimulus words
            let mut si = 0usize;
            for c in 0..b_cyc {
                for &w in &cycle_inputs[cyc_off + c] {
                    self.cores[0].stim_buf[si & (IO_BATCH_CAP - 1)] = w;
                    si += 1;
                }
            }

            if use_paged {
                // Mode 1 Paged: execute each page slice `0..num_pages-1` independently
                let num_pages = plan.num_pages;
                let ddr_rd_page = if self.prog.ddr_rd_cnt > 0 && self.prog.ddr_phase1_len > 0 {
                    Some((self.prog.ddr_phase1_len - 1) / page_len)
                } else {
                    None
                };
                for pg in 0..num_pages {
                    let base = pg * page_len;
                    let plen = (prog_len - base).min(page_len).max(1);
                    total_hw_steps += self.exec_phase_b_slice(base, plen, plen, pg == 0, &mut trap_code);
                    if ddr_rd_page == Some(pg) {
                        self.service_ddr_reads();
                    }
                    if pg + 1 == num_pages && self.prog.ddr_wr_cnt > 0 {
                        self.service_ddr_writes();
                    }
                }
            } else if use_split_ddr {
                // Mode 0 DDR-portal even/odd split passes!
                let p1 = self.prog.ddr_phase1_len;
                let p2 = prog_len.saturating_sub(p1).max(1);
                total_hw_steps += self.exec_phase_b_slice(0, p1, p1, true, &mut trap_code);
                self.service_ddr_reads();
                total_hw_steps += self.exec_phase_b_slice(p1, p2, p2, false, &mut trap_code);
                if self.prog.ddr_wr_cnt > 0 {
                    self.service_ddr_writes();
                }
            } else {
                // Mode 0 Resident fast path (full batches + optional exact tail batch)!
                total_hw_steps += self.exec_phase_b_slice(0, prog_len, b_cyc * prog_len, true, &mut trap_code);
                if self.prog.ddr_wr_cnt > 0 {
                    self.service_ddr_writes();
                }
            }

            // Phase C (Core 0): Drain captured trace words + compute exact 64-bit ARX hash!
            let batch_trace_words = b_cyc * out_per_cyc;
            let mut batch_words = Vec::with_capacity(batch_trace_words);
            for ti in 0..batch_trace_words {
                let w = self.cores[0].trace_buf[ti & (IO_BATCH_CAP - 1)];
                batch_words.push(w);
                let (nh_lo, nh_hi) = trace_hash_step(hash_lo, hash_hi, w, total_trace_cnt);
                hash_lo = nh_lo;
                hash_hi = nh_hi;
                total_trace_cnt = total_trace_cnt.wrapping_add(1);
            }
            for c in 0..b_cyc {
                let start = c * out_per_cyc;
                let end = start + out_per_cyc;
                all_outputs.push(batch_words[start..end].to_vec());
            }

            cyc_off += b_cyc;
        }
        assert_eq!(cyc_off, total_cycles);

        Ok(RunResult {
            cycles: total_cycles,
            num_batches: plan.total_batches,
            batch_cycles: plan.full_batch_cycles,
            tail_cycles: plan.tail_cycles,
            hw_steps: total_hw_steps,
            outputs: all_outputs,
            lane0_trace_hash: (hash_lo as u64) | ((hash_hi as u64) << 32),
            lane0_trap_code: trap_code,
        })
    }
}
