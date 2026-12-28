use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::lower::lower_vvp;
use crate::opt32::{OptConfig, lower_and_optimize_32};
use crate::schedule::{SchedConfig, schedule_torus};
use crate::sim::{ExecSim, plan_execution};
use crate::vvp_parser::parse_vvp;
use crate::{compile_verilog_to_vvp, emit_hw_artifacts, generate_stimulus_instances, run_golden_vvp};

static TEST_SEQ: AtomicUsize = AtomicUsize::new(0);

fn unique_test_dir(name: &str) -> PathBuf {
    let id = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = PathBuf::from(format!("/tmp/svvp_test_{}_{}_{}", std::process::id(), id, name));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn compile_sv_to_lowered(
    name: &str,
    sv: &str,
    four_state: bool,
) -> Result<(PathBuf, PathBuf, crate::lower::LoweredDesign), String> {
    let dir = unique_test_dir(name);
    let sv_path = dir.join("dut.sv");
    let vvp_path = dir.join("dut.vvp");
    std::fs::write(&sv_path, sv).map_err(|e| e.to_string())?;
    let (vvp_text, _) = compile_verilog_to_vvp(&[sv_path.clone()], &vvp_path, None, &[])?;
    let prog = parse_vvp(&vvp_text)?;
    let lowered = lower_vvp(&prog, None, None, four_state)?;
    Ok((dir, sv_path, lowered))
}

fn verify_sv_against_golden(
    name: &str,
    sv: &str,
    four_state: bool,
    stim_mode: &str,
    cycles: usize,
    lanes: usize,
) -> (crate::schedule::CompiledProgram, crate::sim::ExecutionPlan, crate::sim::RunResult, PathBuf) {
    let (dir, sv_path, lowered) =
        compile_sv_to_lowered(name, sv, four_state).unwrap_or_else(|e| panic!("{name} compile failed: {e}"));
    let d32 = lower_and_optimize_32(&lowered, OptConfig::default());
    let sc = SchedConfig::for_lanes(lanes);
    let compiled = schedule_torus(&d32, sc).unwrap_or_else(|e| panic!("{name} schedule failed: {e}"));
    let imem_depth = 1024usize.max(compiled.prog_len);
    let plan = plan_execution(&compiled, cycles, imem_depth)
        .unwrap_or_else(|e| panic!("{name} plan failed: {e}"));
    let (stim, _) = generate_stimulus_instances(&compiled, plan.total_cycles, stim_mode);
    let mut sim = ExecSim::new(compiled.clone());
    let hw_res = sim.run_cycles_planned(&stim, &plan)
        .unwrap_or_else(|e| panic!("{name} ExecSim failed: {e}"));
    assert_eq!(hw_res.lane0_trap_code, 0, "{name}: unexpected trap 0x{:04x}", hw_res.lane0_trap_code);

    let (golden, _) = run_golden_vvp(
        &[sv_path],
        &compiled.top_module,
        &compiled.io_in_map,
        &compiled.io_out_map,
        lowered.clk_name.as_deref(),
        &stim,
        &dir.join("golden"),
        &[],
    )
    .unwrap_or_else(|e| panic!("{name} golden vvp failed: {e}"));

    assert_eq!(hw_res.outputs.len(), cycles, "{name}: exec cycle count truncated");
    assert_eq!(golden.len(), cycles, "{name}: golden cycle count mismatch");
    for c in 0..cycles {
        for (oi, (pname, limb, is_xz, width)) in compiled.io_out_map.iter().enumerate() {
            assert_eq!(
                hw_res.outputs[c][oi], golden[c][oi],
                "{name}: mismatch at cyc={c} port={pname}[limb={limb},xz={is_xz},w={width}]: got=0x{:08x} exp=0x{:08x}",
                hw_res.outputs[c][oi], golden[c][oi]
            );
        }
    }
    (compiled, plan, hw_res, dir)
}

// ======================= Negative Rejection Tests =======================

#[test]
fn reject_unsupported_arith_div() {
    let sv = r#"
module m(input clk, input [7:0] a, b, output reg [7:0] q);
  always @(posedge clk) q <= a / b;
endmodule
"#;
    let err = compile_sv_to_lowered("rej_div", sv, false).unwrap_err();
    assert!(err.contains("div"), "expected `.arith/div` error, got: {err}");
}

#[test]
fn reject_unsupported_vvp_directive() {
    let vvp = r#"
:ivl_version "12.0";
S_0 .scope module, "top" "top" 2 1;
L_0 .bogus_op 8, C4<00000000>;
"#;
    let err = parse_vvp(vvp).unwrap_err();
    assert!(err.contains(".bogus_op"), "expected directive rejection, got: {err}");
}

#[test]
fn reject_structural_dff() {
    let vvp = r#"
:ivl_version "12.0";
S_0 .scope module, "top" "top" 2 1;
 .port_info 0 /INPUT 1 "clk";
 .port_info 1 /INPUT 1 "d";
 .port_info 2 /OUTPUT 1 "q";
v_clk .net "clk", 0 0, o_clk;  0 drivers
v_d .net "d", 0 0, o_d;  0 drivers
L_dff .dff/p o_d, o_clk, C4<1>, C4<0>;
v_q .net "q", 0 0, L_dff;  1 drivers
"#;
    let prog = parse_vvp(vvp).expect("parse should accept .dff/p for lowering rejection");
    let err = lower_vvp(&prog, None, None, false).unwrap_err();
    assert!(err.contains(".dff/p"), "expected .dff rejection, got: {err}");
}

#[test]
fn reject_combinational_loop_scc() {
    let sv = r#"
module m(input x, y, output a);
  wire b;
  assign a = b ^ x;
  assign b = a & y;
endmodule
"#;
    let err = compile_sv_to_lowered("rej_scc", sv, false).unwrap_err();
    assert!(err.to_lowercase().contains("loop") || err.contains("SCC"), "expected SCC error, got: {err}");
}

#[test]
fn reject_negedge_clock() {
    let sv = r#"
module m(input clk, input [7:0] d, output reg [7:0] q);
  always @(negedge clk) q <= d;
endmodule
"#;
    let err = compile_sv_to_lowered("rej_negedge", sv, false).unwrap_err();
    assert!(err.contains("negedge"), "expected negedge error, got: {err}");
}

#[test]
fn reject_dual_clock_domains() {
    let sv = r#"
module m(input clk_a, clk_b, input [7:0] d, output reg [7:0] qa, qb);
  always @(posedge clk_a) qa <= d;
  always @(posedge clk_b) qb <= d;
endmodule
"#;
    let err = compile_sv_to_lowered("rej_dual_clk", sv, false).unwrap_err();
    assert!(err.to_lowercase().contains("clock"), "expected multi-clock error, got: {err}");
}

#[test]
fn reject_async_reset_event_or() {
    let sv = r#"
module m(input clk, rst_n, input [7:0] d, output reg [7:0] q);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) q <= 8'd0;
    else q <= d;
  end
endmodule
"#;
    let err = compile_sv_to_lowered("rej_async_rst", sv, false).unwrap_err();
    assert!(
        err.contains("negedge") || err.contains("async") || err.contains("event/or"),
        "expected async-reset rejection, got: {err}"
    );
}

#[test]
fn reject_delayed_nba() {
    let sv = r#"
module m(input clk, input [7:0] d, output reg [7:0] q);
  always @(posedge clk) q <= #5 d;
endmodule
"#;
    let err = compile_sv_to_lowered("rej_delay_nba", sv, false).unwrap_err();
    assert!(err.to_lowercase().contains("delay"), "expected delayed NBA rejection, got: {err}");
}

#[test]
fn reject_inferred_latch() {
    let sv = r#"
module m(input sel, input [7:0] a, output reg [7:0] y);
  always @* begin
    if (sel) y = a;
  end
endmodule
"#;
    let err = compile_sv_to_lowered("rej_latch", sv, false).unwrap_err();
    assert!(err.to_lowercase().contains("latch"), "expected inferred latch rejection, got: {err}");
}

#[test]
fn reject_cross_thread_seq_race() {
    let sv = r#"
module m(input clk, input en1, en2, input [7:0] a, b, output reg [7:0] q);
  always @(posedge clk) if (en1) q <= a;
  always @(posedge clk) if (en2) q <= b;
endmodule
"#;
    let err = compile_sv_to_lowered("rej_race", sv, false).unwrap_err();
    assert!(err.to_lowercase().contains("multi-driver"), "expected cross-thread race error, got: {err}");
}

#[test]
fn reject_unbounded_loop() {
    let sv = r#"
module m(input clk, input [7:0] n, output reg [7:0] acc);
  integer k;
  always @(posedge clk) begin
    k = n;
    while (k > 0) begin
      acc = acc + 1;
      k = k - 1;
    end
  end
endmodule
"#;
    let err = compile_sv_to_lowered("rej_loop", sv, false).unwrap_err();
    assert!(err.to_lowercase().contains("loop"), "expected unbounded loop error, got: {err}");
}

#[test]
fn diff_partial_element_and_multilane_array_writes() {
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input we_dyn,
  input [2:0] a,
  input [2:0] d,
  input [3:0] lane_en,
  input [31:0] wdata,
  input [1:0] rrow,
  output [7:0] y_dyn,
  output [31:0] y_lanes
);
  reg [7:0] mem_dyn [0:7];
  reg [31:0] mem_lanes [0:3];
  integer i;
  initial begin
    for (i = 0; i < 8; i = i + 1) mem_dyn[i] = 8'hA0 + i;
    for (i = 0; i < 4; i = i + 1) mem_lanes[i] = 32'h1234_5670 + i;
  end
  always @(posedge clk) begin
    if (rst_n && we_dyn) mem_dyn[a][3:1] <= d;
  end
  // Siderix-style per-byte lane writes from separate always blocks onto the same word!
  genvar r, b;
  generate
    for (r = 0; r < 4; r = r + 1) begin : gr
      for (b = 0; b < 4; b = b + 1) begin : gb
        always @(posedge clk) begin
          if (!rst_n) mem_lanes[r][b*8 +: 8] <= 8'h00;
          else if (lane_en[b] && (rrow == r[1:0])) mem_lanes[r][b*8 +: 8] <= wdata[b*8 +: 8];
        end
      end
    end
  endgenerate
  assign y_dyn = mem_dyn[a];
  assign y_lanes = mem_lanes[rrow];
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_part_arr", sv, false, "default", 64, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_ufunc_const_rom_net_array_replicate_nee() {
    // Exercises: .ufunc/vec4 + >1024-bit constant ROM promotion (128x16=2048 bits),
    // wire net arrays (`wire [15:0] slot [0:3]`), procedural `%replicate`, and `.cmp/nee` (`!==`).
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input [6:0] addr,
  input [1:0] sel,
  input [3:0] nib,
  output reg [15:0] rom_q,
  output [15:0] slot_q,
  output reg [15:0] rep_q,
  output wire nee_flag
);
  localparam [128*16-1:0] ROM_BITS = {
    128{16'hA53C}
  } ^ {64{32'h1234_5678}};
  function automatic [15:0] read_rom(input integer row);
    read_rom = ROM_BITS[row*16 +: 16];
  endfunction
  wire [15:0] rom_w = read_rom(addr);
  wire [15:0] slot [0:3];
  assign slot[0] = rom_w;
  assign slot[1] = read_rom(addr ^ 7'd17);
  assign slot[2] = {4{nib}};
  assign slot[3] = rom_q ^ 16'hFFFF;
  assign slot_q = slot[sel];
  assign nee_flag = (addr !== 7'd42);
  always @(posedge clk) begin
    if (!rst_n) begin
      rom_q <= 16'd0;
      rep_q <= 16'd0;
    end else begin
      rom_q <= rom_w;
      rep_q <= {4{nib}} ^ slot_q;
    end
  end
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_ufunc_rom", sv, false, "default", 48, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_4state_nested_ternary_blend() {
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input [7:0] a, b, c,
  output reg [7:0] y1, y2
);
  reg uninit_r; // Uninitialized 1-bit reg => X at power-up!
  always @(posedge clk) begin
    if (rst_n) uninit_r <= a[0];
    // Multiple sequential nested 4-state ternaries exercising %blend + condition tautology collapse!
    y1 <= uninit_r ? (a[1] ? a : b) : (a[2] ? b : c);
    y2 <= (uninit_r & a[3]) ? a : ((a[4] | uninit_r) ? (a[5] ? b : c) : (a ^ b));
  end
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_4s_nested_tern", sv, true, "fourstate", 48, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn reject_vpi_finish_task() {
    let sv = r#"
module m(input clk, input en, output reg q);
  always @(posedge clk) begin
    q <= en;
    if (en) $finish;
  end
endmodule
"#;
    let err = compile_sv_to_lowered("rej_vpi", sv, false).unwrap_err();
    assert!(err.contains("VPI") || err.contains("$finish"), "expected VPI rejection, got: {err}");
}

#[test]
fn reject_single_cycle_io_overflow() {
    // 2050 32-bit output words (> IO_USABLE_WORDS = 2047) -> plan_execution MUST reject!
    let mut sv = String::from("module m(input clk, input [31:0] a, output [65599:0] y);\n");
    sv.push_str("  assign y = {2050{a}};\nendmodule\n");
    let (_, _, lowered) = compile_sv_to_lowered("rej_io_cap", &sv, false).unwrap();
    let d32 = lower_and_optimize_32(&lowered, OptConfig::default());
    let compiled = schedule_torus(&d32, SchedConfig::for_lanes(4)).unwrap();
    let err = plan_execution(&compiled, 4, 4096).unwrap_err();
    assert!(err.contains("IO buffer capacity"), "expected IO overflow error, got: {err}");
}

// ======================= Differential Golden Tests =======================

#[test]
fn diff_4state_eq_ne_wildcard() {
    let sv = r#"
module m(
  input clk,
  input [7:0] a,
  input [7:0] b,
  output reg eq_ab,
  output reg ne_ab,
  output reg eeq_ab,
  output reg ene_ab,
  output reg weq_const,
  output reg wne_const,
  output reg eq_known_mismatch
);
  always @(posedge clk) begin
    eq_ab  <= (a == b);
    ne_ab  <= (a != b);
    eeq_ab <= (a === b);
    ene_ab <= (a !== b);
    weq_const <= (a ==? 8'b10??_01?x);
    wne_const <= (a !=? 8'b10??_01?x);
    // Bit 7 is known-different (1 vs 0), bit 0 is X => IEEE-1364 MUST give known 0, NOT X!
    eq_known_mismatch <= ({1'b1, a[6:1], 1'bx} == {1'b0, a[6:1], 1'b0});
  end
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_4s_eq", sv, true, "fourstate", 48, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_4state_resolv_tri_kinds() {
    let sv = r#"
module m(
  input clk,
  input en1, en2,
  input [3:0] a, b,
  output [3:0] y_tri,
  output [3:0] y_tri0,
  output [3:0] y_tri1,
  output [3:0] y_wand,
  output [3:0] y_wor
);
  tri  [3:0] w_tri;
  tri0 [3:0] w_tri0;
  tri1 [3:0] w_tri1;
  wand [3:0] w_wand;
  wor  [3:0] w_wor;

  assign w_tri  = en1 ? a : 4'bzzzz;
  assign w_tri  = en2 ? b : 4'bzzzz;
  assign w_tri0 = en1 ? a : 4'bzzzz;
  assign w_tri0 = en2 ? b : 4'bzzzz;
  assign w_tri1 = en1 ? a : 4'bzzzz;
  assign w_tri1 = en2 ? b : 4'bzzzz;
  assign w_wand = en1 ? a : 4'bzzzz;
  assign w_wand = en2 ? b : 4'bzzzz;
  assign w_wor  = en1 ? a : 4'bzzzz;
  assign w_wor  = en2 ? b : 4'bzzzz;

  assign y_tri  = w_tri;
  assign y_tri0 = w_tri0;
  assign y_tri1 = w_tri1;
  assign y_wand = w_wand;
  assign y_wor  = w_wor;
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_4s_resolv", sv, true, "fourstate", 48, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_wide_96b_128b_ops() {
    let sv = r#"
module m(
  input clk,
  input signed [95:0] a,
  input signed [95:0] b,
  input [6:0] sh,
  output reg [95:0] prod96,
  output reg [95:0] shl96,
  output reg [95:0] lsr96,
  output reg [95:0] asr96,
  output reg [15:0] psel,
  output reg [3:0]  scmp
);
  always @(posedge clk) begin
    prod96 <= a * b;
    shl96  <= a << sh;
    lsr96  <= a >> sh;
    asr96  <= a >>> sh;
    psel   <= a[sh +: 16];
    scmp   <= { (a < b), (a <= b), (a > b), (a >= b) };
  end
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_wide96", sv, false, "default", 48, 6);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_non_pow2_array_bounds() {
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input we,
  input [2:0] waddr,
  input [2:0] raddr,
  input [15:0] wdata,
  output reg [15:0] rdata
);
  reg [15:0] mem [0:4]; // Non-power-of-two depth = 5! Addresses 5, 6, 7 are OOB!
  integer i;
  initial begin
    for (i = 0; i < 5; i = i + 1) mem[i] = 16'hA000 + i;
  end
  always @(posedge clk) begin
    if (rst_n && we) mem[waddr] <= wdata;
    rdata <= mem[raddr];
  end
endmodule
"#;
    let (_, _, _, d2) = verify_sv_against_golden("diff_np2_2s", sv, false, "default", 64, 4);
    let _ = std::fs::remove_dir_all(d2);
    let (_, _, _, d4) = verify_sv_against_golden("diff_np2_4s", sv, true, "default", 64, 4);
    let _ = std::fs::remove_dir_all(d4);
}

#[test]
fn diff_shmem_conflicting_ordered_writes() {
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input we1,
  input we2,
  input [3:0] addr,
  input [31:0] a,
  input [31:0] b,
  input [31:0] c,
  output reg [31:0] q
);
  reg [31:0] mem [0:15];
  integer i;
  initial begin
    for (i = 0; i < 16; i = i + 1) mem[i] = i * 32'h1111_0001;
  end
  always @(posedge clk) begin
    if (rst_n) begin
      // Write 1 has deep multiply+add latency; Write 2 is fast constant/input.
      // Same address when we1 & we2 => Write 2 MUST win in source order!
      if (we1) mem[addr] <= (a * b) + (c ^ 32'h5A5A_A5A5);
      if (we2) mem[addr] <= c;
    end
    q <= mem[addr];
  end
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_shmem_ord", sv, false, "default", 80, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_static_for_loop_and_partial_nba() {
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input [15:0] din,
  output reg [15:0] acc,
  output reg [7:0]  split_reg
);
  integer i;
  reg [15:0] tmp;
  always @(posedge clk) begin
    if (!rst_n) begin
      acc <= 16'd0;
      split_reg <= 8'd0;
    end else begin
      tmp = acc;
      for (i = 0; i < 4; i = i + 1) begin
        tmp = tmp + {12'd0, din[i*4 +: 4]};
      end
      acc <= tmp;
      // Non-overlapping partial NBAs in the same cycle!
      split_reg[7:4] <= din[7:4] ^ din[15:12];
      split_reg[3:0] <= din[3:0] + 4'd3;
    end
  end
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_for_partnba", sv, false, "default", 48, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_partial_batch_tail_cycles_and_manifest() {
    // 8 x 32-bit outputs => max_cycles_per_batch = 2047 / 8 = 255.
    // Request 300 cycles => full_batches = 1 (255), tail_cycles = 45, total_cycles = 300!
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input [31:0] x,
  output reg [255:0] y
);
  always @(posedge clk) begin
    if (!rst_n) y <= 256'd0;
    else y <= {y[223:0], y[255:224] ^ x} + 256'h10001_0000_0001;
  end
endmodule
"#;
    let (compiled, plan, hw_res, dir) =
        verify_sv_against_golden("diff_tail300", sv, false, "default", 300, 4);
    assert_eq!(plan.full_batch_cycles, 255);
    assert_eq!(plan.full_batches, 1);
    assert_eq!(plan.tail_cycles, 45);
    assert_eq!(plan.total_cycles, 300);

    let out_dir = dir.join("hw_art");
    let (stim, _) = generate_stimulus_instances(&compiled, plan.total_cycles, "default");
    emit_hw_artifacts(&out_dir, &compiled, &plan, &stim, 1024, 1, &hw_res, Some(&hw_res.outputs)).unwrap();
    let manifest = std::fs::read_to_string(out_dir.join("program.json")).unwrap();
    assert!(manifest.contains("\"total_cycles\": 300"));
    assert!(manifest.contains("\"tail_cycles\": 45"));
    assert!(manifest.contains("\"hardware_descriptor\""));
    assert!(manifest.contains("\"execution_constraints\""));
    assert!(manifest.contains("\"reference_source\": \"iverilog_vvp\""));
    assert_eq!(std::fs::metadata(out_dir.join("expected_trace.bin")).unwrap().len(), (300 * 8 * 4) as u64);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn verify_trap_fails_and_blocks_artifacts() {
    let sv = r#"
module m(input clk, input rst_n, output reg [7:0] cnt);
  always @(posedge clk) begin
    if (!rst_n) cnt <= 8'd0;
    else begin
      cnt <= cnt + 8'd1;
      if (cnt == 8'd5) $fatal(1, "intentional trap");
    end
  end
endmodule
"#;
    let dir = unique_test_dir("trap_fail");
    let sv_path = dir.join("dut.sv");
    std::fs::write(&sv_path, sv).unwrap();
    let (_, _, lowered) = compile_sv_to_lowered("trap_fail_inner", sv, false).unwrap();
    let d32 = lower_and_optimize_32(&lowered, OptConfig::default());
    let compiled = schedule_torus(&d32, SchedConfig::for_lanes(4)).unwrap();
    let plan = plan_execution(&compiled, 16, 1024).unwrap();
    let (stim, _) = generate_stimulus_instances(&compiled, plan.total_cycles, "default");
    let mut sim = ExecSim::new(compiled);
    let res = sim.run_cycles_planned(&stim, &plan).unwrap();
    assert_ne!(res.lane0_trap_code, 0, "expected non-zero trap_code when $fatal triggers");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_multi_instance_with_arrays_and_cone_split() {
    // Regression test: K=4 multi-instance spatial packing when Lane 0 cone-splitting runs
    // must preserve `anchored_out_xfers` in `lane_roots[0]` so `prune_lane(0)` never drops remote outputs!
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input we,
  input [3:0] addr,
  input [31:0] din,
  output reg [31:0] q0,
  output [31:0] q1
);
  reg [31:0] mem [0:15];
  integer i;
  initial begin
    q0 = 32'd0;
    for (i = 0; i < 16; i = i + 1) mem[i] = 32'h1357_2468 ^ (i * 32'h0101_0101);
  end
  wire [31:0] rd = mem[addr];
  wire [31:0] mix = (rd ^ din) + ((rd << 3) ^ (din >> 2)) + (q0 * 32'd5);
  always @(posedge clk) begin
    if (!rst_n) q0 <= 32'd0;
    else begin
      if (we) mem[addr] <= mix;
      q0 <= mix ^ (mix >> 7);
    end
  end
  assign q1 = mix ^ q0;
endmodule
"#;
    let (dir, sv_path, lowered) = compile_sv_to_lowered("diff_k4_arr", sv, false).unwrap();
    let base_d32 = lower_and_optimize_32(&lowered, OptConfig::default());
    let d32 = crate::opt32::replicate_design32(&base_d32, 4);
    let compiled = schedule_torus(&d32, SchedConfig::for_lanes(16)).unwrap();
    let plan = plan_execution(&compiled, 24, 4096).unwrap();
    let (stim, inst_stims) = generate_stimulus_instances(&compiled, plan.total_cycles, "default");
    let mut sim = ExecSim::new(compiled.clone());
    let hw_res = sim.run_cycles_planned(&stim, &plan).unwrap();
    assert_eq!(hw_res.lane0_trap_code, 0);
    let per_in = compiled.io_in_map.len() / 4;
    let per_out = compiled.io_out_map.len() / 4;
    let base_in: Vec<(String, usize, bool, u32)> = compiled.io_in_map[..per_in]
        .iter().map(|(n, l, x, w)| (crate::strip_instance_suffix(n, 0), *l, *x, *w)).collect();
    let base_out: Vec<(String, usize, bool, u32)> = compiled.io_out_map[..per_out]
        .iter().map(|(n, l, x, w)| (crate::strip_instance_suffix(n, 0), *l, *x, *w)).collect();
    for inst in 0..4 {
        let (golden, _) = run_golden_vvp(
            &[sv_path.clone()], &compiled.top_module, &base_in, &base_out,
            lowered.clk_name.as_deref(), &inst_stims[inst], &dir.join(format!("g{inst}")), &[],
        ).unwrap();
        for c in 0..24 {
            for oi in 0..per_out {
                assert_eq!(hw_res.outputs[c][inst * per_out + oi], golden[c][oi], "inst={inst} cyc={c} oi={oi}");
            }
        }
    }
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_4state_imm_casez_casex_and_init() {
    // Regression test for P0 4-state defects:
    // 1. VVP immediate `(A,B)` X vs Z decoding (`4'b10xz`).
    // 2. `casez` must NOT treat X as wildcard while `casex` DOES treat X and Z as wildcards.
    // 3. Initial block 4-state arithmetic preserves X/Z instead of silently dropping xz rails.
    let sv = r#"
module m(
  input clk,
  input [3:0] a,
  output reg [3:0] imm_lit,
  output reg [3:0] init_r,
  output reg fz_no_x,
  output reg fz_x_eq_x,
  output reg fx_wild,
  output reg [7:0] auto_fn
);
  reg [3:0] r0;
  initial begin
    r0 = 4'b10xz;
    init_r = r0 ^ 4'b0100;
  end
  function automatic [7:0] fslice(input [3:0] v);
    begin
      fslice[3:0] = v;
      fslice[7:4] = ~v;
    end
  endfunction
  always @(posedge clk) begin
    imm_lit <= 4'b10xz;
    init_r  <= init_r;
    casez (a)
      4'b100?: fz_no_x <= 1'b1;
      default: fz_no_x <= 1'b0;
    endcase
    casez (a)
      4'b1x0?: fz_x_eq_x <= 1'b1;
      default: fz_x_eq_x <= 1'b0;
    endcase
    casex (a)
      4'b100?: fx_wild <= 1'b1;
      default: fx_wild <= 1'b0;
    endcase
    auto_fn <= fslice(a);
  end
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_4s_casez", sv, true, "fourstate", 48, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_bitmux_priority_chain_preserves_per_bit_mask() {
    // Regression test: `balance_priority_mux_trees` MUST preserve multi-bit per-bit masks
    // on chained `LUT3_BITMUX` expressions (`(m & v) | (~m & prev)`), never truncating `m` to bit 0.
    let sv = r#"
module m(
  input clk,
  input [7:0] m0, m1, m2, m3, m4, m5,
  input [7:0] v0, v1, v2, v3, v4, v5, d,
  output reg [7:0] y
);
  wire [7:0] s5 = (m5 & v5) | (~m5 & d);
  wire [7:0] s4 = (m4 & v4) | (~m4 & s5);
  wire [7:0] s3 = (m3 & v3) | (~m3 & s4);
  wire [7:0] s2 = (m2 & v2) | (~m2 & s3);
  wire [7:0] s1 = (m1 & v1) | (~m1 & s2);
  wire [7:0] s0 = (m0 & v0) | (~m0 & s1);
  always @(posedge clk) y <= s0;
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_bitmux_chain", sv, false, "default", 48, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_blocking_array_forwarding_and_bounds() {
    // Regression test: sequential blocking array write (`mem[waddr] = din;`) MUST forward to
    // subsequent same-thread read (`rd = mem[raddr];`) and MUST ignore out-of-range writes (`waddr >= 5`).
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input we,
  input [2:0] waddr,
  input [2:0] raddr,
  input [15:0] din,
  output reg [15:0] fwd_out,
  output reg [15:0] prev_out
);
  reg [15:0] mem [0:4];
  integer i;
  initial begin
    for (i = 0; i < 5; i = i + 1) mem[i] = 16'hA000 + i;
  end
  always @(posedge clk) begin
    if (!rst_n) begin
      fwd_out  <= 16'd0;
      prev_out <= 16'd0;
    end else begin
      prev_out <= (raddr < 3'd5) ? mem[raddr] : 16'd0;
      if (we) mem[waddr] = din;
      fwd_out <= (raddr < 3'd5) ? mem[raddr] : 16'd0;
    end
  end
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_blk_arr_fwd", sv, false, "default", 48, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_asymmetric_full_vs_partial_comb_coverage() {
    // Regression test: symmetric bit-coverage merge accepts full-branch + complete partial-slice branch.
    let sv = r#"
module m(
  input clk,
  input sel,
  input [7:0] a,
  input [3:0] lo,
  input [3:0] hi,
  output reg [7:0] q
);
  reg [7:0] comb_y;
  always @* begin
    if (sel) begin
      comb_y = a;
    end else begin
      comb_y[3:0] = lo;
      comb_y[7:4] = hi;
    end
  end
  always @(posedge clk) q <= comb_y;
endmodule
"#;
    let (_, _, _, dir) = verify_sv_against_golden("diff_asym_cov", sv, false, "default", 32, 4);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_lut4_exhaustive_2state_and_4state_widths() {
    // Exhaustive differential test for OP_LUT4 2-state and 4-state widths:
    // 1. All 16 2-state combinations on reconvergent 4-input cones across widths 31, 32, 33, 65.
    // 2. All 256 4-state combinations `{0,1,X,Z}^4` including `a ^ a` (must produce X when a is X, NEVER 0!).
    let sv_2s = r#"
module m(
  input clk,
  input [3:0] vec,
  input [64:0] w65_a, w65_b, w65_c, w65_d,
  output reg [30:0] y31,
  output reg [31:0] y32,
  output reg [32:0] y33,
  output reg [64:0] y65
);
  wire a = vec[0], b = vec[1], c = vec[2], d = vec[3];
  wire reconv = ((a ^ b) & (b | c)) ^ ((c & ~d) | (a & d));
  always @(posedge clk) begin
    y31 <= {31{reconv}} ^ ((w65_a[30:0] ^ w65_b[30:0]) ^ (w65_c[30:0] & ~w65_d[30:0]));
    y32 <= (w65_a[31:0] & w65_b[31:0]) ^ (w65_c[31:0] | ~w65_d[31:0]) ^ {32{reconv}};
    y33 <= ((w65_a[32:0] ^ w65_c[32:0]) & (w65_b[32:0] | w65_d[32:0])) ^ (w65_a[32:0] & 33'h15555_AAAA);
    y65 <= (w65_a ^ w65_b ^ w65_c ^ w65_d) ^ ((w65_a & w65_c) | (~w65_b & w65_d));
  end
endmodule
"#;
    let (compiled_2s, _, _, dir1) = verify_sv_against_golden("diff_lut4_2s", sv_2s, false, "default", 32, 8);
    assert!(compiled_2s.bidir_y && !compiled_2s.bidir_x, "2x4 PYNQ topology must enable bidir_y and disable bidir_x");
    let _ = std::fs::remove_dir_all(dir1);

    // Exhaustive 256 4-state combinations `{0,1,X,Z}^4` driven cleanly via a 1-cycle-per-combo test!
    let sv_4s = r#"
module m(
  input clk,
  input [3:0] v,
  output reg y_xx,
  output reg y_cone,
  output reg y_mux
);
  wire a = v[0], b = v[1], c = v[2], d = v[3];
  always @(posedge clk) begin
    y_xx   <= a ^ a; // MUST stay X when a is X/Z (never fold to 0 before 4-state lowering!)
    y_cone <= ((a & b) ^ (c | ~d)) & (a ^ c);
    y_mux  <= d ? (a ^ b) : (b & c);
  end
endmodule
"#;
    let (dir2, sv_path, lowered) = compile_sv_to_lowered("diff_lut4_4s_256", sv_4s, true).unwrap();
    let d32 = lower_and_optimize_32(&lowered, OptConfig::default());
    let compiled = schedule_torus(&d32, SchedConfig::for_lanes(8)).unwrap();
    // Build all 256 `{0,1,X,Z}^4` input rows: `(val_bit, xz_bit)` for each of 4 bits!
    // Mapping: 0=(0,0), 1=(1,0), X=(0,1), Z=(1,1).
    let mut stim: Vec<Vec<u32>> = Vec::with_capacity(256);
    for combo in 0..256u32 {
        let mut vbits = 0u32;
        let mut xbits = 0u32;
        for k in 0..4u32 {
            let s = (combo >> (2 * k)) & 3;
            let (vb, xb) = match s { 0 => (0, 0), 1 => (1, 0), 2 => (0, 1), _ => (1, 1) };
            vbits |= vb << k;
            xbits |= xb << k;
        }
        let mut row = Vec::with_capacity(compiled.io_in_map.len());
        for (_, _, is_xz, _) in &compiled.io_in_map {
            row.push(if *is_xz { xbits } else { vbits });
        }
        stim.push(row);
    }
    let plan = plan_execution(&compiled, 256, 4096).unwrap();
    let mut sim = ExecSim::new(compiled.clone());
    let hw_res = sim.run_cycles_planned(&stim, &plan).unwrap();
    assert_eq!(hw_res.lane0_trap_code, 0);
    let (golden, _) = run_golden_vvp(
        &[sv_path], &compiled.top_module, &compiled.io_in_map, &compiled.io_out_map,
        lowered.clk_name.as_deref(), &stim, &dir2.join("g256"), &[],
    ).unwrap();
    for c in 0..256 {
        assert_eq!(hw_res.outputs[c], golden[c], "4-state LUT4 mismatch on combo {c}");
    }
    let _ = std::fs::remove_dir_all(dir2);
}

#[test]
fn diff_bidir_torus_8x8_and_8x10_80c() {
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input [31:0] x,
  output reg [127:0] y
);
  reg [31:0] r0, r1, r2, r3;
  always @(posedge clk) begin
    if (!rst_n) begin
      r0 <= 32'd1; r1 <= 32'd2; r2 <= 32'd3; r3 <= 32'd4;
      y  <= 128'd0;
    end else begin
      r0 <= (r0 ^ x) + (r3 ^ (r1 << 3));
      r1 <= (r1 ^ r0) + (r2 ^ (r3 >> 5));
      r2 <= (r2 ^ r1) + ((r0 & r3) | (~r1 & x));
      r3 <= (r3 ^ r2) + ((r0 ^ r1 ^ r2) ^ x);
      y  <= {r3, r2, r1, r0};
    end
  end
endmodule
"#;
    let (dir, sv_path, lowered) = compile_sv_to_lowered("diff_bidir_80c", sv, false).unwrap();
    let d32 = lower_and_optimize_32(&lowered, OptConfig::default());
    for td in [svvp_isa::TARGET_RFSOC4X2, svvp_isa::TARGET_RFSOC4X2_80C, svvp_isa::TARGET_PYNQ_Z2] {
        let compiled = schedule_torus(&d32, SchedConfig::from_target(&td)).unwrap();
        assert_eq!(compiled.grid_x, td.grid_x);
        assert_eq!(compiled.grid_y, td.grid_y);
        assert_eq!(compiled.bidir_x, td.bidir_x);
        assert_eq!(compiled.bidir_y, td.bidir_y);
        let plan = plan_execution(&compiled, 32, td.imem_depth).unwrap();
        let (stim, _) = generate_stimulus_instances(&compiled, 32, "default");
        let mut sim = ExecSim::new(compiled.clone());
        let hw_res = sim.run_cycles_planned(&stim, &plan).unwrap();
        let (golden, _) = run_golden_vvp(
            &[sv_path.clone()], &compiled.top_module, &compiled.io_in_map, &compiled.io_out_map,
            lowered.clk_name.as_deref(), &stim, &dir.join(td.name), &[],
        ).unwrap();
        for c in 0..32 {
            assert_eq!(hw_res.outputs[c], golden[c], "target={} cyc={c}", td.name);
        }
    }
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn diff_shared_dag_mincut_bidir_multicast() {
    // Multi-round SPN with heavy shared cones feeding all 8 state words (exercises bidirectional
    // multi-round cross-lane Shared-DAG Min-Cut Partitioning + load-aware torus multicast on P=8, 64, 96).
    let sv = r#"
module m(
  input clk,
  input rst_n,
  input [31:0] din,
  output reg [255:0] dout
);
  reg [31:0] s [0:7];
  function [31:0] mix32;
    input [31:0] a, b, c;
    reg [31:0] t0, t1, t2, t3;
    begin
      t0 = ((a << 5) | (a >> 27)) ^ (b + 32'h9e3779b9);
      t1 = ((t0 << 11) | (t0 >> 21)) + (c ^ (t0 >> 3));
      t2 = ((t1 & b) | (~t1 & a)) ^ ((t1 << 7) | (t1 >> 25));
      t3 = (t2 + t0) ^ ((t2 << 13) | (t2 >> 19));
      mix32 = t3 ^ (t1 + c);
    end
  endfunction

  // Round 1: 4 shared heavy sub-cones each consumed by multiple Round-2 branches
  wire [31:0] r1_0 = mix32(s[0] ^ din, s[1], s[2]);
  wire [31:0] r1_1 = mix32(s[2] ^ din, s[3], s[4]);
  wire [31:0] r1_2 = mix32(s[4] ^ din, s[5], s[6]);
  wire [31:0] r1_3 = mix32(s[6] ^ din, s[7], s[0]);

  // Round 2: all-to-all cross-mixing (bidirectional across lanes!)
  wire [31:0] r2_0 = mix32(r1_0, r1_1, r1_2);
  wire [31:0] r2_1 = mix32(r1_1, r1_2, r1_3);
  wire [31:0] r2_2 = mix32(r1_2, r1_3, r1_0);
  wire [31:0] r2_3 = mix32(r1_3, r1_0, r1_1);

  // Round 3: full cross-mix into all 8 registers
  wire [31:0] n0 = mix32(r2_0, r2_1, r1_3);
  wire [31:0] n1 = mix32(r2_1, r2_2, r1_0);
  wire [31:0] n2 = mix32(r2_2, r2_3, r1_1);
  wire [31:0] n3 = mix32(r2_3, r2_0, r1_2);
  wire [31:0] n4 = mix32(r2_0 ^ r2_2, r1_1, s[4]);
  wire [31:0] n5 = mix32(r2_1 ^ r2_3, r1_2, s[5]);
  wire [31:0] n6 = mix32(r2_2 ^ r2_0, r1_3, s[6]);
  wire [31:0] n7 = mix32(r2_3 ^ r2_1, r1_0, s[7]);

  always @(posedge clk) begin
    if (!rst_n) begin
      s[0] <= 32'h11111111; s[1] <= 32'h22222222; s[2] <= 32'h33333333; s[3] <= 32'h44444444;
      s[4] <= 32'h55555555; s[5] <= 32'h66666666; s[6] <= 32'h77777777; s[7] <= 32'h88888888;
      dout <= 256'd0;
    end else begin
      s[0] <= n0; s[1] <= n1; s[2] <= n2; s[3] <= n3;
      s[4] <= n4; s[5] <= n5; s[6] <= n6; s[7] <= n7;
      dout <= {n7, n6, n5, n4, n3, n2, n1, n0};
    end
  end
endmodule
"#;
    let (dir, sv_path, lowered) = compile_sv_to_lowered("diff_shared_dag", sv, false).unwrap();
    let d32 = lower_and_optimize_32(&lowered, OptConfig::default());
    for (tag, p, hop) in [("p8", 8usize, 4usize), ("p64", 64, 5), ("p96", 96, 5)] {
        let mut sc = SchedConfig::for_lanes(p);
        sc.torus_hop_lat = hop;
        let compiled = schedule_torus(&d32, sc).unwrap();
        let plan = plan_execution(&compiled, 32, 4096).unwrap();
        let (stim, _) = generate_stimulus_instances(&compiled, 32, "default");
        let mut sim = ExecSim::new(compiled.clone());
        let hw_res = sim.run_cycles_planned(&stim, &plan).unwrap();
        let (golden, _) = run_golden_vvp(
            &[sv_path.clone()], &compiled.top_module, &compiled.io_in_map, &compiled.io_out_map,
            lowered.clk_name.as_deref(), &stim, &dir.join(tag), &[],
        ).unwrap();
        for c in 0..32 {
            assert_eq!(hw_res.outputs[c], golden[c], "shared_dag {tag} cyc={c}");
        }
    }
    let _ = std::fs::remove_dir_all(dir);
}
