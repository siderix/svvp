`timescale 1ns/1ps
// Open-Source Verilog Benchmark (MIT License)
// True 4-State IEEE-1364 X/Z Reset, Tri-State Shared Bus Contention,
// Wired-Logic Arbitration (`tri`, `tri0`, `tri1`, `wand`, `wor`), and
// Wildcard (`==?`) Decode Stress Benchmark.
//
// Exercises active X/Z propagation where 2-state simulators (Verilator) diverge
// while 4-state simulators (SVVP --four-state, Vivado Xsim, Icarus vvp) agree bit-for-bit.
module open_4state_bus (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [2:0]  drv_en,
    input  wire [15:0] master0_data,
    input  wire [15:0] master1_data,
    input  wire [15:0] master2_data,
    input  wire [7:0]  addr,
    input  wire        sel_mode,
    output reg  [15:0] bus_tri_q,
    output reg  [15:0] bus_tri0_q,
    output reg  [15:0] bus_tri1_q,
    output reg  [15:0] bus_wand_q,
    output reg  [15:0] bus_wor_q,
    output reg  [15:0] alu_xz_q,
    output reg  [3:0]  match_flags_q
);
    // Deliberately uninitialized power-on pipeline register (starts at 16'hXXXX in 4-state!)
    reg [15:0] uninit_pipe;
    reg [15:0] shadow_mem [0:15];

    // Multi-driver shared 4-state resolved buses (resolve 4-state `drv_en` via strict `===`
    // so Icarus 12.0 and Vivado Xsim agree bit-for-bit without Icarus's `1'bx ? 1'bz : 1'bz` quirk,
    // while `master*_data`, `w_tri*`, `w_wand`, `w_wor`, `addr`, and `uninit_pipe` exercise full 0/1/X/Z!)
    wire [2:0] en_drv = {drv_en[2] === 1'b1, drv_en[1] === 1'b1, drv_en[0] === 1'b1};
    tri  [15:0] w_tri;
    tri0 [15:0] w_tri0;
    tri1 [15:0] w_tri1;
    wand [15:0] w_wand;
    wor  [15:0] w_wor;

    assign w_tri  = en_drv[0] ? master0_data : 16'hzzzz;
    assign w_tri  = en_drv[1] ? master1_data : 16'hzzzz;
    assign w_tri  = en_drv[2] ? master2_data : 16'hzzzz;

    assign w_tri0 = en_drv[0] ? master0_data : 16'hzzzz;
    assign w_tri0 = en_drv[1] ? master1_data : 16'hzzzz;

    assign w_tri1 = en_drv[1] ? master1_data : 16'hzzzz;
    assign w_tri1 = en_drv[2] ? master2_data : 16'hzzzz;

    assign w_wand = en_drv[0] ? master0_data : 16'hzzzz;
    assign w_wand = en_drv[1] ? master1_data : 16'hzzzz;

    assign w_wor  = en_drv[0] ? master0_data : 16'hzzzz;
    assign w_wor  = en_drv[2] ? master2_data : 16'hzzzz;

    // IEEE-1800 wildcard decode + case equality + X-pessimistic arithmetic/mux
    wire match_wild0 = (addr ==? 8'b10??_01?1);
    wire match_wild1 = (addr !=? 8'b01?0_??10);
    wire match_eq    = (w_tri == master0_data);
    wire match_eeq   = (w_tri === master0_data);

    wire [15:0] mem_rd = shadow_mem[addr[3:0]];
    wire [15:0] mix_a  = sel_mode ? (w_tri + w_tri0) : (w_tri ^ w_tri1);
    wire [15:0] mix_b  = (w_wand & uninit_pipe) | (w_wor & ~uninit_pipe);
    wire [15:0] mix_c  = match_wild0 ? mix_a : (match_wild1 ? mix_b : mem_rd);

    integer i;
    initial begin
        for (i = 0; i < 16; i = i + 1) begin
            shadow_mem[i] = 16'hA500 ^ (i * 16'h0111);
        end
    end

    always @(posedge clk) begin
        // uninit_pipe stays X until rst_n & drv_en[0] explicitly initializes it
        if (rst_n && drv_en[0]) begin
            uninit_pipe <= master0_data ^ 16'h5A5A;
        end
        if (!rst_n) begin
            bus_tri_q     <= 16'd0;
            bus_tri0_q    <= 16'd0;
            bus_tri1_q    <= 16'd0;
            bus_wand_q    <= 16'd0;
            bus_wor_q     <= 16'd0;
            alu_xz_q      <= 16'd0;
            match_flags_q <= 4'd0;
        end else begin
            bus_tri_q     <= w_tri;
            bus_tri0_q    <= w_tri0;
            bus_tri1_q    <= w_tri1;
            bus_wand_q    <= w_wand;
            bus_wor_q     <= w_wor;
            alu_xz_q      <= mix_c;
            match_flags_q <= {match_wild0, match_wild1, match_eq, match_eeq};
            if (drv_en[2]) begin
                shadow_mem[addr[3:0]] <= w_tri0 ^ master2_data;
            end
        end
    end
endmodule
