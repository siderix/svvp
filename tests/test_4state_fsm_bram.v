// Behavioral Verilog verification DUT exercising:
// - 4-state IEEE-1364 X/Z propagation (0&X=0, 1&X=X, 1|X=1, X?a:b bitwise blend,
//   signed/unsigned compares with X, arithmetic X-pessimism, tri-state Z resolution)
// - Multi-cycle stateful FSM + synchronous dual-port BRAM/FIFO + 32-bit multiply/shift
`timescale 1ns/1ps
module test_4state_fsm_bram (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [15:0] a,
    input  wire [15:0] b,
    input  wire        sel,
    input  wire        we,
    input  wire [3:0]  addr,
    output wire [15:0] y_and,
    output wire [15:0] y_or,
    output wire [15:0] y_mux,
    output wire [15:0] y_arith,
    output wire        y_cmp,
    output wire [15:0] y_mem_rd,
    output reg  [15:0] y_fsm_acc
);
    // 4-state combinational paths
    assign y_and   = a & b;
    assign y_or    = a | b;
    assign y_mux   = sel ? a : b;
    assign y_arith = (a + b) ^ {a[7:0], b[15:8]};
    assign y_cmp   = ($signed(a) > $signed(b));

    // On-chip behavioral BRAM array (maps to executor shadow RAM!)
    reg [15:0] mem [0:15];
    integer i;
    initial begin
        for (i = 0; i < 16; i = i + 1)
            mem[i] = 16'h1000 + i[15:0];
    end
    assign y_mem_rd = mem[addr];

    // Multi-cycle stateful FSM with 32-bit multiply and synchronous RAM write
    reg [1:0] state;
    initial begin
        state = 2'd0;
        y_fsm_acc = 16'd0;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            state <= 2'd0;
            y_fsm_acc <= 16'h0001;
        end else begin
            if (we) begin
                mem[addr] <= a ^ b;
            end
            case (state)
                2'd0: begin
                    y_fsm_acc <= y_fsm_acc + (a & 16'h00ff);
                    state <= 2'd1;
                end
                2'd1: begin
                    y_fsm_acc <= (y_fsm_acc * 16'd3) + mem[addr];
                    state <= 2'd2;
                end
                2'd2: begin
                    y_fsm_acc <= (y_fsm_acc >> 1) ^ b;
                    state <= 2'd3;
                end
                default: begin
                    y_fsm_acc <= y_fsm_acc - a + 16'h0007;
                    state <= 2'd0;
                end
            endcase
        end
    end
endmodule
