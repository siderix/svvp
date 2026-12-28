`timescale 1ns/1ps
// Open-Source Verilog Benchmark (MIT License)
// 1. `open_fir32`: 32-tap Pipelined Transposed-Form 32-bit Fixed-Point FIR Filter
// 2. `open_cordic16`: 16-stage Pipelined 32-bit Fixed-Point CORDIC Rotation/Vectoring Engine

module open_fir32 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,
    input  wire signed [15:0] x_in,
    output reg                out_valid,
    output reg  signed [31:0] y_out
);
    // Symmetric 32-tap low-pass Hamming window fixed-point coefficients (Q1.14)
    function automatic signed [15:0] coeff(input integer k);
        case (k)
            0,  31: coeff = 16'sd83;
            1,  30: coeff = 16'sd114;
            2,  29: coeff = 16'sd196;
            3,  28: coeff = 16'sd324;
            4,  27: coeff = 16'sd491;
            5,  26: coeff = 16'sd690;
            6,  25: coeff = 16'sd911;
            7,  24: coeff = 16'sd1143;
            8,  23: coeff = 16'sd1376;
            9,  22: coeff = 16'sd1598;
            10, 21: coeff = 16'sd1798;
            11, 20: coeff = 16'sd1966;
            12, 19: coeff = 16'sd2094;
            13, 18: coeff = 16'sd2178;
            14, 17: coeff = 16'sd2214;
            default: coeff = 16'sd2231;
        endcase
    endfunction

    reg signed [31:0] acc [0:31];
    reg               v_d;
    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (i = 0; i < 32; i = i + 1) acc[i] <= 32'sd0;
            v_d       <= 1'b0;
            out_valid <= 1'b0;
            y_out     <= 32'sd0;
        end else begin
            if (in_valid) begin
                acc[0] <= $signed(x_in) * $signed(coeff(0));
                for (i = 1; i < 32; i = i + 1) begin
                    acc[i] <= acc[i-1] + ($signed(x_in) * $signed(coeff(i)));
                end
            end
            v_d       <= in_valid;
            out_valid <= v_d;
            y_out     <= acc[31];
        end
    end
endmodule

module open_cordic16 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,
    input  wire signed [31:0] x_in,
    input  wire signed [31:0] y_in,
    input  wire signed [31:0] z_in,
    output reg                out_valid,
    output reg  signed [31:0] x_out,
    output reg  signed [31:0] y_out,
    output reg  signed [31:0] z_out
);
    // Standard 16-stage Q2.29 atan(2^-i) angle table (radians * 2^29)
    function automatic signed [31:0] atan_rom(input integer k);
        case (k)
            0:  atan_rom = 32'sd421657428;
            1:  atan_rom = 32'sd248918915;
            2:  atan_rom = 32'sd131521918;
            3:  atan_rom = 32'sd66762579;
            4:  atan_rom = 32'sd33510843;
            5:  atan_rom = 32'sd16771758;
            6:  atan_rom = 32'sd8387925;
            7:  atan_rom = 32'sd4194219;
            8:  atan_rom = 32'sd2097141;
            9:  atan_rom = 32'sd1048574;
            10: atan_rom = 32'sd524288;
            11: atan_rom = 32'sd262144;
            12: atan_rom = 32'sd131072;
            13: atan_rom = 32'sd65536;
            14: atan_rom = 32'sd32768;
            default: atan_rom = 32'sd16384;
        endcase
    endfunction

    reg signed [31:0] xp [0:15];
    reg signed [31:0] yp [0:15];
    reg signed [31:0] zp [0:15];
    reg [15:0]        vp;

    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            vp        <= 16'd0;
            out_valid <= 1'b0;
            x_out     <= 32'sd0;
            y_out     <= 32'sd0;
            z_out     <= 32'sd0;
            for (i = 0; i < 16; i = i + 1) begin
                xp[i] <= 32'sd0;
                yp[i] <= 32'sd0;
                zp[i] <= 32'sd0;
            end
        end else begin
            xp[0] <= x_in;
            yp[0] <= y_in;
            zp[0] <= z_in;
            vp[0] <= in_valid;
            for (i = 0; i < 15; i = i + 1) begin
                if (zp[i] >= 0) begin
                    xp[i+1] <= xp[i] - (yp[i] >>> i);
                    yp[i+1] <= yp[i] + (xp[i] >>> i);
                    zp[i+1] <= zp[i] - atan_rom(i);
                end else begin
                    xp[i+1] <= xp[i] + (yp[i] >>> i);
                    yp[i+1] <= yp[i] - (xp[i] >>> i);
                    zp[i+1] <= zp[i] + atan_rom(i);
                end
                vp[i+1] <= vp[i];
            end
            if (zp[15] >= 0) begin
                x_out <= xp[15] - (yp[15] >>> 15);
                y_out <= yp[15] + (xp[15] >>> 15);
                z_out <= zp[15] - atan_rom(15);
            end else begin
                x_out <= xp[15] + (yp[15] >>> 15);
                y_out <= yp[15] - (xp[15] >>> 15);
                z_out <= zp[15] + atan_rom(15);
            end
            out_valid <= vp[15];
        end
    end
endmodule

module open_fir32_4x (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,
    input  wire signed [15:0] x_in,
    output wire               out_valid,
    output wire signed [31:0] y_out
);
    wire [3:0]         ov;
    wire signed [31:0] y [0:3];
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : g
            open_fir32 u_fir (
                .clk(clk), .rst_n(rst_n), .in_valid(in_valid),
                .x_in(x_in ^ (16'h1357 * i)),
                .out_valid(ov[i]), .y_out(y[i])
            );
        end
    endgenerate
    assign out_valid = &ov;
    assign y_out = y[0] ^ y[1] ^ y[2] ^ y[3];
endmodule
