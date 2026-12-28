`timescale 1ns/1ps
// Open-Source Verilog Benchmark (MIT License)
// Full 10-Round Pipelined FIPS-197 AES-128 Block Cipher (128-bit/cycle throughput)
// with Algebraic GF(2^8) Tower-Field S-Box + SubBytes + ShiftRows + MixColumns + KeyExpansion.
//
// Verified bit-exact against NIST FIPS-197 Appendix B:
//   Key = 128'h2b7e1516_28aed2a6_abf71588_09cf4f3c
//   PT  = 128'h3243f6a8_885a308d_313198a2_e0370734
//   CT  = 128'h3925841d_02dc09fb_dc118597_196a0b32

module open_gf16_mul (
    input  wire [3:0] x,
    input  wire [3:0] z,
    output wire [3:0] p
);
    assign p[0] = (x[0]&z[0]) ^ (x[3]&z[1]) ^ (x[2]&z[2]) ^ (x[1]&z[3]);
    assign p[1] = (x[1]&z[0]) ^ (x[0]&z[1]) ^ (x[3]&z[1]) ^ (x[3]&z[2]) ^ (x[2]&z[2]) ^ (x[2]&z[3]) ^ (x[1]&z[3]);
    assign p[2] = (x[2]&z[0]) ^ (x[1]&z[1]) ^ (x[0]&z[2]) ^ (x[3]&z[2]) ^ (x[3]&z[3]) ^ (x[2]&z[3]);
    assign p[3] = (x[3]&z[0]) ^ (x[2]&z[1]) ^ (x[1]&z[2]) ^ (x[0]&z[3]) ^ (x[3]&z[3]);
endmodule

module open_aes_sbox (
    input  wire [7:0] a,
    output wire [7:0] y
);
    // Exact composite-field GF((2^4)^2) algebraic FIPS-197 AES S-Box (256/256 verified):
    //   GF(2^8) = GF(2)[x]/(x^8+x^4+x^3+x+1) -> GF(2^4)[y]/(y^2+y+9), GF(2^4) = GF(2)[z]/(z^4+z+1)
    wire [7:0] m;
    assign m[0] = a[0] ^ a[2] ^ a[3] ^ a[5] ^ a[7];
    assign m[1] = a[3] ^ a[4] ^ a[6] ^ a[7];
    assign m[2] = a[1] ^ a[2] ^ a[3] ^ a[4] ^ a[5] ^ a[6] ^ a[7];
    assign m[3] = a[1] ^ a[2] ^ a[5] ^ a[6];
    assign m[4] = a[4] ^ a[5] ^ a[6];
    assign m[5] = a[1] ^ a[4] ^ a[6] ^ a[7];
    assign m[6] = a[2] ^ a[3] ^ a[5] ^ a[7];
    assign m[7] = a[5] ^ a[7];

    wire [3:0] qh  = m[7:4];
    wire [3:0] ql  = m[3:0];
    wire [3:0] qhl = qh ^ ql;

    // qh^2 * 9 in GF(2^4)/(z^4+z+1)
    wire [3:0] sq  = {qh[3], qh[1] ^ qh[3], qh[2], qh[0] ^ qh[2]};
    wire [3:0] sql = {sq[0], sq[3], sq[2], sq[0] ^ sq[1]};

    wire [3:0] ql_qhl;
    open_gf16_mul u_m0 (.x(ql), .z(qhl), .p(ql_qhl));
    wire [3:0] det = sql ^ ql_qhl;

    // Direct 4-bit algebraic GF(2^4) inversion (x^14 in GF(2)[z]/(z^4+z+1)):
    wire [3:0] d2 = {det[3], det[1] ^ det[3], det[2], det[0] ^ det[2]};
    wire [3:0] d4 = {d2[3],  d2[1]  ^ d2[3],  d2[2],  d2[0]  ^ d2[2]};
    wire [3:0] d8 = {d4[3],  d4[1]  ^ d4[3],  d4[2],  d4[0]  ^ d4[2]};
    wire [3:0] d6, d_inv;
    open_gf16_mul u_m1 (.x(d2), .z(d4), .p(d6));
    open_gf16_mul u_m2 (.x(d8), .z(d6), .p(d_inv));

    wire [3:0] ih, il;
    open_gf16_mul u_m3 (.x(qh),  .z(d_inv), .p(ih));
    open_gf16_mul u_m4 (.x(qhl), .z(d_inv), .p(il));
    wire [7:0] inv_m = {ih, il};

    // Combined Affine * M^-1 (composite -> FIPS-197 S-box)
    assign y[0] = inv_m[0] ^ inv_m[2] ^ inv_m[4] ^ inv_m[5] ^ 1'b1;
    assign y[1] = inv_m[0] ^ inv_m[1] ^ inv_m[2] ^ inv_m[3] ^ inv_m[4] ^ inv_m[5] ^ inv_m[6] ^ 1'b1;
    assign y[2] = inv_m[0] ^ inv_m[3] ^ inv_m[6] ^ inv_m[7];
    assign y[3] = inv_m[0] ^ inv_m[2] ^ inv_m[4] ^ inv_m[6];
    assign y[4] = inv_m[0] ^ inv_m[1] ^ inv_m[3] ^ inv_m[6] ^ inv_m[7];
    assign y[5] = inv_m[1] ^ inv_m[2] ^ inv_m[3] ^ inv_m[5] ^ inv_m[6] ^ 1'b1;
    assign y[6] = inv_m[4] ^ inv_m[6] ^ inv_m[7] ^ 1'b1;
    assign y[7] = inv_m[1] ^ inv_m[2] ^ inv_m[5] ^ inv_m[6] ^ inv_m[7];
endmodule

module open_aes_key_round #(
    parameter [7:0] RCON = 8'h01
) (
    input  wire [127:0] key_in,
    output wire [127:0] key_out
);
    wire [31:0] w0 = key_in[127:96];
    wire [31:0] w1 = key_in[95:64];
    wire [31:0] w2 = key_in[63:32];
    wire [31:0] w3 = key_in[31:0];

    wire [7:0] sb0, sb1, sb2, sb3;
    open_aes_sbox u_ks0 (.a(w3[23:16]), .y(sb0));
    open_aes_sbox u_ks1 (.a(w3[15:8]),  .y(sb1));
    open_aes_sbox u_ks2 (.a(w3[7:0]),   .y(sb2));
    open_aes_sbox u_ks3 (.a(w3[31:24]), .y(sb3));

    wire [31:0] g  = {sb0 ^ RCON, sb1, sb2, sb3};
    wire [31:0] n0 = w0 ^ g;
    wire [31:0] n1 = n0 ^ w1;
    wire [31:0] n2 = n1 ^ w2;
    wire [31:0] n3 = n2 ^ w3;
    assign key_out = {n0, n1, n2, n3};
endmodule

module open_aes_round #(
    parameter [7:0] RCON = 8'h01,
    parameter integer FINAL_ROUND = 0
) (
    input  wire [127:0] state_in,
    input  wire [127:0] key_in,
    output wire [127:0] state_out,
    output wire [127:0] key_out
);
    open_aes_key_round #(.RCON(RCON)) u_kexp (.key_in(key_in), .key_out(key_out));

    // SubBytes: 16 parallel S-boxes (column-major FIPS-197 byte numbering: byte 0 = [127:120])
    wire [7:0] sb [0:15];
    genvar bi;
    generate
        for (bi = 0; bi < 16; bi = bi + 1) begin : gen_sb
            open_aes_sbox u_sb (.a(state_in[127 - bi*8 -: 8]), .y(sb[bi]));
        end
    endgenerate

    // ShiftRows
    wire [7:0] sr [0:15];
    assign sr[0]  = sb[0];  assign sr[1]  = sb[5];  assign sr[2]  = sb[10]; assign sr[3]  = sb[15];
    assign sr[4]  = sb[4];  assign sr[5]  = sb[9];  assign sr[6]  = sb[14]; assign sr[7]  = sb[3];
    assign sr[8]  = sb[8];  assign sr[9]  = sb[13]; assign sr[10] = sb[2];  assign sr[11] = sb[7];
    assign sr[12] = sb[12]; assign sr[13] = sb[1];  assign sr[14] = sb[6];  assign sr[15] = sb[11];

    function automatic [7:0] xtime(input [7:0] x);
        xtime = {x[6:0], 1'b0} ^ (x[7] ? 8'h1b : 8'h00);
    endfunction

    // MixColumns (omitted on FINAL_ROUND)
    wire [7:0] mc [0:15];
    genvar col;
    generate
        if (FINAL_ROUND != 0) begin : gen_no_mc
            for (col = 0; col < 16; col = col + 1) begin : gen_pass
                assign mc[col] = sr[col];
            end
        end else begin : gen_mc
            for (col = 0; col < 4; col = col + 1) begin : gen_c
                wire [7:0] s0 = sr[col*4 + 0];
                wire [7:0] s1 = sr[col*4 + 1];
                wire [7:0] s2 = sr[col*4 + 2];
                wire [7:0] s3 = sr[col*4 + 3];
                wire [7:0] t  = s0 ^ s1 ^ s2 ^ s3;
                assign mc[col*4 + 0] = s0 ^ t ^ xtime(s0 ^ s1);
                assign mc[col*4 + 1] = s1 ^ t ^ xtime(s1 ^ s2);
                assign mc[col*4 + 2] = s2 ^ t ^ xtime(s2 ^ s3);
                assign mc[col*4 + 3] = s3 ^ t ^ xtime(s3 ^ s0);
            end
        end
    endgenerate

    wire [127:0] mixed = {
        mc[0], mc[1], mc[2],  mc[3],  mc[4],  mc[5],  mc[6],  mc[7],
        mc[8], mc[9], mc[10], mc[11], mc[12], mc[13], mc[14], mc[15]
    };
    assign state_out = mixed ^ key_out;
endmodule

module open_aes128 (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,
    input  wire [127:0] pt,
    input  wire [127:0] key,
    output reg          out_valid,
    output reg  [127:0] ct
);
    localparam [79:0] RCONS = {
        8'h36, 8'h1b, 8'h80, 8'h40, 8'h20, 8'h10, 8'h08, 8'h04, 8'h02, 8'h01
    };

    reg [127:0] st_pipe  [0:9];
    reg [127:0] key_pipe [0:9];
    reg [9:0]   v_pipe;

    wire [127:0] next_st  [0:9];
    wire [127:0] next_key [0:9];

    genvar r;
    generate
        for (r = 0; r < 10; r = r + 1) begin : gen_rnd
            open_aes_round #(
                .RCON(RCONS[r*8 +: 8]),
                .FINAL_ROUND(r == 9 ? 1 : 0)
            ) u_rnd (
                .state_in (st_pipe[r]),
                .key_in   (key_pipe[r]),
                .state_out(next_st[r]),
                .key_out  (next_key[r])
            );
        end
    endgenerate

    integer k;
    always @(posedge clk) begin
        if (!rst_n) begin
            v_pipe    <= 10'd0;
            out_valid <= 1'b0;
            ct        <= 128'd0;
            for (k = 0; k < 10; k = k + 1) begin
                st_pipe[k]  <= 128'd0;
                key_pipe[k] <= 128'd0;
            end
        end else begin
            st_pipe[0]  <= pt ^ key;
            key_pipe[0] <= key;
            v_pipe[0]   <= in_valid;
            for (k = 1; k < 10; k = k + 1) begin
                st_pipe[k]  <= next_st[k-1];
                key_pipe[k] <= next_key[k-1];
                v_pipe[k]   <= v_pipe[k-1];
            end
            ct        <= next_st[9];
            out_valid <= v_pipe[9];
        end
    end
endmodule

module open_aes128_4x (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,
    input  wire [127:0] pt,
    input  wire [127:0] key,
    output wire         out_valid,
    output wire [127:0] ct
);
    wire [3:0]   ov;
    wire [127:0] c [0:3];
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : g
            localparam [31:0] PT_S  = 32'h1122_3344 * i;
            localparam [31:0] KEY_S = 32'h5566_7788 * i;
            open_aes128 u_aes (
                .clk(clk), .rst_n(rst_n), .in_valid(in_valid),
                .pt(pt ^ {4{PT_S}}),
                .key(key ^ {4{KEY_S}}),
                .out_valid(ov[i]), .ct(c[i])
            );
        end
    endgenerate
    assign out_valid = &ov;
    assign ct = c[0] ^ {c[1][126:0], c[1][127]} ^ {c[2][125:0], c[2][127:126]} ^ {c[3][124:0], c[3][127:125]};
endmodule

module open_aes128_8x (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,
    input  wire [127:0] pt,
    input  wire [127:0] key,
    output wire         out_valid,
    output wire [127:0] ct
);
    wire [7:0]   ov;
    wire [127:0] c [0:7];
    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g
            localparam [31:0] PT_S  = 32'h0909_0909 * i;
            localparam [31:0] KEY_S = 32'h1357_2468 * i;
            open_aes128 u_aes (
                .clk(clk), .rst_n(rst_n), .in_valid(in_valid),
                .pt(pt ^ {4{PT_S}}),
                .key(key ^ {4{KEY_S}}),
                .out_valid(ov[i]), .ct(c[i])
            );
        end
    endgenerate
    assign out_valid = &ov;
    assign ct = c[0] ^ c[1] ^ c[2] ^ c[3] ^ c[4] ^ c[5] ^ c[6] ^ c[7];
endmodule
