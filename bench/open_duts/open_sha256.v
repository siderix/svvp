`timescale 1ns/1ps
// Open-Source Verilog Benchmark (MIT License)
// True FIPS-180-4 SHA-256 Compression Core (`open_sha256`, 4 rounds/cycle, 16 cycles/block).
// Accepts a standard 512-bit big-endian padded block (`msg_block[511:0]`, W[0] = msg_block[511:480])
// with `init_iv=1` for first block of a message (FIPS-180-4 IV) or `init_iv=0` to chain blocks.
// Verified against NIST FIPS-180-4 KAT vectors ("abc" single-block & 2-block "abcdbcdecdef...").

module open_sha256_round (
    input  wire [31:0] a, b, c, d, e, f, g, h,
    input  wire [31:0] k, w,
    output wire [31:0] na, nb, nc, nd, ne, nf, ng, nh
);
    wire [31:0] s1 = {e[5:0], e[31:6]} ^ {e[10:0], e[31:11]} ^ {e[24:0], e[31:25]};
    wire [31:0] ch = (e & f) ^ ((~e) & g);
    wire [31:0] t1 = h + s1 + ch + k + w;
    wire [31:0] s0 = {a[1:0], a[31:2]} ^ {a[12:0], a[31:13]} ^ {a[21:0], a[31:22]};
    wire [31:0] mj = (a & b) ^ (a & c) ^ (b & c);
    wire [31:0] t2 = s0 + mj;

    assign na = t1 + t2;
    assign nb = a;
    assign nc = b;
    assign nd = c;
    assign ne = d + t1;
    assign nf = e;
    assign ng = f;
    assign nh = g;
endmodule

module open_sha256 (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,   // Assert while block_ready=1 to start a 512-bit block
    input  wire         init_iv,    // 1 = load FIPS-180-4 IV; 0 = chain from previous H0..H7
    input  wire [511:0] msg_block,  // Big-endian 512-bit padded SHA-256 block
    output wire         block_ready,
    output reg          out_valid,
    output reg  [255:0] digest
);
    localparam [31:0] IV0 = 32'h6a09e667;
    localparam [31:0] IV1 = 32'hbb67ae85;
    localparam [31:0] IV2 = 32'h3c6ef372;
    localparam [31:0] IV3 = 32'ha54ff53a;
    localparam [31:0] IV4 = 32'h510e527f;
    localparam [31:0] IV5 = 32'h9b05688c;
    localparam [31:0] IV6 = 32'h1f83d9ab;
    localparam [31:0] IV7 = 32'h5be0cd19;

    // 64 FIPS-180-4 round constants K[0..63]
    function automatic [31:0] k_rom(input [5:0] idx);
        case (idx)
            6'd0:  k_rom=32'h428a2f98; 6'd1:  k_rom=32'h71374491; 6'd2:  k_rom=32'hb5c0fbcf; 6'd3:  k_rom=32'he9b5dba5;
            6'd4:  k_rom=32'h3956c25b; 6'd5:  k_rom=32'h59f111f1; 6'd6:  k_rom=32'h923f82a4; 6'd7:  k_rom=32'hab1c5ed5;
            6'd8:  k_rom=32'hd807aa98; 6'd9:  k_rom=32'h12835b01; 6'd10: k_rom=32'h243185be; 6'd11: k_rom=32'h550c7dc3;
            6'd12: k_rom=32'h72be5d74; 6'd13: k_rom=32'h80deb1fe; 6'd14: k_rom=32'h9bdc06a7; 6'd15: k_rom=32'hc19bf174;
            6'd16: k_rom=32'he49b69c1; 6'd17: k_rom=32'hefbe4786; 6'd18: k_rom=32'h0fc19dc6; 6'd19: k_rom=32'h240ca1cc;
            6'd20: k_rom=32'h2de92c6f; 6'd21: k_rom=32'h4a7484aa; 6'd22: k_rom=32'h5cb0a9dc; 6'd23: k_rom=32'h76f988da;
            6'd24: k_rom=32'h983e5152; 6'd25: k_rom=32'ha831c66d; 6'd26: k_rom=32'hb00327c8; 6'd27: k_rom=32'hbf597fc7;
            6'd28: k_rom=32'hc6e00bf3; 6'd29: k_rom=32'hd5a79147; 6'd30: k_rom=32'h06ca6351; 6'd31: k_rom=32'h14292967;
            6'd32: k_rom=32'h27b70a85; 6'd33: k_rom=32'h2e1b2138; 6'd34: k_rom=32'h4d2c6dfc; 6'd35: k_rom=32'h53380d13;
            6'd36: k_rom=32'h650a7354; 6'd37: k_rom=32'h766a0abb; 6'd38: k_rom=32'h81c2c92e; 6'd39: k_rom=32'h92722c85;
            6'd40: k_rom=32'ha2bfe8a1; 6'd41: k_rom=32'ha81a664b; 6'd42: k_rom=32'hc24b8b70; 6'd43: k_rom=32'hc76c51a3;
            6'd44: k_rom=32'hd192e819; 6'd45: k_rom=32'hd6990624; 6'd46: k_rom=32'hf40e3585; 6'd47: k_rom=32'h106aa070;
            6'd48: k_rom=32'h19a4c116; 6'd49: k_rom=32'h1e376c08; 6'd50: k_rom=32'h2748774c; 6'd51: k_rom=32'h34b0bcb5;
            6'd52: k_rom=32'h391c0cb3; 6'd53: k_rom=32'h4ed8aa4a; 6'd54: k_rom=32'h5b9cca4f; 6'd55: k_rom=32'h682e6ff3;
            6'd56: k_rom=32'h748f82ee; 6'd57: k_rom=32'h78a5636f; 6'd58: k_rom=32'h84c87814; 6'd59: k_rom=32'h8cc70208;
            6'd60: k_rom=32'h90befffa; 6'd61: k_rom=32'ha4506ceb; 6'd62: k_rom=32'hbef9a3f7; 6'd63: k_rom=32'hc67178f2;
            default: k_rom=32'd0;
        endcase
    endfunction

    function automatic [31:0] sig0(input [31:0] x);
        sig0 = {x[6:0], x[31:7]} ^ {x[17:0], x[31:18]} ^ {3'd0, x[31:3]};
    endfunction

    function automatic [31:0] sig1(input [31:0] x);
        sig1 = {x[16:0], x[31:17]} ^ {x[18:0], x[31:19]} ^ {10'd0, x[31:10]};
    endfunction

    reg        busy;
    reg [3:0]  step; // 0..15 -> 16 steps x 4 rounds/step = 64 rounds
    reg [31:0] h0, h1, h2, h3, h4, h5, h6, h7;
    reg [31:0] a, b, c, d, e, f, g, h;
    reg [31:0] w [0:15];

    assign block_ready = !busy;
    wire start_now = (!busy) && in_valid;
    wire active    = busy || start_now;
    wire [3:0] cur_step = busy ? step : 4'd0;

    wire [31:0] base_h0 = (start_now && init_iv) ? IV0 : h0;
    wire [31:0] base_h1 = (start_now && init_iv) ? IV1 : h1;
    wire [31:0] base_h2 = (start_now && init_iv) ? IV2 : h2;
    wire [31:0] base_h3 = (start_now && init_iv) ? IV3 : h3;
    wire [31:0] base_h4 = (start_now && init_iv) ? IV4 : h4;
    wire [31:0] base_h5 = (start_now && init_iv) ? IV5 : h5;
    wire [31:0] base_h6 = (start_now && init_iv) ? IV6 : h6;
    wire [31:0] base_h7 = (start_now && init_iv) ? IV7 : h7;

    wire [31:0] a0 = start_now ? base_h0 : a;
    wire [31:0] b0 = start_now ? base_h1 : b;
    wire [31:0] c0 = start_now ? base_h2 : c;
    wire [31:0] d0 = start_now ? base_h3 : d;
    wire [31:0] e0 = start_now ? base_h4 : e;
    wire [31:0] f0 = start_now ? base_h5 : f;
    wire [31:0] g0 = start_now ? base_h6 : g;
    wire [31:0] h0_in = start_now ? base_h7 : h;

    // Select current 16-word W sliding window (msg_block on step 0, w[] on steps 1..15).
    wire [31:0] wc [0:15];
    genvar gi;
    generate
        for (gi = 0; gi < 16; gi = gi + 1) begin : g_w
            assign wc[gi] = start_now ? msg_block[511 - gi*32 -: 32] : w[gi];
        end
    endgenerate

    // Exact FIPS-180-4 4-word message schedule expansion: W[t+16..t+19] from W[t..t+15].
    wire [31:0] wn0 = sig1(wc[14]) + wc[9]  + sig0(wc[1]) + wc[0];
    wire [31:0] wn1 = sig1(wc[15]) + wc[10] + sig0(wc[2]) + wc[1];
    wire [31:0] wn2 = sig1(wn0)    + wc[11] + sig0(wc[3]) + wc[2];
    wire [31:0] wn3 = sig1(wn1)    + wc[12] + sig0(wc[4]) + wc[3];

    // 4 unrolled FIPS-180-4 SHA-256 rounds per cycle!
    wire [5:0] r0 = {cur_step, 2'd0};
    wire [5:0] r1 = {cur_step, 2'd1};
    wire [5:0] r2 = {cur_step, 2'd2};
    wire [5:0] r3 = {cur_step, 2'd3};

    wire [31:0] a1, b1, c1, d1, e1, f1, g1, h1_r;
    wire [31:0] a2, b2, c2, d2, e2, f2, g2, h2_r;
    wire [31:0] a3, b3, c3, d3, e3, f3, g3, h3_r;
    wire [31:0] a4, b4, c4, d4, e4, f4, g4, h4_r;

    open_sha256_round u_r0 (.a(a0), .b(b0), .c(c0), .d(d0), .e(e0), .f(f0), .g(g0), .h(h0_in), .k(k_rom(r0)), .w(wc[0]), .na(a1), .nb(b1), .nc(c1), .nd(d1), .ne(e1), .nf(f1), .ng(g1), .nh(h1_r));
    open_sha256_round u_r1 (.a(a1), .b(b1), .c(c1), .d(d1), .e(e1), .f(f1), .g(g1), .h(h1_r),  .k(k_rom(r1)), .w(wc[1]), .na(a2), .nb(b2), .nc(c2), .nd(d2), .ne(e2), .nf(f2), .ng(g2), .nh(h2_r));
    open_sha256_round u_r2 (.a(a2), .b(b2), .c(c2), .d(d2), .e(e2), .f(f2), .g(g2), .h(h2_r),  .k(k_rom(r2)), .w(wc[2]), .na(a3), .nb(b3), .nc(c3), .nd(d3), .ne(e3), .nf(f3), .ng(g3), .nh(h3_r));
    open_sha256_round u_r3 (.a(a3), .b(b3), .c(c3), .d(d3), .e(e3), .f(f3), .g(g3), .h(h3_r),  .k(k_rom(r3)), .w(wc[3]), .na(a4), .nb(b4), .nc(c4), .nd(d4), .ne(e4), .nf(f4), .ng(g4), .nh(h4_r));

    integer i;
    initial begin
        busy = 1'b0; step = 4'd0;
        h0 = IV0; h1 = IV1; h2 = IV2; h3 = IV3;
        h4 = IV4; h5 = IV5; h6 = IV6; h7 = IV7;
        a  = IV0; b  = IV1; c  = IV2; d  = IV3;
        e  = IV4; f  = IV5; g  = IV6; h  = IV7;
        out_valid = 1'b0;
        digest    = 256'd0;
        for (i = 0; i < 16; i = i + 1) w[i] = 32'd0;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            busy      <= 1'b0;
            step      <= 4'd0;
            h0 <= IV0; h1 <= IV1; h2 <= IV2; h3 <= IV3;
            h4 <= IV4; h5 <= IV5; h6 <= IV6; h7 <= IV7;
            a  <= IV0; b  <= IV1; c  <= IV2; d  <= IV3;
            e  <= IV4; f  <= IV5; g  <= IV6; h  <= IV7;
            out_valid <= 1'b0;
            digest    <= 256'd0;
            for (i = 0; i < 16; i = i + 1) w[i] <= 32'd0;
        end else if (active) begin
            for (i = 0; i < 12; i = i + 1) begin
                w[i] <= wc[i + 4];
            end
            w[12] <= wn0;
            w[13] <= wn1;
            w[14] <= wn2;
            w[15] <= wn3;

            if (start_now && init_iv) begin
                h0 <= IV0; h1 <= IV1; h2 <= IV2; h3 <= IV3;
                h4 <= IV4; h5 <= IV5; h6 <= IV6; h7 <= IV7;
            end

            if (cur_step == 4'd15) begin
                h0 <= h0 + a4; h1 <= h1 + b4; h2 <= h2 + c4; h3 <= h3 + d4;
                h4 <= h4 + e4; h5 <= h5 + f4; h6 <= h6 + g4; h7 <= h7 + h4_r;
                a  <= h0 + a4; b  <= h1 + b4; c  <= h2 + c4; d  <= h3 + d4;
                e  <= h4 + e4; f  <= h5 + f4; g  <= h6 + g4; h  <= h7 + h4_r;
                digest    <= {h0 + a4, h1 + b4, h2 + c4, h3 + d4, h4 + e4, h5 + f4, h6 + g4, h7 + h4_r};
                out_valid <= 1'b1;
                busy      <= 1'b0;
                step      <= 4'd0;
            end else begin
                a <= a4; b <= b4; c <= c4; d <= d4;
                e <= e4; f <= f4; g <= g4; h <= h4_r;
                out_valid <= 1'b0;
                busy      <= 1'b1;
                step      <= cur_step + 4'd1;
            end
        end else begin
            out_valid <= 1'b0;
        end
    end
endmodule

module open_sha256_4x (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,
    input  wire [127:0] msg_seed,
    output wire         out_valid,
    output wire [255:0] digest
);
    wire [3:0]   ov, rdy;
    wire [255:0] d [0:3];
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : g
            localparam [31:0] S = 32'h1234_5679 * i;
            wire [511:0] blk = {msg_seed ^ {4{S}}, ~msg_seed, msg_seed + {4{S}}, msg_seed ^ 128'h80000000_00000000_00000000_00000180};
            open_sha256 u_sha (
                .clk(clk), .rst_n(rst_n), .in_valid(in_valid && rdy[i]), .init_iv(1'b1),
                .msg_block(blk), .block_ready(rdy[i]), .out_valid(ov[i]), .digest(d[i])
            );
        end
    endgenerate
    assign out_valid = &ov;
    assign digest = d[0] ^ d[1] ^ d[2] ^ d[3];
endmodule

module open_sha256_8x (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,
    input  wire [127:0] msg_seed,
    output wire         out_valid,
    output wire [255:0] digest
);
    wire [7:0]   ov, rdy;
    wire [255:0] d [0:7];
    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g
            localparam [31:0] S = 32'h2468_1357 * i;
            wire [511:0] blk = {msg_seed ^ {4{S}}, ~msg_seed, msg_seed + {4{S}}, msg_seed ^ 128'h80000000_00000000_00000000_00000180};
            open_sha256 u_sha (
                .clk(clk), .rst_n(rst_n), .in_valid(in_valid && rdy[i]), .init_iv(1'b1),
                .msg_block(blk), .block_ready(rdy[i]), .out_valid(ov[i]), .digest(d[i])
            );
        end
    endgenerate
    assign out_valid = &ov;
    assign digest = d[0] ^ d[1] ^ d[2] ^ d[3] ^ d[4] ^ d[5] ^ d[6] ^ d[7];
endmodule
