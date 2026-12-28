`timescale 1ns/1ps
// Open-Source Verilog Benchmark (MIT License)
// Multi-Port 10GbE Ethernet Cluster & Heterogeneous Open-Source SoC combining:
//   - Alex Forencich `verilog-ethernet` (MIT, vendored unmodified in `third_party/verilog_ethernet/`):
//       * `axis_eth_fcs_check_64` (10GbE 64-bit CRC32 FCS checker + `lfsr.v`)
//       * `axis_xgmii_rx_64`      (10GbE 64-bit XGMII MAC RX)
//       * `eth_axis_rx` / `eth_axis_tx`
//   - `open_rv32im_soc` (32-bit RV32I_Zmmul RISC-V CPU executing real firmware)
//   - `open_aes128`     (10-round pipelined FIPS-197 AES-128 cipher)
//   - `open_sha256`     (4-round/cycle FIPS-180-4 SHA-256 hash core)
//   - `open_fir32`      (32-tap pipelined FIR filter)
//   - `open_cordic16`   (16-stage pipelined CORDIC engine)

module open_eth_10g_rx_4x (
    input  wire        clk,
    input  wire        rst,
    input  wire [63:0] s_axis_tdata,
    input  wire [7:0]  s_axis_tkeep,
    input  wire        s_axis_tvalid,
    input  wire        s_axis_tlast,
    input  wire        m_axis_tready,
    output wire [63:0] m_axis_tdata,
    output wire [7:0]  m_axis_tkeep,
    output wire        m_axis_tvalid,
    output wire        m_axis_tlast,
    output wire        s_axis_tready,
    output wire [3:0]  bad_fcs
);
    wire [63:0] td [0:3];
    wire [7:0]  tk [0:3];
    wire [3:0]  tv, tl, tr, bf;
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : g
            localparam [31:0] SALT = 32'h0102_0304 * i;
            axis_eth_fcs_check_64 u_fcs (
                .clk(clk), .rst(rst),
                .s_axis_tdata (s_axis_tdata ^ {2{SALT}}),
                .s_axis_tkeep (s_axis_tkeep),
                .s_axis_tvalid(s_axis_tvalid && tr[i]),
                .s_axis_tready(tr[i]),
                .s_axis_tlast (s_axis_tlast),
                .s_axis_tuser (1'b0),
                .m_axis_tdata (td[i]),
                .m_axis_tkeep (tk[i]),
                .m_axis_tvalid(tv[i]),
                .m_axis_tready(m_axis_tready),
                .m_axis_tlast (tl[i]),
                .m_axis_tuser (),
                .busy         (),
                .error_bad_fcs(bf[i])
            );
        end
    endgenerate
    assign m_axis_tdata  = (tv[0] ? td[0] : 64'd0) ^ (tv[1] ? td[1] : 64'd0)
                         ^ (tv[2] ? td[2] : 64'd0) ^ (tv[3] ? td[3] : 64'd0);
    assign m_axis_tkeep  = tk[0] | tk[1] | tk[2] | tk[3];
    assign m_axis_tvalid = |tv;
    assign m_axis_tlast  = |tl;
    assign s_axis_tready = &tr;
    assign bad_fcs       = bf;
endmodule

module open_eth_10g_rx_8x (
    input  wire        clk,
    input  wire        rst,
    input  wire [63:0] s_axis_tdata,
    input  wire [7:0]  s_axis_tkeep,
    input  wire        s_axis_tvalid,
    input  wire        s_axis_tlast,
    input  wire        m_axis_tready,
    output wire [63:0] m_axis_tdata,
    output wire [7:0]  m_axis_tkeep,
    output wire        m_axis_tvalid,
    output wire        m_axis_tlast,
    output wire        s_axis_tready,
    output wire [7:0]  bad_fcs
);
    wire [63:0] td0, td1;
    wire [7:0]  tk0, tk1;
    wire tv0, tv1, tl0, tl1, tr0, tr1;
    wire [3:0] bf0, bf1;
    open_eth_10g_rx_4x u0 (
        .clk(clk), .rst(rst), .s_axis_tdata(s_axis_tdata), .s_axis_tkeep(s_axis_tkeep),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tlast(s_axis_tlast), .m_axis_tready(m_axis_tready),
        .m_axis_tdata(td0), .m_axis_tkeep(tk0), .m_axis_tvalid(tv0), .m_axis_tlast(tl0),
        .s_axis_tready(tr0), .bad_fcs(bf0)
    );
    open_eth_10g_rx_4x u1 (
        .clk(clk), .rst(rst), .s_axis_tdata(s_axis_tdata ^ 64'hdead_beef_cafe_babe), .s_axis_tkeep(s_axis_tkeep),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tlast(s_axis_tlast), .m_axis_tready(m_axis_tready),
        .m_axis_tdata(td1), .m_axis_tkeep(tk1), .m_axis_tvalid(tv1), .m_axis_tlast(tl1),
        .s_axis_tready(tr1), .bad_fcs(bf1)
    );
    assign m_axis_tdata  = td0 ^ {td1[56:0], td1[63:57]};
    assign m_axis_tkeep  = tk0 | tk1;
    assign m_axis_tvalid = tv0 | tv1;
    assign m_axis_tlast  = tl0 | tl1;
    assign s_axis_tready = tr0 & tr1;
    assign bad_fcs       = {bf1, bf0};
endmodule

// Heterogeneous 6-Engine Open-Source SoC (CPU + AES-128 + SHA-256 + 10GbE FCS64 + FIR32 + CORDIC16)
module open_soc_1x (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,
    input  wire         out_ready,
    input  wire [127:0] din,
    input  wire [127:0] key,
    output wire         in_ready,
    output wire         out_valid,
    output wire [127:0] dout,
    output wire [31:0]  status
);
    wire rst = !rst_n;

    // 1. RV32I_Zmmul RISC-V Core
    wire [31:0] cpu_out, cpu_pc;
    wire        cpu_v;
    open_rv32im_soc u_cpu (
        .clk(clk), .rst_n(rst_n), .mmio_in(din[31:0]),
        .mmio_out(cpu_out), .mmio_valid(cpu_v), .pc_dbg(cpu_pc)
    );

    // 2. FIPS-197 10-Round Pipelined AES-128
    wire [127:0] aes_ct;
    wire         aes_v;
    open_aes128 u_aes (
        .clk(clk), .rst_n(rst_n), .in_valid(in_valid),
        .pt(din), .key(key), .out_valid(aes_v), .ct(aes_ct)
    );

    // 3. FIPS-180-4 SHA-256 Compression Core (protocol-gated by `sha_rdy`!)
    wire [255:0] sha_dig;
    wire         sha_v, sha_rdy;
    wire [511:0] sha_blk = {din, key, din ^ key, 128'h80000000_00000000_00000000_00000180};
    open_sha256 u_sha (
        .clk(clk), .rst_n(rst_n), .in_valid(in_valid && sha_rdy), .init_iv(1'b1),
        .msg_block(sha_blk), .block_ready(sha_rdy), .out_valid(sha_v), .digest(sha_dig)
    );

    // 4. Unmodified Alex Forencich 10GbE CRC32 FCS Checker (protocol-correct AXI-Stream backpressure!)
    wire [63:0] fcs_d;
    wire [7:0]  fcs_k;
    wire        fcs_v, fcs_l, fcs_r, fcs_bad;
    axis_eth_fcs_check_64 u_fcs (
        .clk(clk), .rst(rst),
        .s_axis_tdata (din[127:64]),
        .s_axis_tkeep (8'hFF),
        .s_axis_tvalid(in_valid && fcs_r),
        .s_axis_tready(fcs_r),
        .s_axis_tlast (din[0]),
        .s_axis_tuser (1'b0),
        .m_axis_tdata (fcs_d),
        .m_axis_tkeep (fcs_k),
        .m_axis_tvalid(fcs_v),
        .m_axis_tready(out_ready),
        .m_axis_tlast (fcs_l),
        .m_axis_tuser (),
        .busy         (),
        .error_bad_fcs(fcs_bad)
    );

    // 5. 32-Tap Pipelined FIR Filter
    wire signed [31:0] fir_y;
    wire               fir_v;
    open_fir32 u_fir (
        .clk(clk), .rst_n(rst_n), .in_valid(in_valid),
        .x_in(din[15:0]), .out_valid(fir_v), .y_out(fir_y)
    );

    // 6. 16-Stage Pipelined CORDIC Engine
    wire signed [31:0] cx, cy, cz;
    wire               cv;
    open_cordic16 u_cordic (
        .clk(clk), .rst_n(rst_n), .in_valid(in_valid),
        .x_in(din[31:0]), .y_in(din[63:32]), .z_in(din[95:64]),
        .out_valid(cv), .x_out(cx), .y_out(cy), .z_out(cz)
    );

    assign in_ready  = fcs_r & sha_rdy;
    assign out_valid = cpu_v | aes_v | sha_v | fcs_v | fir_v | cv;
    assign dout      = (aes_v ? aes_ct : 128'd0)
                     ^ (sha_v ? (sha_dig[255:128] ^ sha_dig[127:0]) : 128'd0)
                     ^ { (fcs_v ? fcs_d : 64'd0), (fir_v ? fir_y : 32'd0), (cv ? (cx ^ cy ^ cz) : 32'd0) };
    assign status    = (cpu_v ? cpu_out : 32'd0) ^ cpu_pc ^ {19'd0, sha_rdy, fcs_k, fcs_l, fcs_r, fcs_bad, cpu_v};
endmodule

module open_soc_2x (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,
    input  wire         out_ready,
    input  wire [127:0] din,
    input  wire [127:0] key,
    output wire         in_ready,
    output wire         out_valid,
    output wire [127:0] dout,
    output wire [31:0]  status
);
    wire [127:0] d0, d1;
    wire [31:0]  s0, s1;
    wire         v0, v1, r0, r1;
    open_soc_1x u0 (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .out_ready(out_ready), .din(din), .key(key), .in_ready(r0), .out_valid(v0), .dout(d0), .status(s0));
    open_soc_1x u1 (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .out_ready(out_ready), .din(din ^ 128'h9e3779b9_85ebca6b_c2b2ae35_27d4eb2f), .key(key ^ 128'h517cc1b7_27220a95_f1de83e1_6a09e667), .in_ready(r1), .out_valid(v1), .dout(d1), .status(s1));
    assign in_ready  = r0 & r1;
    assign out_valid = v0 | v1;
    assign dout      = d0 ^ {d1[116:0], d1[127:117]};
    assign status    = s0 ^ {s1[24:0],  s1[31:25]};
endmodule
