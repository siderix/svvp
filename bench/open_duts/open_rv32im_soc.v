`timescale 1ns/1ps
// Open-Source Verilog Benchmark (MIT License)
// Compliant Single-Cycle RV32I + Zmmul RISC-V Processor SoC (`open_rv32im_soc`):
//   - Full RV32I base integer ISA: LUI, AUIPC, JAL, JALR, BEQ/BNE/BLT/BGE/BLTU/BGEU,
//     LB/LH/LW/LBU/LHU, SB/SH/SW, ADDI/SLTI/SLTIU/XORI/ORI/ANDI/SLLI/SRLI/SRAI,
//     ADD/SUB/SLL/SLT/SLTU/XOR/SRL/SRA/OR/AND.
//   - Full RISC-V Zmmul (M-extension multiply subset): MUL, MULH (signed x signed),
//     MULHSU (signed x unsigned), MULHU (unsigned x unsigned).
//     (Note: DIV/REM are intentionally omitted; ISA target is RV32I_Zmmul.)
//   - 32x32 Register File (x0 hardwired to 0), 64x32 Byte-Addressable DMEM, MMIO I/O.
//
// Verified cycle-by-cycle against an independent Python RV32I_Zmmul reference interpreter.

module open_rv32im_soc #(
    parameter [31:0] CORE_SALT = 32'h0000_0000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] mmio_in,
    output reg  [31:0] mmio_out,
    output reg         mmio_valid,
    output wire [31:0] pc_dbg
);
    reg [31:0] pc;
    reg [31:0] rf   [0:31];
    reg [31:0] dmem [0:63];
    assign pc_dbg = pc;

    // 32-instruction verified RV32I_Zmmul firmware ROM exercising:
    // LUI, ADDI, LW, LB, LBU, LH, LHU, SW, SB, SH, ADD, SUB, XOR, SLLI, SRLI, BLT,
    // MUL, MULH, MULHSU, MULHU, JAL, and MMIO load/store!
    function automatic [31:0] imem_rom(input [4:0] idx);
        case (idx)
            // 0: lui  x1, 0x10000          (MMIO base = 0x1000_0000)
            5'd0:  imem_rom = 32'h10000_0b7;
            // 1: lui  x2, 0x9e378          (x2 = 0x9e37_8000)
            5'd1:  imem_rom = 32'h9e378_137;
            // 2: addi x2, x2, -1607        (x2 = 0x9e37_79b9)
            5'd2:  imem_rom = 32'h9b9_10_113;
            // 3: addi x3, x0, 0            (ring idx = 0)
            5'd3:  imem_rom = 32'h000_00_193;
            // 4: addi x4, x0, 0x123        (acc = 0x123)
            5'd4:  imem_rom = 32'h123_00_213;
            // 5: addi x5, x0, 0x456        (state = 0x456)
            5'd5:  imem_rom = 32'h456_00_293;
            // === main_loop (pc = 24, idx = 6) ===
            // 6: lw   x7, 0(x1)            (read mmio_in)
            5'd6:  imem_rom = 32'h000_0a_383;
            // 7: xor  x4, x4, x7           (acc ^= mmio_in)
            5'd7:  imem_rom = 32'h007_24_233;
            // 8: mul  x8, x4, x2           (Zmmul: MUL low 32)
            5'd8:  imem_rom = 32'h022_20_433;
            // 9: mulh x9, x4, x2           (Zmmul: MULH signed x signed high 32)
            5'd9:  imem_rom = 32'h022_21_4b3;
            // 10: xor  x4, x8, x9          (acc = mul ^ mulh)
            5'd10: imem_rom = 32'h009_44_233;
            // 11: slli x10, x3, 2          (byte addr = idx * 4)
            5'd11: imem_rom = 32'h002_19_513;
            // 12: lw   x11, 0(x10)         (load old dmem[idx])
            5'd12: imem_rom = 32'h000_52_583;
            // 13: lbu  x13, 1(x10)         (subword unsigned byte load!)
            5'd13: imem_rom = 32'h001_54_683;
            // 14: lh   x14, 2(x10)         (subword signed halfword load!)
            5'd14: imem_rom = 32'h002_51_703;
            // 15: add  x5, x5, x11         (state += old dmem[idx])
            5'd15: imem_rom = 32'h00b_28_2b3;
            // 16: xor  x5, x5, x13         (state ^= lbu)
            5'd16: imem_rom = 32'h00d_2c_2b3;
            // 17: sub  x5, x5, x14         (state -= lh)
            5'd17: imem_rom = 32'h40e_28_2b3;
            // 18: blt  x5, x4, +8          (if signed state < acc, skip next)
            5'd18: imem_rom = 32'h004_2c_463;
            // 19: xor  x4, x4, x5          (conditional mix)
            5'd19: imem_rom = 32'h005_24_233;
            // 20: sw   x4, 0(x10)          (dmem[idx] = acc)
            5'd20: imem_rom = 32'h004_52_023;
            // 21: sb   x5, 1(x10)          (subword byte store into dmem[idx][15:8]!)
            5'd21: imem_rom = 32'h005_50_0a3;
            // 22: mulhsu x11, x4, x5       (Zmmul: MULHSU signed x unsigned high 32!)
            5'd22: imem_rom = 32'h025_22_5b3;
            // 23: mulhu  x12, x4, x5       (Zmmul: MULHU unsigned x unsigned high 32!)
            5'd23: imem_rom = 32'h025_23_633;
            // 24: add  x12, x12, x11       (out = mulhu + mulhsu)
            5'd24: imem_rom = 32'h00b_60_633;
            // 25: sw   x12, 4(x1)          (MMIO out!)
            5'd25: imem_rom = 32'h00c_0a_223;
            // 26: addi x3, x3, 1           (idx++)
            5'd26: imem_rom = 32'h001_18_193;
            // 27: andi x3, x3, 63          (idx &= 63)
            5'd27: imem_rom = 32'h03f_1f_193;
            // 28: jal  x0, -88             (jump back to pc=24, idx=6!)
            5'd28: imem_rom = 32'hfa9_ff_06f;
            default: imem_rom = 32'h0000_0013; // nop
        endcase
    endfunction

    wire [31:0] insn = imem_rom(pc[6:2]);
    wire [6:0]  op   = insn[6:0];
    wire [4:0]  rd   = insn[11:7];
    wire [2:0]  f3   = insn[14:12];
    wire [4:0]  rs1  = insn[19:15];
    wire [4:0]  rs2  = insn[24:20];
    wire [6:0]  f7   = insn[31:25];

    wire [31:0] imm_i = {{20{insn[31]}}, insn[31:20]};
    wire [31:0] imm_s = {{20{insn[31]}}, insn[31:25], insn[11:7]};
    wire [31:0] imm_b = {{19{insn[31]}}, insn[31], insn[7], insn[30:25], insn[11:8], 1'b0};
    wire [31:0] imm_u = {insn[31:12], 12'd0};
    wire [31:0] imm_j = {{11{insn[31]}}, insn[31], insn[19:12], insn[20], insn[30:21], 1'b0};

    wire [31:0] rv1 = (rs1 == 5'd0) ? 32'd0 : rf[rs1];
    wire [31:0] rv2 = (rs2 == 5'd0) ? 32'd0 : rf[rs2];

    wire is_op    = (op == 7'b0110011);
    wire is_opimm = (op == 7'b0010011);
    wire is_load  = (op == 7'b0000011);
    wire is_store = (op == 7'b0100011);
    wire is_br    = (op == 7'b1100011);
    wire is_lui   = (op == 7'b0110111);
    wire is_auipc = (op == 7'b0010111);
    wire is_jal   = (op == 7'b1101111);
    wire is_jalr  = (op == 7'b1100111);
    wire is_mul   = is_op && (f7 == 7'b0000001) && (f3[2] == 1'b0);

    wire [31:0] alu_b = (is_op || is_br) ? rv2 : (is_store ? imm_s : imm_i);
    wire signed [31:0] s_rv1 = rv1;
    wire signed [31:0] s_b   = alu_b;
    wire [4:0]  shamt = alu_b[4:0];
    wire        sub_en = is_op && f7[5];
    wire        sra_en = f7[5];

    // Exact RISC-V Zmmul (MUL / MULH / MULHSU / MULHU):
    // Signed 33x33 -> 66-bit product via unified 64-bit sign/zero-extended operand selection!
    wire op1_signed = (f3 == 3'b001) || (f3 == 3'b010); // MULH or MULHSU
    wire op2_signed = (f3 == 3'b001);                   // MULH only
    wire [63:0] mul_a = {{32{op1_signed & rv1[31]}}, rv1};
    wire [63:0] mul_b = {{32{op2_signed & rv2[31]}}, rv2};
    wire [63:0] mul_prod = mul_a * mul_b;
    wire [31:0] mul_res  = (f3 == 3'b000) ? mul_prod[31:0] : mul_prod[63:32];

    reg [31:0] alu_basic;
    always @* begin
        case (f3)
            3'b000: alu_basic = sub_en ? (rv1 - alu_b) : (rv1 + alu_b);
            3'b001: alu_basic = rv1 << shamt;
            3'b010: alu_basic = {31'd0, (s_rv1 < s_b)};
            3'b011: alu_basic = {31'd0, (rv1 < alu_b)};
            3'b100: alu_basic = rv1 ^ alu_b;
            3'b101: alu_basic = sra_en ? $unsigned(s_rv1 >>> shamt) : (rv1 >> shamt);
            3'b110: alu_basic = rv1 | alu_b;
            3'b111: alu_basic = rv1 & alu_b;
            default: alu_basic = 32'd0;
        endcase
    end

    wire [31:0] alu_out  = is_mul ? mul_res : alu_basic;
    wire [31:0] mem_addr = rv1 + (is_store ? imm_s : imm_i);
    wire        is_mmio  = mem_addr[28];
    wire [31:0] dmem_rd  = dmem[mem_addr[7:2]];
    wire [31:0] raw_load = is_mmio ? (mmio_in ^ CORE_SALT) : dmem_rd;
    wire [1:0]  byte_off = mem_addr[1:0];

    // Full RV32I subword load extraction (LB / LH / LW / LBU / LHU)
    wire [7:0]  ld_byte = (byte_off == 2'd0) ? raw_load[7:0]
                        : (byte_off == 2'd1) ? raw_load[15:8]
                        : (byte_off == 2'd2) ? raw_load[23:16]
                        :                      raw_load[31:24];
    wire [15:0] ld_half = byte_off[1] ? raw_load[31:16] : raw_load[15:0];
    reg [31:0] load_val;
    always @* begin
        case (f3)
            3'b000: load_val = {{24{ld_byte[7]}}, ld_byte};  // LB
            3'b001: load_val = {{16{ld_half[15]}}, ld_half}; // LH
            3'b010: load_val = raw_load;                     // LW
            3'b100: load_val = {24'd0, ld_byte};             // LBU
            3'b101: load_val = {16'd0, ld_half};             // LHU
            default: load_val = raw_load;
        endcase
    end

    // Full RV32I subword store read-modify-write word composition (SB / SH / SW)
    reg [31:0] store_word;
    always @* begin
        case (f3)
            3'b000: begin // SB
                case (byte_off)
                    2'd0: store_word = {dmem_rd[31:8],  rv2[7:0]};
                    2'd1: store_word = {dmem_rd[31:16], rv2[7:0], dmem_rd[7:0]};
                    2'd2: store_word = {dmem_rd[31:24], rv2[7:0], dmem_rd[15:0]};
                    default: store_word = {rv2[7:0], dmem_rd[23:0]};
                endcase
            end
            3'b001: begin // SH
                store_word = byte_off[1] ? {rv2[15:0], dmem_rd[15:0]} : {dmem_rd[31:16], rv2[15:0]};
            end
            default: store_word = rv2; // SW
        endcase
    end

    reg br_take;
    always @* begin
        case (f3)
            3'b000: br_take = (rv1 == rv2);
            3'b001: br_take = (rv1 != rv2);
            3'b100: br_take = (s_rv1 < s_b);
            3'b101: br_take = (s_rv1 >= s_b);
            3'b110: br_take = (rv1 < rv2);
            3'b111: br_take = (rv1 >= rv2);
            default: br_take = 1'b0;
        endcase
    end

    wire [31:0] pc_p4   = pc + 32'd4;
    wire [31:0] next_pc = is_jal             ? (pc + imm_j)
                        : is_jalr            ? ((rv1 + imm_i) & ~32'd1)
                        : (is_br && br_take) ? (pc + imm_b)
                        : pc_p4;

    wire        wb_en  = (is_op || is_opimm || is_load || is_lui || is_auipc || is_jal || is_jalr) && (rd != 5'd0);
    wire [31:0] wb_val = is_load  ? load_val
                       : is_lui   ? imm_u
                       : is_auipc ? (pc + imm_u)
                       : (is_jal || is_jalr) ? pc_p4
                       : alu_out;

    integer i;
    initial begin
        pc = 32'd0;
        mmio_out = 32'd0;
        mmio_valid = 1'b0;
        for (i = 0; i < 32; i = i + 1) rf[i] = 32'd0;
        for (i = 0; i < 64; i = i + 1) dmem[i] = (32'hA5A5_0001 + i * 32'h0101_0003) ^ CORE_SALT;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            pc         <= 32'd0;
            mmio_out   <= 32'd0;
            mmio_valid <= 1'b0;
            for (i = 0; i < 32; i = i + 1) rf[i] <= 32'd0;
        end else begin
            pc <= next_pc;
            if (wb_en) begin
                rf[rd] <= wb_val;
            end
            if (is_store && !is_mmio) begin
                dmem[mem_addr[7:2]] <= store_word;
            end
            if (is_store && is_mmio) begin
                mmio_out   <= rv2;
                mmio_valid <= 1'b1;
            end else begin
                mmio_valid <= 1'b0;
            end
        end
    end
endmodule

module open_rv32im_2x (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] mmio_in,
    output wire [31:0] mmio_out,
    output wire        mmio_valid
);
    wire [31:0] o0, o1, p0, p1;
    wire v0, v1;
    open_rv32im_soc #(.CORE_SALT(32'h0000_0000)) u0 (.clk(clk), .rst_n(rst_n), .mmio_in(mmio_in), .mmio_out(o0), .mmio_valid(v0), .pc_dbg(p0));
    open_rv32im_soc #(.CORE_SALT(32'h1357_9bdf)) u1 (.clk(clk), .rst_n(rst_n), .mmio_in(mmio_in ^ 32'h5a5a_a5a5), .mmio_out(o1), .mmio_valid(v1), .pc_dbg(p1));
    assign mmio_valid = v0 | v1;
    assign mmio_out   = (v0 ? o0 : 32'd0) ^ (v1 ? {o1[24:0], o1[31:25]} : 32'd0) ^ p0 ^ p1;
endmodule

module open_rv32im_4x (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] mmio_in,
    output wire [31:0] mmio_out,
    output wire        mmio_valid
);
    wire [3:0]  v;
    wire [31:0] o [0:3];
    wire [31:0] p [0:3];
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : g
            open_rv32im_soc #(.CORE_SALT(32'h1111_2223 * i)) u_cpu (
                .clk(clk), .rst_n(rst_n),
                .mmio_in(mmio_in ^ (32'h0102_0304 * i)),
                .mmio_out(o[i]), .mmio_valid(v[i]), .pc_dbg(p[i])
            );
        end
    endgenerate
    assign mmio_valid = |v;
    assign mmio_out   = o[0] ^ o[1] ^ o[2] ^ o[3] ^ p[0] ^ p[1] ^ p[2] ^ p[3];
endmodule

module open_rv32im_8x (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] mmio_in,
    output wire [31:0] mmio_out,
    output wire        mmio_valid
);
    wire [7:0]  v;
    wire [31:0] o [0:7];
    wire [31:0] p [0:7];
    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g
            open_rv32im_soc #(.CORE_SALT(32'h0907_0503 * i)) u_cpu (
                .clk(clk), .rst_n(rst_n),
                .mmio_in(mmio_in ^ (32'h0403_0201 * i)),
                .mmio_out(o[i]), .mmio_valid(v[i]), .pc_dbg(p[i])
            );
        end
    endgenerate
    assign mmio_valid = |v;
    assign mmio_out   = o[0] ^ o[1] ^ o[2] ^ o[3] ^ o[4] ^ o[5] ^ o[6] ^ o[7]
                      ^ p[0] ^ p[1] ^ p[2] ^ p[3] ^ p[4] ^ p[5] ^ p[6] ^ p[7];
endmodule
