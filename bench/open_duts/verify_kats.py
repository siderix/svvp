#!/usr/bin/env python3
"""Independent Known-Answer Test (KAT) & Golden Spec Verifier for bench/open_duts/."""
import hashlib, math, os, subprocess, sys, tempfile, zlib

ROOT = os.path.dirname(os.path.abspath(__file__))
TP_ETH = os.path.join(ROOT, "third_party", "verilog_ethernet")

def _check(cond: bool, msg: str) -> None:
    if not cond:
        raise RuntimeError(msg)


def run_iv(tb_code, srcs, top="tb"):
    iverilog_bin = os.environ.get("IVERILOG_BIN") or "iverilog"
    vvp_bin = os.environ.get("VVP_BIN") or "vvp"
    with tempfile.TemporaryDirectory(prefix="svvp_kat_") as td:
        tb = os.path.join(td, "tb.v")
        vvp = os.path.join(td, "sim.vvp")
        with open(tb, "w") as f:
            f.write(tb_code)
        subprocess.check_call([iverilog_bin, "-g2012", "-s", top, "-o", vvp] + srcs + [tb])
        return subprocess.check_output([vvp_bin, vvp], text=True)

def check_aes128():
    tb = """
`timescale 1ns/1ps
module tb;
  reg clk=0, rst_n=0, in_v=0;
  reg [127:0] pt=0, key=0;
  wire ov; wire [127:0] ct;
  open_aes128 dut(.clk(clk), .rst_n(rst_n), .in_valid(in_v), .pt(pt), .key(key), .out_valid(ov), .ct(ct));
  always #5 clk = ~clk;
  integer cyc;
  initial begin
    #12 rst_n = 1;
    // FIPS-197 Appendix B
    @(negedge clk); in_v = 1;
    pt  = 128'h3243f6a8885a308d313198a2e0370734;
    key = 128'h2b7e151628aed2a6abf7158809cf4f3c;
    // FIPS-197 Appendix C.1 (back-to-back pipelined!)
    @(negedge clk);
    pt  = 128'h00112233445566778899aabbccddeeff;
    key = 128'h000102030405060708090a0b0c0d0e0f;
    @(negedge clk); in_v = 0;
    for (cyc = 0; cyc < 16; cyc = cyc + 1) begin
      @(posedge clk); #1;
      if (ov) $display("CT=%032x", ct);
    end
    $finish;
  end
endmodule
"""
    out = run_iv(tb, [os.path.join(ROOT, "open_aes128.v")])
    cts = [l.split("=")[1].strip() for l in out.splitlines() if l.startswith("CT=")]
    exp = ["3925841d02dc09fbdc118597196a0b32", "69c4e0d86a7b0430d8cdb78070b4c55a"]
    _check(cts == exp, f"AES-128 KAT mismatch: got {cts}, exp {exp}")
    print(f"[PASS] open_aes128 FIPS-197 Appendix B & C.1 KAT: {cts}")

def check_sha256():
    # Block 1: "abc" (24 bits = 0x18)
    b_abc = "61626380" + "00" * 52 + "0000000000000018"
    # 2-block NIST vector: "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq" (56 bytes = 448 bits = 0x1c0)
    msg2 = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"
    b2_0 = (msg2 + b"\x80" + b"\x00" * 7).hex()
    b2_1 = ("00" * 56) + f"{len(msg2)*8:016x}"
    tb = f"""
`timescale 1ns/1ps
module tb;
  reg clk=0, rst_n=0, in_v=0, init_iv=0;
  reg [511:0] blk=0;
  wire rdy, ov; wire [255:0] dig;
  open_sha256 dut(.clk(clk), .rst_n(rst_n), .in_valid(in_v), .init_iv(init_iv), .msg_block(blk),
                  .block_ready(rdy), .out_valid(ov), .digest(dig));
  always #5 clk = ~clk;
  task run_block(input iv, input [511:0] b);
    begin
      @(negedge clk);
      while (!rdy) @(negedge clk);
      init_iv = iv; blk = b; in_v = 1;
      @(posedge clk);
      @(negedge clk); in_v = 0;
      while (!ov) begin @(posedge clk); #1; end
      $display("DIG=%064x", dig);
    end
  endtask
  initial begin
    #12 rst_n = 1; @(negedge clk);
    run_block(1'b1, 512'h{b_abc});
    run_block(1'b1, 512'h{b2_0});
    run_block(1'b0, 512'h{b2_1});
    $finish;
  end
endmodule
"""
    out = run_iv(tb, [os.path.join(ROOT, "open_sha256.v")])
    digs = [l.split("=")[1].strip() for l in out.splitlines() if l.startswith("DIG=")]
    exp_abc = hashlib.sha256(b"abc").hexdigest()
    exp_2blk = hashlib.sha256(msg2).hexdigest()
    _check(len(digs) == 3, f"SHA-256 expected 3 digests, got {digs}")
    _check(digs[0] == exp_abc, f"SHA-256 'abc' mismatch: got {digs[0]}, exp {exp_abc}")
    _check(digs[2] == exp_2blk, f"SHA-256 2-block mismatch: got {digs[2]}, exp {exp_2blk}")
    print(f"[PASS] open_sha256 FIPS-180-4 'abc' & 2-block KAT: {digs[0][:16]}... / {digs[2][:16]}...")

def s32(x):
    x &= 0xffffffff
    return x - 0x100000000 if x & 0x80000000 else x

def u32(x):
    return x & 0xffffffff

def check_rv32im():
    # Independent Python RV32I_Zmmul golden simulator executing the exact firmware ROM
    imem = [
        0x100000b7, 0x9e378137, 0x9b910113, 0x00000193, 0x12300213, 0x45600293,
        0x0000a383, 0x00724233, 0x02220433, 0x022214b3, 0x00944233, 0x00219513,
        0x00052583, 0x00154683, 0x00251703, 0x00b282b3, 0x00d2c2b3, 0x40e282b3,
        0x0042c463, 0x00524233, 0x00452023, 0x005500a3, 0x025225b3, 0x02523633,
        0x00b60633, 0x00c0a223, 0x00118193, 0x03f1f193, 0xfa9ff06f,
    ]
    rf = [0]*32
    dmem = [u32(0xA5A50001 + i*0x01010003) for i in range(64)]
    pc = 0
    stim = [u32(0x11111111 * (c + 1) ^ 0xdeadbeef) for c in range(128)]
    exp_mmio = []
    for c in range(128):
        idx = (pc >> 2) & 31
        insn = imem[idx] if idx < len(imem) else 0x00000013
        op = insn & 0x7f
        rd = (insn >> 7) & 31
        f3 = (insn >> 12) & 7
        rs1 = (insn >> 15) & 31
        rs2 = (insn >> 20) & 31
        f7 = (insn >> 25) & 0x7f
        imm_i = s32(((insn >> 20) & 0xfff) | (0xfffff000 if insn & 0x80000000 else 0))
        imm_s = s32((((insn >> 25) << 5) | ((insn >> 7) & 31)) | (0xfffff000 if insn & 0x80000000 else 0))
        b_raw = (((insn >> 31) & 1) << 12) | (((insn >> 7) & 1) << 11) | (((insn >> 25) & 0x3f) << 5) | (((insn >> 8) & 0xf) << 1)
        imm_b = b_raw - 0x2000 if b_raw & 0x1000 else b_raw
        imm_u = insn & 0xfffff000
        j_raw = (((insn >> 31) & 1) << 20) | (((insn >> 12) & 0xff) << 12) | (((insn >> 20) & 1) << 11) | (((insn >> 21) & 0x3ff) << 1)
        imm_j = j_raw - 0x200000 if j_raw & 0x100000 else j_raw
        rv1, rv2 = rf[rs1], rf[rs2]
        next_pc = u32(pc + 4)
        if op == 0x37: # LUI
            if rd: rf[rd] = u32(imm_u)
        elif op == 0x13: # OP-IMM
            sh = imm_i & 31
            if f3 == 0: val = u32(rv1 + imm_i)
            elif f3 == 1: val = u32(rv1 << sh)
            elif f3 == 5: val = u32((s32(rv1) >> sh) if (f7 & 0x20) else (rv1 >> sh))
            elif f3 == 7: val = u32(rv1 & imm_i)
            else: raise NotImplementedError
            if rd: rf[rd] = val
        elif op == 0x33: # OP / Zmmul
            if f7 == 1:
                if f3 == 0: val = u32(rv1 * rv2)
                elif f3 == 1: val = u32((s32(rv1) * s32(rv2)) >> 32)
                elif f3 == 2: val = u32((s32(rv1) * rv2) >> 32)
                elif f3 == 3: val = u32((rv1 * rv2) >> 32)
                else: raise NotImplementedError
            else:
                if f3 == 0: val = u32(rv1 - rv2) if (f7 & 0x20) else u32(rv1 + rv2)
                elif f3 == 4: val = u32(rv1 ^ rv2)
                else: raise NotImplementedError
            if rd: rf[rd] = val
        elif op == 0x03: # LOAD
            addr = u32(rv1 + imm_i)
            raw = stim[c] if (addr & 0x10000000) else dmem[(addr >> 2) & 63]
            bo = addr & 3
            if f3 == 2: val = raw
            elif f3 == 4: val = (raw >> (bo * 8)) & 0xff
            elif f3 == 1:
                h = (raw >> (16 if (bo & 2) else 0)) & 0xffff
                val = u32(h - 0x10000 if h & 0x8000 else h)
            else: raise NotImplementedError
            if rd: rf[rd] = val
        elif op == 0x23: # STORE
            addr = u32(rv1 + imm_s)
            if addr & 0x10000000:
                exp_mmio.append((c, rv2))
            else:
                wi = (addr >> 2) & 63
                bo = addr & 3
                if f3 == 2: dmem[wi] = rv2
                elif f3 == 0:
                    mask = ~(0xff << (bo * 8)) & 0xffffffff
                    dmem[wi] = (dmem[wi] & mask) | ((rv2 & 0xff) << (bo * 8))
                else: raise NotImplementedError
        elif op == 0x63: # BRANCH
            if f3 == 4 and s32(rv1) < s32(rv2):
                next_pc = u32(pc + imm_b)
        elif op == 0x6f: # JAL
            if rd: rf[rd] = next_pc
            next_pc = u32(pc + imm_j)
        pc = next_pc

    tb = """
`timescale 1ns/1ps
module tb;
  reg clk=0, rst_n=0;
  reg [31:0] mmio_in=0;
  wire [31:0] mmio_out, pc_dbg; wire mmio_valid;
  open_rv32im_soc dut(.clk(clk), .rst_n(rst_n), .mmio_in(mmio_in),
                      .mmio_out(mmio_out), .mmio_valid(mmio_valid), .pc_dbg(pc_dbg));
  always #5 clk = ~clk;
  integer c;
  initial begin
    @(negedge clk); rst_n = 0; @(posedge clk);
    @(negedge clk); rst_n = 1;
    for (c = 0; c < 128; c = c + 1) begin
      mmio_in = (32'h11111111 * (c + 1)) ^ 32'hdeadbeef;
      @(posedge clk); #1;
      if (mmio_valid) $display("MMIO %0d %08x", c, mmio_out);
    end
    $finish;
  end
endmodule
"""
    out = run_iv(tb, [os.path.join(ROOT, "open_rv32im_soc.v")])
    got = []
    for l in out.splitlines():
        if l.startswith("MMIO "):
            _, cs, vs = l.split()
            got.append((int(cs), int(vs, 16)))
    _check(len(got) >= 4 and got == exp_mmio, f"RV32I_Zmmul mismatch:\n got={got}\n exp={exp_mmio}")
    print(f"[PASS] open_rv32im_soc Python RV32I_Zmmul Golden Simulator ({len(got)} MMIO outputs exact): {[hex(x[1]) for x in got[:4]]}")

def check_dsp():
    # FIR32 impulse response + CORDIC16 rotation accuracy check
    tb = """
`timescale 1ns/1ps
module tb;
  reg clk=0, rst_n=0, iv=0;
  reg signed [15:0] x_fir=0;
  wire fir_ov; wire signed [31:0] fir_y;
  reg signed [31:0] cx=0, cy=0, cz=0;
  wire cor_ov; wire signed [31:0] ox, oy, oz;
  open_fir32 u_fir(.clk(clk), .rst_n(rst_n), .in_valid(iv), .x_in(x_fir), .out_valid(fir_ov), .y_out(fir_y));
  open_cordic16 u_cor(.clk(clk), .rst_n(rst_n), .in_valid(iv), .x_in(cx), .y_in(cy), .z_in(cz),
                      .out_valid(cor_ov), .x_out(ox), .y_out(oy), .z_out(oz));
  always #5 clk = ~clk;
  integer c;
  initial begin
    @(negedge clk); rst_n=0; @(posedge clk);
    @(negedge clk); rst_n=1;
    // Rotate (K_inv*2^29, 0) by pi/4 (atan_rom(0) = 421657428) -> expect (~cos(pi/4), ~sin(pi/4))!
    // Gain K = prod(sqrt(1 + 2^-2i)) = 1.64676025812 -> K_inv * 2^29 = 325937979
    cx = 32'sd325937979; cy = 32'sd0; cz = 32'sd421657428;
    for (c = 0; c < 40; c = c + 1) begin
      iv = 1'b1;
      x_fir = (c == 0) ? 16'sd1 : 16'sd0;
      @(posedge clk); #1;
      if (c < 35) $display("FIR %0d %0d", c, fir_y);
      if (c == 17) $display("COR %0d %0d %0d", ox, oy, oz);
    end
    $finish;
  end
endmodule
"""
    out = run_iv(tb, [os.path.join(ROOT, "open_dsp.v")])
    fir_vals = {}
    cor = None
    for l in out.splitlines():
        if l.startswith("FIR "):
            _, c, v = l.split(); fir_vals[int(c)] = int(v)
        elif l.startswith("COR "):
            _, x, y, z = l.split(); cor = (int(x), int(y), int(z))
    _check(fir_vals[32] == 83 and fir_vals[16] == 2231, f"FIR32 impulse mismatch: {fir_vals}")
    cos_got = cor[0] / (1 << 29)
    sin_got = cor[1] / (1 << 29)
    err = max(abs(cos_got - math.sqrt(0.5)), abs(sin_got - math.sqrt(0.5)))
    _check(err < 2e-4, f"CORDIC16 pi/4 error too large: cos={cos_got}, sin={sin_got}, err={err}")
    print(f"[PASS] open_fir32 impulse & open_cordic16 cos/sin(pi/4)={cos_got:.6f}/{sin_got:.6f} (err={err:.2e})")

def check_eth_fcs():
    # Standard 60-byte payload + 4-byte IEEE 802.3 CRC32 FCS -> error_bad_fcs==0, then flip 1 bit -> error_bad_fcs==1!
    payload = bytes((i * 7 + 3) & 0xff for i in range(60))
    fcs = zlib.crc32(payload).to_bytes(4, "little")
    good_frame = payload + fcs
    bad_frame = bytearray(good_frame); bad_frame[10] ^= 0x01; bad_frame = bytes(bad_frame)
    def words64(b):
        return [int.from_bytes(b[i:i+8], "little") for i in range(0, len(b), 8)]
    gw, bw = words64(good_frame), words64(bad_frame)
    tb_lines = [
        "`timescale 1ns/1ps",
        "module tb;",
        "  reg clk=0, rst=1, sv=0, sl=0; reg [63:0] sd=0; reg [7:0] sk=8'hff;",
        "  wire sr, mv, ml, bad; wire [63:0] md; wire [7:0] mk;",
        "  axis_eth_fcs_check_64 dut(.clk(clk),.rst(rst),.s_axis_tdata(sd),.s_axis_tkeep(sk),",
        "    .s_axis_tvalid(sv),.s_axis_tready(sr),.s_axis_tlast(sl),.s_axis_tuser(1'b0),",
        "    .m_axis_tdata(md),.m_axis_tkeep(mk),.m_axis_tvalid(mv),.m_axis_tready(1'b1),",
        "    .m_axis_tlast(ml),.m_axis_tuser(),.busy(),.error_bad_fcs(bad));",
        "  always #5 clk = ~clk;",
        "  integer bad_cnt=0, last_cnt=0;",
        "  always @(posedge clk) begin if (bad) bad_cnt <= bad_cnt + 1; if (mv && ml) last_cnt <= last_cnt + 1; end",
        "  task send_w(input [63:0] w, input l); begin",
        "    @(negedge clk); sd=w; sk=8'hff; sv=1; sl=l;",
        "    @(posedge clk); while (!sr) @(posedge clk);",
        "  end endtask",
        "  initial begin",
        "    #22 rst=0;",
    ]
    for idx, w in enumerate(gw):
        tb_lines.append(f"    send_w(64'h{w:016x}, 1'b{1 if idx==len(gw)-1 else 0});")
    tb_lines.append("    @(negedge clk); sv=0; sl=0; repeat(6) @(posedge clk);")
    tb_lines.append('    $display("AFTER_GOOD bad=%0d last=%0d", bad_cnt, last_cnt);')
    for idx, w in enumerate(bw):
        tb_lines.append(f"    send_w(64'h{w:016x}, 1'b{1 if idx==len(bw)-1 else 0});")
    tb_lines.append("    @(negedge clk); sv=0; sl=0; repeat(6) @(posedge clk);")
    tb_lines.append('    $display("AFTER_BAD bad=%0d last=%0d", bad_cnt, last_cnt);')
    tb_lines.append("    $finish; end endmodule")
    out = run_iv("\n".join(tb_lines), [os.path.join(TP_ETH, "lfsr.v"), os.path.join(TP_ETH, "axis_eth_fcs_check_64.v")])
    _check("AFTER_GOOD bad=0 last=1" in out and "AFTER_BAD bad=1 last=2" in out, f"ETH FCS KAT failed:\n{out}")
    print("[PASS] axis_eth_fcs_check_64 (MIT verilog-ethernet) IEEE 802.3 CRC32 valid & corrupted frame KAT!")

if __name__ == "__main__":
    check_aes128()
    check_sha256()
    check_rv32im()
    check_dsp()
    check_eth_fcs()
    print("ALL INDEPENDENT OPEN-SOURCE BENCHMARK KATS PASSED 100%!")
