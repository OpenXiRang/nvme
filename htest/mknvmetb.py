"""nvme behavior testbench: verifies CC/CSTS, INTMS/INTMC, PIO Admin/NVM, and RegManager SQ/CQ DMA."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
words = int(k.get("words", 64))
dma_en = bool(k.get("dma", False))
irq_set = bool(k.get("irqSet", True))

txt = f'''package Nvme{label}Tb;

import ConfigReg::*;
import RegFile::*;
import RegIf::*;
import Nvme::*;

function Bit#(32) applyStrb(Bit#(32) oldD, Bit#(32) newD, Bit#(4) strb);
  Bit#(32) res = oldD;
  if (strb[0] == 1) res[7:0]   = newD[7:0];
  if (strb[1] == 1) res[15:8]  = newD[15:8];
  if (strb[2] == 1) res[23:16] = newD[23:16];
  if (strb[3] == 1) res[31:24] = newD[31:24];
  return res;
endfunction

(* synthesize *)
module mkNvme{label}Tb(Empty);
  NvmeIfc#(8, 32, {words}) dut <- mkNvme(NvmeCfg {{
    dma: {str(dma_en).title()},
    irqSet: {str(irq_set).title()}
  }});
  RegFile#(Bit#(8), Bit#(32)) ram <- mkRegFileFull();
  Reg#(Bit#(16)) cyc <- mkConfigReg(0);
  Reg#(Bool) bad <- mkReg(False);

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 2000) begin $display("TIMEOUT"); $finish(1); end
  endrule

  rule dma_ram;
    let req = dut.dma.req;
    Bit#(8) idx = truncate(req.addr >> 2);
    Bit#(32) old = ram.sub(idx);
    Bool doInit = (cyc >= 1 && cyc <= 8);
    Bit#(8) ia = idx;
    Bit#(32) iv = applyStrb(old, req.wdata, req.wstrb);
    case (cyc)
      1: begin ia = 8'h00; iv = 32'h0005_0001; end
      2: begin ia = 8'h06; iv = 32'h0000_0100; end
      3: begin ia = 8'h0A; iv = 32'd3; end
      4: begin ia = 8'h40; iv = 32'hDEAD_BEEF; end
      5: begin ia = 8'h10; iv = 32'h0006_0002; end
      6: begin ia = 8'h16; iv = 32'h0000_0140; end
      7: begin ia = 8'h1A; iv = 32'd3; end
      8: begin ia = 8'h50; iv = 32'h0; end
    endcase
    if (doInit || (dut.dma.valid && req.write)) ram.upd(ia, iv);
    dut.dma.ready(!doInit && dut.dma.valid);
    dut.dma.resp(!doInit && dut.dma.valid, RegRsp {{ rdata: old, err: False }});
  endrule

  rule step (cyc >= 12 && cyc[1:0] == 0);
    Bool failNow = False;
    case (cyc >> 2)
      3: begin
        let x <- dut.regs.access(RegReq {{ addr: 8'hF4, write: False, wdata: 0, wstrb: 4'hF }});
        if (x.rdata != 32'h0600_004B) begin $display("FAIL arch_id=%08h", x.rdata); failNow = True; end
      end
      4: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h14, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      5: begin
        let x <- dut.regs.access(RegReq {{ addr: 8'h1C, write: False, wdata: 0, wstrb: 4'hF }});
        if (x.rdata[0] != 1'b1) begin $display("FAIL CSTS.RDY=%08h", x.rdata); failNow = True; end
      end
      6: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h74, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      7: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h50, write: True, wdata: 32'h8001_0006, wstrb: 4'hF }});
      end
      9: begin
        let x <- dut.regs.access(RegReq {{ addr: 8'h5C, write: False, wdata: 0, wstrb: 4'hF }});
        if (x.rdata != 32'h4E56_4D45) begin $display("FAIL IDENTIFY=%08h", x.rdata); failNow = True; end
        if (!dut.irq) begin $display("FAIL irq after PIO"); failNow = True; end
      end
      10: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h0C, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      11: begin
        if (dut.irq) begin $display("FAIL INTMS failed to mask irq"); failNow = True; end
        let _ <- dut.regs.access(RegReq {{ addr: 8'h10, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      12: begin
        if (!dut.irq) begin $display("FAIL INTMC failed to unmask irq"); failNow = True; end
        let _ <- dut.regs.access(RegReq {{ addr: 8'h7C, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      13: begin
        if (dut.irq) begin $display("FAIL irq_clr"); failNow = True; end
        let _ <- dut.regs.access(RegReq {{ addr: 8'h54, write: True, wdata: 32'd7, wstrb: 4'hF }});
      end
      14: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h58, write: True, wdata: 32'hCAFE_BABE, wstrb: 4'hF }});
      end
      15: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h50, write: True, wdata: 32'h0002_0001, wstrb: 4'hF }});
      end
      17: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h50, write: True, wdata: 32'h0003_0002, wstrb: 4'hF }});
      end
      19: begin
        let x <- dut.regs.access(RegReq {{ addr: 8'h5C, write: False, wdata: 0, wstrb: 4'hF }});
        if (x.rdata != 32'hCAFE_BABE) begin $display("FAIL PIO R/W=%08h", x.rdata); failNow = True; end
      end
      20: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h54, write: True, wdata: {words} + 5, wstrb: 4'hF }});
      end
      21: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h50, write: True, wdata: 32'h0004_0002, wstrb: 4'hF }});
      end
      23: begin
        let x <- dut.regs.access(RegReq {{ addr: 8'h60, write: False, wdata: 0, wstrb: 4'hF }});
        if (x.rdata[23:16] == 8'h00) begin $display("FAIL expected OOB sc=%08h", x.rdata); failNow = True; end
      end
      24: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h7C, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      25: begin
        if ({str(dma_en).title()}) begin
          let _ <- dut.regs.access(RegReq {{ addr: 8'h24, write: True, wdata: 32'h000F_000F, wstrb: 4'hF }});
        end
      end
      26: begin
        if ({str(dma_en).title()}) begin
          let _ <- dut.regs.access(RegReq {{ addr: 8'h28, write: True, wdata: 32'h0000_0000, wstrb: 4'hF }});
        end
      end
      27: begin
        if ({str(dma_en).title()}) begin
          let _ <- dut.regs.access(RegReq {{ addr: 8'h30, write: True, wdata: 32'h0000_0200, wstrb: 4'hF }});
        end
      end
      28: begin
        if ({str(dma_en).title()}) begin
          let _ <- dut.regs.access(RegReq {{ addr: 8'h40, write: True, wdata: 32'd2, wstrb: 4'hF }});
        end
      end
      48: begin
        if ({str(dma_en).title()}) begin
          let cnt <- dut.regs.access(RegReq {{ addr: 8'h64, write: False, wdata: 0, wstrb: 4'hF }});
          Bit#(32) cqe0 = ram.sub(8'h83);
          Bit#(32) cqe1 = ram.sub(8'h87);
          Bit#(32) d50  = ram.sub(8'h50);
          if (cnt.rdata != 2) begin $display("FAIL dma_cnt=%0d", cnt.rdata); failNow = True; end
          if (d50 != 32'hDEAD_BEEF) begin $display("FAIL dma roundtrip=%08h", d50); failNow = True; end
          if (cqe0[15:0] != 16'h0005 || cqe1[15:0] != 16'h0006) begin
            $display("FAIL CQE=%08h %08h", cqe0, cqe1);
            failNow = True;
          end
        end
      end
      49: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h14, write: True, wdata: 32'h0000_4001, wstrb: 4'hF }});
      end
      51: begin
        let x <- dut.regs.access(RegReq {{ addr: 8'h1C, write: False, wdata: 0, wstrb: 4'hF }});
        Bool finFail = failNow || (x.rdata[3:2] != 2'b10);
        if (x.rdata[3:2] != 2'b10) $display("FAIL SHST=%08h", x.rdata);
        if (bad || finFail) $finish(1);
        $display("PASS nvme");
        $finish(0);
      end
    endcase
    if (failNow) bad <= True;
  endrule
endmodule
endpackage
'''
(out / f"Nvme{label}Tb.bsv").write_text(txt, encoding="utf-8")
