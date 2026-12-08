package Nvme;

import Vector::*;
import ConfigReg::*;
import RegIf::*;
import NvmeRegs::*;

typedef struct {
  Bool dma;
  Bool irqSet;
} NvmeCfg;

interface NvmeIfc#(numeric type aw, numeric type dw, numeric type words);
  interface RegIf#(aw, dw)      regs;
  interface RegManager#(32, 32) dma;
  (* always_ready *) method Bool irq;
endinterface

typedef enum {
  NvIdle, NvRdCdw0, NvRdPrp1, NvRdLba, NvRdMem, NvWrCqe0, NvWrCqe1, NvWrCqe2, NvWrCqe3
} NvDmaSt deriving (Bits, Eq);

module mkNvme#(NvmeCfg cfg)(NvmeIfc#(aw, dw, words))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw),
              Add#(_w0, 1, dw), Add#(_w1, 2, dw), Add#(_w2, 32, dw),
              Add#(_idx, TLog#(words), 32));

  NvmeRegsIfc#(aw, dw) r <- mkNvmeRegs(NvmeRegsCfg { dma: cfg.dma, irqSet: cfg.irqSet });

  Integer nWords = valueOf(words);
  Vector#(words, Reg#(Bit#(32))) mem <- replicateM(mkConfigReg(0));

  Reg#(Bool)     cstsRdy  <- mkConfigReg(False);
  Reg#(Bit#(2))  cstsShst <- mkConfigReg(0);
  Reg#(Bit#(32)) intMask[2] <- mkCReg(2, 0);
  Reg#(Bit#(32)) irqRaw[2]  <- mkCReg(2, 0);
  Reg#(Bit#(32)) ioSqR    <- mkConfigReg(0);
  Reg#(Bit#(32)) ioCqR    <- mkConfigReg(0);
  Reg#(Bit#(32)) pioRdatR <- mkConfigReg(0);
  Reg#(Bit#(32)) pioCqeR  <- mkConfigReg(0);

  Reg#(Bool)     pioPend[2] <- mkCReg(2, False);
  Reg#(Bit#(32)) pioCmd[2]  <- mkCReg(2, 0);

  Reg#(Bit#(12)) sqHead   <- mkConfigReg(0);
  Reg#(Bit#(12)) sqTail[2] <- mkCReg(2, 0);
  Reg#(Bit#(12)) cqTail   <- mkConfigReg(0);
  Reg#(Bit#(12)) cqHead[2] <- mkCReg(2, 0);
  Reg#(Bit#(1))  cqPhase  <- mkConfigReg(1);
  Reg#(Bit#(32)) dmaCnt   <- mkConfigReg(0);

  // RegManager DMA engine
  Wire#(Bool)            dmaRdy  <- mkDWire(False);
  Wire#(Bool)            dmaRspV <- mkDWire(False);
  Wire#(RegRsp#(32))     dmaRspX <- mkDWire(unpack(0));
  Reg#(NvDmaSt)          dmaSt   <- mkConfigReg(NvIdle);
  Reg#(Bool)             dmaBusy <- mkConfigReg(False);
  Reg#(Bool)             dmaSent <- mkConfigReg(False);
  Reg#(RegReq#(32, 32))  dmaReq  <- mkConfigReg(unpack(0));
  Reg#(Bit#(8))          dOp     <- mkConfigReg(0);
  Reg#(Bit#(16))         dCid    <- mkConfigReg(0);
  Reg#(Bit#(32))         dPrp1   <- mkConfigReg(0);
  Reg#(Bit#(32))         dLba    <- mkConfigReg(0);
  Reg#(Bit#(32))         dDw0    <- mkConfigReg(0);
  Reg#(Bit#(8))          dSc     <- mkConfigReg(0);

  Bit#(32) activeIrq = irqRaw[0] & r.irq_en & ~intMask[0];

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(16) nw = fromInteger(nWords);
    r.arch_id_in(32'h0600_004B);
    r.cap_in({ 14'b0, pack(cfg.irqSet), pack(cfg.dma), nw });
    r.version_in(32'h0001_0000);
    r.cap_lo_in(32'h0A01_000F);
    r.cap_hi_in(32'h0000_0020);
    r.vs_in(32'h0001_0400);
    r.int_mask_in(intMask[0]);
    r.csts_in({ 28'b0, cstsShst, 1'b0, pack(cstsRdy) });
    r.iosq_lo_in(ioSqR);
    r.iocq_lo_in(ioCqR);
    r.pio_rdata_in(pioRdatR);
    r.pio_cqe_in(pioCqeR);
    r.dma_cnt_in(cfg.dma ? dmaCnt : 0);
    r.irq_raw_in(irqRaw[0]);
    r.irq_sts_in(activeIrq);
  endrule

  rule step_core;
    Bool doIrq = False;
    if (r.cc_en == 1'b0) begin
      cstsRdy  <= False;
      cstsShst <= 2'b00;
      if (dmaSt != NvIdle && !dmaBusy) dmaSt <= NvIdle;
    end else begin
      cstsRdy <= True;
      if (r.cc_shn != 2'b00) cstsShst <= 2'b10;

      if (pioPend[0]) begin
        pioPend[0] <= False;
        Bit#(8)  op  = pioCmd[0][7:0];
        Bit#(16) cid = { 8'b0, pioCmd[0][23:16] };
        Bool isAdm   = (pioCmd[0][31] == 1'b1);
        Bit#(8) sc   = 8'h00;
        if (isAdm) begin
          case (op)
            8'h06: pioRdatR <= 32'h4E56_4D45;
            8'h01: ioSqR    <= r.pio_lba;
            8'h05: ioCqR    <= r.pio_lba;
            default: sc = 8'h01;
          endcase
        end else begin
          Bit#(TLog#(words)) idx = truncate(r.pio_lba);
          Bool ok = (r.pio_lba < fromInteger(nWords));
          case (op)
            8'h00: noAction;
            8'h01: if (ok) mem[idx] <= r.pio_wdata; else sc = 8'h80;
            8'h02: if (ok) pioRdatR <= mem[idx];    else sc = 8'h80;
            default: sc = 8'h01;
          endcase
        end
        pioCqeR <= { 1'b1, 7'b0, sc, cid };
        doIrq = True;
      end else if (cfg.dma) begin
        Bit#(32) sqBase = r.asq_lo + (zeroExtend(sqHead) << 6);
        Bit#(32) cqBase = r.acq_lo + (zeroExtend(cqTail) << 4);
        Bit#(12) asqs   = r.aqa[11:0];
        Bit#(12) acqs   = r.aqa[27:16];
        if (!dmaBusy) begin
          case (dmaSt)
            NvIdle: if (sqHead != sqTail[0]) begin
              dmaReq  <= RegReq { addr: sqBase, write: False, wdata: 0, wstrb: 4'hF };
              dmaBusy <= True;
              dmaSent <= False;
              dmaSt   <= NvRdCdw0;
            end
            NvRdPrp1: begin
              dmaReq  <= RegReq { addr: sqBase + 24, write: False, wdata: 0, wstrb: 4'hF };
              dmaBusy <= True;
              dmaSent <= False;
            end
            NvRdLba: begin
              dmaReq  <= RegReq { addr: sqBase + 40, write: False, wdata: 0, wstrb: 4'hF };
              dmaBusy <= True;
              dmaSent <= False;
            end
            NvRdMem: begin
              if (dOp == 8'h01) begin
                dmaReq  <= RegReq { addr: dPrp1, write: False, wdata: 0, wstrb: 4'hF };
                dmaBusy <= True;
                dmaSent <= False;
              end else if (dOp == 8'h02 || dOp == 8'h06) begin
                Bit#(TLog#(words)) idx = truncate(dLba);
                Bool ok = (dOp == 8'h06) || (dLba < fromInteger(nWords));
                Bit#(32) wv = (dOp == 8'h06) ? 32'h4E56_4D45 : (ok ? mem[idx] : 0);
                dmaReq  <= RegReq { addr: dPrp1, write: True, wdata: wv, wstrb: 4'hF };
                dmaBusy <= True;
                dmaSent <= False;
                dSc     <= ok ? 8'h00 : 8'h80;
                dDw0    <= wv;
              end else begin
                dSc   <= 8'h01;
                dDw0  <= 0;
                dmaSt <= NvWrCqe0;
              end
            end
            NvWrCqe0: begin
              dmaReq  <= RegReq { addr: cqBase, write: True, wdata: dDw0, wstrb: 4'hF };
              dmaBusy <= True;
              dmaSent <= False;
            end
            NvWrCqe1: begin
              dmaReq  <= RegReq { addr: cqBase + 4, write: True, wdata: 0, wstrb: 4'hF };
              dmaBusy <= True;
              dmaSent <= False;
            end
            NvWrCqe2: begin
              dmaReq  <= RegReq { addr: cqBase + 8, write: True, wdata: { 16'b0, 4'b0, sqHead }, wstrb: 4'hF };
              dmaBusy <= True;
              dmaSent <= False;
            end
            NvWrCqe3: begin
              Bit#(16) sts = { 7'b0, dSc[7:0], cqPhase };
              dmaReq  <= RegReq { addr: cqBase + 12, write: True, wdata: { sts, dCid }, wstrb: 4'hF };
              dmaBusy <= True;
              dmaSent <= False;
            end
            default: noAction;
          endcase
        end else if (dmaRspV) begin
          dmaBusy <= False;
          dmaSent <= False;
          case (dmaSt)
            NvRdCdw0: begin
              dOp   <= dmaRspX.rdata[7:0];
              dCid  <= dmaRspX.rdata[31:16];
              dmaSt <= NvRdPrp1;
            end
            NvRdPrp1: begin
              dPrp1 <= dmaRspX.rdata;
              dmaSt <= NvRdLba;
            end
            NvRdLba: begin
              dLba  <= dmaRspX.rdata;
              dmaSt <= NvRdMem;
            end
            NvRdMem: begin
              if (dOp == 8'h01) begin
                Bit#(TLog#(words)) idx = truncate(dLba);
                if (dLba < fromInteger(nWords)) begin
                  mem[idx] <= dmaRspX.rdata;
                  dSc      <= 8'h00;
                end else begin
                  dSc      <= 8'h80;
                end
                dDw0 <= dmaRspX.rdata;
              end
              dmaSt <= NvWrCqe0;
            end
            NvWrCqe0: dmaSt <= NvWrCqe1;
            NvWrCqe1: dmaSt <= NvWrCqe2;
            NvWrCqe2: dmaSt <= NvWrCqe3;
            NvWrCqe3: begin
              Bit#(12) nxSq = (sqHead >= asqs) ? 0 : (sqHead + 1);
              Bit#(12) nxCq = (cqTail >= acqs) ? 0 : (cqTail + 1);
              if (cqTail >= acqs) cqPhase <= ~cqPhase;
              sqHead  <= nxSq;
              cqTail  <= nxCq;
              dmaCnt  <= dmaCnt + 1;
              pioCqeR <= { 1'b1, 7'b0, dSc, dCid };
              doIrq   = True;
              dmaSt   <= NvIdle;
            end
            default: dmaSt <= NvIdle;
          endcase
        end
      end
    end

    if (doIrq) irqRaw[0] <= irqRaw[0] | 32'h1;
  endrule

  rule dma_ack (cfg.dma && dmaBusy && !dmaSent && dmaRdy && !dmaRspV);
    dmaSent <= True;
  endrule

  rule catch_sw;
    Bit#(32) nxMask = intMask[1];
    if (r.intms_wr) nxMask = nxMask | r.intms_wr_val;
    if (r.intmc_wr) nxMask = nxMask & ~r.intmc_wr_val;
    intMask[1] <= nxMask;

    Bit#(32) nxIrq = irqRaw[1];
    if (r.irq_clr_wr) nxIrq = nxIrq & ~r.irq_clr_wr_val;
    if (cfg.irqSet && r.irq_set_wr) nxIrq = nxIrq | r.irq_set_wr_val;
    irqRaw[1] <= nxIrq;

    if (r.pio_cmd_wr) begin
      pioPend[1] <= True;
      pioCmd[1]  <= r.pio_cmd_wr_val;
    end
    if (cfg.dma && r.sq0tdbl_wr) sqTail[1] <= truncate(r.sq0tdbl_wr_val);
    if (cfg.dma && r.cq0hdbl_wr) cqHead[1] <= truncate(r.cq0hdbl_wr_val);
  endrule

  interface regs = r.regs;
  interface RegManager dma;
    method Bool valid = cfg.dma && dmaBusy && !dmaSent;
    method RegReq#(32, 32) req = dmaReq;
    method Action ready(Bool v); dmaRdy._write(v); endmethod
    method Action resp(Bool v, RegRsp#(32) x);
      dmaRspV._write(v);
      dmaRspX._write(x);
    endmethod
  endinterface
  method Bool irq = (activeIrq != 0);
endmodule

endpackage
