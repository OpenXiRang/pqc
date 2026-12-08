package Pqc;

import Vector::*;
import ConfigReg::*;
import RegIf::*;
import PqcRegs::*;

typedef struct {
  String scheme;
} PqcCfg;

interface PqcIfc#(numeric type aw, numeric type dw, numeric type points);
  interface RegIf#(aw, dw) regs;
  (* always_ready *) method Bool irq;
endinterface

function Bit#(32) modMul(Bit#(32) a, Bit#(32) b, Bit#(32) q);
  Bit#(64) p = zeroExtend(a) * zeroExtend(b);
  return truncate(p % zeroExtend(q));
endfunction

function Bit#(32) modPowInt(Bit#(32) base, Integer exp, Bit#(32) q);
  Bit#(32) res = 1;
  Bit#(32) cur = base % q;
  Integer e = exp;
  for (Integer i = 0; i < 24; i = i + 1) begin
    if ((e % 2) == 1) res = modMul(res, cur, q);
    cur = modMul(cur, cur, q);
    e = e / 2;
  end
  return res;
endfunction

module mkPqc#(PqcCfg cfg)(PqcIfc#(aw, dw, points))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw), Add#(_w0, 32, dw));

  PqcRegsIfc#(aw, dw) r <- mkPqcRegs;

  Integer nPts = valueOf(points);
  Bool isDsa = (cfg.scheme == "mldsa");
  Bit#(32) modQ = isDsa ? 32'd8380417 : 32'd3329;
  // Primitive roots for Z_q: 17 for q=3329 (order 256), 1753^? actually 1753^(8192/512)=1753^16 for ML-DSA; 1753 has order 1024
  Bit#(32) rootW = isDsa ? modPowInt(32'd1753, 1024 / nPts, modQ)
                         : modPowInt(32'd17,   256 / nPts,  modQ);
  Bit#(32) invRoot = isDsa ? modPowInt(rootW, 8380415, modQ) : modPowInt(rootW, 3327, modQ);
  Bit#(32) invN    = isDsa ? modPowInt(fromInteger(nPts), 8380415, modQ) : modPowInt(fromInteger(nPts), 3327, modQ);

  Vector#(points, Reg#(Bit#(32))) bankA   <- replicateM(mkConfigReg(0));
  Vector#(points, Reg#(Bit#(32))) bankB   <- replicateM(mkConfigReg(0));
  Vector#(points, Reg#(Bit#(32))) bankOut <- replicateM(mkConfigReg(0));

  Reg#(Bool)     busyR   <- mkConfigReg(False);
  Reg#(Bool)     doneR   <- mkConfigReg(False);
  Reg#(Bit#(8))  opR     <- mkConfigReg(0);
  Reg#(Bit#(8))  idxR    <- mkConfigReg(0);
  Reg#(Bit#(8))  kIdxR   <- mkConfigReg(0);
  Reg#(Bit#(32)) accR    <- mkConfigReg(0);
  Reg#(Bit#(32)) twR     <- mkConfigReg(1);

  Reg#(Bool)     cmdP[2] <- mkCReg(2, False);
  Reg#(Bit#(8))  cmdV[2] <- mkCReg(2, 0);

  Bit#(32) outRd = 0;
  for (Integer i = 0; i < nPts; i = i + 1) begin
    if (r.poly_idx == fromInteger(i)) outRd = bankOut[i];
  end

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(16) n16 = fromInteger(nPts);
    r.arch_id_in(32'h0600_0063);
    r.cap_in({ 15'b0, pack(isDsa), n16 });
    r.version_in(32'h0001_0000);
    r.bank_out_rd_in(outRd);
    r.sts_in({ 30'b0, pack(doneR), pack(busyR) });
  endrule

  rule step_pqc;
    if (!busyR) begin
      if (cmdP[0]) begin
        cmdP[0] <= False;
        opR     <= cmdV[0];
        busyR   <= True;
        doneR   <= False;
        idxR    <= 0;
        kIdxR   <= 0;
        accR    <= 0;
        twR     <= 1;
      end
    end else begin
      Bit#(8) curJ = idxR;
      Bit#(8) curK = kIdxR;
      if (opR <= 3) begin
        Bit#(32) av = bankA[0];
        Bit#(32) bv = bankB[0];
        for (Integer i = 0; i < nPts; i = i + 1) begin
          if (curJ == fromInteger(i)) begin
            av = bankA[i] % modQ;
            bv = bankB[i] % modQ;
          end
        end
        Bit#(32) y = 0;
        if (opR == 1) y = (av + bv >= modQ) ? (av + bv - modQ) : (av + bv);
        else if (opR == 2) y = (av >= bv) ? (av - bv) : (av + modQ - bv);
        else y = modMul(av, bv, modQ);
        for (Integer i = 0; i < nPts; i = i + 1) begin
          if (curJ == fromInteger(i)) bankOut[i] <= y;
        end
        if (curJ + 1 >= fromInteger(nPts)) begin
          busyR <= False;
          doneR <= True;
        end else begin
          idxR <= curJ + 1;
        end
      end else begin
        // DFT/NTT matrix-vector step: out[k] = sum_j src[j] * w^(k*j) (or invW / invN for opR==5)
        Bit#(32) aj = 0;
        for (Integer i = 0; i < nPts; i = i + 1) begin
          if (curJ == fromInteger(i)) aj = (opR == 4 ? bankA[i] : bankB[i]) % modQ;
        end
        Bit#(32) term = modMul(aj, twR, modQ);
        Bit#(32) nxAcc = (accR + term >= modQ) ? (accR + term - modQ) : (accR + term);
        Bit#(32) wkBase = (opR == 4) ? rootW : invRoot;

        // Use iterative power in outer loop by storing stepW or updating twR: handled below
        if (curJ + 1 >= fromInteger(nPts)) begin
          Bit#(32) finVal = (opR == 5) ? modMul(nxAcc, invN, modQ) : nxAcc;
          for (Integer i = 0; i < nPts; i = i + 1) begin
            if (curK == fromInteger(i)) bankOut[i] <= finVal;
          end
          accR <= 0;
          twR  <= 1;
          idxR <= 0;
          if (curK + 1 >= fromInteger(nPts)) begin
            busyR <= False;
            doneR <= True;
          end else begin
            kIdxR <= curK + 1;
          end
        end else begin
          accR <= nxAcc;
          // Multiply twR by w^k: compute w^k via small k-index lookup
          Bit#(32) wPow = 1;
          Bit#(32) curP = 1;
          for (Integer i = 0; i < nPts; i = i + 1) begin
            if (curK == fromInteger(i)) wPow = curP;
            curP = modMul(curP, wkBase, modQ);
          end
          twR  <= modMul(twR, wPow, modQ);
          idxR <= curJ + 1;
        end
      end
    end
  endrule

  interface RegIf regs;
    method ActionValue#(RegRsp#(dw)) access(RegReq#(aw, dw) req);
      Bit#(8) a = truncate(req.addr);
      if (req.write) begin
        Bit#(32) v = truncate(req.wdata);
        if (a == 8'h04) begin
          for (Integer i = 0; i < nPts; i = i + 1)
            if (r.poly_idx == fromInteger(i)) bankA[i] <= v;
        end else if (a == 8'h08) begin
          for (Integer i = 0; i < nPts; i = i + 1)
            if (r.poly_idx == fromInteger(i)) bankB[i] <= v;
        end else if (a == 8'h0C && v != 0) begin
          cmdP[1] <= True;
          cmdV[1] <= v[7:0];
        end
      end
      let rsp <- r.regs.access(req);
      return rsp;
    endmethod
  endinterface

  method Bool irq = doneR && (r.ctrl[0] == 1'b1);
endmodule

endpackage
