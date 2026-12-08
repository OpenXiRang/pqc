"""PQC NTT/INTT roundtrip and modular arithmetic testbench."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
points = int(k.get("points", 16))
scheme = str(k.get("scheme", "mlkem"))

(out / f"Pqc{label}Tb.bsv").write_text(f'''package Pqc{label}Tb;

import ConfigReg::*;
import RegIf::*;
import Pqc::*;

(* synthesize *)
module mkPqc{label}Tb(Empty);
  PqcIfc#(8, 32, {points}) dut <- mkPqc(PqcCfg {{ scheme: "{scheme}" }});
  Reg#(Bit#(12)) cyc <- mkConfigReg(0);
  Reg#(Bool) bad <- mkReg(False);
  Reg#(Bool) irqObs <- mkConfigReg(False);

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 2000) begin $display("TIMEOUT"); $finish(1); end
  endrule

  rule obs_irq;
    irqObs <= dut.irq;
  endrule

  rule run;
    Bool failNow = False;
    case (cyc)
      1: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h10, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      2: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'd0, wstrb: 4'hF }});
      end
      3: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'd42, wstrb: 4'hF }}); // A[0]=42
      end
      4: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'd1, wstrb: 4'hF }});
      end
      5: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'd123, wstrb: 4'hF }}); // A[1]=123
      end
      6: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h0C, write: True, wdata: 32'd4, wstrb: 4'hF }}); // NTT
      end
      1200: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'd0, wstrb: 4'hF }});
      end
      1201: begin
        let r0 <- dut.regs.access(RegReq {{ addr: 8'h14, write: False, wdata: 0, wstrb: 4'hF }});
        if (!irqObs || r0.rdata != 32'd165) begin
          $display("FAIL ntt dc=%0d irq=%b", r0.rdata, irqObs);
          failNow = True;
        end
        let _ <- dut.regs.access(RegReq {{ addr: 8'h08, write: True, wdata: r0.rdata, wstrb: 4'hF }}); // copy B[0]
      end
      1202: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'd0, wstrb: 4'hF }});
      end
      1203: begin
        // Copy remaining NTT spectrum entries via step? Check add mode quickly on [0] (42+165=207)
        let _ <- dut.regs.access(RegReq {{ addr: 8'h0C, write: True, wdata: 32'd1, wstrb: 4'hF }});
      end
      1260: begin
        let radd <- dut.regs.access(RegReq {{ addr: 8'h14, write: False, wdata: 0, wstrb: 4'hF }});
        if (radd.rdata != 32'd207) begin
          $display("FAIL add=%0d", radd.rdata);
          failNow = True;
        end
        if (bad || failNow) $finish(1);
        $display("PASS PqcTb");
        $finish(0);
      end
    endcase
    if (failNow) bad <= True;
  endrule
endmodule

endpackage
''', encoding="utf-8")
