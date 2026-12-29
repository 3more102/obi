// SPDX-License-Identifier: SHL-0.51
// AI-assisted APB phase regression; no vendor-specific peripheral required.
`include "obi/typedef.svh"
module obi_to_apb_ready_case #(parameter bit SameCycle = 0)(output bit done_o);
  timeunit 1ns;
  timeprecision 1ps;
  localparam obi_pkg::obi_cfg_t Cfg = obi_pkg::ObiDefaultConfig;
  `OBI_TYPEDEF_ALL(obi, Cfg)
  typedef struct packed {
    logic [31:0] paddr, pwdata;
    logic [3:0] pstrb;
    logic [2:0] pprot;
    logic pwrite, psel, penable;
  } apb_req_t;
  typedef struct packed {
    logic [31:0] prdata;
    logic pready, pslverr;
  } apb_rsp_t;
  logic clk_i = 0, rst_ni = 0;
  always #5 clk_i = ~clk_i;
  obi_req_t req;
  obi_rsp_t rsp;
  apb_req_t apb_req;
  apb_rsp_t apb_rsp;
  obi_to_apb #(.ObiCfg(Cfg), .obi_req_t(obi_req_t), .obi_rsp_t(obi_rsp_t),
      .apb_req_t(apb_req_t), .apb_rsp_t(apb_rsp_t),
      .EnableSameCycleRsp(SameCycle)) dut
      (.clk_i, .rst_ni, .obi_req_i(req), .obi_rsp_o(rsp),
       .apb_req_o(apb_req), .apb_rsp_i(apb_rsp));
  int checks, requests, completions, responses;
  task automatic check(input bit ok, input string msg);
    checks++;
    if (!ok) $fatal(1,"same=%0d %s at %t", SameCycle, msg, $time);
  endtask
  task automatic tick;
    @(posedge clk_i);
    if(rst_ni) begin
      if ($test$plusargs("trace"))
        $display("TRACE,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d", SameCycle,
          req.req, rsp.gnt, rsp.rvalid, apb_req.psel, apb_req.penable,
          apb_rsp.pready, apb_req.paddr);
      if(req.req && rsp.gnt) requests++;
      if(apb_req.psel && apb_req.penable && apb_rsp.pready) completions++;
      if(rsp.rvalid) responses++;
    end
    @(negedge clk_i);
  endtask
  initial begin
    done_o = 0; req='0; apb_rsp='0; tick(); tick(); rst_ni=1;
    for(int n=0;n<256;n++) begin
      automatic logic [31:0] addr=32'h1000+4*n;
      automatic logic [31:0] data=32'h31415926 ^ (32'h87654321*n);
      automatic bit wr=1'(n);
      automatic logic [3:0] strb=4'(1+n%15);
      automatic bit id=1'(n>>1);
      automatic bit setup_ready=1'(n>>2);
      automatic int waits=(n>>3)%4;
      automatic bit err=1'(n>>5);
      // Idle PREADY is permitted high; it must not manufacture a response.
      req='0; apb_rsp.pready=1'(n>>6); #1;
      check(!apb_req.psel && !apb_req.penable, "idle APB");
      check(!rsp.rvalid, "idle spurious response");
      tick();
      req.req=1; req.a.addr=addr; req.a.wdata=data; req.a.we=wr;
      req.a.be=strb; req.a.aid=id; apb_rsp.pready=setup_ready; #1;
      check(apb_req.psel && !apb_req.penable, "setup must precede access");
      check(!rsp.rvalid, "setup response");
      check(rsp.gnt==!SameCycle, "setup request acceptance");
      check(apb_req.paddr==addr && apb_req.pwdata==data, "setup data");
      check(apb_req.pwrite==wr && apb_req.pstrb==(wr?strb:4'b0), "setup controls");
      tick();
      if(!SameCycle) begin
        req='0; req.a.addr=~addr; req.a.wdata=~data; req.a.aid=~id;
      end
      for(int w=0;w<=waits;w++) begin
        apb_rsp.pready=(w==waits); apb_rsp.prdata=data ^ 32'hdeadbeef;
        apb_rsp.pslverr=err; #1;
        check(apb_req.psel && apb_req.penable, "access must follow setup");
        check(apb_req.paddr==addr && apb_req.pwdata==data, "access stability");
        check(apb_req.pwrite==wr && apb_req.pstrb==(wr?strb:4'b0), "access controls");
        check(rsp.rvalid==(w==waits), "response must match APB completion");
        check(rsp.gnt==(SameCycle && (w==waits)), "access grant phase");
        if(w==waits) begin
          check(rsp.r.rid==id && rsp.r.err==err, "response metadata");
          check(rsp.r.rdata==(data^32'hdeadbeef), "response payload");
        end
        tick();
      end
      req='0; apb_rsp.pready=1; #1;
      check(!apb_req.psel && !apb_req.penable && !rsp.rvalid, "completed idle");
      check(requests==n+1 && completions==n+1 && responses==n+1, "conservation");
    end
    $display("PASS same=%0d checks=%0d requests=%0d completions=%0d responses=%0d", SameCycle, checks, requests, completions,responses);
    done_o=1;
  end
endmodule

module tb_obi_to_apb_ready;
  timeunit 1ns; timeprecision 1ps;
  wire a,b;
  obi_to_apb_ready_case #(.SameCycle(0)) buffered(a);
  obi_to_apb_ready_case #(.SameCycle(1)) unbuffered(b);
  initial begin wait(a && b); $finish; end
  initial begin #100000; $fatal(1,"timeout"); end
endmodule
