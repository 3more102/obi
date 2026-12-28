// SPDX-License-Identifier: SHL-0.51
// Deterministic public-interface regression for independent OBI cut directions.
module obi_cut_case #(
  parameter bit BReq=0, BRsp=0, HasReady=1
)(output bit done_o);
  timeunit 1ns;
  timeprecision 1ps;
  localparam obi_pkg::obi_cfg_t Cfg = '{
    UseRReady: HasReady, CombGnt: 1'b0, AddrWidth: 32, DataWidth: 32,
    IdWidth: 4, Integrity: 1'b0, BeFull: 1'b1,
    OptionalCfg: obi_pkg::ObiMinimalOptionalConfig
  };
  typedef struct packed {
    logic [31:0] addr, wdata;
    logic [3:0] be, aid;
    logic we;
    logic a_optional;
  } a_t;
  typedef struct packed {
    logic [31:0] rdata;
    logic [3:0] rid;
    logic err, r_optional;
  } r_t;
  typedef struct packed {a_t a; logic req, rready;} req_t;
  typedef struct packed {r_t r; logic gnt, rvalid;} rsp_t;
  logic clk, rst_n;
  req_t sreq, mreq;
  rsp_t srsp, mrsp;
  obi_cut #(.ObiCfg(Cfg),.obi_a_chan_t(a_t),.obi_r_chan_t(r_t),
    .obi_req_t(req_t),.obi_rsp_t(rsp_t),.BypassReq(BReq),.BypassRsp(BRsp)) dut
    (.clk_i(clk),.rst_ni(rst_n),.sbr_port_req_i(sreq),.sbr_port_rsp_o(srsp),
     .mgr_port_req_o(mreq),.mgr_port_rsp_i(mrsp));

  a_t req_q[$];
  r_t rsp_q[$], pending[$], expect_q[$];
  int unsigned rng=32'hba920481, serial=0;
  int checks=0, accepted=0, downstream=0, delivered=0;
  int a_full=0, r_full=0, a_hold=0, r_hold=0, discarded=0;
  function automatic int unsigned next_rand();
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return rng;
  endfunction
  function automatic a_t make_req(int unsigned n);
    a_t x;
    x.addr=32'h4000 + n*4; x.wdata=32'h65fc0249 ^ (n*32'h391f183d);
    x.be=4'b0001 << (n%4); x.aid=4'(n); x.we=1'(n); x.a_optional=0;
    return x;
  endfunction
  function automatic r_t make_rsp(a_t x);
    r_t y;
    y.rdata=x.wdata ^ x.addr ^ 32'hacebf001; y.rid=x.aid;
    y.err=(x.aid==4'd9); y.r_optional=0;
    return y;
  endfunction
  task automatic check(bit cond, string msg);
    checks++;
    if (!cond) $fatal(1,"BReq=%0d BRsp=%0d RReady=%0d: %s",BReq,BRsp,HasReady,msg);
  endtask
  task automatic edge_();
    #1; clk=1; #2; clk=0; #1;
  endtask
  task automatic cycle(bit drain, int t);
    bit a_in, a_out, r_in, r_out;
    bit exp_a_valid, exp_a_ready, exp_r_valid, exp_r_ready, consumer;
    a_t ea, tossed_a;
    r_t er, tossed_r;
    int unsigned z;
    z=next_rand();
    // Hold each producer's payload until a handshake. In drain mode no new
    // request is created, but pending responses continue to progress.
    if (!sreq.req && !drain && (t<32 || z[0] || z[5])) begin
      sreq.req=1; sreq.a=make_req(serial); serial++;
    end
    mrsp.gnt=drain || (t>15 && (t<32 || z[3] || z[4]));
    consumer=!HasReady || drain || (t>70 && (z[1] || z[2]));
    sreq.rready=consumer;
    if (!mrsp.rvalid && pending.size()>0 && (drain || t<90 || z[7] || z[8])) begin
      mrsp.rvalid=1; mrsp.r=pending[0];
    end
    #1;
    // Independent abstract queues: bypass is zero storage; registered spill
    // is two entries, with ready false at full even during concurrent pop.
    exp_a_valid=BReq ? sreq.req : req_q.size()>0;
    exp_a_ready=BReq ? mrsp.gnt : req_q.size()<2;
    exp_r_valid=BRsp ? mrsp.rvalid : rsp_q.size()>0;
    exp_r_ready=BRsp ? consumer : rsp_q.size()<2;
    check(srsp.gnt===exp_a_ready,"request ready");
    check(mreq.req===exp_a_valid,"request valid");
    check(srsp.rvalid===exp_r_valid,"response valid");
    if (HasReady) check(mreq.rready===exp_r_ready,"response ready");
    if (exp_a_valid) begin
      ea=BReq ? sreq.a : req_q[0];
      check(mreq.a===ea,"request payload/order");
    end
    if (exp_r_valid) begin
      er=BRsp ? mrsp.r : rsp_q[0];
      check(srsp.r===er,"response payload/order");
    end
    a_in=sreq.req && srsp.gnt;
    a_out=mreq.req && mrsp.gnt;
    r_in=mrsp.rvalid && (HasReady ? mreq.rready : 1'b1);
    r_out=srsp.rvalid && consumer;
    if (!BReq && req_q.size()==2) a_full++;
    if (!BRsp && rsp_q.size()==2) r_full++;
    if (mreq.req && !mrsp.gnt) a_hold++;
    if (srsp.rvalid && !consumer) r_hold++;
    // End-to-end expected response ledger, independent of the two spill
    // queues. Subordinate produces a response only after a downstream
    // request handshake, and preserves it when backpressured.
    if (a_in) begin
      expect_q.push_back(make_rsp(sreq.a)); accepted++;
    end
    if (r_out) begin
      check(expect_q.size()>0,"unsolicited response");
      er=expect_q.pop_front();
      check(srsp.r===er,"end-to-end response");
      delivered++;
    end
    if (a_out) begin
      pending.push_back(make_rsp(mreq.a)); downstream++;
    end
    if (r_in) begin
      check(pending.size()>0,"unsolicited downstream response");
      tossed_r=pending.pop_front();
    end
    if (!BReq) begin
      if (a_out) tossed_a=req_q.pop_front();
      if (a_in) req_q.push_back(sreq.a);
    end
    if (!BRsp) begin
      if (r_out) tossed_r=rsp_q.pop_front();
      if (r_in) rsp_q.push_back(mrsp.r);
    end
    edge_();
    if (a_in) sreq.req=0;
    if (r_in) mrsp.rvalid=0;
  endtask
  task automatic reset_();
    // Coordinated endpoint reset discards the old epoch's outstanding
    // requests/responses, rather than expecting protocol recovery of them.
    discarded+=expect_q.size();
    rst_n=0; sreq='0; mrsp='0;
    req_q.delete(); rsp_q.delete(); pending.delete(); expect_q.delete();
    #2;
    check(!mreq.req && !srsp.rvalid,"reset empties both directions");
    edge_(); rst_n=1; #1;
  endtask
  initial begin
    clk=0; rst_n=1; sreq='0; mrsp='0; done_o=0;
    rng ^= 32'(BReq)*32'h00109203 ^ 32'(BRsp)*32'h20050701 ^ 32'(HasReady)*32'hf194625d;
    reset_();
    for (int epoch=0;epoch<3;epoch++) begin
      for (int t=0;t<1000;t++) cycle(0,t);
      if (epoch==1) reset_();
      else begin
        for (int t=0;t<250;t++) cycle(1,t);
        check(!sreq.req && !mrsp.rvalid && req_q.size()==0 && rsp_q.size()==0 &&
              pending.size()==0 && expect_q.size()==0,"drain completes");
      end
    end
    check(accepted==delivered+discarded,"transaction accounting");
    check(accepted>300 && delivered>300 && downstream>300,"traffic coverage");
    if (!BReq) check(a_full>0,"request full coverage");
    if (!BRsp && HasReady) check(r_full>0,"response full coverage");
    check(a_hold>0,"request backpressure coverage");
    if (HasReady) check(r_hold>0,"response backpressure coverage");
    $display("PASS req=%0d rsp=%0d rready=%0d checks=%0d accepted=%0d downstream=%0d delivered=%0d discarded=%0d a_full=%0d r_full=%0d a_hold=%0d r_hold=%0d",
      BReq,BRsp,HasReady,checks,accepted,downstream,delivered,discarded,a_full,r_full,a_hold,r_hold);
    done_o=1;
  end
endmodule

module tb_obi_cut;
  timeunit 1ns;
  timeprecision 1ps;
  wire [7:0] done;
  for(genvar j=0;j<8;j++) begin : gen_config
    obi_cut_case #(.BReq(j[0]),.BRsp(j[1]),.HasReady(j[2])) tc(done[j]);
  end
  initial begin
    wait(&done);
    $display("PASS all eight cut configurations");
    $finish;
  end
endmodule
