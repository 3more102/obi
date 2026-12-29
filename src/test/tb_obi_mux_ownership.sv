// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "obi/typedef.svh"

// Directed, deterministic owner scoreboard for ordered OBI transactions.
// With ID routing enabled, the downstream ID contains the accepting input
// port; with FIFO routing enabled, the queue determines the response owner.
module obi_mux_ownership_case #(
  parameter int unsigned N = 2,
  parameter int unsigned Capacity = 1,
  parameter bit RouteId = 0,
  parameter bit RReady = 1
)(output logic done);
  localparam int unsigned Requests = 48;
  localparam int unsigned IdBits = 4;
  localparam int unsigned Extra = cf_math_pkg::idx_width(N);

  function automatic obi_pkg::obi_cfg_t cfg(input int unsigned idwidth);
    obi_pkg::obi_cfg_t c;
    c = obi_pkg::obi_default_cfg(32, 32, idwidth, obi_pkg::ObiMinimalOptionalConfig);
    c.UseRReady = RReady;
    return c;
  endfunction
  localparam obi_pkg::obi_cfg_t InCfg = cfg(IdBits);
  localparam obi_pkg::obi_cfg_t OutCfg = cfg(IdBits + Extra);
  `OBI_TYPEDEF_ALL(in_obi, InCfg)
  `OBI_TYPEDEF_ALL(out_obi, OutCfg)

  logic clk=0, rst_n=0;
  in_obi_req_t [N-1:0] in_req;
  in_obi_rsp_t [N-1:0] in_rsp;
  out_obi_req_t out_req;
  out_obi_rsp_t out_rsp;

  obi_mux #(
    .SbrPortObiCfg(InCfg), .MgrPortObiCfg(OutCfg),
    .sbr_port_obi_req_t(in_obi_req_t), .sbr_port_a_chan_t(in_obi_a_chan_t),
    .sbr_port_obi_rsp_t(in_obi_rsp_t), .sbr_port_r_chan_t(in_obi_r_chan_t),
    .mgr_port_obi_req_t(out_obi_req_t), .mgr_port_obi_rsp_t(out_obi_rsp_t),
    .NumSbrPorts(N), .NumMaxTrans(Capacity), .UseIdForRouting(RouteId)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .testmode_i(1'b0),
    .sbr_ports_req_i(in_req), .sbr_ports_rsp_o(in_rsp),
    .mgr_port_req_o(out_req), .mgr_port_rsp_i(out_rsp)
  );

  int unsigned sent[N], received[N];
  int unsigned queue_owner[N*Requests], queue_seq[N*Requests];
  int unsigned head, tail, cycle, checks, full_cycles, held_a, stalled_r;
  bit previous_stall, r_pending;
  out_obi_a_chan_t previous_a;

  function automatic in_obi_a_chan_t stimulus(input int unsigned port, seq_no);
    in_obi_a_chan_t a = '0;
    a.addr = 32'h20000000 | (port << 16) | (seq_no << 2);
    a.wdata = 32'h13579bdf ^ (port << 20) ^ (seq_no * 32'h01010101);
    a.we = 1'(seq_no ^ port);
    a.be = 4'(1 + (seq_no + port) % 15);
    a.aid = IdBits'(seq_no ^ (port * 3));
    return a;
  endfunction

  function automatic out_obi_r_chan_t reply(input int unsigned port, seq_no);
    out_obi_r_chan_t r = '0;
    r.rdata = 32'hfedcba98 ^ (port << 17) ^ (seq_no * 32'h11110101);
    r.rid = (IdBits+Extra)'((port << IdBits) | ((seq_no ^ (port*3)) & 15));
    r.err = 1'((seq_no + port) % 3 == 0);
    return r;
  endfunction

  task automatic check(input bit condition, input string description);
    checks++;
    if (!condition)
      $fatal(1, "N=%0d RouteId=%0d Capacity=%0d RReady=%0d cycle=%0d %s",
             N, RouteId, Capacity, RReady, cycle, description);
  endtask

  initial begin
    done=0; in_req='0; out_rsp='0; head=0; tail=0; checks=0;
    full_cycles=0; held_a=0; stalled_r=0; previous_stall=0; r_pending=0;
    foreach (sent[i]) begin sent[i]=0; received[i]=0; end
    #2; clk=1; #2; clk=0; rst_n=1;
    for (cycle=0; cycle<6000 && head<N*Requests; cycle++) begin
      automatic int who, granted, response_owner, response_seq;
      automatic int accepted, accepted_seq, completed;
      automatic bit any_req;
      automatic in_obi_a_chan_t expected_a;
      who=-1; granted=0; accepted=-1; accepted_seq=-1; completed=-1;
      response_owner = -1; response_seq = -1; any_req=0;
      for (int i=0;i<N;i++) begin
        // Every outstanding input holds its payload until granted.
        in_req[i].req = sent[i]<Requests && (cycle >= i*2);
        in_req[i].a = stimulus(i,sent[i]);
        in_req[i].rready = !RReady || (cycle>=48 && ((cycle + i*5)%13<7));
        any_req |= in_req[i].req;
      end
      out_rsp.gnt = cycle % 11 < 7;
      if (head<tail && (r_pending || (cycle>=24 && cycle%7 != 3))) begin
        response_owner = int'(queue_owner[head]);
        response_seq = int'(queue_seq[head]);
        out_rsp.rvalid=1;
        out_rsp.r=reply(response_owner,response_seq);
      end else begin
        out_rsp.rvalid=0; out_rsp.r='0;
      end
      #2;

      check(out_req.req == (any_req && (RouteId || tail-head<Capacity)),
            "request admission/full credit");
      if (!RouteId && tail-head==Capacity) full_cycles++;
      if (out_req.req) begin
        who=int'((out_req.a.addr>>16)&255);
        check(who>=0 && who<N && in_req[who].req, "selected request owner");
        expected_a=stimulus(who,sent[who]);
        check(out_req.a.addr==expected_a.addr && out_req.a.wdata==expected_a.wdata &&
              out_req.a.we==expected_a.we && out_req.a.be==expected_a.be &&
              out_req.a.a_optional==expected_a.a_optional, "request payload");
        check(out_req.a.aid==(IdBits+Extra)'((who<<IdBits)|int'(expected_a.aid)), "extended request ID");
      end
      if (previous_stall) begin
        check(out_req.req && out_req.a==previous_a, "request lock during stall");
        held_a++;
      end
      previous_stall=out_req.req && !out_rsp.gnt;
      previous_a=out_req.a;
      for (int i=0;i<N;i++) begin
        if (in_req[i].req && in_rsp[i].gnt) begin
          granted++; accepted=i; accepted_seq=int'(sent[i]);
        end
        check(in_rsp[i].rvalid == (out_rsp.rvalid && response_owner==i), "response valid owner");
        if (out_rsp.rvalid && response_owner==i) begin
          check(in_rsp[i].r.rdata==out_rsp.r.rdata &&
                in_rsp[i].r.rid==IdBits'(out_rsp.r.rid) &&
                in_rsp[i].r.err==out_rsp.r.err &&
                in_rsp[i].r.r_optional==out_rsp.r.r_optional, "response payload / narrowed ID");
          if (RReady) check(out_req.rready==in_req[i].rready,"response owner readiness");
        end
      end
      check(granted==int'(out_req.req && out_rsp.gnt), "exact request grant count");
      if (granted==1) begin
        check(accepted==who,"granted owner");
        queue_owner[tail]=accepted; queue_seq[tail]=sent[accepted];
        tail++; sent[accepted]++;
      end
      r_pending=out_rsp.rvalid && RReady && !out_req.rready;
      if (out_rsp.rvalid && !r_pending) begin
        completed=response_owner;
        check(response_seq==int'(received[completed]),"per-input response order");
        received[completed]++; head++;
      end
      if (r_pending) stalled_r++;
      if ($test$plusargs("trace"))
        $display("TRACE,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
                 N,Capacity,RouteId,RReady,cycle,who,accepted,accepted_seq,
                 response_owner,response_seq,completed,tail-head,int'(r_pending));
      #2; clk=1; #2; clk=0;
    end
    check(head==N*Requests && tail==head,"all requests retired");
    foreach (sent[i]) check(sent[i]==Requests && received[i]==Requests,"each input retired");
    check(held_a>0,"request stall covered");
    if (!RouteId) check(full_cycles>0,"full queue covered");
    if (RReady) check(stalled_r>0,"response stall covered");
    $display("PASS,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
             N, Capacity, RouteId, RReady, cycle, checks, head, full_cycles, held_a, stalled_r);
    done=1;
  end
endmodule

module tb_obi_mux_ownership;
  logic [7:0] done;
  obi_mux_ownership_case #(2,1,0,0) a(done[0]);
  obi_mux_ownership_case #(2,1,0,1) b(done[1]);
  obi_mux_ownership_case #(3,3,0,1) c(done[2]);
  obi_mux_ownership_case #(5,5,0,1) d(done[3]);
  obi_mux_ownership_case #(2,1,1,0) e(done[4]);
  obi_mux_ownership_case #(2,1,1,1) f(done[5]);
  obi_mux_ownership_case #(3,3,1,1) g(done[6]);
  obi_mux_ownership_case #(5,5,1,1) h(done[7]);
  initial begin wait (&done); $finish; end
endmodule
