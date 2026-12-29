// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "obi/typedef.svh"

// Check the external request/response contract, not encodings of the isolate
// state machine. The outstanding queue is populated only by interface
// handshakes, and the subordinate returns a deterministic response per request.
module obi_isolate_contract_case #(
  parameter int unsigned MaxTrans = 2,
  parameter bit UseRReady = 0,
  parameter bit TerminateTransaction = 0
) (
  input logic clk_i,
  output bit done_o
);
  function automatic obi_pkg::obi_cfg_t make_cfg();
    obi_pkg::obi_cfg_t cfg;
    cfg = obi_pkg::obi_default_cfg(32, 32, 5, obi_pkg::ObiMinimalOptionalConfig);
    cfg.UseRReady = UseRReady;
    return cfg;
  endfunction
  localparam obi_pkg::obi_cfg_t Cfg = make_cfg();
  `OBI_TYPEDEF_ALL(obi, Cfg)

  typedef enum int {NoAccept, Forwarded, Terminated} action_e;
  typedef struct packed {
    obi_r_chan_t value;
    bit local_error;
  } expected_t;

  logic rst_n, isolate, isolated;
  obi_req_t sbr_req, mgr_req;
  obi_rsp_t sbr_rsp, mgr_rsp;
  expected_t expected_q[$];
  obi_r_chan_t downstream_q[$];
  int unsigned checks, cycles, forwarded, terminated, completed;
  int unsigned token;
  bit source_waiting, response_waiting;
  obi_a_chan_t last_source;
  obi_r_chan_t last_response;

  obi_isolate #(
    .ObiCfg(Cfg), .NumMaxTrans(MaxTrans),
    .TerminateTransaction(TerminateTransaction),
    .obi_req_t(obi_req_t), .obi_rsp_t(obi_rsp_t)
  ) dut (
    .clk_i, .rst_ni(rst_n), .testmode_i(1'b0),
    .sbr_req_i(sbr_req), .sbr_rsp_o(sbr_rsp),
    .mgr_req_o(mgr_req), .mgr_rsp_i(mgr_rsp),
    .isolate_i(isolate), .isolated_o(isolated)
  );

  function automatic obi_a_chan_t request(input int unsigned id);
    obi_a_chan_t result;
    result = '0;
    result.addr = 32'h80000000 ^ (id * 4);
    result.wdata = 32'h0bad1234 ^ (id * 32'hd0e1f235);
    result.be = 4'b1111;
    result.aid = 5'(id);
    result.we = id[0];
    return result;
  endfunction

  function automatic obi_r_chan_t response(
      input obi_a_chan_t a, input bit local_error);
    obi_r_chan_t result;
    result = '0;
    result.rid = a.aid;
    result.err = local_error;
    result.rdata = local_error ? 32'h1501a7ed : (a.addr ^ 32'hab12cd34);
    return result;
  endfunction

  task automatic check(input bit condition, input string what);
    checks++;
    if (!condition) begin
      $fatal(1, "isolate max=%0d ready=%0d term=%0d cycle=%0d: %s",
             MaxTrans, UseRReady, TerminateTransaction, cycles, what);
    end
  endtask

  // Drive inputs at the falling edge. Check the independently predicted
  // interface transfer before the rising edge, then update the scoreboard
  // in bus order (old response retires before any new accepted request).
  task automatic cycle(
      input bit req, input int unsigned id, input bit grant, input bit emit,
      input bit ready, input bit iso, input action_e action,
      input bit exp_forward, input bit exp_isolated);
    expected_t item, popped;
    obi_r_chan_t retired;
    bit upstream_accept, downstream_accept, upstream_response, external_response;
    bit expected_valid, response_ready;
    @(negedge clk_i);
    cycles++;
    sbr_req = '0;
    sbr_req.req = req;
    sbr_req.a = request(id);
    sbr_req.rready = !UseRReady || ready;
    isolate = iso;
    response_ready = sbr_req.rready;
    mgr_rsp = '0;
    mgr_rsp.gnt = grant;
    mgr_rsp.rvalid = emit;
    if (emit) begin
      check(downstream_q.size() > 0, "test sent unsolicited external response");
      mgr_rsp.r = downstream_q[0];
    end
    if (source_waiting) begin
      check(req && sbr_req.a === last_source, "test changed stalled source request");
    end
    if (response_waiting) begin
      check(emit && mgr_rsp.r === last_response, "test changed stalled response");
    end
    #1;
    upstream_accept = sbr_req.req && sbr_rsp.gnt;
    downstream_accept = mgr_req.req && mgr_rsp.gnt;
    upstream_response = sbr_rsp.rvalid && response_ready;
    external_response = emit && (!UseRReady || mgr_req.rready);
    expected_valid = 0;
    if (expected_q.size() > 0) begin
      item = expected_q[0];
      expected_valid = item.local_error || emit;
    end

    check(isolated === exp_isolated, "isolation acknowledgment");
    check(mgr_req.req === exp_forward, "downstream request forwarding");
    if (exp_forward) begin
      check(mgr_req.a === sbr_req.a, "forwarded request payload");
    end
    if (exp_isolated) begin
      check(mgr_req === '0, "isolated downstream interface must be quiet");
      check(downstream_q.size() == 0, "isolation with outstanding external response");
    end
    check(upstream_accept == (action != NoAccept), "upstream request grant");
    check(downstream_accept == (action == Forwarded), "downstream request grant");
    check(sbr_rsp.rvalid === expected_valid, "response valid");
    if (expected_valid) begin
      check(sbr_rsp.r === item.value, "response ID/data/error/order");
    end
    check(upstream_response == (expected_valid && response_ready), "response transfer");
    check(external_response == (upstream_response && !item.local_error),
          "external response retirement agrees with upstream scoreboard");

    if ($test$plusargs("trace")) begin
      $display("TRACE %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0h %0d %0h %0h %0h %0h %0h",
               MaxTrans, UseRReady, TerminateTransaction, cycles,
               iso, isolated, req, sbr_rsp.gnt, response_ready,
               mgr_req.req, mgr_rsp.gnt, mgr_req.rready, mgr_rsp.rvalid,
               sbr_rsp.rvalid, sbr_rsp.r.err, mgr_rsp.r.err, sbr_req.a.aid,
               sbr_req.a.addr, sbr_rsp.r.rid, sbr_rsp.r.rdata,
               mgr_rsp.r.rid, mgr_rsp.r.rdata, sbr_req.a, mgr_req.a);
    end

    source_waiting = req && !upstream_accept;
    last_source = sbr_req.a;
    response_waiting = emit && !external_response;
    last_response = mgr_rsp.r;
    if (upstream_response) begin
      popped = expected_q.pop_front();
      completed++;
    end
    if (external_response) begin
      retired = downstream_q.pop_front();
    end
    if (action != NoAccept) begin
      item.local_error = action == Terminated;
      item.value = response(sbr_req.a, item.local_error);
      expected_q.push_back(item);
      if (action == Forwarded) begin
        forwarded++;
        downstream_q.push_back(item.value);
      end else begin
        terminated++;
      end
    end
    check(downstream_q.size() <= MaxTrans, "outstanding capacity");
    @(posedge clk_i);
  endtask

  task automatic reset_case();
    @(negedge clk_i);
    rst_n = 1'b0;
    isolate = 0;
    sbr_req = '0;
    mgr_rsp = '0;
    expected_q.delete();
    downstream_q.delete();
    source_waiting = 0;
    response_waiting = 0;
    repeat (2) @(negedge clk_i);
    rst_n = 1'b1;
  endtask

  typedef struct packed {
    bit req;
    int unsigned id;
    bit grant, emit, ready, iso;
    action_e action;
    bit forward_req, isolated;
  } step_t;
  step_t steps[$];

  // Keep the transaction driver as a single call site for all configurations,
  // rather than expanding its scoreboard at every directed stimulus step.
  task automatic add_step(
      input bit req, input int unsigned id, input bit grant, input bit emit,
      input bit ready, input bit iso, input action_e action,
      input bit exp_forward, input bit exp_isolated);
    step_t step;
    step = '{req, id, grant, emit, ready, iso, action, exp_forward, exp_isolated};
    steps.push_back(step);
  endtask

  initial begin
    done_o = 0;
    token = 1;
    rst_n = 0;
    sbr_req = '0;
    mgr_rsp = '0;
    isolate = 0;
    // Repeat directed scenarios with changing address/write/ID/data payloads.
    for (int trial = 0; trial < 32; trial++) begin
      reset_case();
      steps.delete();
      // A pending response plus a requested isolation while a second A phase
      // is stalled. The A phase must be forwarded until accepted.
      add_step(1, token, 1, 0, 1, 0, Forwarded, 1, 0);
      token++;
      add_step(1, token, 0, 0, 1, 1, NoAccept, 1, 0);
      add_step(1, token, 0, 0, 1, 1, NoAccept, 1, 0);
      add_step(1, token, 1, 0, 1, 1, Forwarded, 1, 0);
      token++;
      // New requests cannot pass while existing responses are drained.
      add_step(0, token, 1, 1, !UseRReady, 1, NoAccept, 0, 0);
      if (UseRReady) begin
        add_step(0, token, 1, 1, 0, 1, NoAccept, 0, 0);
        add_step(0, token, 1, 1, 1, 1, NoAccept, 0, 0);
      end
      add_step(0, token, 1, 1, !UseRReady, 1, NoAccept, 0, 0);
      if (UseRReady) begin
        add_step(0, token, 1, 1, 0, 1, NoAccept, 0, 0);
        add_step(0, token, 1, 1, 1, 1, NoAccept, 0, 0);
      end

      if (TerminateTransaction) begin
        // Isolated requests now get a local error with matching ID. Exercise
        // response backpressure, release isolation while an error is pending,
        // and ensure the first normal response does not replace that error.
        add_step(1, token, 1, 0, 1, 1, Terminated, 0, 1);
        token++;
        if (UseRReady) begin
          add_step(1, token, 1, 0, 0, 1, NoAccept, 0, 1);
          add_step(1, token, 1, 0, 1, 1, NoAccept, 0, 1);
        end else begin
          add_step(1, token, 1, 0, 1, 1, NoAccept, 0, 1);
        end
        add_step(1, token, 1, 0, 1, 0, Terminated, 0, 1);
        token++;
        if (UseRReady) begin
          add_step(1, token, 1, 0, 0, 0, NoAccept, 0, 0);
        end
        add_step(1, token, 1, 0, 1, 0, Forwarded, 1, 0);
      end else begin
        // In stall mode an isolated request remains ungranted and must
        // survive de-isolation unchanged.
        add_step(1, token, 1, 0, 1, 1, NoAccept, 0, 1);
        add_step(1, token, 1, 0, 1, 0, NoAccept, 0, 1);
        add_step(1, token, 1, 0, 1, 0, Forwarded, 1, 0);
      end
      token++;
      add_step(0, token, 1, 1, 1, 0, NoAccept, 0, 0);

      // Cancel isolation during drain, before the outstanding external
      // response arrives. It must still be forwarded normally.
      add_step(1, token, 1, 0, 1, 1, Forwarded, 1, 0);
      token++;
      add_step(1, token, 1, 0, 1, 0, NoAccept, 0, 0);
      add_step(1, token, 1, 1, 1, 0, Forwarded, 1, 0);
      token++;
      add_step(0, token, 1, 1, 1, 0, NoAccept, 0, 0);

      // Fill to the advertised bound, offer one more request, then
      // retire and reuse the capacity without losing the waiting request.
      repeat (MaxTrans) begin
        add_step(1, token, 1, 0, 1, 0, Forwarded, 1, 0);
        token++;
      end
      add_step(1, token, 1, 0, 1, 0, NoAccept, 0, 0);
      add_step(1, token, 1, 1, 1, 0, NoAccept, 0, 0);
      add_step(1, token, 1, 1, 1, 0, Forwarded, 1, 0);
      token++;
      repeat (MaxTrans - 1) begin
        add_step(0, token, 1, 1, 1, 0, NoAccept, 0, 0);
      end
      // Idle isolation exercises the empty counter path.
      add_step(0, token, 1, 0, 1, 1, NoAccept, 0, 0);
      add_step(0, token, 1, 0, 1, 1, NoAccept, 0, 0);
      add_step(0, token, 1, 0, 1, 0, NoAccept, 0, 1);
      add_step(0, token, 1, 0, 1, 0, NoAccept, 0, 0);
      foreach (steps[i]) begin
        cycle(steps[i].req, steps[i].id, steps[i].grant, steps[i].emit,
              steps[i].ready, steps[i].iso, steps[i].action,
              steps[i].forward_req, steps[i].isolated);
      end
      check(expected_q.size() == 0 && downstream_q.size() == 0,
            "all test transactions completed");
    end
    check(completed == forwarded + terminated, "transaction accounting");
    $display("isolate max=%0d ready=%0d term=%0d cycles=%0d checks=%0d fwd=%0d err=%0d rsp=%0d",
             MaxTrans, UseRReady, TerminateTransaction, cycles, checks,
             forwarded, terminated, completed);
    done_o = 1;
  end
endmodule

module tb_obi_isolate;
  logic clk = 0;
  always #5 clk = ~clk;
  wire [11:0] done;
  for (genvar c = 0; c < 3; c++) begin : gen_capacity
    for (genvar r = 0; r < 2; r++) begin : gen_ready
      for (genvar t = 0; t < 2; t++) begin : gen_terminate
        obi_isolate_contract_case #(
          .MaxTrans(c == 0 ? 2 : (c == 1 ? 3 : 5)),
          .UseRReady(r != 0),
          .TerminateTransaction(t != 0)
        ) i_case (
          .clk_i(clk), .done_o(done[c*4+r*2+t])
        );
      end
    end
  end
  initial begin
    wait (&done);
    $display("tb_obi_isolate PASS: all 12 configurations");
    $finish;
  end
  initial begin
    #1000000;
    $fatal(1, "tb_obi_isolate timeout");
  end
endmodule
