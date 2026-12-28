// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "obi/typedef.svh"

// Direct verification of the error subordinate's bounded response queue.
module obi_err_sbr_tb_case #(
  parameter bit UseReady = 1'b1,
  parameter int unsigned Depth = 3,
  parameter logic [31:0] ErrorData = 32'h1234abcd
) (
  output bit done
);
  timeunit 1ns;
  timeprecision 1ps;
  import obi_pkg::*;
  localparam int unsigned Capacity = UseReady ? Depth : 1;
  localparam obi_cfg_t Cfg = '{
    UseRReady: UseReady, CombGnt: 1'b0, AddrWidth: 32, DataWidth: 32,
    IdWidth: 4, Integrity: 1'b0, BeFull: 1'b1,
    OptionalCfg: ObiMinimalOptionalConfig
  };
  // Full typedefs provide all optional ports; the configuration controls
  // whether the response-ready field participates in the handshake.
  `OBI_TYPEDEF_ALL(bus, Cfg)
  logic clk, rst_n;
  bus_req_t req;
  bus_rsp_t rsp;

  obi_err_sbr #(
    .ObiCfg(Cfg),
    .obi_req_t(bus_req_t),
    .obi_rsp_t(bus_rsp_t),
    .NumMaxTrans(Depth),
    .RspData(ErrorData)
  ) dut (
    .clk_i(clk),
    .rst_ni(rst_n),
    .testmode_i(1'b0),
    .obi_req_i(req),
    .obi_rsp_o(rsp)
  );

  typedef logic [3:0] id_t;
  id_t expected[$];
  int unsigned issued, received, cycles, checks;
  int unsigned full_cycles, held_cycles, simultaneous_cycles;
  bit request_pending;

  task automatic tick(input bit want_request, input bit ready);
    bit push, pop;
    if (!request_pending) begin
      req.req = want_request;
      if (want_request) begin
        req.a.aid = id_t'(issued * 7 + 3);
        req.a.addr = 32'(issued * 4);
        req.a.we = issued[0];
        req.a.be = 4'hf;
        req.a.wdata = 32'h9876abcd ^ issued;
      end
    end
    req.rready = ready;
    #1ns;

    if (rsp.gnt !== (expected.size() < Capacity))
      $fatal(1, "Ready=%0b Depth=%0d cycle=%0d grant/queue mismatch",
             UseReady, Depth, cycles);
    checks++;
    if (rsp.rvalid !== (expected.size() != 0))
      $fatal(1, "Ready=%0b Depth=%0d cycle=%0d valid/queue mismatch",
             UseReady, Depth, cycles);
    checks++;
    if (expected.size() != 0) begin
      if (rsp.r.rid !== expected[0])
        $fatal(1, "Ready=%0b Depth=%0d cycle=%0d response ID mismatch",
               UseReady, Depth, cycles);
      checks++;
      if (rsp.r.err !== 1'b1 || rsp.r.rdata !== ErrorData)
        $fatal(1, "Ready=%0b Depth=%0d cycle=%0d error payload mismatch",
               UseReady, Depth, cycles);
      checks++;
    end

    push = req.req && rsp.gnt;
    pop = rsp.rvalid && (!UseReady || ready);
    full_cycles += (expected.size() == Capacity) ? 1 : 0;
    held_cycles += (rsp.rvalid && UseReady && !ready) ? 1 : 0;
    simultaneous_cycles += (push && pop) ? 1 : 0;
    if (pop) begin
      void'(expected.pop_front());
      received++;
    end
    if (push) begin
      expected.push_back(req.a.aid);
      issued++;
    end
    request_pending = req.req && !rsp.gnt;
    #1ns clk = 1'b1;
    #1ns clk = 1'b0;
    cycles++;
  endtask

  initial begin
    done = 1'b0;
    clk = 1'b0;
    rst_n = 1'b0;
    req = '0;
    issued = 0;
    received = 0;
    cycles = 0;
    checks = 0;
    full_cycles = 0;
    held_cycles = 0;
    simultaneous_cycles = 0;
    request_pending = 1'b0;
    #1ns clk = 1'b1;
    #1ns clk = 1'b0;
    rst_n = 1'b1;

    // Fill the response queue and hold the last pending request stable.
    repeat (12) tick(1, 0);
    // Make progress with ready asserted and then vary both independently.
    repeat (12) tick(1, 1);
    for (int i = 0; i < 2048; i++)
      tick(((i * 17 + 11) % 29) < 20, (i % 23) < 13);

    // Drain all admitted requests, including a request stalled at the end
    // of the generated stream. No new request is started during draining.
    repeat (Capacity + 4) tick(0, 1);
    if (expected.size() != 0 || request_pending || issued != received)
      $fatal(1, "Ready=%0b Depth=%0d incomplete drain", UseReady, Depth);
    if (issued < 600 || full_cycles == 0)
      $fatal(1, "Ready=%0b Depth=%0d insufficient request/full coverage",
             UseReady, Depth);
    if (UseReady && held_cycles == 0)
      $fatal(1, "Depth=%0d insufficient backpressure coverage", Depth);
    if (Capacity > 1 && simultaneous_cycles == 0)
      $fatal(1, "Depth=%0d insufficient simultaneous push/pop coverage", Depth);

    $write("UseReady=%0b Depth=%0d Capacity=%0d issued=%0d received=%0d ",
           UseReady, Depth, Capacity, issued, received);
    $display("cycles=%0d checks=%0d full=%0d held=%0d simultaneous=%0d",
             cycles, checks, full_cycles, held_cycles, simultaneous_cycles);
    done = 1'b1;
  end
endmodule

module tb_obi_err_sbr;
  timeunit 1ns;
  timeprecision 1ps;
  wire d0, d1, d3, d5;
  obi_err_sbr_tb_case #(.UseReady(0), .Depth(4), .ErrorData(32'hbadcab1e)) i_default(d0);
  obi_err_sbr_tb_case #(.Depth(1), .ErrorData(32'h01020304)) i_depth1(d1);
  obi_err_sbr_tb_case #(.Depth(3), .ErrorData(32'h1234abcd)) i_depth3(d3);
  obi_err_sbr_tb_case #(.Depth(5), .ErrorData(32'hdecafbad)) i_depth5(d5);
  initial begin
    wait (d0 && d1 && d3 && d5);
    $display("All OBI error subordinate queue checks passed");
    $finish;
  end
  initial begin
    #20us;
    $fatal(1, "OBI error subordinate test timed out");
  end
endmodule
