// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "obi/typedef.svh"

// Native test of the no-RREADY SRAM adapter with byte-enabled synchronous memory.
module tb_obi_sram_shim_case #(
  parameter int unsigned DataWidth = 32,
  parameter int unsigned IdWidth = 4
) (
  output bit done
);
  timeunit 1ns;
  timeprecision 1ps;
  import obi_pkg::*;
  localparam int unsigned ByteWidth = DataWidth / 8;
  localparam int unsigned Words = 32;
  localparam obi_cfg_t Cfg = obi_default_cfg(16, DataWidth, IdWidth,
                                             ObiMinimalOptionalConfig);
  `OBI_TYPEDEF_DEFAULT_ALL(bus, Cfg)

  typedef logic [DataWidth-1:0] data_t;
  typedef logic [IdWidth-1:0] id_t;
  logic clk, rst_n;
  bus_req_t req;
  bus_rsp_t rsp;
  logic sram_req, sram_we, sram_gnt;
  logic [15:0] sram_addr;
  data_t sram_wdata, sram_rdata;
  logic [ByteWidth-1:0] sram_be;

  obi_sram_shim #(.ObiCfg(Cfg), .obi_req_t(bus_req_t), .obi_rsp_t(bus_rsp_t)) dut (
    .clk_i(clk), .rst_ni(rst_n), .obi_req_i(req), .obi_rsp_o(rsp),
    .req_o(sram_req), .we_o(sram_we), .addr_o(sram_addr), .wdata_o(sram_wdata),
    .be_o(sram_be), .gnt_i(sram_gnt), .rdata_i(sram_rdata)
  );

  // Separate physical-port memory model and reference memory driven by
  // accepted OBI requests. Writes respond too; write response data is not checked.
  data_t memory [Words];
  data_t reference [Words];
  bit modified [Words];
  initial begin
    sram_rdata = '0;
    for (int word = 0; word < Words; word++)
      for (int lane = 0; lane < ByteWidth; lane++)
        memory[word][lane*8+:8] = 8'(word * 11 + lane * 7 + 91);
  end
  always @(posedge clk) begin
    if (rst_n && sram_req && sram_gnt) begin
      sram_rdata <= memory[int'(sram_addr) / ByteWidth];
      if (sram_we)
        for (int lane = 0; lane < ByteWidth; lane++)
          if (sram_be[lane])
            memory[int'(sram_addr) / ByteWidth][lane*8+:8] <= sram_wdata[lane*8+:8];
    end
  end

  bit pending, expected_valid, expected_write;
  id_t expected_id;
  data_t expected_data;
  int unsigned issued, received, reads, writes, modified_reads;
  int unsigned cycles, checks, stall_cycles, consecutive_grants;

  task automatic tick(input bit want_req, input bit grant);
    int unsigned word;
    bit accepted;
    if (!pending) begin
      req.req = want_req;
      if (want_req) begin
        word = issued % Words;
        req.a.addr = 16'(word * ByteWidth);
        req.a.aid = id_t'(issued * 7 + 3);
        // Write all words, then read them back, including partial byte masks.
        req.a.we = ((issued / Words) % 2 == 0);
        for (int lane = 0; lane < ByteWidth; lane++)
          req.a.wdata[lane*8+:8] = 8'(issued * 13 + lane * 19 + 41);
        req.a.be = '1;
        if (req.a.we) begin
          case (word % 3)
            0: req.a.be = ByteWidth'(1 << (word % ByteWidth));
            1: req.a.be = ByteWidth'('h55);
            default: req.a.be = '1;
          endcase
        end
      end
    end
    sram_gnt = grant;
    #1ns;

    if ({sram_req,sram_we,sram_addr,sram_wdata,sram_be} !==
        {req.req,req.a.we,req.a.addr,req.a.wdata,req.a.be})
      $fatal(1, "DataWidth=%0d cycle=%0d SRAM request mapping mismatch",
             DataWidth, cycles);
    checks++;
    if (rsp.gnt !== grant)
      $fatal(1, "DataWidth=%0d cycle=%0d grant mismatch", DataWidth, cycles);
    checks++;
    if (rsp.rvalid !== expected_valid)
      $fatal(1, "DataWidth=%0d cycle=%0d response-valid mismatch", DataWidth, cycles);
    checks++;
    if (expected_valid) begin
      if (rsp.r.rid !== expected_id || rsp.r.err !== 1'b0)
        $fatal(1, "DataWidth=%0d cycle=%0d response ID/status mismatch",
               DataWidth, cycles);
      checks++;
      if (!expected_write) begin
        if (rsp.r.rdata !== expected_data)
          $fatal(1, "DataWidth=%0d cycle=%0d readback mismatch", DataWidth, cycles);
        checks++;
      end
      received++;
    end

    accepted = req.req && grant;
    if (req.req && !grant) stall_cycles++;
    if (accepted && expected_valid) consecutive_grants++;
    expected_valid = accepted;
    if (accepted) begin
      word = int'(req.a.addr) / ByteWidth;
      expected_id = req.a.aid;
      expected_write = req.a.we;
      expected_data = reference[word];
      if (req.a.we) begin
        writes++;
        modified[word] = 1'b1;
        for (int lane = 0; lane < ByteWidth; lane++)
          if (req.a.be[lane])
            reference[word][lane*8+:8] = req.a.wdata[lane*8+:8];
      end else begin
        reads++;
        if (modified[word]) modified_reads++;
      end
      issued++;
    end
    pending = req.req && !grant;
    #1ns clk = 1'b1;
    #1ns clk = 1'b0;
    cycles++;
  endtask

  initial begin
    done = 0;
    clk = 0;
    rst_n = 0;
    req = '0;
    sram_gnt = 0;
    pending = 0;
    expected_valid = 0;
    issued = 0;
    received = 0;
    reads = 0;
    writes = 0;
    modified_reads = 0;
    cycles = 0;
    checks = 0;
    stall_cycles = 0;
    consecutive_grants = 0;
    for (int word = 0; word < Words; word++) begin
      modified[word] = 0;
      for (int lane = 0; lane < ByteWidth; lane++)
        reference[word][lane*8+:8] = 8'(word * 11 + lane * 7 + 91);
    end
    #1ns clk = 1'b1;
    #1ns clk = 1'b0;
    rst_n = 1'b1;

    repeat (8) tick(1, 0);
    repeat (64) tick(1, 1); // directed complete write/read pair
    for (int i = 0; i < 4096; i++)
      tick(((i * 17 + 3) % 29) < 21, (i % 13) < 9);
    repeat (3) tick(0, 1); // grant any held request and drain the last response

    if (issued != received || pending || expected_valid)
      $fatal(1, "DataWidth=%0d incomplete drain", DataWidth);
    if (reads < 500 || writes < 500 || modified_reads != reads ||
        stall_cycles == 0 || consecutive_grants == 0)
      $fatal(1, "DataWidth=%0d insufficient scenario coverage", DataWidth);
    $write("DataWidth=%0d IdWidth=%0d issued=%0d received=%0d reads=%0d writes=%0d ",
           DataWidth, IdWidth, issued, received, reads, writes);
    $display("cycles=%0d checks=%0d stalled=%0d consecutive=%0d modified_reads=%0d",
             cycles, checks, stall_cycles, consecutive_grants, modified_reads);
    done = 1;
  end
endmodule

module tb_obi_sram_shim;
  timeunit 1ns;
  timeprecision 1ps;
  wire d32, d64;
  tb_obi_sram_shim_case #(.DataWidth(32), .IdWidth(1)) i_32(d32);
  tb_obi_sram_shim_case #(.DataWidth(64), .IdWidth(5)) i_64(d64);
  initial begin
    wait (d32 && d64);
    $display("All OBI SRAM shim checks passed");
    $finish;
  end
  initial begin
    #20us;
    $fatal(1, "OBI SRAM shim test timed out");
  end
endmodule
