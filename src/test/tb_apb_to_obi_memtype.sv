// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "obi/typedef.svh"

// Generic numeric APB-to-OBI conversion. In particular Memtype is an
// independently selectable optional field, not a dependency on ATOP.
module tb_apb_to_obi_memtype_case #(
  parameter bit UseMemtype = 1'b0,
  parameter bit UseAtop = 1'b0,
  parameter type a_optional_t = logic
)(
  input logic clk_i,
  output logic done_o
);
  timeunit 1ns;
  timeprecision 1ps;

  localparam obi_pkg::obi_optional_cfg_t OptionalCfg = '{
      UseMemtype: UseMemtype, UseAtop: UseAtop, default: 0
  };
  localparam obi_pkg::obi_cfg_t Cfg = obi_pkg::obi_default_cfg(32, 32, 3, OptionalCfg);

  `OBI_TYPEDEF_A_CHAN_T(a_chan_t, Cfg.AddrWidth, Cfg.DataWidth, Cfg.IdWidth, a_optional_t)
  `OBI_TYPEDEF_DEFAULT_REQ_T(obi_req_t, a_chan_t)
  `OBI_TYPEDEF_MINIMAL_R_OPTIONAL(r_optional_t)
  `OBI_TYPEDEF_R_CHAN_T(r_chan_t, Cfg.DataWidth, Cfg.IdWidth, r_optional_t)
  `OBI_TYPEDEF_RSP_T(obi_rsp_t, r_chan_t)

  typedef struct packed {
    logic [31:0] paddr;
    logic [31:0] pwdata;
    logic [3:0] pstrb;
    logic [2:0] pprot;
    logic pwrite;
    logic psel;
    logic penable;
  } apb_req_t;
  typedef struct packed {
    logic [31:0] prdata;
    logic pslverr;
    logic pready;
  } apb_rsp_t;

  logic rst_n;
  apb_req_t apb_req;
  apb_rsp_t apb_rsp;
  obi_req_t obi_req;
  obi_rsp_t obi_rsp;
  int unsigned completed, checks, addr_stalls, resp_stalls;
  int unsigned mem_checks, atop_checks;

  apb_to_obi #(
    .ObiCfg(Cfg), .apb_req_t(apb_req_t), .apb_rsp_t(apb_rsp_t),
    .obi_req_t(obi_req_t), .obi_rsp_t(obi_rsp_t)
  ) dut (
    .clk_i, .rst_ni(rst_n), .apb_req_i(apb_req), .apb_rsp_o(apb_rsp),
    .obi_req_o(obi_req), .obi_rsp_i(obi_rsp)
  );

  if (UseMemtype) begin : gen_check_memtype
    always @(posedge clk_i) begin
      if (!rst_n) mem_checks = 0;
      else if (obi_req.req) begin
        mem_checks++;
        assert (obi_req.a.a_optional.memtype === obi_pkg::DefaultMemtype)
          else $fatal(1, "MEMTYPE_DEFAULT");
      end
    end
  end
  else begin : gen_no_memtype
    assign mem_checks = 0;
  end
  if (UseAtop) begin : gen_check_atop
    always @(posedge clk_i) begin
      if (!rst_n) atop_checks = 0;
      else if (obi_req.req) begin
        atop_checks++;
        assert (obi_req.a.a_optional.atop === obi_pkg::DefaultAtop)
          else $fatal(1, "ATOP_DEFAULT");
      end
    end
  end

  else begin : gen_no_atop
    assign atop_checks = 0;
  end

  task automatic check_address();
    assert (obi_req.req && !apb_rsp.pready) else $fatal(1, "ADDR_PHASE");
    assert (obi_req.a.addr === apb_req.paddr) else $fatal(1, "ADDR_DATA");
    assert (obi_req.a.we === apb_req.pwrite) else $fatal(1, "WRITE_ENABLE");
    assert (obi_req.a.be === (apb_req.pwrite ? apb_req.pstrb : 4'hf))
      else $fatal(1, "BYTE_ENABLE");
    assert (obi_req.a.wdata === apb_req.pwdata) else $fatal(1, "WRITE_DATA");
    assert (obi_req.a.aid === 3'b000) else $fatal(1, "ADDRESS_ID");
    checks += 6;
  endtask

  initial begin
    done_o = 0;
    rst_n = 0;
    apb_req = '0;
    obi_rsp = '0;
    completed = 0;
    checks = 0;
    addr_stalls = 0;
    resp_stalls = 0;
    repeat (2) @(negedge clk_i);
    rst_n = 1;
    // 256 transactions per optional configuration. Requests retain stable
    // APB payload through access; OBI subordinate responds after the grant.
    for (int unsigned i = 0; i < 256; i++) begin
      apb_req.psel = 1;
      apb_req.penable = 0;
      apb_req.paddr = 32'h1000 + 4*i;
      apb_req.pwrite = i[0];
      apb_req.pstrb = apb_req.pwrite ? 4'(1 + ((i >> 1) % 15)) : 4'b0000;
      apb_req.pwdata = 32'hfedcba98 ^ (i * 32'h1020305);
      apb_req.pprot = 3'(i);
      obi_rsp = '0;
      #1;
      check_address();
      @(negedge clk_i);
      apb_req.penable = 1;

      repeat (i % 4) begin
        #1;
        check_address();
        addr_stalls++;
        @(negedge clk_i);
      end
      obi_rsp.gnt = 1;
      #1;
      check_address();
      @(negedge clk_i);
      obi_rsp.gnt = 0;

      repeat (i % 5) begin
        #1;
        assert (!obi_req.req && !apb_rsp.pready) else $fatal(1, "RESP_WAIT");
        checks++;
        resp_stalls++;
        @(negedge clk_i);
      end
      obi_rsp.rvalid = 1;
      obi_rsp.r.rdata = 32'h12345678 ^ (i * 32'h8070605);
      obi_rsp.r.err = i[2];
      #1;
      assert (!obi_req.req && apb_rsp.pready) else $fatal(1, "RESP_PHASE");
      assert (apb_rsp.prdata === obi_rsp.r.rdata) else $fatal(1, "READ_DATA");
      assert (apb_rsp.pslverr === obi_rsp.r.err) else $fatal(1, "ERROR");
      checks += 3;
      @(negedge clk_i);
      completed++;
      apb_req = '0;
      obi_rsp = '0;
      #1;
      assert (!obi_req.req && !apb_rsp.pready) else $fatal(1, "IDLE");
      checks++;
      @(negedge clk_i);
    end
    $display("RESULT mem=%0d atop=%0d transactions=%0d checks=%0d addr_stalls=%0d resp_stalls=%0d mem_checks=%0d atop_checks=%0d",
             UseMemtype, UseAtop, completed, checks, addr_stalls, resp_stalls,
             mem_checks, atop_checks);
    done_o = 1;
  end
endmodule

module tb_apb_to_obi_memtype;
  timeunit 1ns;
  timeprecision 1ps;

  logic clk = 0;
  always #5 clk = ~clk;
  logic [3:0] done;

  typedef struct packed {
    obi_pkg::memtype_t memtype;
  } memtype_only_t;
  `OBI_TYPEDEF_ATOP_A_OPTIONAL(atop_only_t)
  typedef struct packed {
    obi_pkg::atop_t atop;
    obi_pkg::memtype_t memtype;
  } both_t;

  tb_apb_to_obi_memtype_case #(.UseMemtype(1), .a_optional_t(memtype_only_t))
    u_mem (.clk_i(clk), .done_o(done[0]));
  tb_apb_to_obi_memtype_case #(.UseAtop(1), .a_optional_t(atop_only_t))
    u_atop (.clk_i(clk), .done_o(done[1]));
  tb_apb_to_obi_memtype_case #(.UseMemtype(1), .UseAtop(1), .a_optional_t(both_t))
    u_both (.clk_i(clk), .done_o(done[2]));
  tb_apb_to_obi_memtype_case u_neither (.clk_i(clk), .done_o(done[3]));

  initial begin
    wait (&done);
    $finish;
  end
  initial begin
    #100000;
    $fatal(1, "WATCHDOG");
  end
endmodule
