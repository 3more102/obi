// SPDX-License-Identifier: SHL-0.51

// Signal-level regression for the response-ready adapter. The downstream
// model always returns responses in order, independently of upstream ready.
module tb_obi_rready_converter_case #(
  parameter int unsigned Depth = 1,
  parameter bit CombRspReq = 1
) (
  output bit done_o
);
  typedef struct packed {logic [31:0] addr; logic [7:0] id;} a_t;
  typedef struct packed {logic [31:0] data; logic [7:0] id; logic err;} r_t;
  bit clk;
  always #5 clk = ~clk;
  logic rst_n;
  a_t a_in, a_out;
  r_t r_in, r_out;
  logic req, grant, req_out, grant_in;
  logic rvalid, ready, rvalid_in;

  obi_rready_converter #(
    .obi_a_chan_t(a_t), .obi_r_chan_t(r_t),
    .Depth(Depth), .CombRspReq(CombRspReq)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .test_mode_i(1'b0),
    .sbr_a_chan_i(a_in), .req_i(req), .gnt_o(grant),
    .sbr_r_chan_o(r_out), .rvalid_o(rvalid), .rready_i(ready),
    .mgr_a_chan_o(a_out), .req_o(req_out), .gnt_i(grant_in),
    .mgr_r_chan_i(r_in), .rvalid_i(rvalid_in)
  );

  // Two independent queues: already accepted downstream transactions awaiting
  // a reply, and returned payloads awaiting consumption. Neither uses a DUT
  // internal signal. The response is deterministic from the accepted request.
  r_t awaiting[$], buffered[$];
  int checks, accepted, delivered, cycles, blocked, same_cycle, full_reuse;
  int full_hold, delayed, pass_through;
  int unsigned rng = 32'h834de921;
  function automatic int unsigned random_word();
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
  endfunction
  function automatic r_t reply(input a_t a);
    return '{a.addr ^ 32'h5cde197b, a.id, ^a.addr};
  endfunction

  task automatic check(input bit ok, input string what);
    checks++;
    if (!ok) $fatal(1, "depth=%0d comb=%0d cycle=%0d: %s",
                     Depth, CombRspReq, cycles, what);
  endtask

  // Advance a cycle with an optional previously accepted downstream response.
  task automatic step(input bit send_response);
    bit expect_valid, can_request, take_req, take_rsp;
    int inflight;
    r_t expected, temp;
    rvalid_in = send_response && awaiting.size() != 0;
    r_in = rvalid_in ? awaiting[0] : '0;
    inflight = awaiting.size() + buffered.size();
    expect_valid = buffered.size() != 0 || rvalid_in;
    expected = buffered.size() != 0 ? buffered[0] : r_in;
    take_rsp = expect_valid && ready;
    can_request = inflight < int'(Depth) || (CombRspReq && take_rsp);
    take_req = req && grant_in && can_request;
    #1;
    check(req_out == (req && can_request), "request credit gate");
    check(grant == (grant_in && can_request), "grant credit gate");
    check(a_out == a_in, "address payload");
    check(rvalid == expect_valid, "response valid");
    if (expect_valid) check(r_out == expected, "ordered response payload");
    if (req && !can_request) blocked++;
    if (inflight == int'(Depth) && !take_rsp) full_hold++;
    if (inflight == int'(Depth) && take_rsp && take_req) full_reuse++;
    if (take_rsp && take_req) same_cycle++;
    if (take_rsp && buffered.size() == 0 && rvalid_in) pass_through++;
    if (awaiting.size() > 0 && !rvalid_in) delayed++;
    @(posedge clk);
    if (rvalid_in) begin
      temp = awaiting.pop_front();
      buffered.push_back(temp);
    end
    if (take_rsp) begin
      temp = buffered.pop_front();
      delivered++;
    end
    if (take_req) begin
      awaiting.push_back(reply(a_in));
      accepted++;
    end
    check(awaiting.size() + buffered.size() <= int'(Depth), "reference capacity");
    @(negedge clk);
    cycles++;
    // On a held request, keep payload and request asserted to the next cycle.
    if (take_req) req = 0;
  endtask

  task automatic offer();
    if (!req) begin
      req = 1;
      a_in = '{random_word(), 8'(random_word())};
    end
  endtask

  initial begin
    rst_n=0; req=0; ready=0; grant_in=0; rvalid_in=0; a_in='0; r_in='0;
    repeat (3) @(negedge clk);
    rst_n=1;
    // Fill credits while downstream responses are delayed.
    grant_in=1;
    repeat (Depth+2) begin offer(); step(0); end
    // Return all outstanding responses while upstream is stalled.
    repeat (Depth+2) begin offer(); step(1); end
    // At full, a response handshake allows immediate reuse only in comb mode.
    ready=1;
    repeat (4*Depth+6) begin offer(); step(1); end
    // Independent random stalls in grants, responses, and upstream ready.
    repeat (1800) begin
      if (random_word()%4 != 0) offer();
      grant_in = (random_word()%5 != 0);
      ready = (random_word()%3 != 0);
      step(random_word()%4 != 0);
    end
    // Finish any held request and drain both queues.
    grant_in=1;ready=1;
    while (req || awaiting.size()!=0 || buffered.size()!=0) step(1);
    check(accepted==delivered, "conservation");
    check(blocked>0 && full_hold>0 && delayed>0 && pass_through>0, "coverage");
    check((Depth==1 && !CombRspReq) ? same_cycle==0 : same_cycle>0, "simultaneous request/response coverage");
    check(CombRspReq ? full_reuse>0 : full_reuse==0, "full credit reuse coverage");
    $display("PASS depth=%0d comb=%0d accepted=%0d delivered=%0d cycles=%0d checks=%0d blocked=%0d full_hold=%0d full_reuse=%0d simultaneous=%0d delayed=%0d bypass=%0d",
             Depth, CombRspReq, accepted, delivered, cycles, checks, blocked,
             full_hold, full_reuse, same_cycle, delayed, pass_through);
    req=0;ready=0;grant_in=0;rvalid_in=0;
    done_o=1;
  end
endmodule

module tb_obi_rready_converter;
  bit [5:0] done;
  tb_obi_rready_converter_case #(1,0) d10(done[0]);
  tb_obi_rready_converter_case #(1,1) d11(done[1]);
  tb_obi_rready_converter_case #(3,0) d30(done[2]);
  tb_obi_rready_converter_case #(3,1) d31(done[3]);
  tb_obi_rready_converter_case #(5,0) d50(done[4]);
  tb_obi_rready_converter_case #(5,1) d51(done[5]);
  initial begin
    wait (&done);
    $finish;
  end
  initial begin
    #100000;
    $fatal(1,"watchdog");
  end
endmodule
