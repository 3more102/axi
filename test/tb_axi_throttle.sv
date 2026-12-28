// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "axi/typedef.svh"

// Exercise independent runtime write/read credits and multibeat R completion.
// This is a module-level AW/B and AR/R accounting check, not a full AXI traffic model.
module tb_axi_throttle_case #(
  parameter int unsigned MaxW = 3,
  parameter int unsigned MaxR = 5
) (
  output bit done
);
  timeunit 1ns;
  timeprecision 1ps;

  typedef logic [31:0] addr_t;
  typedef logic [31:0] data_t;
  typedef logic [3:0] strb_t;
  typedef logic [1:0] id_t;
  typedef logic [1:0] user_t;
  `AXI_TYPEDEF_ALL(axi, addr_t, id_t, data_t, strb_t, user_t)
  typedef logic [cc_pkg::idx_width(MaxW)-1:0] w_credit_t;
  typedef logic [cc_pkg::idx_width(MaxR)-1:0] r_credit_t;

  logic clk, rst_n;
  axi_req_t req, out_req;
  axi_resp_t rsp, in_rsp;
  w_credit_t w_credit;
  r_credit_t r_credit;

  axi_throttle #(
    .MaxNumAwPending(MaxW), .MaxNumArPending(MaxR),
    .axi_req_t(axi_req_t), .axi_rsp_t(axi_resp_t)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n),
    .req_i(req), .rsp_o(rsp), .req_o(out_req), .rsp_i(in_rsp),
    .w_credit_i(w_credit), .r_credit_i(r_credit)
  );

  int unsigned writes_pending;
  int unsigned read_beats[$];
  int unsigned aw_issued, b_received, ar_issued, r_completed, r_beats_received;
  int unsigned cycles, checks, partial_beats, stalled_last, stalled_b;
  int unsigned reduced_w, reduced_r, simultaneous_w, simultaneous_r;
  bit aw_held, ar_held, b_held, r_held, w_held;
  bit r_head_last;

  task automatic tick(
    input bit want_aw, input bit want_ar, input bit aw_ready, input bit ar_ready,
    input bit want_b, input bit want_r, input bit b_ready, input bit r_ready,
    input int unsigned wc, input int unsigned rc
  );
    bit allow_aw, allow_ar, accepted_aw, accepted_ar, accepted_b, accepted_r;
    int unsigned completed_read;
    if (!aw_held) begin
      req.aw_valid = want_aw;
      req.aw = '0;
      req.aw.id = 2'd1;
      req.aw.addr = 32'h1000 + aw_issued*4;
    end
    if (!ar_held) begin
      req.ar_valid = want_ar;
      req.ar = '0;
      req.ar.id = 2'd2;
      req.ar.addr = 32'h2000 + ar_issued*16;
      req.ar.len = 8'(ar_issued % 4);
    end
    // A separate W stream verifies unthrottled passthrough without a
    // complete burst-level AXI master/slave implementation.
    if (!w_held) begin
      req.w_valid = (cycles % 3 != 0);
      req.w = '0;
      req.w.data = cycles * 32'h9e3779b1;
      req.w.strb = 4'(cycles);
      req.w.last = cycles[0];
      req.w.user = 2'(cycles >> 1);
    end
    req.b_ready = b_ready;
    req.r_ready = r_ready;
    in_rsp.aw_ready = aw_ready;
    in_rsp.ar_ready = ar_ready;
    in_rsp.w_ready = (cycles % 5 != 0);

    if (!b_held) begin
      in_rsp.b_valid = want_b && writes_pending != 0;
      in_rsp.b = '0;
      in_rsp.b.id = 2'd1;
      in_rsp.b.resp = 2'(b_received);
      in_rsp.b.user = 2'(b_received >> 1);
    end
    r_head_last = (read_beats.size() != 0 && read_beats[0] == 1);
    if (!r_held) begin
      in_rsp.r_valid = want_r && read_beats.size() != 0;
      in_rsp.r = '0;
      in_rsp.r.id = 2'd2;
      in_rsp.r.last = r_head_last;
      in_rsp.r.data = 32'h4819abcd ^ r_beats_received;
      in_rsp.r.resp = 2'(r_beats_received);
      in_rsp.r.user = 2'(r_beats_received >> 1);
    end

    // Nonzero credits only, representable in the documented port width.
    // Test dynamic reductions below the current number outstanding.
    if (wc < 1 || wc > MaxW || rc < 1 || rc > MaxR)
      $fatal(1, "Invalid test credit");
    w_credit = w_credit_t'(wc);
    r_credit = r_credit_t'(rc);
    allow_aw = (writes_pending < wc);
    allow_ar = (read_beats.size() < rc);
    #1ns;

    if (out_req.aw_valid !== (req.aw_valid && allow_aw) ||
        rsp.aw_ready !== (aw_ready && allow_aw))
      $fatal(1, "MaxW=%0d cycle=%0d AW credit mismatch", MaxW, cycles);
    checks++;
    if (out_req.ar_valid !== (req.ar_valid && allow_ar) ||
        rsp.ar_ready !== (ar_ready && allow_ar))
      $fatal(1, "MaxR=%0d cycle=%0d AR credit mismatch", MaxR, cycles);
    checks++;
    if ({out_req.aw,out_req.ar} !== {req.aw,req.ar})
      $fatal(1, "cycle=%0d address payload mismatch", cycles);
    checks++;
    if ({out_req.w,out_req.w_valid,out_req.b_ready,out_req.r_ready} !==
        {req.w,req.w_valid,req.b_ready,req.r_ready})
      $fatal(1, "cycle=%0d non-address request mismatch", cycles);
    checks++;
    if ({rsp.w_ready,rsp.b,rsp.b_valid,rsp.r,rsp.r_valid} !==
        {in_rsp.w_ready,in_rsp.b,in_rsp.b_valid,in_rsp.r,in_rsp.r_valid})
      $fatal(1, "cycle=%0d non-address response mismatch", cycles);
    checks++;

    accepted_aw = req.aw_valid && rsp.aw_ready;
    accepted_ar = req.ar_valid && rsp.ar_ready;
    accepted_b = rsp.b_valid && req.b_ready;
    accepted_r = rsp.r_valid && req.r_ready;
    if (writes_pending > wc) reduced_w++;
    if (read_beats.size() > rc) reduced_r++;
    if (in_rsp.b_valid && !req.b_ready) stalled_b++;
    if (in_rsp.r_valid && in_rsp.r.last && !req.r_ready) stalled_last++;
    if (accepted_aw && accepted_b) simultaneous_w++;
    if (accepted_ar && accepted_r && r_head_last) simultaneous_r++;

    // Independent unbounded integer write accounting and queue of remaining
    // read beats. Only an accepted final beat completes a read request.
    if (accepted_b) begin
      if (writes_pending == 0) $fatal(1, "B without pending write");
      writes_pending--;
      b_received++;
    end
    if (accepted_aw) begin
      writes_pending++;
      aw_issued++;
    end
    if (accepted_r) begin
      if (read_beats.size() == 0) $fatal(1, "R without pending read");
      r_beats_received++;
      if (read_beats[0] == 1) begin
        completed_read = read_beats.pop_front();
        if (completed_read != 1) $fatal(1, "Invalid scoreboard completion");
        r_completed++;
      end else begin
        read_beats[0]--;
        partial_beats++;
      end
    end
    if (accepted_ar) begin
      read_beats.push_back(int'(req.ar.len) + 1);
      ar_issued++;
    end

    aw_held = req.aw_valid && !rsp.aw_ready;
    ar_held = req.ar_valid && !rsp.ar_ready;
    w_held = req.w_valid && !rsp.w_ready;
    b_held = in_rsp.b_valid && !req.b_ready;
    r_held = in_rsp.r_valid && !req.r_ready;
    #1ns clk = 1'b1;
    #1ns clk = 1'b0;
    cycles++;
  endtask

  initial begin
    done = 0;
    clk = 0;
    rst_n = 0;
    req = '0;
    in_rsp = '0;
    w_credit = w_credit_t'(MaxW);
    r_credit = r_credit_t'(MaxR);
    writes_pending = 0;
    aw_issued = 0;
    b_received = 0;
    ar_issued = 0;
    r_completed = 0;
    r_beats_received = 0;
    cycles = 0;
    checks = 0;
    partial_beats = 0;
    stalled_last = 0;
    stalled_b = 0;
    reduced_w = 0;
    reduced_r = 0;
    simultaneous_w = 0;
    simultaneous_r = 0;
    aw_held = 0; ar_held = 0; b_held = 0; r_held = 0; w_held = 0;
    #1ns clk = 1'b1;
    #1ns clk = 1'b0;
    rst_n = 1'b1;

    // Fill both independent limits, then reduce while there is work pending.
    repeat (8) tick(1,1,1,1,0,0,0,0,MaxW,MaxR);
    repeat (8) tick(1,1,1,1,1,1,1,1,1,1);
    for (int unsigned i = 0; i < 4096; i++)
      tick((i%7)<5, (i%11)<8, (i%13)<9, (i%17)<12,
           (i%19)<14, (i%23)<17, (i%5)<3, (i%7)<4,
           1 + (i % MaxW), 1 + ((i*7+1) % MaxR));
    repeat (64) tick(0,0,1,1,1,1,1,1,MaxW,MaxR);

    if (writes_pending != 0 || read_beats.size() != 0 || aw_held || ar_held ||
        aw_issued != b_received || ar_issued != r_completed)
      $fatal(1, "Incomplete throttle drain");
    if (aw_issued < 250 || ar_issued < 150 || partial_beats == 0 ||
        stalled_last == 0 || stalled_b == 0 || reduced_w == 0 || reduced_r == 0 ||
        simultaneous_w == 0 || simultaneous_r == 0)
      $fatal(1, "Insufficient throttle test coverage");

    $write("MaxW=%0d MaxR=%0d AW=%0d B=%0d AR=%0d RLAST=%0d beats=%0d ",
           MaxW, MaxR, aw_issued, b_received, ar_issued, r_completed, r_beats_received);
    $write("cycles=%0d checks=%0d partial=%0d stalled_B=%0d stalled_last=%0d ",
           cycles, checks, partial_beats, stalled_b, stalled_last);
    $display("reduced_W=%0d reduced_R=%0d simultaneous_W=%0d simultaneous_R=%0d",
             reduced_w, reduced_r, simultaneous_w, simultaneous_r);
    done = 1;
  end
endmodule

module tb_axi_throttle;
  timeunit 1ns;
  timeprecision 1ps;
  wire d35, d53;
  tb_axi_throttle_case #(.MaxW(3), .MaxR(5)) i_35(d35);
  tb_axi_throttle_case #(.MaxW(5), .MaxR(3)) i_53(d53);
  initial begin
    wait (d35 && d53);
    $display("All AXI throttle credit checks passed");
    $finish;
  end
  initial begin
    #20us;
    $fatal(1, "AXI throttle test timed out");
  end
endmodule
