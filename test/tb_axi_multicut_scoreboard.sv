// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. See LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "axi/typedef.svh"

// Verify independent channel transport, not complete transaction semantics.
// The model uses only endpoint handshakes and payloads, no DUT internals.
module axi_multicut_scoreboard_case #(
  parameter int unsigned NoCuts = 1
) (
  output bit done
);
  timeunit 1ns;
  timeprecision 1ps;

  typedef logic [31:0] addr_t;
  typedef logic [63:0] data_t;
  typedef logic [7:0] strb_t;
  typedef logic [3:0] id_t;
  typedef logic [2:0] user_t;
  `AXI_TYPEDEF_AW_CHAN_T(aw_t, addr_t, id_t, user_t)
  `AXI_TYPEDEF_W_CHAN_T(w_t, data_t, strb_t, user_t)
  `AXI_TYPEDEF_B_CHAN_T(b_t, id_t, user_t)
  `AXI_TYPEDEF_AR_CHAN_T(ar_t, addr_t, id_t, user_t)
  `AXI_TYPEDEF_R_CHAN_T(r_t, data_t, id_t, user_t)
  `AXI_TYPEDEF_REQ_T(req_t, aw_t, w_t, ar_t)
  `AXI_TYPEDEF_RESP_T(resp_t, b_t, r_t)

  localparam int unsigned LaneCount = 5;
  typedef logic [127:0] payload_t;
  bit clk_i, rst_ni;
  req_t slv_req, mst_req;
  resp_t slv_resp, mst_resp;

  axi_multicut #(
    .NoCuts(NoCuts),
    .aw_chan_t(aw_t), .w_chan_t(w_t), .b_chan_t(b_t),
    .ar_chan_t(ar_t), .r_chan_t(r_t),
    .axi_req_t(req_t), .axi_resp_t(resp_t)
  ) dut (
    .clk_i, .rst_ni, .slv_req_i(slv_req), .slv_resp_o(slv_resp),
    .mst_req_o(mst_req), .mst_resp_i(mst_resp)
  );

  // Order is AW, W, AR, B, R, with B/R moving in reverse direction.
  bit [LaneCount-1:0] pending;
  bit [LaneCount-1:0] ready;
  wire [LaneCount-1:0] in_ready =
      {mst_req.r_ready, mst_req.b_ready, slv_resp.ar_ready,
       slv_resp.w_ready, slv_resp.aw_ready};
  wire [LaneCount-1:0] out_valid =
      {slv_resp.r_valid, slv_resp.b_valid, mst_req.ar_valid,
       mst_req.w_valid, mst_req.aw_valid};

  payload_t offered[LaneCount];
  payload_t sent[LaneCount];
  payload_t observed[LaneCount];
  always_comb begin
    slv_req = '0;
    mst_resp = '0;
    slv_req.aw = aw_t'(offered[0]);
    slv_req.w = w_t'(offered[1]);
    slv_req.ar = ar_t'(offered[2]);
    mst_resp.b = b_t'(offered[3]);
    mst_resp.r = r_t'(offered[4]);
    {mst_resp.r_valid, mst_resp.b_valid, slv_req.ar_valid,
     slv_req.w_valid, slv_req.aw_valid} = pending;
    {slv_req.r_ready, slv_req.b_ready, mst_resp.ar_ready,
     mst_resp.w_ready, mst_resp.aw_ready} = ready;
    sent = '{payload_t'(slv_req.aw), payload_t'(slv_req.w), payload_t'(slv_req.ar),
             payload_t'(mst_resp.b), payload_t'(mst_resp.r)};
    observed = '{payload_t'(mst_req.aw), payload_t'(mst_req.w), payload_t'(mst_req.ar),
                 payload_t'(slv_resp.b), payload_t'(slv_resp.r)};
  end

  // Per-lane queues of full channel structs, encoded as zero-extended payloads.
  payload_t history[LaneCount][4096];
  int unsigned enqueue_cycle[LaneCount][4096];
  int unsigned rd[LaneCount], wr[LaneCount];
  int unsigned accepted[LaneCount], delivered[LaneCount], output_stalls[LaneCount];
  int unsigned discarded[LaneCount], max_depth[LaneCount];
  int unsigned checks, cycles;
  bit [LaneCount-1:0] stalled;
  payload_t held[LaneCount];
  int unsigned prng = 32'h7549c3d1;

  function automatic int unsigned next_random();
    prng ^= prng << 13;
    prng ^= prng >> 17;
    prng ^= prng << 5;
    return prng;
  endfunction

  task automatic require_check(input bit condition, input string label_text,
                               input int lane);
    checks++;
    if (!condition) begin
      $fatal(1, "NoCuts=%0d cycle=%0d lane=%0d %s", NoCuts, cycles, lane, label_text);
    end
  endtask

  task automatic step(input bit [LaneCount-1:0] offer_mask,
                      input bit [LaneCount-1:0] ready_mask,
                      input bit isolated = 1'b0);
    bit [LaneCount-1:0] fired;
    ready = ready_mask;
    for (int i = 0; i < LaneCount; i++) begin
      if (offer_mask[i] && !pending[i]) begin
        offered[i] = {next_random(), next_random(), next_random(), next_random()};
        pending[i] = 1'b1;
      end
    end
    #1ns;
    fired = pending & in_ready;
    for (int i = 0; i < LaneCount; i++) begin
      if (stalled[i]) begin
        require_check(out_valid[i] && (observed[i] === held[i]), "output stall hold", i);
      end
      // Zero cuts must be transparent on data AND both handshake directions.
      if (NoCuts == 0) begin
        require_check((out_valid[i] === pending[i]) && (in_ready[i] === ready[i]),
                      "zero-cut handshake", i);
        require_check(observed[i] === sent[i], "zero-cut payload", i);
      end
      if (fired[i]) begin
        require_check(wr[i] < 4096, "scoreboard capacity", i);
        history[i][wr[i]] = sent[i];
        enqueue_cycle[i][wr[i]] = cycles;
        wr[i]++;
        accepted[i]++;
      end
      if (out_valid[i] && ((NoCuts != 0) || ready[i])) begin
        require_check(rd[i] < wr[i], "spurious downstream valid", i);
        require_check(observed[i] === history[i][rd[i]], "ordered complete payload", i);
        require_check(int'(cycles - enqueue_cycle[i][rd[i]]) >= int'(NoCuts), "minimum latency", i);
        if (isolated) begin
          require_check(cycles - enqueue_cycle[i][rd[i]] == NoCuts, "isolated latency", i);
        end
        if (ready[i]) begin
          rd[i]++;
          delivered[i]++;
        end
      end
      if (out_valid[i] && !ready[i]) output_stalls[i]++;
      stalled[i] = out_valid[i] && !ready[i];
      held[i] = observed[i];
      if (wr[i] - rd[i] > max_depth[i]) max_depth[i] = wr[i] - rd[i];
      require_check(wr[i] - rd[i] <= 2*NoCuts, "outstanding bound", i);
    end
    #1ns; clk_i = 1'b1;
    #1ns; clk_i = 1'b0;
    pending &= ~fired;
    cycles++;
  endtask

  task automatic drain();
    repeat (2*NoCuts + 5) step('0, '1);
    require_check(pending == '0, "pending source after drain", -1);
    for (int i = 0; i < LaneCount; i++) begin
      require_check(rd[i] == wr[i], "undelivered payload after drain", i);
    end
  endtask

  task automatic reset_pipe();
    // Pending offers and buffered items are abandoned at system reset.
    for (int i = 0; i < LaneCount; i++) begin
      discarded[i] += wr[i] - rd[i];
      wr[i] = 0;
      rd[i] = 0;
    end
    pending = '0;
    ready = '0;
    stalled = '0;
    rst_ni = 1'b0;
    #1ns; clk_i = 1'b1;
    #1ns; clk_i = 1'b0;
    #1ns; rst_ni = 1'b1;
    repeat (NoCuts + 2) step('0, '1);
  endtask

  initial begin
    bit [LaneCount-1:0] offer_mask, ready_mask;
    done = 1'b0;
    reset_pipe();
    // Single isolated item per lane observes exact no-stall latency.
    step('1, '1, 1'b1);
    repeat (NoCuts + 2) step('0, '1, 1'b1);
    drain();

    // Saturate all lanes, then drain with simultaneous independent handshakes.
    repeat (2*NoCuts + 4) step('1, '0);
    for (int i = 0; i < LaneCount; i++) begin
      require_check(wr[i] - rd[i] == 2*NoCuts, "saturation depth", i);
    end
    drain();

    repeat (1600) begin
      offer_mask = LaneCount'(next_random());
      ready_mask = LaneCount'(next_random());
      step(offer_mask, ready_mask);
    end
    drain();

    // Reset with occupied buffers; assert no stale payload emerges after reset.
    repeat (2*NoCuts + 4) step('1, '0);
    reset_pipe();
    repeat (300) begin
      offer_mask = LaneCount'(next_random());
      ready_mask = LaneCount'(next_random());
      step(offer_mask, ready_mask);
    end
    drain();
    for (int i = 0; i < LaneCount; i++) begin
      require_check(accepted[i] == delivered[i] + discarded[i], "conservation", i);
      require_check(delivered[i] >= 300 && output_stalls[i] > 0, "lane coverage", i);
      require_check(max_depth[i] == 2*NoCuts, "depth coverage", i);
      $display("MULTICUT cuts=%0d lane=%0d accepted=%0d delivered=%0d discarded=%0d stalls=%0d max_depth=%0d",
               NoCuts, i, accepted[i], delivered[i], discarded[i], output_stalls[i],
               max_depth[i]);
    end
    $display("MULTICUT cuts=%0d cycles=%0d checks=%0d PASS", NoCuts, cycles, checks);
    done = 1'b1;
  end
endmodule

module tb_axi_multicut_scoreboard;
  timeunit 1ns;
  timeprecision 1ps;
  wire [2:0] done;
  axi_multicut_scoreboard_case #(.NoCuts(0)) bypass_case (.done(done[0]));
  axi_multicut_scoreboard_case #(.NoCuts(1)) single_case (.done(done[1]));
  axi_multicut_scoreboard_case #(.NoCuts(3)) multiple_case (.done(done[2]));
  initial begin
    wait (&done);
    $finish;
  end
  initial begin
    #100us;
    $fatal(1, "multicut scoreboard timeout");
  end
endmodule
