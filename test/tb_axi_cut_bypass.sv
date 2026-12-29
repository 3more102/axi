// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. See LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "axi/typedef.svh"

// Isolated channel transport checks, rather than complete AXI transactions.
// Exercise every independent bypass mask, including mixed-direction cuts.
module axi_cut_bypass_case #(
  parameter bit GlobalBypass = 0,
  parameter bit [4:0] Mask = {5{GlobalBypass}}
) (
  output bit done_o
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

  bit clk, rst_n;
  req_t slv_req, mst_req;
  resp_t slv_resp, mst_resp;
  axi_cut #(
    .Bypass(GlobalBypass),
    .BypassAw(Mask[0]), .BypassW(Mask[1]), .BypassAr(Mask[2]),
    .BypassB(Mask[3]), .BypassR(Mask[4]),
    .aw_chan_t(aw_t), .w_chan_t(w_t), .ar_chan_t(ar_t),
    .b_chan_t(b_t), .r_chan_t(r_t), .axi_req_t(req_t), .axi_resp_t(resp_t)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .slv_req_i(slv_req), .slv_resp_o(slv_resp),
    .mst_req_o(mst_req), .mst_resp_i(mst_resp)
  );

  typedef logic [127:0] payload_t;
  payload_t offered[5], observed[5], sent[5];
  bit [4:0] pending, sink_ready;
  wire [4:0] input_ready = {mst_req.r_ready, mst_req.b_ready,
      slv_resp.ar_ready, slv_resp.w_ready, slv_resp.aw_ready};
  wire [4:0] output_valid = {slv_resp.r_valid, slv_resp.b_valid,
      mst_req.ar_valid, mst_req.w_valid, mst_req.aw_valid};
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
     mst_resp.w_ready, mst_resp.aw_ready} = sink_ready;
    sent = '{payload_t'(slv_req.aw), payload_t'(slv_req.w),
             payload_t'(slv_req.ar), payload_t'(mst_resp.b), payload_t'(mst_resp.r)};
    observed = '{payload_t'(mst_req.aw), payload_t'(mst_req.w),
                 payload_t'(mst_req.ar), payload_t'(slv_resp.b), payload_t'(slv_resp.r)};
  end

  // Two-entry abstract FIFO per registered lane. No internal RTL state read.
  payload_t history[5][$];
  int unsigned checks, sends[5], receives[5], drops[5], high_water[5];
  bit [4:0] consumed;

  task automatic check(bit condition, string what, int lane);
    checks++;
    if (!condition)
      $fatal(1, "mask=%05b global=%0b lane=%0d %s", Mask, GlobalBypass, lane, what);
  endtask

  task automatic tick();
    #2;
    for (int lane = 0; lane < 5; lane++) begin
      if (Mask[lane]) begin
        check(input_ready[lane] == sink_ready[lane], "bypass ready", lane);
        check(output_valid[lane] == pending[lane], "bypass valid", lane);
        check(observed[lane] == sent[lane], "bypass data", lane);
      end else begin
        check(input_ready[lane] == (history[lane].size() < 2), "cut ready", lane);
        check(output_valid[lane] == (history[lane].size() != 0), "cut valid", lane);
        if (history[lane].size() != 0)
          check(observed[lane] == history[lane][0], "cut data", lane);
        if (output_valid[lane] && sink_ready[lane]) begin
          void'(history[lane].pop_front());
        end
        if (pending[lane] && input_ready[lane])
          history[lane].push_back(sent[lane]);
        if (history[lane].size() > high_water[lane])
          high_water[lane] = history[lane].size();
      end
      consumed[lane] = pending[lane] && input_ready[lane];
      sends[lane] += int'(consumed[lane]);
      receives[lane] += int'(output_valid[lane] && sink_ready[lane]);
    end
    clk = 1;
    #2;
    clk = 0;
    #1;
  endtask

  task automatic reset();
    pending = '0;
    sink_ready = '0;
    rst_n = 0;
    #2;
    clk = 1;
    #2;
    clk = 0;
    for (int lane = 0; lane < 5; lane++) begin
      drops[lane] += history[lane].size();
      history[lane].delete();
    end
    rst_n = 1;
    #1;
    consumed = '1;
  endtask

  initial begin
    reset();
    // Force each registered lane to fill both entries. Then exercise independent
    // valid and ready patterns, retaining every blocked source payload.
    for (int sequence_no = 0; sequence_no < 3; sequence_no++) begin
      for (int cycle = 0; cycle < 128; cycle++) begin
        for (int lane = 0; lane < 5; lane++) begin
          if (!pending[lane] || consumed[lane]) begin
            pending[lane] = cycle < 8 || ((cycle + lane * 3) % 7) < 5;
            offered[lane] = {32'(sequence_no), 32'(cycle), 32'(lane),
                             32'(32'h9e3779b9 * (1 + cycle * 5 + lane))};
          end
          sink_ready[lane] = cycle >= 8 && ((cycle + lane * 2) % 9) < 5;
        end
        tick();
      end
      // Reset while some lanes may hold data; the model records discarded items.
      if (sequence_no != 2) reset();
    end
    sink_ready = '1;
    repeat (5) begin
      pending &= ~consumed;
      tick();
    end
    for (int lane = 0; lane < 5; lane++) begin
      check(history[lane].size() == 0, "drained", lane);
      check(sends[lane] == receives[lane] + drops[lane], "conservation", lane);
      check(high_water[lane] == (Mask[lane] ? 0 : 2), "capacity covered", lane);
      check(receives[lane] > 0, "traffic covered", lane);
    end
    $display("PASS mask=%05b global=%0b checks=%0d", Mask, GlobalBypass, checks);
    done_o = 1;
  end
endmodule

module tb_axi_cut_bypass;
  timeunit 1ns;
  timeprecision 1ps;
  wire [63:0] done;
  for (genvar config_no = 0; config_no < 64; config_no++) begin : gen_config
    axi_cut_bypass_case #(
      .GlobalBypass(config_no >= 32), .Mask(5'(config_no))
    ) i_case (.done_o(done[config_no]));
  end
  initial begin
    wait (&done);
    $finish;
  end
  initial begin
    #10000;
    $fatal(1, "test timed out");
  end
endmodule
