// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

`include "axi/typedef.svh"

// Test equal, single-bit and extended ID widths on all five AXI channels.
module tb_axi_id_prepend_case #(
  parameter int unsigned SlvWidth = 4,
  parameter int unsigned MstWidth = 6,
  parameter int unsigned NoBus = 3
) (
  output bit done
);
  timeunit 1ns;
  timeprecision 1ps;

  localparam int unsigned PreWidth = MstWidth - SlvWidth;
  localparam int unsigned PrePortWidth = (PreWidth == 0) ? 1 : PreWidth;
  typedef logic [31:0] addr_t;
  typedef logic [31:0] data_t;
  typedef logic [3:0] strb_t;
  typedef logic [1:0] user_t;
  typedef logic [SlvWidth-1:0] slv_id_t;
  typedef logic [MstWidth-1:0] mst_id_t;
  `AXI_TYPEDEF_ALL(slv, addr_t, slv_id_t, data_t, strb_t, user_t)
  `AXI_TYPEDEF_ALL(mst, addr_t, mst_id_t, data_t, strb_t, user_t)

  logic [PrePortWidth-1:0] pre_id;
  slv_aw_chan_t [NoBus-1:0] slv_aw;
  slv_w_chan_t  [NoBus-1:0] slv_w;
  slv_b_chan_t  [NoBus-1:0] slv_b;
  slv_ar_chan_t [NoBus-1:0] slv_ar;
  slv_r_chan_t  [NoBus-1:0] slv_r;
  mst_aw_chan_t [NoBus-1:0] mst_aw;
  mst_w_chan_t  [NoBus-1:0] mst_w;
  mst_b_chan_t  [NoBus-1:0] mst_b;
  mst_ar_chan_t [NoBus-1:0] mst_ar;
  mst_r_chan_t  [NoBus-1:0] mst_r;
  logic [NoBus-1:0] slv_aw_v, slv_aw_r, mst_aw_v, mst_aw_r;
  logic [NoBus-1:0] slv_ar_v, slv_ar_r, mst_ar_v, mst_ar_r;
  logic [NoBus-1:0] slv_w_v, slv_w_r, mst_w_v, mst_w_r;
  logic [NoBus-1:0] slv_b_v, slv_b_r, mst_b_v, mst_b_r;
  logic [NoBus-1:0] slv_r_v, slv_r_r, mst_r_v, mst_r_r;

  axi_id_prepend #(
    .NoBus(NoBus), .AxiIdWidthSlvPort(SlvWidth), .AxiIdWidthMstPort(MstWidth),
    .slv_aw_chan_t(slv_aw_chan_t), .slv_w_chan_t(slv_w_chan_t),
    .slv_b_chan_t(slv_b_chan_t), .slv_ar_chan_t(slv_ar_chan_t),
    .slv_r_chan_t(slv_r_chan_t), .mst_aw_chan_t(mst_aw_chan_t),
    .mst_w_chan_t(mst_w_chan_t), .mst_b_chan_t(mst_b_chan_t),
    .mst_ar_chan_t(mst_ar_chan_t), .mst_r_chan_t(mst_r_chan_t)
  ) dut (
    .pre_id_i(pre_id),
    .slv_aw_chans_i(slv_aw), .slv_aw_valids_i(slv_aw_v), .slv_aw_readies_o(slv_aw_r),
    .slv_w_chans_i(slv_w), .slv_w_valids_i(slv_w_v), .slv_w_readies_o(slv_w_r),
    .slv_b_chans_o(slv_b), .slv_b_valids_o(slv_b_v), .slv_b_readies_i(slv_b_r),
    .slv_ar_chans_i(slv_ar), .slv_ar_valids_i(slv_ar_v), .slv_ar_readies_o(slv_ar_r),
    .slv_r_chans_o(slv_r), .slv_r_valids_o(slv_r_v), .slv_r_readies_i(slv_r_r),
    .mst_aw_chans_o(mst_aw), .mst_aw_valids_o(mst_aw_v), .mst_aw_readies_i(mst_aw_r),
    .mst_w_chans_o(mst_w), .mst_w_valids_o(mst_w_v), .mst_w_readies_i(mst_w_r),
    .mst_b_chans_i(mst_b), .mst_b_valids_i(mst_b_v), .mst_b_readies_o(mst_b_r),
    .mst_ar_chans_o(mst_ar), .mst_ar_valids_o(mst_ar_v), .mst_ar_readies_i(mst_ar_r),
    .mst_r_chans_i(mst_r), .mst_r_valids_i(mst_r_v), .mst_r_readies_o(mst_r_r)
  );

  // Deterministic payload patterns that vary every channel and bus. This is
  // a combinational field-routing check, not a transaction legality model.
  function automatic logic [127:0] pattern(input int unsigned x);
    logic [31:0] a, b, c, d;
    a = x * 32'h9e3779b1 + 32'h3c6ef372;
    b = a * 32'h85ebca6b + 32'hbb67ae85;
    c = b * 32'hc2b2ae35 + 32'ha54ff53a;
    d = c * 32'h27d4eb2f + 32'h510e527f;
    return {a,b,c,d};
  endfunction

  int unsigned scenarios, checks;
  int unsigned low_id, prefix, sample, bus, seed;
  mst_id_t exp_aw_id, exp_ar_id;
  logic [63:0] handshakes;

  initial begin
    done = 1'b0;
    scenarios = 0;
    checks = 0;
    // For equal widths, also vary the unused one-bit prefix port.
    for (prefix = 0; prefix < (1 << PrePortWidth); prefix++)
      for (low_id = 0; low_id < (1 << SlvWidth); low_id++)
        for (sample = 0; sample < 64; sample++) begin
          pre_id = PrePortWidth'(prefix);
          for (bus = 0; bus < NoBus; bus++) begin
            seed = ((prefix * (1 << SlvWidth) + low_id) * 64 + sample) * NoBus + bus;
            slv_aw[bus] = slv_aw_chan_t'(pattern(seed * 5));
            slv_ar[bus] = slv_ar_chan_t'(pattern(seed * 5 + 1));
            slv_w[bus] = slv_w_chan_t'(pattern(seed * 5 + 2));
            mst_b[bus] = mst_b_chan_t'(pattern(seed * 5 + 3));
            mst_r[bus] = mst_r_chan_t'(pattern(seed * 5 + 4));
            slv_aw[bus].id = slv_id_t'(low_id + bus);
            slv_ar[bus].id = slv_id_t'(low_id + sample + 2*bus);
            // Responses carry independently varied high bits, which must
            // be removed regardless of the currently selected prefix.
            mst_b[bus].id = mst_id_t'(low_id + sample + bus);
            mst_r[bus].id = mst_id_t'(low_id * 3 + sample + bus);
            handshakes = 64'(pattern(seed + 1));
            {slv_aw_v[bus], mst_aw_r[bus], slv_ar_v[bus], mst_ar_r[bus],
             slv_w_v[bus], mst_w_r[bus], mst_b_v[bus], slv_b_r[bus],
             mst_r_v[bus], slv_r_r[bus]} = handshakes[9:0];
          end
          #1ns;

          for (bus = 0; bus < NoBus; bus++) begin
            exp_aw_id = mst_id_t'(
              ((PreWidth == 0) ? 0 : (prefix * (1 << SlvWidth))) +
              int'(slv_aw[bus].id));
            exp_ar_id = mst_id_t'(
              ((PreWidth == 0) ? 0 : (prefix * (1 << SlvWidth))) +
              int'(slv_ar[bus].id));
            if (mst_aw[bus].id !== exp_aw_id ||
                {mst_aw[bus].addr,mst_aw[bus].len,mst_aw[bus].size,
                 mst_aw[bus].burst,mst_aw[bus].lock,mst_aw[bus].cache,
                 mst_aw[bus].prot,mst_aw[bus].qos,mst_aw[bus].region,
                 mst_aw[bus].atop,mst_aw[bus].user} !==
                {slv_aw[bus].addr,slv_aw[bus].len,slv_aw[bus].size,
                 slv_aw[bus].burst,slv_aw[bus].lock,slv_aw[bus].cache,
                 slv_aw[bus].prot,slv_aw[bus].qos,slv_aw[bus].region,
                 slv_aw[bus].atop,slv_aw[bus].user})
              $fatal(1, "Slv=%0d Mst=%0d bus=%0d AW mapping mismatch",
                     SlvWidth, MstWidth, bus);
            checks++;
            if (mst_ar[bus].id !== exp_ar_id ||
                {mst_ar[bus].addr,mst_ar[bus].len,mst_ar[bus].size,
                 mst_ar[bus].burst,mst_ar[bus].lock,mst_ar[bus].cache,
                 mst_ar[bus].prot,mst_ar[bus].qos,mst_ar[bus].region,
                 mst_ar[bus].user} !==
                {slv_ar[bus].addr,slv_ar[bus].len,slv_ar[bus].size,
                 slv_ar[bus].burst,slv_ar[bus].lock,slv_ar[bus].cache,
                 slv_ar[bus].prot,slv_ar[bus].qos,slv_ar[bus].region,
                 slv_ar[bus].user})
              $fatal(1, "Slv=%0d Mst=%0d bus=%0d AR mapping mismatch",
                     SlvWidth, MstWidth, bus);
            checks++;
            if ({mst_w[bus].data,mst_w[bus].strb,mst_w[bus].last,mst_w[bus].user} !==
                {slv_w[bus].data,slv_w[bus].strb,slv_w[bus].last,slv_w[bus].user})
              $fatal(1, "Slv=%0d Mst=%0d bus=%0d W passthrough mismatch",
                     SlvWidth, MstWidth, bus);
            checks++;
            if (slv_b[bus].id !== slv_id_t'(int'(mst_b[bus].id) % (1 << SlvWidth)) ||
                {slv_b[bus].resp,slv_b[bus].user} !==
                {mst_b[bus].resp,mst_b[bus].user})
              $fatal(1, "Slv=%0d Mst=%0d bus=%0d B mapping mismatch",
                     SlvWidth, MstWidth, bus);
            checks++;
            if (slv_r[bus].id !== slv_id_t'(int'(mst_r[bus].id) % (1 << SlvWidth)) ||
                {slv_r[bus].data,slv_r[bus].resp,slv_r[bus].last,slv_r[bus].user} !==
                {mst_r[bus].data,mst_r[bus].resp,mst_r[bus].last,mst_r[bus].user})
              $fatal(1, "Slv=%0d Mst=%0d bus=%0d R mapping mismatch",
                     SlvWidth, MstWidth, bus);
            checks++;
            if ({mst_aw_v[bus],slv_aw_r[bus],mst_ar_v[bus],slv_ar_r[bus],
                 mst_w_v[bus],slv_w_r[bus],slv_b_v[bus],mst_b_r[bus],
                 slv_r_v[bus],mst_r_r[bus]} !==
                {slv_aw_v[bus],mst_aw_r[bus],slv_ar_v[bus],mst_ar_r[bus],
                 slv_w_v[bus],mst_w_r[bus],mst_b_v[bus],slv_b_r[bus],
                 mst_r_v[bus],slv_r_r[bus]})
              $fatal(1, "Slv=%0d Mst=%0d bus=%0d handshake mismatch",
                     SlvWidth, MstWidth, bus);
            checks++;
          end
          scenarios++;
        end
    if (scenarios != (1 << PrePortWidth) * (1 << SlvWidth) * 64 ||
        checks != scenarios * NoBus * 6)
      $fatal(1, "Unexpected AXI ID prepend test count");
    $display("Slv=%0d Mst=%0d buses=%0d scenarios=%0d checks=%0d",
             SlvWidth, MstWidth, NoBus, scenarios, checks);
    done = 1'b1;
  end
endmodule

module tb_axi_id_prepend;
  timeunit 1ns;
  timeprecision 1ps;
  wire d11, d12, d44, d46, d37;
  tb_axi_id_prepend_case #(.SlvWidth(1), .MstWidth(1), .NoBus(1)) i_11(d11);
  tb_axi_id_prepend_case #(.SlvWidth(1), .MstWidth(2), .NoBus(3)) i_12(d12);
  tb_axi_id_prepend_case #(.SlvWidth(4), .MstWidth(4), .NoBus(3)) i_44(d44);
  tb_axi_id_prepend_case #(.SlvWidth(4), .MstWidth(6), .NoBus(3)) i_46(d46);
  tb_axi_id_prepend_case #(.SlvWidth(3), .MstWidth(7), .NoBus(2)) i_37(d37);
  initial begin
    wait (d11 && d12 && d44 && d46 && d37);
    $display("All AXI ID prepend channel mapping checks passed");
    $finish;
  end
  initial begin
    #20us;
    $fatal(1, "AXI ID prepend test timed out");
  end
endmodule
