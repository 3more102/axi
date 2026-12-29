// SPDX-License-Identifier: SHL-0.51
// Deterministic field/handshake contract for the struct-based adapter.
`include "axi/typedef.svh"

module tb_axi_lite_to_axi_struct_case #(
  parameter int unsigned DataWidth = 32
) (
  output logic done
);
  timeunit 1ns;
  timeprecision 1ps;

  typedef logic [39:0] addr_t;
  typedef logic [DataWidth-1:0] data_t;
  typedef logic [DataWidth/8-1:0] strb_t;
  typedef logic [4:0] id_t;
  typedef logic [6:0] user_t;
  `AXI_TYPEDEF_ALL(full, addr_t, id_t, data_t, strb_t, user_t)
  `AXI_LITE_TYPEDEF_ALL(lite, addr_t, data_t, strb_t)

  lite_req_t input_req;
  lite_resp_t output_resp;
  full_req_t output_req;
  full_resp_t input_resp;
  axi_pkg::cache_t aw_cache, ar_cache;

  axi_lite_to_axi #(
    .AxiDataWidth(DataWidth),
    .req_lite_t(lite_req_t),
    .resp_lite_t(lite_resp_t),
    .axi_req_t(full_req_t),
    .axi_resp_t(full_resp_t)
  ) i_dut (
    .slv_req_lite_i(input_req),
    .slv_resp_lite_o(output_resp),
    .slv_aw_cache_i(aw_cache),
    .slv_ar_cache_i(ar_cache),
    .mst_req_o(output_req),
    .mst_resp_i(input_resp)
  );

  initial begin
    done = 0;
    for (int unsigned flags = 0; flags < 1024; flags++) begin
      full_req_t expected_req;
      lite_resp_t expected_resp;
      input_req = '0;
      input_resp = '0;
      input_req.aw.addr = addr_t'(40'hc320_160219 ^ (40'(flags) << 28));
      input_req.ar.addr = addr_t'(40'h5a50_bdf013 ^ (40'(flags) << 17));
      input_req.aw.prot = axi_pkg::prot_t'(flags);
      input_req.ar.prot = axi_pkg::prot_t'(flags >> 3);
      input_req.w.data = data_t'(64'hdfa0_1532_94d6_98b7 ^ (64'(flags) << 23));
      input_req.w.strb = strb_t'(flags * 19);
      input_req.aw_valid = flags[0];
      input_req.w_valid = flags[1];
      input_req.ar_valid = flags[2];
      input_req.r_ready = flags[3];
      input_req.b_ready = flags[4];
      input_resp.aw_ready = flags[5];
      input_resp.w_ready = flags[6];
      input_resp.ar_ready = flags[7];
      input_resp.r_valid = flags[8];
      input_resp.b_valid = flags[9];
      input_resp.r.data = data_t'(64'ha53b_1488_20ed_19c3 ^ (64'(flags) << 34));
      input_resp.r.resp = axi_pkg::resp_t'(flags >> 5);
      input_resp.b.resp = axi_pkg::resp_t'(flags >> 7);
      input_resp.r.id = id_t'(flags);
      input_resp.b.id = id_t'(flags >> 3);
      input_resp.r.user = user_t'(flags);
      input_resp.b.user = user_t'(flags >> 3);
      input_resp.r.last = 1'b1;
      aw_cache = axi_pkg::cache_t'(flags >> 2);
      ar_cache = axi_pkg::cache_t'(flags >> 6);

      // Explicit outputs: unused full-AXI fields must be zero for this
      // single-beat converter. The Lite responses omit full-AXI metadata.
      expected_req = '0;
      expected_req.aw.addr = input_req.aw.addr;
      expected_req.aw.prot = input_req.aw.prot;
      expected_req.aw.size = axi_pkg::size_t'(DataWidth == 32 ? 2 : 3);
      expected_req.aw.cache = aw_cache;
      expected_req.aw.burst = axi_pkg::BURST_FIXED;
      expected_req.ar.addr = input_req.ar.addr;
      expected_req.ar.prot = input_req.ar.prot;
      expected_req.ar.size = axi_pkg::size_t'(DataWidth == 32 ? 2 : 3);
      expected_req.ar.cache = ar_cache;
      expected_req.ar.burst = axi_pkg::BURST_FIXED;
      expected_req.w.data = input_req.w.data;
      expected_req.w.strb = input_req.w.strb;
      expected_req.w.last = 1;
      expected_req.aw_valid = input_req.aw_valid;
      expected_req.w_valid = input_req.w_valid;
      expected_req.ar_valid = input_req.ar_valid;
      expected_req.b_ready = input_req.b_ready;
      expected_req.r_ready = input_req.r_ready;
      expected_resp = '0;
      expected_resp.aw_ready = input_resp.aw_ready;
      expected_resp.w_ready = input_resp.w_ready;
      expected_resp.ar_ready = input_resp.ar_ready;
      expected_resp.b_valid = input_resp.b_valid;
      expected_resp.r_valid = input_resp.r_valid;
      expected_resp.b.resp = input_resp.b.resp;
      expected_resp.r.resp = input_resp.r.resp;
      expected_resp.r.data = input_resp.r.data;
      #1ns;
      if (output_req !== expected_req)
        $fatal(1, "Request mismatch width=%0d flags=%0d", DataWidth, flags);
      if (output_resp !== expected_resp)
        $fatal(1, "Response mismatch width=%0d flags=%0d", DataWidth, flags);
      if ($test$plusargs("trace"))
        $display("TRACE %0d %0d %0h %0h", DataWidth, flags, output_req, output_resp);
    end
    $display("PASS width=%0d configurations=1024 comparisons=2048", DataWidth);
    done = 1;
  end
endmodule

module tb_axi_lite_to_axi_struct;
  timeunit 1ns;
  timeprecision 1ps;
  logic done32, done64;
  tb_axi_lite_to_axi_struct_case #(.DataWidth(32)) i_32 (.done(done32));
  tb_axi_lite_to_axi_struct_case #(.DataWidth(64)) i_64 (.done(done64));

  initial begin
    wait(done32 && done64);
    $finish;
  end
endmodule
