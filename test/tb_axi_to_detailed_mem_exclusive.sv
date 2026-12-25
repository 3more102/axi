// SPDX-License-Identifier: SHL-0.51
`timescale 1ns/1ps
`include "axi/typedef.svh"

module tb_axi_to_detailed_mem_exclusive #(
  parameter bit HideStrb = 1'b0,
  parameter bit SpillB = 1'b0
);
  typedef logic [31:0] addr_t;
  typedef logic [63:0] data_t;
  typedef logic [7:0] strb_t;
  typedef logic [3:0] id_t;
  typedef logic user_t;
  `AXI_TYPEDEF_ALL(axi, addr_t, id_t, data_t, strb_t, user_t)

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  axi_req_t req = '0;
  axi_resp_t rsp;
  logic [1:0] mem_req, mem_rvalid, mem_exokay, mem_err;
  logic [1:0] bank_exokay, bank_error;
  logic [1:0] mem_we, mem_lock;
  addr_t [1:0] mem_addr;
  logic [1:0][31:0] mem_wdata;
  logic [1:0][3:0] mem_strb;
  int checked = 0;

  axi_to_detailed_mem #(
    .axi_req_t(axi_req_t), .axi_resp_t(axi_resp_t),
    .AddrWidth(32), .DataWidth(64), .IdWidth(4), .UserWidth(1),
    .NumBanks(2), .BufDepth(2), .HideStrb(HideStrb), .SpillB(SpillB)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .busy_o(), .axi_req_i(req), .axi_resp_o(rsp),
    .mem_req_o(mem_req), .mem_gnt_i(2'b11), .mem_addr_o(mem_addr),
    .mem_wdata_o(mem_wdata), .mem_strb_o(mem_strb), .mem_atop_o(),
    .mem_lock_o(mem_lock), .mem_we_o(mem_we), .mem_id_o(), .mem_user_o(),
    .mem_cache_o(), .mem_prot_o(), .mem_qos_o(), .mem_region_o(),
    .mem_rvalid_i(mem_rvalid), .mem_rdata_i('0), .mem_err_i(mem_err),
    .mem_exokay_i(mem_exokay)
  );

  // One-cycle ordered response per bank. Each bank independently indicates
  // support for a successful exclusive access or an error.
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      mem_rvalid <= '0;
      mem_exokay <= '0;
      mem_err <= '0;
    end else begin
      mem_rvalid <= mem_req;
      mem_exokay <= mem_req & bank_exokay & mem_lock;
      mem_err <= mem_req & bank_error;
    end
  end

  task automatic run_write(
    input string title, input bit locked, input bit two_beats,
    input strb_t first_strb, input strb_t second_strb,
    input logic [1:0] exclusive_banks, input logic [1:0] error_banks,
    input axi_pkg::resp_t expected
  );
    logic aw_seen, w_seen;
    @(negedge clk);
    bank_exokay = exclusive_banks;
    bank_error = error_banks;
    req.aw_valid = 1;
    req.aw.id = id_t'(checked);
    req.aw.addr = 32'h100;
    req.aw.size = 3'd3;
    req.aw.len = two_beats ? 8'd1 : 8'd0;
    req.aw.burst = axi_pkg::BURST_INCR;
    req.aw.lock = locked;
    req.w_valid = 1;
    req.w.data = 'h1122334455667788;
    req.w.strb = first_strb;
    req.w.last = !two_beats;
    req.b_ready = 0;
    aw_seen = 0;
    w_seen = 0;
    do begin
      @(posedge clk);
      aw_seen |= rsp.aw_ready && req.aw_valid;
      w_seen |= rsp.w_ready && req.w_valid;
      @(negedge clk);
      if (aw_seen) req.aw_valid = 0;
      if (w_seen) req.w_valid = 0;
    end while (!aw_seen || !w_seen);
    if (two_beats) begin
      req.w_valid = 1;
      req.w.last = 1;
      req.w.strb = second_strb;
      do @(posedge clk); while (!rsp.w_ready);
      @(negedge clk);
      req.w_valid = 0;
    end
    // Wait for B while deliberately stalled; verify it remains stable.
    do @(posedge clk); while (!rsp.b_valid);
    for (int n = 0; n < 3; n++) begin
      if (rsp.b.resp !== expected || rsp.b.id !== id_t'(checked))
        $fatal(1, "%s: BRESP=%b expected=%b BID=%h", title, rsp.b.resp, expected, rsp.b.id);
      @(posedge clk);
    end
    @(negedge clk);
    req.b_ready = 1;
    @(posedge clk);
    if (!rsp.b_valid || rsp.b.resp !== expected)
      $fatal(1, "%s: B changed under stall", title);
    @(negedge clk);
    req.b_ready = 0;
    checked++;
    $display("PASS %s", title);
  endtask

  initial begin
    bank_exokay=0; bank_error=0;
    repeat (3) @(posedge clk);
    @(negedge clk); rst_n=1;
    run_write("exclusive zero-only, no support",1,0,8'h00,8'h00,2'b00,2'b00,axi_pkg::RESP_OKAY);
    run_write("locked full write, no support",1,0,8'hff,8'h00,2'b00,2'b00,axi_pkg::RESP_OKAY);
    run_write("exclusive zero-only, support",1,0,8'h00,8'h00,2'b11,2'b00,axi_pkg::RESP_OKAY);
    run_write("exclusive all-zero two-beat",1,1,8'h00,8'h00,2'b11,2'b00,axi_pkg::RESP_OKAY);
    run_write("exclusive zero first",1,1,8'h00,8'hff,2'b11,2'b00,axi_pkg::RESP_EXOKAY);
    run_write("exclusive zero last",1,1,8'hff,8'h00,2'b11,2'b00,axi_pkg::RESP_EXOKAY);
    run_write("exclusive zero plus unsupported bank",1,1,8'h00,8'hff,2'b01,2'b00,axi_pkg::RESP_OKAY);
    run_write("inactive bank neutral",1,0,8'h0f,8'h00,2'b01,2'b00,axi_pkg::RESP_EXOKAY);
    run_write("normal zero-only",0,0,8'h00,8'h00,2'b11,2'b00,axi_pkg::RESP_OKAY);
    run_write("bank error takes precedence",1,1,8'hff,8'h00,2'b11,2'b01,axi_pkg::RESP_SLVERR);
    run_write("next zero-only after error",1,0,8'h00,8'h00,2'b11,2'b00,axi_pkg::RESP_OKAY);
    $display("PASS %0d cases HideStrb=%0d SpillB=%0d",checked,HideStrb,SpillB);
    $finish;
  end
  initial begin
    #100000; $fatal(1,"timeout");
  end
endmodule
