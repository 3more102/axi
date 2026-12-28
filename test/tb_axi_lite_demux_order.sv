// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51.
// SPDX-License-Identifier: SHL-0.51

`include "axi/typedef.svh"

module tb_axi_lite_demux_order_case #(
  parameter bit FallThrough = 1'b0
) (output logic done_o);
  localparam int N = 3;
  typedef logic [31:0] addr_t;
  typedef logic [31:0] data_t;
  typedef logic [3:0] strb_t;
  `AXI_LITE_TYPEDEF_AW_CHAN_T(aw_t, addr_t)
  `AXI_LITE_TYPEDEF_W_CHAN_T(w_t, data_t, strb_t)
  `AXI_LITE_TYPEDEF_B_CHAN_T(b_t)
  `AXI_LITE_TYPEDEF_AR_CHAN_T(ar_t, addr_t)
  `AXI_LITE_TYPEDEF_R_CHAN_T(r_t, data_t)
  `AXI_LITE_TYPEDEF_REQ_T(req_t, aw_t, w_t, ar_t)
  `AXI_LITE_TYPEDEF_RESP_T(resp_t, b_t, r_t)

  logic clk = 0;
  logic rst_n = 0;
  req_t req;
  resp_t resp;
  req_t [N-1:0] out_req;
  resp_t [N-1:0] in_resp;
  logic [1:0] aw_sel, ar_sel;
  int checks = 0, cycles = 0;
  int write_route[$], b_route[$], read_route[$];
  // Unique read payloads identify each target; B response also identifies each target.
  function automatic r_t read_payload(int port);
    return '{data:32'h55aa0000 + 32'(port), resp:axi_pkg::resp_t'(port == 0 ? 0 : port+1)};
  endfunction
  function automatic b_t write_payload(int port);
    return '{resp:axi_pkg::resp_t'(port == 0 ? 0 : port+1)};
  endfunction

  axi_lite_demux #(
    .aw_chan_t(aw_t), .w_chan_t(w_t), .b_chan_t(b_t),
    .ar_chan_t(ar_t), .r_chan_t(r_t), .axi_req_t(req_t), .axi_resp_t(resp_t),
    .NoMstPorts(N), .MaxTrans(3), .FallThrough(FallThrough),
    .SpillAw(0), .SpillAr(0), .SpillW(0), .SpillB(0), .SpillR(0)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .slv_req_i(req),
    .slv_aw_select_i(aw_sel), .slv_ar_select_i(ar_sel), .slv_resp_o(resp),
    .mst_reqs_o(out_req), .mst_resps_i(in_resp)
  );
  always #5 clk = ~clk;

  task automatic check(input bit ok, input string what);
    checks++;
    if (!ok) $fatal(1, "LITE_DEMUX FAIL ft=%0d cycle=%0d %s", FallThrough, cycles, what);
  endtask

  task automatic tick();
    @(posedge clk);
    cycles++;
    @(negedge clk);
  endtask

  // Address and data independently accepted; compare full payload to chosen endpoint.
  task automatic aw(input int port, input bit stall);
    aw_t payload;
    payload = '{addr:32'h1000 + 32'(port)*16, prot:axi_pkg::prot_t'(port)};
    aw_sel = 2'(port);
    req.aw = payload;
    req.aw_valid = 1;
    for (int j=0; j<N; j++) in_resp[j].aw_ready = (j != port || !stall);
    #1;
    for (int j=0; j<N; j++)
      check(out_req[j].aw_valid == (j==port), "AW onehot select");
    check(out_req[port].aw == payload, "AW full payload");
    check(resp.aw_ready == !stall, "AW ready only selected endpoint");
    if (stall) begin
      tick();
      // W is independent of AW acceptance. An issued, stable AW selection can
      // reserve its W route even while the addressed endpoint stalls AW.
      write_route.push_back(port);
      w(32'habcde001, 4'h5, 1);
      in_resp[port].aw_ready = 1;
      #1;
      check(resp.aw_ready && out_req[port].aw_valid && out_req[port].aw == payload,
            "locked AW route and full payload");
      tick();
    end else begin
      tick();
      write_route.push_back(port);
    end
    req.aw_valid = 0;
  endtask

  task automatic w(input data_t value, input strb_t strobe, input bit stall);
    int port;
    w_t payload;
    check(write_route.size()!=0, "test W route exists");
    port = write_route[0];
    payload = '{data:value, strb:strobe};
    req.w = payload;
    req.w_valid = 1;
    for (int j=0; j<N; j++) in_resp[j].w_ready = (j != port || !stall);
    #1;
    for (int j=0; j<N; j++)
      check(out_req[j].w_valid == (j==port), "W follows outstanding AW order");
    check(out_req[port].w == payload, "W full payload");
    check(resp.w_ready == !stall, "W ready follows target only");
    if (stall) begin
      tick();
      in_resp[port].w_ready = 1;
      #1;
      check(resp.w_ready && out_req[port].w_valid && out_req[port].w == payload,
            "held W payload under backpressure");
    end
    tick();
    req.w_valid = 0;
    port = write_route.pop_front();
    b_route.push_back(port);
  endtask

  task automatic ar(input int port, input bit stall);
    ar_t payload;
    payload = '{addr:32'h9000 + 32'(port)*32, prot:axi_pkg::prot_t'(port+1)};
    ar_sel = 2'(port);
    req.ar = payload;
    req.ar_valid = 1;
    for (int j=0; j<N; j++) in_resp[j].ar_ready = (j != port || !stall);
    #1;
    for (int j=0; j<N; j++)
      check(out_req[j].ar_valid == (j==port), "AR onehot select");
    check(out_req[port].ar == payload, "AR full payload");
    check(resp.ar_ready == !stall, "AR ready follows target only");
    if (stall) begin
      tick();
      in_resp[port].ar_ready = 1;
      #1;
      check(resp.ar_ready && out_req[port].ar_valid && out_req[port].ar == payload,
            "held AR under backpressure");
    end
    tick();
    req.ar_valid = 0;
    read_route.push_back(port);
  endtask

  task automatic b_read(input bit stall, input bit head_late);
    int port;
    port = b_route[0];
    // Responses from all later addresses may arrive before the head.
    req.b_ready = 1;
    if (head_late) begin
      in_resp[port].b_valid = 0;
      #1;
      check(!resp.b_valid, "later B cannot overtake head");
      for (int j=0; j<N; j++) if(j!=port) check(!out_req[j].b_ready, "later B blocked");
      tick();
    end
    in_resp[port].b_valid = 1;
    req.b_ready = !stall;
    #1;
    check(resp.b_valid && resp.b == write_payload(port), "ordered B payload");
    for (int j=0; j<N; j++)
      check(out_req[j].b_ready == (j==port && !stall), "B ready only queue head");
    if(stall) begin
      tick();
      req.b_ready = 1;
      #1;
      check(resp.b_valid && resp.b == write_payload(port), "held B under backpressure");
    end
    tick();
    in_resp[port].b_valid = 0;
    port = b_route.pop_front();
    req.b_ready = 0;
  endtask

  task automatic r_read(input bit stall, input bit head_late);
    int port;
    port = read_route[0];
    req.r_ready = 1;
    if(head_late) begin
      in_resp[port].r_valid = 0;
      #1;
      check(!resp.r_valid, "later R cannot overtake head");
      for (int j=0; j<N; j++) if(j!=port) check(!out_req[j].r_ready, "later R blocked");
      tick();
    end
    in_resp[port].r_valid = 1;
    req.r_ready = !stall;
    #1;
    check(resp.r_valid && resp.r == read_payload(port), "ordered R full payload");
    for (int j=0; j<N; j++)
      check(out_req[j].r_ready == (j==port && !stall), "R ready only queue head");
    if(stall) begin
      tick();
      req.r_ready = 1;
      #1;
      check(resp.r_valid && resp.r == read_payload(port), "held R under backpressure");
    end
    tick();
    in_resp[port].r_valid = 0;
    port = read_route.pop_front();
    req.r_ready = 0;
  endtask

  initial begin
    req='0; in_resp='0; aw_sel='0; ar_sel='0; done_o=0;
    repeat(2) tick();
    rst_n=1;
    tick();
    for(int iter=0;iter<24;iter++) begin
      int p0,p1,p2;
      p0=iter%3; p1=(iter+1)%3; p2=(iter+2)%3;
      aw(p0, 1);
      aw(p2, 0);
      aw(p1, 0);
      w(32'h12345000+32'(iter),4'ha,1);
      w(32'h87654000+32'(iter),4'hf,0);
      ar(p1, 1);
      ar(p0, 0);
      ar(p2, 0);
      // Hold the later two valid responses while the head is delayed.
      for(int j=0;j<N;j++) begin
        in_resp[j].b=write_payload(j);
        in_resp[j].r=read_payload(j);
        in_resp[j].b_valid=(j!=p0);
        in_resp[j].r_valid=(j!=p1);
      end
      b_read(1,1);
      r_read(1,1);
      b_read(0,0);
      r_read(0,0);
      b_read(0,0);
      r_read(0,0);
      check(write_route.size()==0 && b_route.size()==0 && read_route.size()==0,
            "scoreboards drained");
      #1;
      check(!resp.b_valid && !resp.r_valid, "no spurious responses after drain");
      tick();
    end
    // Reset while requests are outstanding; downstream endpoints reset too.
    aw(2,0); w(32'hdead1234,4'h3,0); ar(1,0);
    rst_n=0; req='0; in_resp='0;
    write_route.delete(); b_route.delete(); read_route.delete();
    repeat(2) tick();
    rst_n=1;
    #1;
    check(!resp.b_valid && !resp.r_valid, "reset removes old responses");
    tick();
    aw(0,0); w(32'h99112233,4'hf,0); ar(2,0);
    in_resp[0].b=write_payload(0); in_resp[2].r=read_payload(2);
    b_read(0,0); r_read(0,0);
    check(b_route.size()==0 && read_route.size()==0,"post-reset routes drained");
    $display("LITE_DEMUX PASS ft=%0d cycles=%0d checks=%0d",FallThrough,cycles,checks);
    done_o=1;
  end
endmodule

module tb_axi_lite_demux_order;
  logic done0, done1;
  tb_axi_lite_demux_order_case #(.FallThrough(0)) c0(.done_o(done0));
  tb_axi_lite_demux_order_case #(.FallThrough(1)) c1(.done_o(done1));
  initial begin
    wait(done0 && done1);
    $finish;
  end
  initial begin
    #100000;
    $fatal(1,"LITE_DEMUX watchdog");
  end
endmodule
