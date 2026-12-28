// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51.

// Standalone transaction scoreboard for AXI-Lite mux arbitration and response routing.
// No hierarchical inspection of the DUT; requests and responses are independently queued.
`include "axi/typedef.svh"

module axi_lite_mux_scoreboard #(
  parameter int unsigned Ports = 3,
  parameter int unsigned Depth = 2,
  parameter bit FallThrough = 0,
  parameter logic [4:0] Spill = 5'b00000
)(output bit done_o);
  timeunit 1ns;
  timeprecision 1ps;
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

  localparam int Count = 90;
  bit clk, rst_n;
  req_t [Ports-1:0] req;
  resp_t [Ports-1:0] resp;
  req_t mst_req;
  resp_t mst_resp;
  axi_lite_mux #(
    .aw_chan_t(aw_t), .w_chan_t(w_t), .b_chan_t(b_t), .ar_chan_t(ar_t),
    .r_chan_t(r_t), .axi_req_t(req_t), .axi_resp_t(resp_t),
    .NoSlvPorts(Ports), .MaxTrans(Depth), .FallThrough(FallThrough),
    .SpillAw(Spill[0]), .SpillW(Spill[1]), .SpillB(Spill[2]),
    .SpillAr(Spill[3]), .SpillR(Spill[4])
  ) dut (.clk_i(clk), .rst_ni(rst_n), .slv_reqs_i(req), .slv_resps_o(resp),
         .mst_req_o(mst_req), .mst_resp_i(mst_resp));

  int unsigned rng = 32'h91b793a1 + Ports + Depth*13 + int'(Spill)*127;
  function automatic int unsigned next_rand();
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
  endfunction

  function automatic addr_t token(int port, int index);
    return addr_t'((port+1)*4096 + index*4);
  endfunction
  function automatic aw_t aw_value(int port, int index);
    return '{addr: token(port,index), prot: 3'(port+index)};
  endfunction
  function automatic ar_t ar_value(int port, int index);
    return '{addr: token(port,index), prot: 3'(port+index+3)};
  endfunction
  function automatic w_t w_value(int port, int index);
    return '{data: token(port,index)^32'habc00000, strb: 4'(1+index%15)};
  endfunction
  function automatic b_t b_value(addr_t key);
    return '{resp: 2'((key>>2)%4)};
  endfunction
  function automatic r_t r_value(addr_t key);
    return '{data: key ^ 32'hbeef1234, resp: 2'((key>>3)%4)};
  endfunction
  function automatic int port_of(addr_t key);
    return int'(key>>12)-1;
  endfunction

  int aw_in[Ports], w_in[Ports], ar_in[Ports], b_out[Ports], r_out[Ports];
  int aw_seen[Ports], w_seen[Ports], ar_seen[Ports];
  addr_t aw_pending[$], w_pending[$], b_pending[$], r_pending[$];
  addr_t b_expected[$], r_expected[$];
  req_t prev_mreq;
  resp_t prev_mresp;
  req_t [Ports-1:0] prev_req;
  resp_t [Ports-1:0] prev_resp;
  int checks, aw_total, w_total, ar_total, b_total, r_total;
  int aw_stalls, w_stalls, ar_stalls, b_stalls, r_stalls, contention, early_w;

  task automatic check(bit ok, string label);
    checks++;
    if (!ok) $fatal(1, "mux scoreboard P%0d D%0d S%05b: %s", Ports, Depth, Spill, label);
  endtask

  initial begin
    addr_t key, other;
    int p, aw_compete, b_valids, r_valids;
    bit drain, finished;
    req = '0;
    mst_resp = '0;
    rst_n = 0;
    clk = 0;
    #5ns; clk = 1; #5ns; clk = 0;
    #5ns; clk = 1; #5ns; clk = 0;
    rst_n = 1;
    for (int cycle = 0; cycle < 18000; cycle++) begin
      drain = cycle >= 12000;
      // Ready/valid changes only away from edge. A blocked valid stays asserted.
      for (int i = 0; i < Ports; i++) begin
        if (!prev_req[i].aw_valid || prev_resp[i].aw_ready)
          req[i].aw_valid = aw_in[i] < Count && (drain || cycle<50 || next_rand()%4!=0);
        if (!prev_req[i].w_valid || prev_resp[i].w_ready)
          req[i].w_valid = w_in[i] < Count && (drain || next_rand()%3!=0);
        if (!prev_req[i].ar_valid || prev_resp[i].ar_ready)
          req[i].ar_valid = ar_in[i] < Count && (drain || cycle<50 || next_rand()%4!=0);
        req[i].aw = aw_value(i,aw_in[i]);
        req[i].w = w_value(i,w_in[i]);
        req[i].ar = ar_value(i,ar_in[i]);
        req[i].b_ready = drain || (cycle%19>=5 && next_rand()%3!=0);
        req[i].r_ready = drain || (cycle%23>=6 && next_rand()%3!=0);
      end
      // Force significant independent AW/W and AR stalls in addition to randomized stalls.
      mst_resp.aw_ready = drain || (cycle%17>=7 && next_rand()%3!=0);
      mst_resp.w_ready = drain || (cycle%13>=3 && next_rand()%3!=0);
      mst_resp.ar_ready = drain || (cycle%11>=4 && next_rand()%3!=0);
      if (!prev_mresp.b_valid || prev_mreq.b_ready)
        mst_resp.b_valid = b_pending.size()!=0 && (drain || next_rand()%3!=0);
      if (!prev_mresp.r_valid || prev_mreq.r_ready)
        mst_resp.r_valid = r_pending.size()!=0 && (drain || next_rand()%3!=0);
      mst_resp.b = b_value(b_pending.size()!=0 ? b_pending[0] : '0);
      mst_resp.r = r_value(r_pending.size()!=0 ? r_pending[0] : '0);
      #4ns;

      if (prev_mreq.aw_valid && !prev_mresp.aw_ready)
        check(mst_req.aw_valid && mst_req.aw===prev_mreq.aw,"AW changed under stall");
      if (prev_mreq.w_valid && !prev_mresp.w_ready)
        check(mst_req.w_valid && mst_req.w===prev_mreq.w,"W changed under stall");
      if (prev_mreq.ar_valid && !prev_mresp.ar_ready)
        check(mst_req.ar_valid && mst_req.ar===prev_mreq.ar,"AR changed under stall");
      aw_stalls += int'(mst_req.aw_valid && !mst_resp.aw_ready);
      w_stalls += int'(mst_req.w_valid && !mst_resp.w_ready);
      ar_stalls += int'(mst_req.ar_valid && !mst_resp.ar_ready);
      b_stalls += int'(mst_resp.b_valid && !mst_req.b_ready);
      r_stalls += int'(mst_resp.r_valid && !mst_req.r_ready);
      aw_compete = 0;
      for (int i=0;i<Ports;i++) begin
        aw_compete += int'(req[i].aw_valid);
        if (req[i].aw_valid && resp[i].aw_ready) aw_in[i]++;
        if (req[i].w_valid && resp[i].w_ready) w_in[i]++;
        if (req[i].ar_valid && resp[i].ar_ready) ar_in[i]++;
      end
      contention += int'(aw_compete>1);

      if (mst_req.aw_valid && mst_resp.aw_ready) begin
        p=port_of(mst_req.aw.addr);
        check(p>=0 && p<Ports,"AW unknown source");
        check(mst_req.aw===aw_value(p,aw_seen[p]),"AW payload/order");
        aw_seen[p]++;
        check(aw_seen[p]<=aw_in[p],"AW without accepted source");
        aw_pending.push_back(mst_req.aw.addr);
        aw_total++;
      end
      if (mst_req.w_valid && mst_resp.w_ready) begin
        key=mst_req.w.data^32'habc00000;
        p=port_of(key);
        check(p>=0 && p<Ports,"W unknown source");
        check(mst_req.w===w_value(p,w_seen[p]),"W payload/order");
        w_seen[p]++;
        check(w_seen[p]<=w_in[p],"W without accepted source");
        early_w += int'(w_seen[p]>aw_seen[p]);
        w_pending.push_back(key);
        w_total++;
      end
      if (mst_req.ar_valid && mst_resp.ar_ready) begin
        p=port_of(mst_req.ar.addr);
        check(p>=0 && p<Ports,"AR unknown source");
        check(mst_req.ar===ar_value(p,ar_seen[p]),"AR payload/order");
        ar_seen[p]++;
        check(ar_seen[p]<=ar_in[p],"AR without accepted source");
        r_pending.push_back(mst_req.ar.addr);
        ar_total++;
      end
      while (aw_pending.size()!=0 && w_pending.size()!=0) begin
        key=aw_pending.pop_front();
        other=w_pending.pop_front();
        check(key==other,"AW/W ownership mismatch");
        b_pending.push_back(key);
      end

      if (mst_resp.b_valid && mst_req.b_ready) begin
        check(b_pending.size()!=0,"B master without transaction");
        b_expected.push_back(b_pending.pop_front());
      end
      if (mst_resp.r_valid && mst_req.r_ready) begin
        check(r_pending.size()!=0,"R master without transaction");
        r_expected.push_back(r_pending.pop_front());
      end
      b_valids=0; r_valids=0;
      for (int i=0;i<Ports;i++) begin
        if (prev_resp[i].b_valid && !prev_req[i].b_ready)
          check(resp[i].b_valid && resp[i].b===prev_resp[i].b,"B changed under stall");
        if (prev_resp[i].r_valid && !prev_req[i].r_ready)
          check(resp[i].r_valid && resp[i].r===prev_resp[i].r,"R changed under stall");
        b_valids += int'(resp[i].b_valid);
        r_valids += int'(resp[i].r_valid);
        if (resp[i].b_valid && req[i].b_ready) begin
          check(b_expected.size()!=0,"B delivered without master response");
          key=b_expected.pop_front();
          check(port_of(key)==i && key==token(i,b_out[i]),"B owner/order");
          check(resp[i].b===b_value(key),"B payload");
          b_out[i]++; b_total++;
        end
        if (resp[i].r_valid && req[i].r_ready) begin
          check(r_expected.size()!=0,"R delivered without master response");
          key=r_expected.pop_front();
          check(port_of(key)==i && key==token(i,r_out[i]),"R owner/order");
          check(resp[i].r===r_value(key),"R payload");
          r_out[i]++; r_total++;
        end
      end
      // A single response channel may not fan out a valid response to multiple ports.
      check(b_valids<=1 && r_valids<=1,"response valid fanout");
      prev_mreq=mst_req; prev_mresp=mst_resp; prev_req=req; prev_resp=resp;
      #1ns; clk=1; #5ns; clk=0;

      finished = b_total==Ports*Count && r_total==Ports*Count;
      if (finished) begin
        for (int i=0;i<Ports;i++)
          check(aw_in[i]==Count && w_in[i]==Count && ar_in[i]==Count &&
                aw_seen[i]==Count && w_seen[i]==Count && ar_seen[i]==Count &&
                b_out[i]==Count && r_out[i]==Count,"per-port drain");
        check(aw_pending.size()==0 && w_pending.size()==0 && b_pending.size()==0 &&
              r_pending.size()==0 && b_expected.size()==0 && r_expected.size()==0,
              "outstanding queues after drain");
        check(aw_total==Ports*Count && w_total==Ports*Count && ar_total==Ports*Count,
              "master transaction count");
        check(aw_stalls>0 && w_stalls>0 && ar_stalls>0 && b_stalls>0 && r_stalls>0,
              "all-channel backpressure coverage");
        if (Ports>1) check(contention>0,"contention coverage");
        $display("MUX P=%0d D=%0d F=%0d S=%05b checks=%0d AW/W/AR/B/R=%0d/%0d/%0d/%0d/%0d stalls=%0d/%0d/%0d/%0d/%0d contention=%0d earlyW=%0d",
                 Ports,Depth,FallThrough,Spill,checks,aw_total,w_total,ar_total,b_total,r_total,
                 aw_stalls,w_stalls,ar_stalls,b_stalls,r_stalls,contention,early_w);
        done_o=1;
        break;
      end
    end
    if (!done_o) $fatal(1,"mux scoreboard timeout");
  end
endmodule

module tb_axi_lite_mux;
  timeunit 1ns;
  timeprecision 1ps;
  wire [4:0] done;
  axi_lite_mux_scoreboard #(.Ports(1),.Depth(1),.Spill(5'b11111)) p1(done[0]);
  axi_lite_mux_scoreboard #(.Ports(2),.Depth(1)) p2(done[1]);
  axi_lite_mux_scoreboard #(.Ports(3),.Depth(2),.FallThrough(1)) p3(done[2]);
  axi_lite_mux_scoreboard #(.Ports(3),.Depth(3),.Spill(5'b11111)) p4(done[3]);
  axi_lite_mux_scoreboard #(.Ports(4),.Depth(4),.Spill(5'b01001)) p5(done[4]);
  initial begin
    wait (&done);
    $display("PASS: five AXI-Lite mux configurations");
    $finish;
  end
endmodule
