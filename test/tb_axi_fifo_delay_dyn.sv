// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51.

// Exact, channel-level timing and payload scoreboard for axi_fifo_delay_dyn.
// Isolated variable-delay samples, then buffered constant-delay backpressure.
// Absolute cycle timestamps avoid reproducing the DUT's modular counter.
`include "axi/typedef.svh"

module axi_fifo_delay_lane_scoreboard #(
  parameter type payload_t = logic,
  parameter int unsigned Depth = 4,
  parameter int unsigned MaxDelay = 16,
  parameter int unsigned Lane = 0
)(
  input logic clk_i, rst_ni,
  output logic valid_o,
  input logic ready_i,
  output logic [$clog2(MaxDelay):0] delay_o,
  output int unsigned token_o,
  input payload_t input_payload_i,
  input logic valid_i,
  output logic ready_o,
  input payload_t output_payload_i,
  output bit done_o
);
  timeunit 1ns;
  timeprecision 1ps;
  typedef struct packed {
    payload_t payload;
    int unsigned eligible_cycle;
  } sample_t;
  sample_t queue[$];

  localparam int Isolated = 34;
  localparam int Count = 264;
  int unsigned rng = 32'h7ef931d3 + Depth*97 + Lane*17 + MaxDelay;
  function automatic int unsigned next_rand();
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return rng;
  endfunction

  int checks, sent, received, input_stalls, output_stalls, max_occupancy, isolated_checks;
  bit held_input;
  task automatic check(bit ok, string label);
    checks++;
    if(!ok) $fatal(1,"delay lane %0d depth%0d max%0d: %s",Lane,Depth,MaxDelay,label);
  endtask

  initial begin
    sample_t item;
    bit expected_valid, expected_ready, accept, retire;
    valid_o=0; ready_o=0; delay_o='0; token_o=0;
    wait(rst_ni);
    for(int unsigned cycle=0;cycle<40000;cycle++) begin
      @(negedge clk_i);
      // No simultaneous deadlines in the variable-delay phase: one admitted item at a time.
      // Constant delay in the stress phase gives strictly ordered deadlines.
      if(!held_input) begin
        token_o=sent;
        if(sent<Isolated) begin
          valid_o=(received==sent);
          delay_o=($clog2(MaxDelay)+1)'((sent*7+Lane*3)%(MaxDelay+1));
        end else if(received>=Isolated) begin
          valid_o=(sent<Count) && (cycle>=30000 || next_rand()%4!=0);
          delay_o=($clog2(MaxDelay)+1)'(1+Lane*3);
        end else begin
          valid_o=0;
        end
      end
      // Deliberate long stalls mixed with randomized ready. Isolated phase always ready.
      ready_o=(received<Isolated || cycle>=30000 ||
               (cycle%31>=11 && next_rand()%3!=0));
      #4ns;
      if(Depth==0) begin
        check(ready_i===ready_o,"bypass ready");
        check(valid_i===valid_o,"bypass valid");
        if(valid_i) check(output_payload_i===input_payload_i,"bypass payload");
      end else begin
        expected_ready=queue.size()<int'(Depth);
        expected_valid=(queue.size()!=0 && queue[0].eligible_cycle<=cycle);
        check(ready_i===expected_ready,"buffer ready/capacity");
        check(valid_i===expected_valid,"output eligibility cycle");
        if(valid_i) begin
          check(queue.size()!=0,"ghost data");
          check(output_payload_i===queue[0].payload,"payload/order");
          if(received<Isolated) begin
            check(queue[0].eligible_cycle==cycle,"isolated delay exact");
            isolated_checks++;
          end
        end
      end
      accept=valid_o && ready_i;
      retire=valid_i && ready_o;
      if(Depth!=0) begin
        if(retire) item=queue.pop_front();
        if(accept) queue.push_back('{payload:input_payload_i,
                                     eligible_cycle:cycle+int'(delay_o)+2});
        if(queue.size()>max_occupancy) max_occupancy=queue.size();
        check(queue.size()<=Depth,"bounded occupancy");
      end
      input_stalls+=int'(valid_o&&!ready_i);
      output_stalls+=int'(valid_i&&!ready_o);
      held_input=valid_o&&!ready_i;
      sent+=int'(accept);
      received+=int'(retire);
      @(posedge clk_i);
      if(received==Count) begin
        check(sent==Count && queue.size()==0,"exact drain");
        check(output_stalls>0 && input_stalls>0,"two-sided stalls");
        if(Depth!=0) begin
          check(max_occupancy==Depth,"full capacity exercised");
          check(isolated_checks==Isolated,"every isolated delay sampled");
        end
        @(negedge clk_i); valid_o=0; ready_o=1;
        repeat(10) begin
          #4ns; check(!valid_i,"unexpected valid after drain"); @(negedge clk_i);
        end
        $display("DELAY lane=%0d depth=%0d max=%0d checks=%0d accepted=%0d retired=%0d isolated=%0d stalls=%0d/%0d occupancy=%0d",
                 Lane,Depth,MaxDelay,checks,sent,received,isolated_checks,
                 input_stalls,output_stalls,max_occupancy);
        done_o=1;
        break;
      end
    end
    if(!done_o) $fatal(1,"delay lane timeout");
  end
endmodule

module axi_fifo_delay_dyn_scoreboard #(
  parameter int unsigned Config = 0,
  parameter int unsigned MaxDelay = 16,
  parameter int unsigned DepthAW = 4,
  parameter int unsigned DepthW = 4,
  parameter int unsigned DepthB = 4,
  parameter int unsigned DepthAR = 4,
  parameter int unsigned DepthR = 4
)(output bit done_o);
  timeunit 1ns;
  timeprecision 1ps;
  typedef logic [31:0] addr_t;
  typedef logic [31:0] data_t;
  typedef logic [3:0] strb_t;
  typedef logic [3:0] id_t;
  typedef logic [2:0] user_t;
  `AXI_TYPEDEF_ALL(axi, addr_t,id_t,data_t,strb_t,user_t)
  bit clk, rst_n;
  logic [$clog2(MaxDelay):0] aw_delay,w_delay,b_delay,ar_delay,r_delay;
  int unsigned aw_token,w_token,b_token,ar_token,r_token;
  axi_req_t slv_req,mst_req;
  axi_resp_t slv_resp,mst_resp;
  wire [4:0] done;
  initial begin
    rst_n=0; clk=0;
    #22ns; rst_n=1;
  end
  always #5ns clk=~clk;

  function automatic axi_aw_chan_t make_aw(int unsigned n);
    axi_aw_chan_t x='0;
    x.addr=addr_t'(32'h10000000+n*4); x.id=id_t'(n*3+1);
    x.size=axi_pkg::size_t'(2); x.burst=axi_pkg::BURST_INCR;
    x.prot=3'(n); x.user=user_t'(n*5);
    return x;
  endfunction
  function automatic axi_ar_chan_t make_ar(int unsigned n);
    axi_ar_chan_t x='0;
    x.addr=addr_t'(32'h20000000+n*4); x.id=id_t'(n*5+3);
    x.size=axi_pkg::size_t'(2); x.burst=axi_pkg::BURST_INCR;
    x.prot=3'(n*3); x.user=user_t'(n+1);
    return x;
  endfunction
  function automatic axi_w_chan_t make_w(int unsigned n);
    axi_w_chan_t x='0;
    x.data=32'habc00000^n; x.strb=strb_t'(1+n%15); x.last=1;
    x.user=user_t'(n*3);
    return x;
  endfunction
  function automatic axi_b_chan_t make_b(int unsigned n);
    axi_b_chan_t x='0;
    x.id=id_t'(n*7+1); x.resp=axi_pkg::resp_t'(n%4); x.user=user_t'(n/3);
    return x;
  endfunction
  function automatic axi_r_chan_t make_r(int unsigned n);
    axi_r_chan_t x='0;
    x.id=id_t'(n*3+2); x.data=32'hface1234^n; x.last=1;
    x.resp=axi_pkg::resp_t'(n%4); x.user=user_t'(n/2);
    return x;
  endfunction
  assign slv_req.aw=make_aw(aw_token);
  assign slv_req.w=make_w(w_token);
  assign slv_req.ar=make_ar(ar_token);
  assign mst_resp.b=make_b(b_token);
  assign mst_resp.r=make_r(r_token);

  axi_fifo_delay_dyn #(
    .aw_chan_t(axi_aw_chan_t), .w_chan_t(axi_w_chan_t), .b_chan_t(axi_b_chan_t),
    .ar_chan_t(axi_ar_chan_t), .r_chan_t(axi_r_chan_t),
    .axi_req_t(axi_req_t), .axi_resp_t(axi_resp_t),
    .DepthAW(DepthAW), .DepthW(DepthW), .DepthB(DepthB), .DepthAR(DepthAR),
    .DepthR(DepthR), .MaxDelay(MaxDelay)
  ) dut (.clk_i(clk),.rst_ni(rst_n),.aw_delay_i(aw_delay),.w_delay_i(w_delay),
         .b_delay_i(b_delay),.ar_delay_i(ar_delay),.r_delay_i(r_delay),
         .slv_req_i(slv_req),.slv_resp_o(slv_resp),.mst_req_o(mst_req),.mst_resp_i(mst_resp));

  axi_fifo_delay_lane_scoreboard #(.payload_t(axi_aw_chan_t),.Depth(DepthAW),.MaxDelay(MaxDelay),.Lane(0)) aw (
    .clk_i(clk),.rst_ni(rst_n),.valid_o(slv_req.aw_valid),.ready_i(slv_resp.aw_ready),
    .delay_o(aw_delay),.token_o(aw_token),.input_payload_i(slv_req.aw),
    .valid_i(mst_req.aw_valid),.ready_o(mst_resp.aw_ready),.output_payload_i(mst_req.aw),.done_o(done[0]));
  axi_fifo_delay_lane_scoreboard #(.payload_t(axi_w_chan_t),.Depth(DepthW),.MaxDelay(MaxDelay),.Lane(1)) w (
    .clk_i(clk),.rst_ni(rst_n),.valid_o(slv_req.w_valid),.ready_i(slv_resp.w_ready),
    .delay_o(w_delay),.token_o(w_token),.input_payload_i(slv_req.w),
    .valid_i(mst_req.w_valid),.ready_o(mst_resp.w_ready),.output_payload_i(mst_req.w),.done_o(done[1]));
  axi_fifo_delay_lane_scoreboard #(.payload_t(axi_b_chan_t),.Depth(DepthB),.MaxDelay(MaxDelay),.Lane(2)) b (
    .clk_i(clk),.rst_ni(rst_n),.valid_o(mst_resp.b_valid),.ready_i(mst_req.b_ready),
    .delay_o(b_delay),.token_o(b_token),.input_payload_i(mst_resp.b),
    .valid_i(slv_resp.b_valid),.ready_o(slv_req.b_ready),.output_payload_i(slv_resp.b),.done_o(done[2]));
  axi_fifo_delay_lane_scoreboard #(.payload_t(axi_ar_chan_t),.Depth(DepthAR),.MaxDelay(MaxDelay),.Lane(3)) ar (
    .clk_i(clk),.rst_ni(rst_n),.valid_o(slv_req.ar_valid),.ready_i(slv_resp.ar_ready),
    .delay_o(ar_delay),.token_o(ar_token),.input_payload_i(slv_req.ar),
    .valid_i(mst_req.ar_valid),.ready_o(mst_resp.ar_ready),.output_payload_i(mst_req.ar),.done_o(done[3]));
  axi_fifo_delay_lane_scoreboard #(.payload_t(axi_r_chan_t),.Depth(DepthR),.MaxDelay(MaxDelay),.Lane(4)) r (
    .clk_i(clk),.rst_ni(rst_n),.valid_o(mst_resp.r_valid),.ready_i(mst_req.r_ready),
    .delay_o(r_delay),.token_o(r_token),.input_payload_i(mst_resp.r),
    .valid_i(slv_resp.r_valid),.ready_o(slv_req.r_ready),.output_payload_i(slv_resp.r),.done_o(done[4]));
  initial begin
    wait (&done);
    $display("CONFIG %0d pass",Config);
    done_o=1;
  end
endmodule

module tb_axi_fifo_delay_dyn;
  timeunit 1ns;
  timeprecision 1ps;
  wire [2:0] done;
  axi_fifo_delay_dyn_scoreboard #(.Config(0),.DepthAW(0),.DepthW(0),.DepthB(0),.DepthAR(0),.DepthR(0)) a(done[0]);
  axi_fifo_delay_dyn_scoreboard #(.Config(1),.DepthAW(1),.DepthW(2),.DepthB(4),.DepthAR(8),.DepthR(1)) b(done[1]);
  axi_fifo_delay_dyn_scoreboard #(.Config(2),.MaxDelay(32),.DepthAW(4),.DepthW(0),.DepthB(2),.DepthAR(0),.DepthR(8)) c(done[2]);
  initial begin
    wait (&done);
    $display("PASS: three AXI dynamic FIFO delay configurations");
    $finish;
  end
endmodule
