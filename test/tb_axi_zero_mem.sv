// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51.

// Verify the zero-memory endpoint using ordinary, aligned full-width INCR bursts.
// Nonzero writes to a location are followed by reads of the same location.
// Separate per-ID response scoreboards permit legal inter-ID reordering.
`include "axi/typedef.svh"

module axi_zero_mem_scoreboard #(
  parameter int unsigned DataWidth = 32,
  parameter int unsigned IdWidth = 4
)(output bit done_o);
  timeunit 1ns;
  timeprecision 1ps;
  localparam int Count=48;
  localparam int Phase=24;
  localparam int NumIds=2**IdWidth;
  typedef logic [31:0] addr_t;
  typedef logic [DataWidth-1:0] data_t;
  typedef logic [DataWidth/8-1:0] strb_t;
  typedef logic [IdWidth-1:0] id_t;
  typedef logic [2:0] user_t;
  `AXI_TYPEDEF_ALL(axi,addr_t,id_t,data_t,strb_t,user_t)
  bit clk,rst_n,busy;
  axi_req_t req;
  axi_resp_t resp;
  axi_zero_mem #(.axi_req_t(axi_req_t),.axi_resp_t(axi_resp_t),
                 .AddrWidth(32),.DataWidth(DataWidth),.IdWidth(IdWidth),
                 .NumBanks(1),.BufDepth(1)) dut
    (.clk_i(clk),.rst_ni(rst_n),.busy_o(busy),.axi_req_i(req),.axi_resp_o(resp));

  int unsigned rng=32'h719d5a13+DataWidth*31+IdWidth;
  function automatic int unsigned next_rand();
    rng ^= rng<<13; rng ^= rng>>17; rng ^= rng<<5;
    return rng;
  endfunction
  function automatic int length(int index);
    case(index%8)
      0: return 1;
      1: return 2;
      2: return 3;
      3: return 8;
      4: return 16;
      5: return 17;
      6: return 127;
      default: return 256;
    endcase
  endfunction
  function automatic id_t wid(int index);
    return id_t'(index*3+1);
  endfunction
  function automatic id_t rid(int index);
    return id_t'(index*5+2);
  endfunction
  function automatic axi_aw_chan_t aw_value(int index);
    axi_aw_chan_t x='0;
    x.id=wid(index); x.addr=addr_t'(index*4096);
    x.len=axi_pkg::len_t'(length(index)-1);
    x.size=axi_pkg::size_t'($clog2(DataWidth/8));
    x.burst=axi_pkg::BURST_INCR; x.user=user_t'(index);
    return x;
  endfunction
  function automatic axi_ar_chan_t ar_value(int index);
    axi_ar_chan_t x='0;
    x.id=rid(index); x.addr=addr_t'(index*4096);
    x.len=axi_pkg::len_t'(length(index)-1);
    x.size=axi_pkg::size_t'($clog2(DataWidth/8));
    x.burst=axi_pkg::BURST_INCR; x.user=user_t'(index*3);
    return x;
  endfunction
  function automatic axi_w_chan_t w_value(int index,int beat);
    axi_w_chan_t x='0;
    logic [31:0] pattern=32'hf1234567 ^ (index<<12) ^ beat;
    // Nonzero write data, either full or nonzero partial strobes.
    for(int j=0;j<DataWidth/32;j++) x.data[j*32+:32]=pattern ^ (32'h10101*j);
    x.strb=(beat%3==0) ? strb_t'('1) : strb_t'(1<<(beat%(DataWidth/8)));
    x.last=(beat+1==length(index));
    x.user=user_t'(beat);
    return x;
  endfunction

  typedef struct packed {int index; int remaining;} burst_t;
  burst_t aw_queue[$];
  burst_t read_queues[NumIds][$];
  int b_pending[NumIds];
  int aw_sent, ar_sent, w_index, w_beat, b_received, r_received, write_beats, read_beats;
  int expected_beats, checks, full_w, full_r, raw_reads, busy_cycles, partial_writes;
  int aw_stall,w_stall,ar_stall,b_stall,r_stall,overlap;
  axi_req_t prev_req;
  axi_resp_t prev_resp;
  task automatic check(bit ok,string what);
    checks++;
    if(!ok) $fatal(1,"zero mem DW%0d ID%0d: %s",DataWidth,IdWidth,what);
  endtask
  task automatic cycle_edge();
    #1ns; clk=1; #5ns; clk=0;
  endtask

  initial begin
    burst_t item;
    int id, write_limit, read_limit;
    bit drain;
    req='0; rst_n=0; clk=0;
    #4ns; cycle_edge(); #4ns; cycle_edge(); rst_n=1;
    for(int i=0;i<Count;i++) expected_beats+=length(i);
    for(int cycle=0;cycle<100000;cycle++) begin
      drain=cycle>=80000;
      // First complete Phase writes to nonzero data; then read the exact same
      // addresses. Afterwards both remaining request streams are concurrent.
      write_limit=(r_received<Phase) ? Phase : Count;
      read_limit=(b_received<Phase) ? 0 : ((r_received<Phase) ? Phase : Count);
      if(!prev_req.aw_valid || prev_resp.aw_ready)
        req.aw_valid=(aw_sent<write_limit) && (drain || next_rand()%4!=0);
      if(!prev_req.w_valid || prev_resp.w_ready)
        req.w_valid=(w_index<write_limit) && (drain || next_rand()%3!=0);
      if(!prev_req.ar_valid || prev_resp.ar_ready)
        req.ar_valid=(ar_sent<read_limit) && (drain || next_rand()%4!=0);
      req.aw=aw_value(aw_sent);
      req.w=w_value(w_index,w_beat);
      req.ar=ar_value(ar_sent);
      req.b_ready=drain || (cycle%47>=25 && next_rand()%3!=0);
      req.r_ready=drain || (cycle%29>=12 && next_rand()%3!=0);
      #4ns;
      if(prev_resp.b_valid && !prev_req.b_ready)
        check(resp.b_valid && resp.b===prev_resp.b,"B changed under backpressure");
      if(prev_resp.r_valid && !prev_req.r_ready)
        check(resp.r_valid && resp.r===prev_resp.r,"R changed under backpressure");
      if(req.aw_valid && resp.aw_ready) begin
        aw_queue.push_back('{index:aw_sent,remaining:length(aw_sent)});
        aw_sent++;
      end
      if(req.w_valid && resp.w_ready) begin
        check(aw_queue.size()!=0,"W accepted without prior or same-cycle AW");
        item=aw_queue.pop_front();
        check(item.index==w_index,"W over wrong write burst");
        check(req.w.last==(item.remaining==1),"W last");
        check(req.w.data!='0 && req.w.strb!='0,"nonzero write stimulus");
        partial_writes+=int'(req.w.strb!=strb_t'('1));
        write_beats++;
        if(item.remaining==1) begin
          b_pending[int'(wid(item.index))]++;
          full_w+=int'(length(item.index)==256);
          w_index++; w_beat=0;
        end else begin
          item.remaining--; aw_queue.push_front(item); w_beat++;
        end
      end
      if(req.ar_valid && resp.ar_ready) begin
        if(ar_sent<Phase) check(b_received>=Phase,"read before all initial writes completed");
        read_queues[int'(rid(ar_sent))].push_back('{index:ar_sent,remaining:length(ar_sent)});
        ar_sent++;
      end
      if(resp.b_valid) begin
        id=int'(resp.b.id);
        check(b_pending[id]>0,"B without completed W burst or wrong ID");
        check(resp.b.resp==axi_pkg::RESP_OKAY && resp.b.user=='0,"B response/user");
        if(req.b_ready) begin
          b_pending[id]--; b_received++;
        end
      end
      if(resp.r_valid) begin
        id=int'(resp.r.id);
        check(read_queues[id].size()!=0,"R without accepted AR or wrong ID");
        item=read_queues[id][0];
        check(resp.r.data==='0,"read data not zero");
        check(resp.r.resp==axi_pkg::RESP_OKAY && resp.r.user=='0,"R response/user");
        check(resp.r.last==(item.remaining==1),"R last");
        if(req.r_ready) begin
          item=read_queues[id].pop_front();
          raw_reads+=int'(item.index<Phase);
          if(item.remaining==1) begin
            r_received++;
            full_r+=int'(length(item.index)==256);
          end else begin
            item.remaining--;
            read_queues[id].push_front(item);
          end
          read_beats++;
        end
      end
      aw_stall+=int'(req.aw_valid&&!resp.aw_ready);
      w_stall+=int'(req.w_valid&&!resp.w_ready);
      ar_stall+=int'(req.ar_valid&&!resp.ar_ready);
      b_stall+=int'(resp.b_valid&&!req.b_ready);
      r_stall+=int'(resp.r_valid&&!req.r_ready);
      overlap+=int'(req.aw_valid && req.ar_valid && r_received>=Phase);
      busy_cycles+=int'(busy);
      prev_req=req; prev_resp=resp;
      cycle_edge();
      if(b_received==Count && r_received==Count) begin
        check(aw_sent==Count && ar_sent==Count && w_index==Count,"total bursts");
        check(write_beats==expected_beats && read_beats==expected_beats,"total beats");
        check(aw_queue.size()==0,"write drain");
        for(int i=0;i<NumIds;i++)
          check(read_queues[i].size()==0 && b_pending[i]==0,"per-ID drain");
        check(aw_stall>0 && w_stall>0 && ar_stall>0 && b_stall>0 && r_stall>0,
              "all five channels stalled");
        check(full_w>0 && full_r>0 && overlap>0 && busy_cycles>0 && partial_writes>0,
              "max-burst/concurrent/busy/partial write coverage");
        check(raw_reads==expected_beats/2,"read-after-write beat coverage");
        req='0; req.r_ready=1; req.b_ready=1;
        repeat(12) begin
          #4ns; check(!resp.b_valid && !resp.r_valid && !busy,"unexpected response/busy after drain");
          cycle_edge();
        end
        $display("ZERO DW=%0d ID=%0d checks=%0d writes=%0d reads=%0d W/Rbeats=%0d/%0d RAWbeats=%0d partialW=%0d maxW/R=%0d/%0d stalls=%0d/%0d/%0d/%0d/%0d overlap=%0d busy=%0d",
                 DataWidth,IdWidth,checks,b_received,r_received,write_beats,read_beats,
                 raw_reads,partial_writes,full_w,full_r,aw_stall,w_stall,ar_stall,b_stall,r_stall,
                 overlap,busy_cycles);
        done_o=1;
        break;
      end
    end
    if(!done_o) $fatal(1,"zero mem scoreboard timeout");
  end
endmodule

module tb_axi_zero_mem;
  timeunit 1ns;
  timeprecision 1ps;
  wire [2:0] done;
  axi_zero_mem_scoreboard #(.DataWidth(32),.IdWidth(2)) a(done[0]);
  axi_zero_mem_scoreboard #(.DataWidth(64),.IdWidth(4)) b(done[1]);
  axi_zero_mem_scoreboard #(.DataWidth(128),.IdWidth(3)) c(done[2]);
  initial begin
    wait (&done);
    $display("PASS: three AXI zero memory configurations");
    $finish;
  end
endmodule
