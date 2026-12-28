// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51.

// Standalone scoreboard for ordinary (non-atomic) AXI4 error slave transactions.
// Checks bursts, IDs, response payload/last, flow control and outstanding reset.
`include "axi/typedef.svh"

module axi_err_slv_scoreboard #(
  parameter int unsigned DataWidth = 32,
  parameter int unsigned RespWidth = 64,
  parameter int unsigned Depth = 2,
  parameter bit Filter = 0,
  parameter axi_pkg::resp_t Resp = axi_pkg::RESP_DECERR
)(output bit done_o);
  timeunit 1ns;
  timeprecision 1ps;
  localparam int Count = 72;
  localparam logic [RespWidth-1:0] ResponseData = RespWidth'(80'h1a5b1234feed89abcdef);
  typedef logic [31:0] addr_t;
  typedef logic [3:0] id_t;
  typedef logic [DataWidth-1:0] data_t;
  typedef logic [DataWidth/8-1:0] strb_t;
  typedef logic [2:0] user_t;
  `AXI_TYPEDEF_ALL(axi, addr_t, id_t, data_t, strb_t, user_t)
  typedef struct packed {
    id_t id;
    int unsigned beats;
  } burst_t;

  bit clk, rst_n;
  axi_req_t req;
  axi_resp_t resp;
  axi_err_slv #(
    .AxiIdWidth(4), .axi_req_t(axi_req_t), .axi_resp_t(axi_resp_t),
    .Resp(Resp), .RespWidth(RespWidth), .RespData(ResponseData),
    .ATOPs(Filter), .MaxTrans(Depth)
  ) dut (.clk_i(clk), .rst_ni(rst_n), .slv_req_i(req), .slv_resp_o(resp));

  int unsigned rng = 32'h8f53e42d + DataWidth*13 + RespWidth*17 + Depth*31 + int'(Filter);
  function automatic int unsigned next_rand();
    rng ^= rng<<13;
    rng ^= rng>>17;
    rng ^= rng<<5;
    return rng;
  endfunction

  function automatic int unsigned length(int index);
    case(index%9)
      0: return 1;
      1: return 2;
      2: return 3;
      3: return 4;
      4: return 8;
      5: return 16;
      6: return 17;
      7: return 127;
      default: return 256;
    endcase
  endfunction
  function automatic id_t write_id(int index);
    return id_t'(index*7+3);
  endfunction
  function automatic id_t read_id(int index);
    return id_t'(index*5+1);
  endfunction
  function automatic data_t expected_data();
    data_t out = '0;
    for (int i=0;i<DataWidth;i++)
      if(i<RespWidth) out[i]=ResponseData[i];
    return out;
  endfunction
  function automatic axi_aw_chan_t make_aw(int index);
    axi_aw_chan_t out = '0;
    out.id=write_id(index);
    out.addr=addr_t'(index*4096);
    out.len=axi_pkg::len_t'(length(index)-1);
    out.size=axi_pkg::size_t'($clog2(DataWidth/8));
    out.burst=axi_pkg::BURST_INCR;
    return out;
  endfunction
  function automatic axi_ar_chan_t make_ar(int index);
    axi_ar_chan_t out = '0;
    out.id=read_id(index);
    out.addr=addr_t'(32'h100000+index*4096);
    out.len=axi_pkg::len_t'(length(index+3)-1);
    out.size=axi_pkg::size_t'($clog2(DataWidth/8));
    out.burst=axi_pkg::BURST_INCR;
    return out;
  endfunction
  function automatic axi_w_chan_t make_w(int index, int beat);
    axi_w_chan_t out='0;
    logic [31:0] pattern = 32'h4ba50123 ^ (index<<16) ^ beat;
    out.data=data_t'(pattern);
    out.strb= strb_t'((beat%2==0) ? '1 : 1);
    out.last=beat+1==length(index);
    return out;
  endfunction

  int checks;
  task automatic check(bit ok, string label);
    checks++;
    if (!ok) $fatal(1,"error slave DW%0d RW%0d D%0d F%0d: %s",DataWidth,RespWidth,Depth,Filter,label);
  endtask
  task automatic clock_edge();
    #1ns; clk=1; #5ns; clk=0;
  endtask

  task automatic exercise_reset();
    bit aw_sent, w_sent, ar_sent;
    req='0; rst_n=0; clk=0;
    #4ns; clock_edge();
    #4ns; clock_edge(); rst_n=1;
    // One complete write and an incomplete read, with both responses blocked.
    for (int cycle=0;cycle<100;cycle++) begin
      req.aw=make_aw(0); req.aw_valid=!aw_sent;
      req.w=make_w(0,0); req.w_valid=!w_sent;
      req.ar=make_ar(0); req.ar_valid=!ar_sent;
      #4ns;
      if(req.aw_valid && resp.aw_ready) aw_sent=1;
      if(req.w_valid && resp.w_ready) w_sent=1;
      if(req.ar_valid && resp.ar_ready) ar_sent=1;
      if(aw_sent && w_sent && ar_sent && resp.b_valid && resp.r_valid) begin
        clock_edge();
        break;
      end
      clock_edge();
    end
    check(aw_sent && w_sent && ar_sent && resp.b_valid && resp.r_valid,
          "reset setup did not reach blocked outstanding responses");
    req='0; rst_n=0;
    #4ns; clock_edge();
    #4ns; clock_edge(); rst_n=1;
    req.b_ready=1; req.r_ready=1;
    repeat(10) begin
      #4ns;
      check(!resp.b_valid && !resp.r_valid,"stale response after reset");
      clock_edge();
    end
    req='0;
  endtask

  burst_t writes[$], reads[$];
  id_t completed[$];
  int aw_sent, ar_sent, w_index, w_beat, b_received, r_received, w_beats, r_beats;
  int aw_stall, ar_stall, w_stall, b_stall, r_stall, concurrent, full_r_burst, full_w_burst;
  int w_expected_beats, r_expected_beats;
  axi_req_t prev_req;
  axi_resp_t prev_resp;

  initial begin
    burst_t current;
    id_t id;
    bit drain;
    exercise_reset();
    for (int i=0;i<Count;i++) begin
      w_expected_beats+=length(i);
      r_expected_beats+=length(i+3);
    end
    for (int cycle=0;cycle<100000;cycle++) begin
      drain=cycle>=80000;
      if(!prev_req.aw_valid || prev_resp.aw_ready)
        req.aw_valid=aw_sent<Count && (drain || next_rand()%5!=0);
      if(!prev_req.w_valid || prev_resp.w_ready)
        req.w_valid=w_index<Count && (drain || next_rand()%4!=0);
      if(!prev_req.ar_valid || prev_resp.ar_ready)
        req.ar_valid=ar_sent<Count && (drain || next_rand()%5!=0);
      req.aw=make_aw(aw_sent);
      req.w=make_w(w_index,w_beat);
      req.ar=make_ar(ar_sent);
      req.b_ready=drain || (cycle%37>=22 && next_rand()%3!=0);
      req.r_ready=drain || (cycle%29>=10 && next_rand()%3!=0);
      #4ns;
      if(prev_resp.b_valid && !prev_req.b_ready)
        check(resp.b_valid && resp.b===prev_resp.b,"B changed under stall");
      if(prev_resp.r_valid && !prev_req.r_ready)
        check(resp.r_valid && resp.r===prev_resp.r,"R changed under stall");
      // Process accepted AW before W to permit legal same-cycle AW/W transfer.
      if(req.aw_valid && resp.aw_ready) begin
        writes.push_back('{id:write_id(aw_sent),beats:length(aw_sent)});
        aw_sent++;
      end
      if(req.w_valid && resp.w_ready) begin
        check(writes.size()!=0,"W accepted without AW");
        current=writes.pop_front();
        check(current.id==write_id(w_index),"W consumed wrong AW order");
        check(req.w.last==(current.beats==1),"write burst length");
        if(current.beats==1) begin
          completed.push_back(current.id);
          full_w_burst+=int'(length(w_index)==256);
          w_index++; w_beat=0;
        end else begin
          current.beats--;
          writes.push_front(current);
          w_beat++;
        end
        w_beats++;
      end
      if(req.ar_valid && resp.ar_ready) begin
        reads.push_back('{id:read_id(ar_sent),beats:length(ar_sent+3)});
        ar_sent++;
      end
      if(resp.b_valid) begin
        check(completed.size()!=0,"B without completed W burst");
        check(resp.b.id==completed[0],"B ID");
        check(resp.b.resp==Resp && resp.b.user=='0,"B response/user");
        if(req.b_ready) begin
          id=completed.pop_front();
          check(id==write_id(b_received),"B order");
          b_received++;
        end
      end
      if(resp.r_valid) begin
        check(reads.size()!=0,"R without AR");
        current=reads[0];
        check(resp.r.id==current.id,"R ID");
        check(resp.r.data===expected_data(),"R data extension/truncation");
        check(resp.r.resp==Resp && resp.r.user=='0,"R response/user");
        check(resp.r.last==(current.beats==1),"R last");
        if(req.r_ready) begin
          current=reads.pop_front();
          if(current.beats==1) begin
            check(current.id==read_id(r_received),"R burst order");
            full_r_burst+=int'(length(r_received+3)==256);
            r_received++;
          end else begin
            current.beats--;
            reads.push_front(current);
          end
          r_beats++;
        end
      end
      aw_stall+=int'(req.aw_valid&&!resp.aw_ready);
      ar_stall+=int'(req.ar_valid&&!resp.ar_ready);
      w_stall+=int'(req.w_valid&&!resp.w_ready);
      b_stall+=int'(resp.b_valid&&!req.b_ready);
      r_stall+=int'(resp.r_valid&&!req.r_ready);
      concurrent+=int'(resp.b_valid && resp.r_valid);
      prev_req=req; prev_resp=resp;
      clock_edge();
      if(b_received==Count && r_received==Count) begin
        check(aw_sent==Count && ar_sent==Count && w_index==Count,"total requests");
        check(w_beats==w_expected_beats && r_beats==r_expected_beats,"total beats");
        check(writes.size()==0 && reads.size()==0 && completed.size()==0,"drained queues");
        check(aw_stall>0 && ar_stall>0 && w_stall>0 && b_stall>0 && r_stall>0,
              "all five channels stalled");
        check(concurrent>0 && full_r_burst>0 && full_w_burst>0,"concurrency and 256-beat coverage");
        req='0; req.b_ready=1; req.r_ready=1;
        repeat(10) begin
          #4ns; check(!resp.b_valid && !resp.r_valid,"unexpected response after drain"); clock_edge();
        end
        $display("ERR DW=%0d RW=%0d D=%0d F=%0d RESP=%0d checks=%0d AW/AR/B/R=%0d/%0d/%0d/%0d W/Rbeats=%0d/%0d stalls=%0d/%0d/%0d/%0d/%0d concurrent=%0d maxW/R=%0d/%0d",
                 DataWidth,RespWidth,Depth,Filter,Resp,checks,aw_sent,ar_sent,b_received,r_received,
                 w_beats,r_beats,aw_stall,ar_stall,w_stall,b_stall,r_stall,concurrent,
                 full_w_burst,full_r_burst);
        done_o=1;
        break;
      end
    end
    if(!done_o) $fatal(1,"error slave timeout");
  end
endmodule

module tb_axi_err_slv;
  timeunit 1ns;
  timeprecision 1ps;
  wire [3:0] done;
  axi_err_slv_scoreboard #(.DataWidth(16),.RespWidth(64),.Depth(1)) a(done[0]);
  axi_err_slv_scoreboard #(.DataWidth(64),.RespWidth(8),.Depth(2),
                           .Resp(axi_pkg::RESP_SLVERR)) b(done[1]);
  axi_err_slv_scoreboard #(.DataWidth(128),.RespWidth(80),.Depth(4)) c(done[2]);
  axi_err_slv_scoreboard #(.DataWidth(32),.RespWidth(32),.Depth(3),.Filter(1)) d(done[3]);
  initial begin
    wait (&done);
    $display("PASS: four AXI error slave configurations (non-atomic traffic)");
    $finish;
  end
endmodule
