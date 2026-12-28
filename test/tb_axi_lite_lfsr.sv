// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51.

// Write-side handshake regression: serial shifting blocks W acceptance and
// must not enqueue B responses for an unaccepted, held WVALID.
`include "axi/typedef.svh"

module axi_lite_lfsr_write_scoreboard #(
  parameter int unsigned DataWidth=32,
  parameter bit BlockInitialB=0
)(output bit done_o);
  timeunit 1ns;
  timeprecision 1ps;
  localparam int Count=180;
  typedef logic [31:0] addr_t;
  typedef logic [DataWidth-1:0] data_t;
  typedef logic [DataWidth/8-1:0] strb_t;
  `AXI_LITE_TYPEDEF_AW_CHAN_T(aw_t,addr_t)
  `AXI_LITE_TYPEDEF_W_CHAN_T(w_t,data_t,strb_t)
  `AXI_LITE_TYPEDEF_B_CHAN_T(b_t)
  `AXI_LITE_TYPEDEF_AR_CHAN_T(ar_t,addr_t)
  `AXI_LITE_TYPEDEF_R_CHAN_T(r_t,data_t)
  `AXI_LITE_TYPEDEF_REQ_T(req_t,aw_t,w_t,ar_t)
  `AXI_LITE_TYPEDEF_RESP_T(resp_t,b_t,r_t)
  bit clk,rst_n,w_ser_en,w_ser_in;
  logic w_ser_out;
  req_t req;
  resp_t rsp;
  axi_lite_lfsr #(.DataWidth(DataWidth),.axi_lite_req_t(req_t),.axi_lite_rsp_t(resp_t)) dut (
    .clk_i(clk),.rst_ni(rst_n),.req_i(req),.rsp_o(rsp),
    .w_ser_data_i(w_ser_in),.w_ser_data_o(w_ser_out),.w_ser_en_i(w_ser_en),
    .r_ser_data_i(1'b0),.r_ser_data_o(),.r_ser_en_i(1'b0));

  int unsigned rng=32'h853fac11+DataWidth*13+int'(BlockInitialB)*29;
  function automatic int unsigned next_rand();
    rng ^= rng<<13; rng ^= rng>>17; rng ^= rng<<5;
    return rng;
  endfunction
  function automatic aw_t aw_value(int index);
    return '{addr:addr_t'(index*(DataWidth/8)),prot:3'(index)};
  endfunction
  function automatic w_t w_value(int index);
    w_t x='0;
    logic [31:0] pattern=32'habcd5555 ^ (index*32'h123457);
    for(int j=0;j<DataWidth/32;j++) x.data[j*32+:32]=pattern^(32'h12345678*j);
    x.strb=strb_t'(index%((1<<(DataWidth/8))-1)+1);
    if(index%5==0)x.strb='1;
    return x;
  endfunction

  // Independent bit-level reference for the supported 32/64-bit ordinary
  // compression and serial shift modes. Write strobes mask input byte data.
  data_t state='1;
  function automatic data_t compressed(data_t old,w_t word);
    data_t mixed=old;
    data_t shifted;
    logic feedback_bit;
    for(int j=0;j<DataWidth/8;j++)
      if(word.strb[j]) mixed[j*8+:8]=word.data[j*8+:8];
    if(DataWidth==32)
      feedback_bit=old[DataWidth-1]^old[DataWidth-3]^old[DataWidth-7]^old[DataWidth-8];
    else
      feedback_bit=old[DataWidth-1]^old[DataWidth-2]^old[DataWidth-4]^old[DataWidth-5];
    shifted=old>>1;
    shifted[DataWidth-1]=feedback_bit;
    return shifted^mixed;
  endfunction

  int checks,aw_sent,w_sent,b_received,pending;
  int blocked_w_cycles,serial_cycles,serial_with_b,full_cycles,b_stalls,partial_writes;
  req_t prev_req;
  resp_t prev_rsp;
  task automatic check(bit ok,string label);
    checks++;
    if(!ok)$fatal(1,"AXI-Lite LFSR DW%0d initialBblocked%0d: %s",DataWidth,BlockInitialB,label);
  endtask
  task automatic edge_();
    #1ns;clk=1;#5ns;clk=0;
  endtask

  initial begin
    bit drain,accept;
    req='0;rst_n=0;clk=0;w_ser_en=0;w_ser_in=0;
    #4ns;edge_();#4ns;edge_();rst_n=1;
    for(int cycle=0;cycle<10000;cycle++)begin
      drain=cycle>=8000;
      if(cycle==0)begin
        // Address first, then hold write data during a serial shift.
        req.aw_valid=1;req.w_valid=0;w_ser_en=0;req.b_ready=0;
      end else if(cycle<=5)begin
        req.aw_valid=0;req.w_valid=1;w_ser_en=1;req.b_ready=!BlockInitialB;
      end else if(cycle==6)begin
        req.aw_valid=0;req.w_valid=1;w_ser_en=0;req.b_ready=0;
      end else if(cycle<=10)begin
        // A real B response may remain buffered while shifting resumes.
        req.aw_valid=0;req.w_valid=0;w_ser_en=1;req.b_ready=(cycle>=9);
      end else begin
        w_ser_en=!drain && cycle%29<9;
        if(!prev_req.aw_valid || prev_rsp.aw_ready)
          req.aw_valid=(aw_sent<Count) && (drain || next_rand()%4!=0);
        if(!prev_req.w_valid || prev_rsp.w_ready)
          req.w_valid=(w_sent<aw_sent) && (drain || next_rand()%3!=0);
        req.b_ready=drain || (cycle%19>=10 && next_rand()%3!=0);
      end
      req.aw=aw_value(aw_sent);
      req.w=w_value(w_sent);
      w_ser_in=1'(next_rand());
      #4ns;
      check(w_ser_out===state[0],"write LFSR serial output");
      check(rsp.aw_ready===!w_ser_en,"AW serial gating");
      check(rsp.w_ready===(!w_ser_en && pending<2),"W ready / response capacity");
      // This is a non-fall-through B FIFO: only previous W handshakes
      // authorize BVALID, regardless of serial activity or BREADY.
      check(rsp.b_valid===(pending>0),"B valid without accepted write");
      if(rsp.b_valid)check(rsp.b.resp==axi_pkg::RESP_OKAY,"B response");
      if(prev_rsp.b_valid && !prev_req.b_ready)
        check(rsp.b_valid && rsp.b===prev_rsp.b,"B changed under stall");
      if(w_ser_en)begin
        serial_cycles++;
        blocked_w_cycles+=int'(req.w_valid);
        serial_with_b+=int'(rsp.b_valid);
      end
      full_cycles+=int'(pending==2);
      b_stalls+=int'(rsp.b_valid&&!req.b_ready);
      if(req.aw_valid && rsp.aw_ready)aw_sent++;
      accept=req.w_valid && rsp.w_ready;
      if(accept)begin
        check(w_sent<aw_sent,"W stimulus missing accepted AW");
        w_sent++;pending++;
        partial_writes+=int'(req.w.strb!=strb_t'('1));
      end
      if(rsp.b_valid && req.b_ready)begin
        pending--;b_received++;
      end
      check(pending>=0 && pending<=2 && b_received<=w_sent,"response accounting");
      if(w_ser_en)begin
        state=state>>1;
        state[DataWidth-1]=w_ser_in;
      end else if(accept)begin
        state=compressed(state,req.w);
      end
      prev_req=req;prev_rsp=rsp;
      edge_();
      if(b_received==Count)begin
        check(aw_sent==Count && w_sent==Count && pending==0,"exact drain");
        check(blocked_w_cycles>=5 && serial_with_b>0 && full_cycles>0 &&
              b_stalls>0 && partial_writes>0,"serial/full/stall/partial coverage");
        // Shift the complete final write state, comparing every recorded bit.
        req='0;req.b_ready=1;w_ser_en=1;w_ser_in=0;
        repeat(DataWidth)begin
          #4ns;
          check(w_ser_out===state[0],"final write state serial extraction");
          check(!rsp.b_valid,"extra B after drain");
          state=state>>1;edge_();
        end
        $display("LFSR DW=%0d blockedInitialB=%0d checks=%0d AW/W/B=%0d/%0d/%0d serial=%0d heldW=%0d serialB=%0d full=%0d Bstalls=%0d partial=%0d",
          DataWidth,BlockInitialB,checks,aw_sent,w_sent,b_received,serial_cycles,
          blocked_w_cycles,serial_with_b,full_cycles,b_stalls,partial_writes);
        done_o=1;break;
      end
    end
    if(!done_o)$fatal(1,"AXI-Lite LFSR scoreboard timeout");
  end
endmodule

module tb_axi_lite_lfsr;
  timeunit 1ns;
  timeprecision 1ps;
  wire [3:0] done;
  axi_lite_lfsr_write_scoreboard #(.DataWidth(32),.BlockInitialB(0)) a(done[0]);
  axi_lite_lfsr_write_scoreboard #(.DataWidth(32),.BlockInitialB(1)) b(done[1]);
  axi_lite_lfsr_write_scoreboard #(.DataWidth(64),.BlockInitialB(0)) c(done[2]);
  axi_lite_lfsr_write_scoreboard #(.DataWidth(64),.BlockInitialB(1)) d(done[3]);
  initial begin
    wait(&done);
    $display("PASS: four AXI-Lite LFSR write configurations");
    $finish;
  end
endmodule
