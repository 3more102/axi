// SPDX-License-Identifier: SHL-0.51
`include "axi/typedef.svh"

// Aligned INCR bursts only. Independently enumerate the cache lines reached
// by each beat, and check ordered invalidations and unrelated channel routing.
module tb_axi_inval_filter_case #(
  parameter int unsigned LineBytes = 16,
  parameter int unsigned Depth = 1
)(output bit done_o);
  typedef logic [31:0] addr_t;
  typedef logic [63:0] data_t;
  typedef logic [7:0] strb_t;
  typedef logic [3:0] id_t;
  typedef logic [2:0] user_t;
  `AXI_TYPEDEF_ALL(axi, addr_t, id_t, data_t, strb_t, user_t)
  typedef struct packed {addr_t addr; bit last;} invalidation_t;
  bit clk;
  always #5 clk=~clk;
  logic rst_n, enable, inval_valid, inval_ready;
  addr_t inval_addr;
  axi_req_t req,mst_req;
  axi_resp_t rsp,mst_rsp;
  axi_inval_filter #(
    .MaxTxns(Depth), .AddrWidth(32), .L1LineWidth(LineBytes),
    .aw_chan_t(axi_aw_chan_t), .req_t(axi_req_t), .resp_t(axi_resp_t)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n), .en_i(enable),
    .slv_req_i(req), .slv_resp_o(rsp),
    .mst_req_o(mst_req), .mst_resp_i(mst_rsp),
    .inval_addr_o(inval_addr), .inval_valid_o(inval_valid), .inval_ready_i(inval_ready)
  );

  invalidation_t expected[$];
  int pending;
  int cycles,checks,aw_accepted,enabled_aw,disabled_aw,completed,inv_count;
  int multi_line,aw_blocked,inv_stalled,concurrent;
  int unsigned rng=32'h84ebd72a;
  function automatic int unsigned random_word();
    rng ^= rng<<13; rng ^= rng>>17; rng ^= rng<<5;
    return rng;
  endfunction
  task automatic check(input bit pass,input string message);
    checks++;
    if(!pass) $fatal(1,"line=%0d depth=%0d cycle=%0d: %s",LineBytes,Depth,cycles,message);
  endtask

  // Reference uses each byte's line number to discover new lines (not
  // the DUT's offset calculation). First result is original AW address.
  task automatic queue_burst(input axi_aw_chan_t aw);
    int unsigned bytes_per_beat, address, line_number, prev_line;
    int start_count;
    invalidation_t item;
    bytes_per_beat=1 << aw.size;
    prev_line='1;
    start_count=expected.size();
    for(int i=0;i<=int'(aw.len);i++) begin
      for(int j=0;j<int'(bytes_per_beat);j++) begin
        address=aw.addr+unsigned'(i)*bytes_per_beat+unsigned'(j);
        line_number=address/LineBytes;
        if(line_number != prev_line) begin
          item.addr=(prev_line=='1) ? aw.addr : line_number*LineBytes;
          item.last=0;
          expected.push_back(item);
          prev_line=line_number;
        end
      end
    end
    item=expected.pop_back();
    item.last=1;
    expected.push_back(item);
    if(expected.size()-start_count>1) multi_line++;
    pending++;
  endtask

  task automatic offer(input bit en,input int unsigned addr,input int unsigned size,
                       input int unsigned beats);
    if(!req.aw_valid) begin
      enable=en;
      req.aw='0;
      req.aw.addr=addr;
      req.aw.id=4'(random_word());
      req.aw.user=3'(random_word());
      req.aw.len=8'(beats-1);
      req.aw.size=3'(size);
      req.aw.burst=axi_pkg::BURST_INCR;
      req.aw.cache=4'(random_word());
      req.aw.qos=4'(random_word());
      req.aw_valid=1;
    end
  endtask

  task automatic step(input bit downstream_ready,input bit ready);
    bit push,pop,full;
    axi_req_t want_req;
    axi_resp_t want_rsp;
    invalidation_t item;
    inval_ready=ready;
    mst_rsp.aw_ready=downstream_ready;

    // Other channels are sampled independently to test transparent routing.
    // This is a signal-level check, not a complete AXI traffic master.
    req.ar=axi_ar_chan_t'({random_word(),random_word(),random_word()});
    req.w=axi_w_chan_t'({random_word(),random_word(),random_word()});
    req.ar_valid=1'(random_word());req.w_valid=1'(random_word());
    req.r_ready=1'(random_word());req.b_ready=1'(random_word());
    mst_rsp.r=axi_r_chan_t'({random_word(),random_word(),random_word()});
    mst_rsp.b=axi_b_chan_t'(random_word());
    mst_rsp.ar_ready=1'(random_word());mst_rsp.w_ready=1'(random_word());
    mst_rsp.r_valid=1'(random_word());mst_rsp.b_valid=1'(random_word());

    full=pending==int'(Depth);
    want_req=req; want_rsp=mst_rsp;
    if(full) begin want_req.aw_valid=0;want_rsp.aw_ready=0;end
    push=req.aw_valid && downstream_ready && !full;
    #1;
    check(mst_req==want_req,"request payload/handshake routing");
    check(rsp==want_rsp,"response payload/handshake routing");
    if(req.aw_valid && full) aw_blocked++;

    if(push) begin
      aw_accepted++;
      if(enable) begin enabled_aw++;queue_burst(req.aw);end
      else disabled_aw++;
    end
    check(inval_valid==(expected.size()!=0),"invalidation valid");
    if(expected.size()!=0) begin
      item=expected[0];
      check(inval_addr==item.addr,"invalidation address/order");
      if(!ready) inv_stalled++;
    end
    pop=(expected.size()!=0)&&ready;
    if(push&&pop) concurrent++;
    @(posedge clk);
    if(pop) begin
      item=expected.pop_front();
      inv_count++;
      if(item.last) begin pending--;completed++;end
    end
    check(pending>=0 && pending<=int'(Depth),"reference burst capacity");
    @(negedge clk);
    cycles++;
    if(push) req.aw_valid=0;
  endtask

  initial begin
    rst_n=0;enable=0;inval_ready=0;req='0;mst_rsp='0;
    repeat(3) @(negedge clk);
    rst_n=1;
    // Force full FIFO with crossing bursts; hold invalidation stalls, then drain.
    repeat(Depth+2) begin offer(1,32'h100+LineBytes-8,3,8);step(1,0);end
    repeat(Depth*12+16) step(1,1);
    // A burst that ends exactly at a line boundary must not invalidate another.
    offer(1,32'h200+LineBytes-8,3,1);step(1,1);
    repeat(5) step(1,1);
    offer(0,32'h300+LineBytes-8,3,10);step(1,1);
    repeat(5) step(1,1);
    repeat(2800) begin
      int unsigned sz, address, beats;
      sz=random_word()%4;
      address=32'h400+((random_word()%512)>>sz<<sz);
      beats=1+(random_word()%16);
      if(random_word()%4!=0) offer(random_word()%5!=0,address,sz,beats);
      step(random_word()%6!=0,random_word()%3!=0);
    end
    while(req.aw_valid || pending>0) step(1,1);
    check(expected.size()==0 && enabled_aw==completed,"conservation");
    check(disabled_aw>0 && multi_line>0 && aw_blocked>0 && inv_stalled>0 && concurrent>0,"coverage");
    $display("PASS line=%0d depth=%0d cycles=%0d checks=%0d accepted=%0d enabled=%0d disabled=%0d completed=%0d invalidations=%0d multi_line=%0d aw_blocked=%0d inv_stalled=%0d concurrent=%0d",
             LineBytes,Depth,cycles,checks,aw_accepted,enabled_aw,disabled_aw,completed,
             inv_count,multi_line,aw_blocked,inv_stalled,concurrent);
    req='0;mst_rsp='0;enable=0;inval_ready=0;done_o=1;
  end
endmodule

module tb_axi_inval_filter;
  bit[3:0] done;
  tb_axi_inval_filter_case #(16,1) c0(done[0]);
  tb_axi_inval_filter_case #(16,3) c1(done[1]);
  tb_axi_inval_filter_case #(32,1) c2(done[2]);
  tb_axi_inval_filter_case #(32,3) c3(done[3]);
  initial begin wait(&done);$finish;end
  initial begin #100000;$fatal(1,"watchdog");end
endmodule
