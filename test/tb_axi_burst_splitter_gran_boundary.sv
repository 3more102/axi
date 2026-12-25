`include "axi/typedef.svh"
module tb_axi_burst_splitter_gran_boundary;
  timeunit 1ns; timeprecision 1ps;
  import axi_pkg::*;
  typedef logic [31:0] addr_t;
  typedef logic [31:0] data_t;
  typedef logic [3:0] id_t;
  typedef logic [3:0] strb_t;
  typedef logic user_t;
  `AXI_TYPEDEF_ALL(axi, addr_t, id_t, data_t, strb_t, user_t)
  logic clk=0, rst_n=0;
  always #5ns clk=~clk;
  len_t limit;
  axi_req_t s,m;
  axi_resp_t sr,mr;
  axi_burst_splitter_gran #(.MaxReadTxns(2),.MaxWriteTxns(2),.AddrWidth(32),.DataWidth(32),.IdWidth(4),.UserWidth(1),.axi_req_t(axi_req_t),.axi_resp_t(axi_resp_t),.axi_aw_chan_t(axi_aw_chan_t),.axi_w_chan_t(axi_w_chan_t),.axi_b_chan_t(axi_b_chan_t),.axi_ar_chan_t(axi_ar_chan_t),.axi_r_chan_t(axi_r_chan_t)) dut (.clk_i(clk),.rst_ni(rst_n),.len_limit_i(limit),.slv_req_i(s),.slv_resp_o(sr),.mst_req_o(m),.mst_resp_i(mr));
  int rd_left, wr_left, rd_seen, wr_seen, data_seen;
  addr_t rd_addr;
  logic b_pending;
  int n; cache_t cache; burst_t burst; bit allow_split;
  localparam addr_t BASE=32'h1000;
  function automatic int fragment(input int seen);
    return (n-seen < int'(limit)+1) ? n-seen : int'(limit)+1;
  endfunction
  always_comb begin
    mr='0;
    mr.ar_ready=rd_left==0;
    mr.aw_ready=wr_left==0 && !b_pending;
    mr.w_ready=wr_left>0;
    mr.r_valid=rd_left>0;
    mr.r.id=4'h3; mr.r.data=rd_addr; mr.r.last=rd_left==1;
    mr.r.resp=RESP_OKAY;
    mr.b_valid=b_pending; mr.b.id=4'h3; mr.b.resp=RESP_OKAY;
  end
  always @(posedge clk) begin
    if (!rst_n) begin
      rd_left<=0; wr_left<=0; rd_seen<=0; wr_seen<=0; data_seen<=0; b_pending<=0; rd_addr<=0;
    end else begin
      if (m.ar_valid && mr.ar_ready) begin
        if (!allow_split || int'(m.ar.len)+1!=fragment(rd_seen) || m.ar.addr!=BASE+4*rd_seen || m.ar.id!=4'h3 || m.ar.cache!=cache || m.ar.burst!=burst || m.ar.size!=3'd2) $fatal(1,"AR fragment wrong n=%0d seen=%0d",n,rd_seen);
        rd_left<=int'(m.ar.len)+1; rd_seen<=rd_seen+int'(m.ar.len)+1; rd_addr<=m.ar.addr;
      end else if (mr.r_valid && m.r_ready) begin rd_left<=rd_left-1; rd_addr<=rd_addr+4; end
      if (m.aw_valid && mr.aw_ready) begin
        if (!allow_split || int'(m.aw.len)+1!=fragment(wr_seen) || m.aw.addr!=BASE+4*wr_seen || m.aw.id!=4'h3 || m.aw.cache!=cache || m.aw.burst!=burst || m.aw.size!=3'd2) $fatal(1,"AW fragment wrong n=%0d seen=%0d",n,wr_seen);
        wr_left<=int'(m.aw.len)+1; wr_seen<=wr_seen+int'(m.aw.len)+1;
      end
      if (m.w_valid && mr.w_ready) begin
        if (!allow_split || m.w.data!=BASE+4*data_seen || m.w.strb!=4'hf || m.w.last!=(wr_left==1)) $fatal(1,"W fragment wrong");
        wr_left<=wr_left-1; data_seen<=data_seen+1; if (wr_left==1) b_pending<=1;
      end
      if (mr.b_valid && m.b_ready) b_pending<=0;
    end
  end
  task automatic run(input int beats, input int lim, input burst_t b, input cache_t c, input bit ok);
    @(negedge clk); rst_n=0; s='0; n=beats; limit=len_t'(lim); burst=b; cache=c; allow_split=ok;
    repeat (3) @(negedge clk); rst_n=1;
    @(negedge clk); s.ar_valid=1; s.ar.addr=BASE; s.ar.id=4'h3; s.ar.len=len_t'(n-1); s.ar.size=3'd2; s.ar.burst=b; s.ar.cache=c;
    do @(posedge clk); while(!sr.ar_ready);
    @(negedge clk); s.ar_valid=0; s.r_ready=1;
    for(int i=0;i<n;i++) begin
      do @(posedge clk); while(!sr.r_valid);
      if(sr.r.resp!=(ok?RESP_OKAY:RESP_SLVERR) || sr.r.last!=(i==n-1) || sr.r.id!=4'h3 || (ok && sr.r.data!=BASE+4*i)) $fatal(1,"R mismatch beats=%0d index=%0d resp=%0d expected_ok=%0d",n,i,sr.r.resp,ok);
    end
    @(negedge clk); s.r_ready=0;
    if(rd_seen!=(ok?n:0)) $fatal(1,"AR total mismatch");
    s.aw_valid=1; s.aw.addr=BASE; s.aw.id=4'h3; s.aw.len=len_t'(n-1); s.aw.size=3'd2; s.aw.burst=b; s.aw.cache=c;
    do @(posedge clk); while(!sr.aw_ready);
    @(negedge clk); s.aw_valid=0;
    for(int i=0;i<n;i++) begin
      s.w_valid=1; s.w.data=BASE+4*i; s.w.strb=4'hf; s.w.last=(i==n-1);
      do @(posedge clk); while(!sr.w_ready);
      @(negedge clk); s.w_valid=0;
    end
    s.b_ready=1; do @(posedge clk); while(!sr.b_valid);
    if(sr.b.resp!=(ok?RESP_OKAY:RESP_SLVERR) || sr.b.id!=4'h3) $fatal(1,"B mismatch n=%0d response=%0d",n,sr.b.resp);
    @(negedge clk); s.b_ready=0;
    if(wr_seen!=(ok?n:0)||data_seen!=(ok?n:0)) $fatal(1,"AW/W total mismatch");
    $display("PASS AR AW beats=%0d limit=%0d burst=%0d cache=%0d accepted=%0d",n,lim,b,c,ok);
  endtask
  initial begin
    s='0; limit=0;
    run(17,3,BURST_INCR,4'b0000,1);
    run(16,3,BURST_INCR,4'b0000,0);
    run(18,7,BURST_INCR,4'b0000,1);
    run(16,15,BURST_INCR,4'b0000,1);
    run(16,3,BURST_INCR,4'b0010,1);
    run(4,1,BURST_WRAP,4'b0010,0);
    run(16,3,BURST_FIXED,4'b0000,0);
    $display("ALL 14 READ/WRITE cases PASS"); $finish;
  end
  initial begin #100000ns; $fatal(1,"timeout"); end
endmodule
