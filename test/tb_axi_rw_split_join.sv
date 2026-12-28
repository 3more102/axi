// SPDX-License-Identifier: SHL-0.51
`include "axi/typedef.svh"

// Independent routing checks for each module, not just a round trip where
// complementary wiring errors could cancel. All ten active handshakes are
// exhaustively varied with unrelated inactive-channel payloads populated.
module tb_axi_rw_split_join_case #(
  parameter int unsigned AddrWidth = 32,
  parameter int unsigned DataWidth = 32,
  parameter int unsigned IdWidth = 2,
  parameter int unsigned UserWidth = 1
)(output bit done_o);
  timeunit 1ns;
  timeprecision 1ps;
  typedef logic [AddrWidth-1:0] addr_t;
  typedef logic [DataWidth-1:0] data_t;
  typedef logic [DataWidth/8-1:0] strb_t;
  typedef logic [IdWidth-1:0] id_t;
  typedef logic [UserWidth-1:0] user_t;
  `AXI_TYPEDEF_ALL(axi, addr_t, id_t, data_t, strb_t, user_t)

  bit clk;
  always #5 clk=~clk;
  logic rst_n;
  axi_req_t split_in, split_read, split_write;
  axi_resp_t split_out, split_read_rsp, split_write_rsp;
  axi_req_t join_read, join_write, join_out;
  axi_resp_t join_in, join_read_rsp, join_write_rsp;

  axi_rw_split #(.axi_req_t(axi_req_t),.axi_resp_t(axi_resp_t)) i_split (
    .clk_i(clk),.rst_ni(rst_n),
    .slv_req_i(split_in),.slv_resp_o(split_out),
    .mst_read_req_o(split_read),.mst_read_resp_i(split_read_rsp),
    .mst_write_req_o(split_write),.mst_write_resp_i(split_write_rsp)
  );
  axi_rw_join #(.axi_req_t(axi_req_t),.axi_resp_t(axi_resp_t)) i_join (
    .clk_i(clk),.rst_ni(rst_n),
    .slv_read_req_i(join_read),.slv_read_resp_o(join_read_rsp),
    .slv_write_req_i(join_write),.slv_write_resp_o(join_write_rsp),
    .mst_req_o(join_out),.mst_resp_i(join_in)
  );

  int unsigned rng=32'hdd813b42;
  int checks,scenarios;
  int unsigned handshakes[5];
  function automatic int unsigned random_word();
    rng ^= rng<<13; rng ^= rng>>17; rng ^= rng<<5;
    return rng;
  endfunction
  function automatic axi_req_t random_req();
    logic [$bits(axi_req_t)-1:0] bits;
    foreach(bits[i]) begin
      if(i%32==0) void'(random_word());
      bits[i]=rng[i%32];
    end
    return axi_req_t'(bits);
  endfunction
  function automatic axi_resp_t random_rsp();
    logic [$bits(axi_resp_t)-1:0] bits;
    foreach(bits[i]) begin
      if(i%32==0) void'(random_word());
      bits[i]=rng[i%32];
    end
    return axi_resp_t'(bits);
  endfunction
  task automatic check(input bit ok,input string message);
    checks++;
    if(!ok) $fatal(1,"AW=%0d DW=%0d case=%0d: %s",AddrWidth,DataWidth,scenarios,message);
  endtask

  task automatic trial(input logic [9:0] pattern);
    axi_req_t sr,sw,jr;
    axi_resp_t ss,rr,wr;
    split_in=random_req();
    split_read_rsp=random_rsp();
    split_write_rsp=random_rsp();
    join_read=random_req();
    join_write=random_req();
    join_in=random_rsp();

    // All combinations of independent AW, W, B, AR and R valid/ready.
    split_in.aw_valid=pattern[0];split_in.w_valid=pattern[1];
    split_in.b_ready=pattern[2];split_in.ar_valid=pattern[3];split_in.r_ready=pattern[4];
    split_write_rsp.aw_ready=pattern[5];split_write_rsp.w_ready=pattern[6];
    split_write_rsp.b_valid=pattern[7];split_read_rsp.ar_ready=pattern[8];
    split_read_rsp.r_valid=pattern[9];
    split_read_rsp.b_valid=0;split_write_rsp.r_valid=0;

    // Independently drive join on a permuted handshake pattern and unrelated
    // data. Illegal opposite-direction valids must stay low in correct use.
    join_write.aw_valid=pattern[9];join_write.w_valid=pattern[8];
    join_write.b_ready=pattern[7];join_read.ar_valid=pattern[6];join_read.r_ready=pattern[5];
    join_in.aw_ready=pattern[4];join_in.w_ready=pattern[3];
    join_in.b_valid=pattern[2];join_in.ar_ready=pattern[1];join_in.r_valid=pattern[0];
    join_read.aw_valid=0;join_read.w_valid=0;join_write.ar_valid=0;

    // Packed expected structs begin at zero so every unused output bit is
    // checked, not just valid flags. Assign source channels as whole structs.
    sr='0;sw='0;ss='0;jr='0;rr='0;wr='0;
    sr.ar=split_in.ar;sr.ar_valid=split_in.ar_valid;sr.r_ready=split_in.r_ready;
    sw.aw=split_in.aw;sw.aw_valid=split_in.aw_valid;
    sw.w=split_in.w;sw.w_valid=split_in.w_valid;sw.b_ready=split_in.b_ready;
    ss.ar_ready=split_read_rsp.ar_ready;ss.r=split_read_rsp.r;ss.r_valid=split_read_rsp.r_valid;
    ss.aw_ready=split_write_rsp.aw_ready;ss.w_ready=split_write_rsp.w_ready;
    ss.b=split_write_rsp.b;ss.b_valid=split_write_rsp.b_valid;

    jr.aw=join_write.aw;jr.aw_valid=join_write.aw_valid;
    jr.w=join_write.w;jr.w_valid=join_write.w_valid;jr.b_ready=join_write.b_ready;
    jr.ar=join_read.ar;jr.ar_valid=join_read.ar_valid;jr.r_ready=join_read.r_ready;
    rr.r=join_in.r;rr.r_valid=join_in.r_valid;rr.ar_ready=join_in.ar_ready;
    wr.b=join_in.b;wr.b_valid=join_in.b_valid;
    wr.aw_ready=join_in.aw_ready;wr.w_ready=join_in.w_ready;
    #1;
    check(split_read==sr,"split read request/unused write lanes");
    check(split_write==sw,"split write request/unused read lanes");
    check(split_out==ss,"split response selection");
    check(join_out==jr,"join request selection");
    check(join_read_rsp==rr,"join read response/unused write lanes");
    check(join_write_rsp==wr,"join write response/unused read lanes");

    if(split_read.ar_valid&&split_read_rsp.ar_ready) handshakes[0]++;
    if(split_read_rsp.r_valid&&split_read.r_ready) handshakes[1]++;
    if(split_write.aw_valid&&split_write_rsp.aw_ready) handshakes[2]++;
    if(split_write.w_valid&&split_write_rsp.w_ready) handshakes[3]++;
    if(split_write_rsp.b_valid&&split_write.b_ready) handshakes[4]++;
    @(negedge clk);
    scenarios++;
  endtask

  initial begin
    int illegal;
    rst_n=0;split_in='0;split_read_rsp='0;split_write_rsp='0;
    join_read='0;join_write='0;join_in='0;
    repeat(3) @(negedge clk);rst_n=1;
    // Optional separate negative runs exercise actual DUT assertions.
    if($value$plusargs("illegal=%d",illegal)) begin
      case(illegal)
        1: split_read_rsp.b_valid=1;
        2: split_write_rsp.r_valid=1;
        3: join_read.aw_valid=1;
        4: join_read.w_valid=1;
        5: join_write.ar_valid=1;
        default: $fatal(1,"unknown assertion scenario");
      endcase
      repeat(2) @(negedge clk);
      $fatal(1,"DUT failed to reject illegal direction");
    end
    repeat(4) begin
      for(int i=0;i<1024;i++) trial(10'(i));
    end
    for(int i=0;i<5;i++) check(handshakes[i]==1024,"handshake coverage");
    $display("PASS aw=%0d dw=%0d id=%0d user=%0d scenarios=%0d checks=%0d AR=%0d R=%0d AW=%0d W=%0d B=%0d",
             AddrWidth,DataWidth,IdWidth,UserWidth,scenarios,checks,
             handshakes[0],handshakes[1],handshakes[2],handshakes[3],handshakes[4]);
    split_in='0;split_read_rsp='0;split_write_rsp='0;
    join_read='0;join_write='0;join_in='0;
    done_o=1;
  end
endmodule
module tb_axi_rw_split_join;
  timeunit 1ns;
  timeprecision 1ps;
  bit [1:0] done;
  tb_axi_rw_split_join_case #(32,32,2,1) c0(done[0]);
  tb_axi_rw_split_join_case #(48,64,7,5) c1(done[1]);
  initial begin wait(&done);$finish;end
  initial begin #100000;$fatal(1,"watchdog");end
endmodule
