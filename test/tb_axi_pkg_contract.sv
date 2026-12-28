// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51.

// Independent package utility contract tests: compare width helpers to actual
// packed typedefs, and response precedence to the documented rank ordering.
`include "axi/typedef.svh"

module axi_pkg_width_contract #(
  parameter int unsigned AddrWidth=32,
  parameter int unsigned DataWidth=32,
  parameter int unsigned IdWidth=4,
  parameter int unsigned Pattern=0
)(output bit done_o);
  // Use different user types for all five channels so swapping width
  // arguments cannot be hidden by equal widths.
  localparam int AwUser=1+Pattern*7;
  localparam int WUser=3+Pattern*9;
  localparam int BUser=5+Pattern*13;
  localparam int ArUser=9+Pattern*5;
  localparam int RUser=13+Pattern*17;
  typedef logic [AddrWidth-1:0] addr_t;
  typedef logic [DataWidth-1:0] data_t;
  typedef logic [DataWidth/8-1:0] strb_t;
  typedef logic [IdWidth-1:0] id_t;
  typedef logic [AwUser-1:0] aw_user_t;
  typedef logic [WUser-1:0] w_user_t;
  typedef logic [BUser-1:0] b_user_t;
  typedef logic [ArUser-1:0] ar_user_t;
  typedef logic [RUser-1:0] r_user_t;
  `AXI_TYPEDEF_AW_CHAN_T(aw_t,addr_t,id_t,aw_user_t)
  `AXI_TYPEDEF_W_CHAN_T(w_t,data_t,strb_t,w_user_t)
  `AXI_TYPEDEF_B_CHAN_T(b_t,id_t,b_user_t)
  `AXI_TYPEDEF_AR_CHAN_T(ar_t,addr_t,id_t,ar_user_t)
  `AXI_TYPEDEF_R_CHAN_T(r_t,data_t,id_t,r_user_t)
  `AXI_TYPEDEF_REQ_T(req_t,aw_t,w_t,ar_t)
  `AXI_TYPEDEF_RESP_T(rsp_t,b_t,r_t)

  task automatic verify(int unsigned actual,int unsigned expected,string label);
    if(actual!=expected)
      $fatal(1,"width contract ADDR%0d DATA%0d ID%0d pattern%0d %s: helper=%0d typedef=%0d",
        AddrWidth,DataWidth,IdWidth,Pattern,label,actual,expected);
  endtask

  initial begin
    verify(axi_pkg::aw_width(AddrWidth,IdWidth,AwUser),$bits(aw_t),"AW");
    verify(axi_pkg::w_width(DataWidth,WUser),$bits(w_t),"W");
    verify(axi_pkg::b_width(IdWidth,BUser),$bits(b_t),"B");
    verify(axi_pkg::ar_width(AddrWidth,IdWidth,ArUser),$bits(ar_t),"AR");
    verify(axi_pkg::r_width(DataWidth,IdWidth,RUser),$bits(r_t),"R");
    verify(axi_pkg::req_width(AddrWidth,DataWidth,IdWidth,AwUser,ArUser,WUser),
           $bits(req_t),"request");
    verify(axi_pkg::rsp_width(DataWidth,IdWidth,RUser,BUser),$bits(rsp_t),"response");
    done_o=1;
  end
endmodule

module axi_pkg_response_contract(output bit done_o);
  typedef axi_pkg::resp_t resp_t;
  localparam resp_t Order[4]='{
    axi_pkg::RESP_EXOKAY, axi_pkg::RESP_OKAY, axi_pkg::RESP_SLVERR, axi_pkg::RESP_DECERR
  };
  int checks;
  task automatic check(bit ok,string label);
    checks++;
    if(!ok)$fatal(1,"response precedence contract: %s",label);
  endtask

  initial begin
    resp_t a,b,c,fold,expected,reverse_fold;
    int indices[5];
    int maximum;
    for(int i=0;i<4;i++)begin
      a=Order[i];
      check(axi_pkg::resp_precedence(a,a)==a,"idempotence");
      check(axi_pkg::resp_precedence(a,Order[0])==a &&
            axi_pkg::resp_precedence(Order[0],a)==a,"EXOKAY identity");
      for(int j=0;j<4;j++)begin
        b=Order[j];
        expected=Order[i>j?i:j];
        check(axi_pkg::resp_precedence(a,b)==expected,"pair ranking");
        check(axi_pkg::resp_precedence(a,b)==axi_pkg::resp_precedence(b,a),"commutativity");
        for(int k=0;k<4;k++)begin
          c=Order[k];
          check(axi_pkg::resp_precedence(axi_pkg::resp_precedence(a,b),c)==
                axi_pkg::resp_precedence(a,axi_pkg::resp_precedence(b,c)),"associativity");
        end
      end
    end
    // Exhaustively fold every five-response sequence, comparing both orders
    // to the largest rank independently accumulated from the sequence.
    for(int code=0;code<1024;code++)begin
      fold=Order[0];reverse_fold=Order[0];maximum=0;
      for(int pos=0;pos<5;pos++)begin
        indices[pos]=(code>>(2*pos))&3;
        if(indices[pos]>maximum)maximum=indices[pos];
        fold=axi_pkg::resp_precedence(fold,Order[indices[pos]]);
      end
      for(int pos=4;pos>=0;pos--)
        reverse_fold=axi_pkg::resp_precedence(reverse_fold,Order[indices[pos]]);
      check(fold==Order[maximum],"five-response forward fold");
      check(reverse_fold==Order[maximum],"five-response reverse fold");
    end
    $display("RESPONSE checks=%0d pairs=16 triples=64 five_response_sequences=1024",
             checks);
    done_o=1;
  end
endmodule

module tb_axi_pkg_contract;
  localparam int AddrWidths[4]='{1,16,32,64};
  localparam int DataWidths[7]='{8,32,64,128,256,512,1024};
  localparam int IdWidths[4]='{1,4,8,16};
  localparam int Configurations=4*7*4*2;
  wire [Configurations-1:0] widths_done;
  wire responses_done;
  for(genvar a=0;a<4;a++)begin:gen_addr
    for(genvar d=0;d<7;d++)begin:gen_data
      for(genvar i=0;i<4;i++)begin:gen_id
        for(genvar p=0;p<2;p++)begin:gen_pattern
          localparam int Index=((a*7+d)*4+i)*2+p;
          axi_pkg_width_contract #(
            .AddrWidth(AddrWidths[a]),.DataWidth(DataWidths[d]),
            .IdWidth(IdWidths[i]),.Pattern(p)
          ) i_width(widths_done[Index]);
        end
      end
    end
  end
  axi_pkg_response_contract i_response(responses_done);
  initial begin
    wait((&widths_done)&&responses_done);
    $display("WIDTH configs=%0d checks=%0d",Configurations,7*Configurations);
    $display("PASS: AXI package width and response contracts");
    $finish;
  end
endmodule
