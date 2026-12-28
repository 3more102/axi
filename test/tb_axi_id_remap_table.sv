// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License. You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51.

// AI-assisted, independently checked scoreboard for the remap-table interface.
module axi_id_remap_table_scoreboard #(
  parameter int unsigned Entries = 3,
  parameter int unsigned Capacity = 3,
  localparam int unsigned IdWidth = 4,
  localparam int unsigned IdxWidth = cc_pkg::idx_width(Entries)
) (
  output bit done_o
);
  typedef logic [IdWidth-1:0] id_t;
  typedef logic [IdxWidth-1:0] idx_t;

  logic clk = 0, rst_n = 0;
  logic [Entries-1:0] free_entries;
  idx_t free_id, mapped_id, push_slot, pop_slot;
  logic full, exists, exists_full, push, pop;
  id_t push_id, query_id, popped_id;
  int unsigned owner[Entries];
  int unsigned count[Entries];
  int unsigned checks, steps, pushes, pops, same_slot, cross_slot, full_seen, reset_live;
  int unsigned rng = 32'hb18e3257 ^ (Entries << 8) ^ Capacity;

  axi_id_remap_table #(
    .InpIdWidth(IdWidth), .MaxUniqInpIds(Entries), .MaxTxnsPerId(Capacity)
  ) dut (
    .clk_i(clk), .rst_ni(rst_n),
    .free_o(free_entries), .free_oup_id_o(free_id), .full_o(full),
    .push_i(push), .push_inp_id_i(push_id), .push_oup_id_i(push_slot),
    .exists_inp_id_i(query_id), .exists_o(exists), .exists_oup_id_o(mapped_id),
    .exists_full_o(exists_full),
    .pop_i(pop), .pop_oup_id_i(pop_slot), .pop_inp_id_o(popped_id)
  );

  function automatic int unsigned next_random();
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
  endfunction

  function automatic int find_owner(input int unsigned id);
    for (int i = 0; i < Entries; i++) begin
      if (count[i] != 0 && owner[i] == id) return i;
    end
    return -1;
  endfunction

  task automatic verify();
    int lowest;
    int expected;
    lowest = -1;
    for (int i = 0; i < Entries; i++) begin
      if (count[i] == 0 && lowest == -1) lowest = i;
    end
    #1;
    for (int i = 0; i < Entries; i++) begin
      checks++;
      if (free_entries[i] !== (count[i] == 0))
        $fatal(1, "remap free: E=%0d C=%0d step=%0d slot=%0d", Entries, Capacity, steps, i);
    end
    checks++;
    if (full !== (lowest == -1))
      $fatal(1, "remap full: E=%0d C=%0d step=%0d", Entries, Capacity, steps);
    if (lowest != -1) begin
      checks++;
      if (free_id !== idx_t'(lowest)) $fatal(1, "remap lowest free at step=%0d", steps);
    end else full_seen++;

    // Exhaust every lookup ID, including stale IDs in previously freed entries.
    for (int i = 0; i < (1 << IdWidth); i++) begin
      query_id = id_t'(i);
      expected = find_owner(i);
      #1;
      checks++;
      if (exists !== (expected != -1))
        $fatal(1, "remap exists: E=%0d C=%0d step=%0d id=%0d", Entries, Capacity, steps, i);
      if (expected != -1) begin
        checks += 2;
        if (mapped_id !== idx_t'(expected))
          $fatal(1, "remap lookup slot: step=%0d id=%0d", steps, i);
        if (exists_full !== (count[expected] == Capacity))
          $fatal(1, "remap per-ID capacity: step=%0d id=%0d", steps, i);
      end
    end

    // pop_inp_id_o is meaningful only for occupied entries.
    for (int i = 0; i < Entries; i++) begin
      if (count[i] != 0) begin
        pop_slot = idx_t'(i);
        #1;
        checks++;
        if (popped_id !== id_t'(owner[i]))
          $fatal(1, "remap reverse lookup: step=%0d slot=%0d", steps, i);
      end
    end
  endtask

  task automatic step(input int ps, input int unsigned id, input int bs);
    // Every operation is admitted against the previous model state. Never push
    // an existing ID to a different entry or pop an empty entry.
    if (ps >= 0) begin
      if (ps >= Entries || count[ps] >= Capacity ||
          (count[ps] != 0 && owner[ps] != id) ||
          (find_owner(id) != -1 && find_owner(id) != ps))
        $fatal(1, "invalid scoreboard push");
    end
    if (bs >= 0 && (bs >= Entries || count[bs] == 0))
      $fatal(1, "invalid scoreboard pop");
    push = ps >= 0;
    pop = bs >= 0;
    push_slot = idx_t'(ps < 0 ? 0 : ps);
    pop_slot = idx_t'(bs < 0 ? 0 : bs);
    push_id = id_t'(id);
    #1;
    if (bs >= 0) begin
      checks++;
      if (popped_id !== id_t'(owner[bs])) $fatal(1, "remap pop ID before edge");
    end
    clk = 1;
    #1;
    clk = 0;
    push = 0;
    pop = 0;
    if (ps >= 0) begin
      owner[ps] = id;
      count[ps]++;
      pushes++;
    end
    if (bs >= 0) begin
      count[bs]--;
      pops++;
    end
    if (ps >= 0 && bs >= 0) begin
      if (ps == bs) same_slot++;
      else cross_slot++;
    end
    steps++;
    verify();
  endtask

  task automatic reset_table();
    bit live;
    live = 0;
    for (int i = 0; i < Entries; i++) begin
      if (count[i] != 0) live = 1;
      count[i] = 0;
      owner[i] = 0;
    end
    if (live) reset_live++;
    push = 0;
    pop = 0;
    rst_n = 0;
    #1;
    clk = 1;
    #1;
    clk = 0;
    rst_n = 1;
    verify();
  endtask

  initial begin : run
    int ps, bs, start;
    int unsigned id;
    done_o = 0;
    reset_table();
    // Non-lowest explicit slot pushes, every slot and maximal per-ID occupancy.
    for (int i = Entries - 1; i >= 0; i--) step(i, 2*i+1, -1);
    if (Capacity > 1) begin
      // Push and pop the very same occupied slot (net count unchanged).
      for (int i = 0; i < Entries; i++) step(i, 2*i+1, i);
    end
    for (int i = 0; i < Entries; i++) begin
      for (int n = 1; n < Capacity; n++) step(i, 2*i+1, -1);
    end
    for (int i = 0; i < Entries; i++) begin
      for (int n = 0; n < Capacity; n++) step(-1, 0, i);
    end
    if (Entries > 1) begin
      step(0, 0, -1);
      step(Entries-1, 15, 0);
      step(-1, 0, Entries-1);
    end
    step(0, 15, -1);
    reset_table();
    // Fixed-seed legal stress; choose arbitrary free slot and sparse input ID,
    // hold ownership for live IDs, and independently choose valid pop entries.
    for (int trial = 0; trial < 1200; trial++) begin
      ps = -1;
      bs = -1;
      id = next_random() % (1 << IdWidth);
      if ((next_random() & 3) != 0) begin
        ps = find_owner(id);
        if (ps == -1) begin
          start = int'(next_random() % Entries);
          for (int i = 0; i < Entries; i++) begin
            if (ps == -1 && count[(start+i)%Entries] == 0) ps = (start+i)%Entries;
          end
        end else if (count[ps] == Capacity) ps = -1;
      end
      if ((next_random() & 3) != 0) begin
        start = int'(next_random() % Entries);
        for (int i = 0; i < Entries; i++) begin
          if (bs == -1 && count[(start+i)%Entries] != 0) bs = (start+i)%Entries;
        end
      end
      step(ps, id, bs);
      if (trial % 211 == 210) reset_table();
    end
    for (int i = 0; i < Entries; i++) begin
      while (count[i] != 0) step(-1, 0, i);
    end
    if (full_seen == 0 || reset_live == 0 || pushes == 0 || pops == 0 ||
        (Entries > 1 && cross_slot == 0) || (Capacity > 1 && same_slot == 0))
      $fatal(1, "remap coverage witness missing");
    $display("REMAP_TABLE PASS entries=%0d capacity=%0d steps=%0d checks=%0d pushes=%0d pops=%0d same_slot=%0d cross_slot=%0d full_seen=%0d reset_live=%0d",
             Entries, Capacity, steps, checks, pushes, pops, same_slot, cross_slot, full_seen,
             reset_live);
    done_o = 1;
  end
endmodule

module tb_axi_id_remap_table;
  wire [4:0] done;
  axi_id_remap_table_scoreboard #(.Entries(1), .Capacity(1)) c11 (.done_o(done[0]));
  axi_id_remap_table_scoreboard #(.Entries(1), .Capacity(3)) c13 (.done_o(done[1]));
  axi_id_remap_table_scoreboard #(.Entries(3), .Capacity(1)) c31 (.done_o(done[2]));
  axi_id_remap_table_scoreboard #(.Entries(3), .Capacity(3)) c33 (.done_o(done[3]));
  axi_id_remap_table_scoreboard #(.Entries(4), .Capacity(5)) c45 (.done_o(done[4]));
  initial begin
    wait (&done);
    $finish;
  end
endmodule
