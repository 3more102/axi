// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Directed, deterministic scoreboard for the demux's per-ID accounting.
// Exercise the documented MaxTrans threshold, including a simultaneous AR push
// and ATOP injection stepping over it, and independently routed pop operations.
module tb_axi_demux_id_counters_case #(
  parameter int unsigned MaxTrans = 4
) (
  output logic done_o
);
  timeunit 1ns;
  timeprecision 1ps;

  localparam int unsigned AxiIdBits = 2;
  localparam int unsigned NoIds = 2**AxiIdBits;
  localparam int unsigned CounterWidth = 3;
  typedef logic [AxiIdBits-1:0] id_t;
  typedef logic [1:0] select_t;

  logic clk, rst_n;
  id_t lookup_id, push_id, inject_id, pop_id;
  select_t lookup_select, push_select;
  logic occupied, full, any_outstanding, push, inject, pop;

  int count [NoIds];
  select_t destination [NoIds];
  int unsigned checks, scenarios;

  axi_demux_id_counters #(
    .AxiIdBits         ( AxiIdBits    ),
    .CounterWidth      ( CounterWidth ),
    .MaxTrans          ( MaxTrans     ),
    .mst_port_select_t ( select_t     )
  ) i_dut (
    .clk_i                        ( clk             ),
    .rst_ni                       ( rst_n           ),
    .lookup_axi_id_i              ( lookup_id       ),
    .lookup_mst_select_o          ( lookup_select   ),
    .lookup_mst_select_occupied_o ( occupied        ),
    .full_o                       ( full            ),
    .push_axi_id_i                ( push_id         ),
    .push_mst_select_i            ( push_select     ),
    .push_i                       ( push            ),
    .inject_axi_id_i              ( inject_id       ),
    .inject_i                     ( inject          ),
    .pop_axi_id_i                 ( pop_id          ),
    .pop_i                        ( pop             ),
    .any_outstanding_trx_o        ( any_outstanding )
  );

  task automatic check_state();
    logic expect_full, expect_any;
    expect_full = 1'b0;
    expect_any = 1'b0;
    for (int i = 0; i < NoIds; i++) begin
      expect_full |= count[i] >= int'(MaxTrans);
      expect_any |= count[i] != 0;
      lookup_id = id_t'(i);
      #1ns;
      if (occupied !== (count[i] != 0)) begin
        $fatal(1, "limit=%0d ID=%0d count=%0d occupied=%b",
               MaxTrans, i, count[i], occupied);
      end
      if ((count[i] != 0) && (lookup_select !== destination[i])) begin
        $fatal(1, "limit=%0d ID=%0d select=%0d expected=%0d",
               MaxTrans, i, lookup_select, destination[i]);
      end
      checks++;
    end
    if (full !== expect_full || any_outstanding !== expect_any) begin
      $fatal(1, "limit=%0d full=%b expected=%b any=%b expected=%b",
             MaxTrans, full, expect_full, any_outstanding, expect_any);
    end
    checks += 2;
  endtask

  task automatic reset_dut();
    clk = 1'b0;
    rst_n = 1'b0;
    push = 1'b0;
    inject = 1'b0;
    pop = 1'b0;
    lookup_id = '0;
    push_id = '0;
    inject_id = '0;
    pop_id = '0;
    push_select = '0;
    for (int i = 0; i < NoIds; i++) begin
      count[i] = 0;
      destination[i] = '0;
    end
    #1ns;
    clk = 1'b1;
    #1ns;
    clk = 1'b0;
    rst_n = 1'b1;
    check_state();
  endtask

  // All three events may happen in one cycle, with independent IDs.
  // -1 denotes no event. The integer model does not mirror the RTL case table.
  task automatic run_cycle(input int p, input int a, input int r);
    push = p >= 0;
    inject = a >= 0;
    pop = r >= 0;
    push_id = id_t'(p);
    inject_id = id_t'(a);
    pop_id = id_t'(r);
    if (p >= 0) begin
      // Change the destination only for a previously unoccupied ID.
      push_select = (count[p] == 0) ? destination[p] + 1'b1 : destination[p];
      destination[p] = push_select;
    end
    if (r >= 0 && count[r] == 0) $fatal(1, "invalid stimulus: empty pop");
    for (int i = 0; i < NoIds; i++) begin
      count[i] += int'(p == i) + int'(a == i) - int'(r == i);
    end
    #1ns;
    clk = 1'b1;
    #1ns;
    clk = 1'b0;
    check_state();
  endtask

  initial begin
    done_o = 1'b0;
    checks = 0;
    scenarios = 0;

    // Enumerate every combination of push/injection/pop IDs and no-event
    // choices, starting below each threshold. Keep one legal outstanding
    // request on non-target IDs so independent response IDs are exercised.
    for (int target = 0; target < NoIds; target++) begin
      for (int initial_count = 0; initial_count < int'(MaxTrans); initial_count++) begin
        for (int p = -1; p < int'(NoIds); p++) begin
          for (int a = -1; a < int'(NoIds); a++) begin
            for (int r = -1; r < int'(NoIds); r++) begin
              // No responses with no earlier request. Do not require a
              // destination-map convention for injection into an empty ID
              // unless the same cycle includes its address push.
              if ((initial_count == 0) &&
                  ((r == target) || ((a == target) && (p != target)))) continue;

              scenarios++;
              reset_dut();
              for (int id = 0; id < NoIds; id++) begin
                repeat ((id == target) ? initial_count : 1) run_cycle(id, -1, -1);
              end
              run_cycle(p, a, r);

              // Drain every ID. This distinguishes an off-by-one error even
              // when another ID initially keeps full/any asserted globally.
              for (int id = 0; id < NoIds; id++) begin
                while (count[id] != 0) run_cycle(-1, -1, id);
              end
              run_cycle(-1, -1, -1);
            end
          end
        end
      end
    end

    // Four target IDs; each zero-count case admits 84 combinations, all
    // positive-count cases admit all 125 combinations. Guard against an
    // accidentally empty enumeration (for example signed/unsigned bounds).
    if (scenarios != NoIds * (84 + (MaxTrans - 1) * 125)) begin
      $fatal(1, "limit=%0d unexpected scenario count: %0d", MaxTrans, scenarios);
    end

    // Reset with live state and then reuse the same ID after it drains.
    reset_dut();
    run_cycle(1, -1, -1);
    run_cycle(-1, -1, 1);
    run_cycle(1, -1, -1);
    reset_dut();
    $display("MaxTrans=%0d: %0d scenarios, %0d scoreboard checks passed",
             MaxTrans, scenarios, checks);
    done_o = 1'b1;
  end
endmodule

module tb_axi_demux_id_counters;
  timeunit 1ns;
  timeprecision 1ps;

  logic [2:0] done;
  tb_axi_demux_id_counters_case #(.MaxTrans(3)) i_limit3 (.done_o(done[0]));
  tb_axi_demux_id_counters_case #(.MaxTrans(4)) i_limit4 (.done_o(done[1]));
  tb_axi_demux_id_counters_case #(.MaxTrans(7)) i_limit7 (.done_o(done[2]));

  initial begin
    wait (&done);
    $display("All demux ID counter scenarios passed");
    $finish;
  end

  initial begin
    #2ms;
    $fatal(1, "demux ID counter test timed out");
  end
endmodule
