// =============================================================================
// FILE: rtl/backend_completion.sv
// WHAT: Page 3, top half:
//         "6 result holds: A0 / A1 / A2 / BR / LSU / CSR"
//         "validate + fair arbiter (max 2)"
//         -> "FE ROB completion 0/1", "PRF writes", "IQ wakeup"
//
// -----------------------------------------------------------------------------
// HOLDS
// -----------------------------------------------------------------------------
// One 1-entry register per execution unit.  A finished result sits here
// until the arbiter grants it.  "Extra results wait; never overwrite": the IQ
// only issues to a unit whose hold is FREE this cycle (hold_free_o), so a new
// result can never land on top of a waiting one.
//
// A hold counts as FREE if it is empty OR it is leaving this cycle (granted
// or dropped).  That's the "result space reserved" condition from page 1,
// and it lets a unit issue every cycle when its hold drains every cycle.
//
// -----------------------------------------------------------------------------
// VALIDATE  (all must be true)
// -----------------------------------------------------------------------------
//   live[index].valid                       the instruction is still in flight
//   live[index].tag == result.tag           FULL tag (index + generation) matches
//   !live[index].completed                  never complete twice
//   !(kill && result's branch bit)          "KILL BEFORE writeback/completion/wakeup"
//   if it writes a register:
//     live[index].pdst == result pdst       "pdst == live destination"
//     owner_valid[pdst] && owner[pdst] == result.tag
//                                           only the current owner may write
// A result that FAILS is stale (e.g. its instruction was squashed) and is
// DROPPED: it never reaches the ROB, the PRF or the IQ.
//
// -----------------------------------------------------------------------------
// FAIR ARBITER
// -----------------------------------------------------------------------------
// Round robin over the 6 holds, up to 2 grants per cycle.  A pointer
// remembers where to start looking next time, so no hold can starve.
// Example: pointer = 4, valid holds = {1, 2, 5}
//   look at 4 (no), 5 (yes -> grant 0), 0 (no), 1 (yes -> grant 1), stop
//   next pointer = 2 (one past the last grant)
//
// Grant k drives channel k: completion_k to the ROB, PRF write k, wakeup k.
// There is NO completion-ready signal; the frontend must take it.
// =============================================================================
module backend_completion
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
(
    input  logic              clk_i,
    input  logic              rst_ni,

    input  logic              flush_i,
    input  logic              kill_i,
    input  logic              clear_i,

    // ---- results entering the holds this cycle ----
    input  fu_result_t        alu_res_i [NUM_ALU],
    input  fu_result_t        br_res_i,
    input  fu_result_t        csr_res_i,

    // ---- LSU result handshake (backend_memory_if result_valid / result_ready) ----
    input  logic              lsu_valid_i,
    input  execution_result_t lsu_res_i,
    output logic              lsu_ready_o,

    // ---- what we validate against ----
    input  live_entry_t       live_i        [ROB_ENTRY_COUNT],
    input  logic              owner_valid_i [PHYS_REG_COUNT],
    input  rob_tag_t          owner_i       [PHYS_REG_COUNT],

    // ---- result space, back to the IQ's select ----
    output logic              hold_free_o   [NUM_HOLDS],

    // ---- the 2 authorized broadcasts (completion 0 / 1) ----
    output bcast_t            bcast_o       [NUM_BCAST],
    output execution_result_t comp_o        [NUM_BCAST],

    output logic              holds_empty_o           // testbench / debug
);

    fu_result_t hold_q [NUM_HOLDS];   // the 6 holds
    logic       auth   [NUM_HOLDS];   // passed validation (may be granted)
    logic       drop   [NUM_HOLDS];   // failed validation (throw away)
    logic       grant  [NUM_HOLDS];   // won the arbiter this cycle
    logic       leave  [NUM_HOLDS];   // granted OR dropped -> empty next cycle
    logic [2:0] rr_ptr_q, rr_ptr_d;   // round-robin start pointer (0..5)
    int         g_idx  [NUM_BCAST];   // which hold got grant 0 / grant 1
    logic       g_ok   [NUM_BCAST];   // was grant 0 / grant 1 given

    // =========================================================================
    // 1. VALIDATE each hold
    // =========================================================================
    always_comb begin
        for (int h = 0; h < NUM_HOLDS; h++) begin
            execution_result_t r;
            live_entry_t       L;
            logic              ok;
            r  = hold_q[h].res;
            L  = live_i[r.rob_tag.index];           // look up this result's ROB slot

            ok = rst_ni && !flush_i && hold_q[h].valid &&
                 L.valid && (L.tag == r.rob_tag) && // still live, FULL tag match
                 L.issued && !L.completed &&
                 !(kill_i && L.bb); // authoritative live metadata, not returned flags

            if (r.writeback_valid)
                ok = ok && L.has_dst && (r.writeback_pdst == L.pdst) &&
                     owner_valid_i[r.writeback_pdst] &&
                     (owner_i[r.writeback_pdst] == r.rob_tag);

            auth[h] = ok;
            drop[h] = hold_q[h].valid && !ok;
        end
    end

    // =========================================================================
    // 2. FAIR (ROUND-ROBIN) ARBITER: up to 2 grants
    // =========================================================================
    always_comb begin
        int unsigned h;
        for (int k = 0; k < NUM_BCAST; k++) begin
            g_idx[k] = 0;
            g_ok[k]  = 1'b0;
        end
        for (int i = 0; i < NUM_HOLDS; i++) grant[i] = 1'b0;

        // walk the 6 holds starting at the pointer, wrapping around
        for (int k = 0; k < NUM_HOLDS; k++) begin
            h = (int'(rr_ptr_q) + k) % NUM_HOLDS;
            if (auth[h]) begin
                if (!g_ok[0]) begin
                    g_ok[0] = 1'b1; g_idx[0] = int'(h); grant[h] = 1'b1;
                end else if (!g_ok[1]) begin
                    g_ok[1] = 1'b1; g_idx[1] = int'(h); grant[h] = 1'b1;
                end
            end
        end

        // next time, start one past the last hold we granted
        if (g_ok[1])      rr_ptr_d = 3'((g_idx[1] + 1) % NUM_HOLDS);
        else if (g_ok[0]) rr_ptr_d = 3'((g_idx[0] + 1) % NUM_HOLDS);
        else              rr_ptr_d = rr_ptr_q;
    end

    // =========================================================================
    // 3. BROADCAST OUTPUTS (completion 0 / 1)
    // =========================================================================
    always_comb begin
        for (int k = 0; k < NUM_BCAST; k++) begin
            execution_result_t r;
            r = hold_q[g_idx[k]].res;
            comp_o[k]        = r;                          // shared format, to the ROB
            bcast_o[k].valid = g_ok[k];
            bcast_o[k].tag   = r.rob_tag;
            bcast_o[k].wb    = g_ok[k] && r.writeback_valid;
            bcast_o[k].pdst  = r.writeback_pdst;
            bcast_o[k].value = r.value;
        end
    end

    // =========================================================================
    // 4. FREE / LEAVING
    // =========================================================================
    always_comb begin
        for (int h = 0; h < NUM_HOLDS; h++) begin
            leave[h]       = grant[h] || drop[h];
            hold_free_o[h] = !hold_q[h].valid || leave[h];
        end
        // the LSU may hand us a result only when its hold has room
        lsu_ready_o   = rst_ni && hold_free_o[H_LSU] && !flush_i;
        holds_empty_o = 1'b1;
        for (int h = 0; h < NUM_HOLDS; h++)
            if (hold_q[h].valid) holds_empty_o = 1'b0;
    end

    // =========================================================================
    // 5. HOLD REGISTERS
    // =========================================================================
    // Gather the 6 incoming results into one array in hold order.
    fu_result_t incoming [NUM_HOLDS];
    always_comb begin
        incoming[H_ALU0]      = alu_res_i[0];
        incoming[H_ALU1]      = alu_res_i[1];
        incoming[H_ALU2]      = alu_res_i[2];
        incoming[H_BR]        = br_res_i;
        incoming[H_CSR]       = csr_res_i;
        incoming[H_LSU].valid = lsu_valid_i && lsu_ready_o;   // handshake happened
        incoming[H_LSU].res   = lsu_res_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            for (int h = 0; h < NUM_HOLDS; h++) hold_q[h] <= '0;
            rr_ptr_q <= '0;
        end else if (flush_i) begin
            for (int h = 0; h < NUM_HOLDS; h++) hold_q[h].valid <= 1'b0;
            rr_ptr_q <= '0;
        end else begin
            rr_ptr_q <= rr_ptr_d;
            for (int h = 0; h < NUM_HOLDS; h++) begin
                if (incoming[h].valid) begin
                    // A new result arrives (the hold was free, guaranteed by the IQ).
                    if (kill_i && incoming[h].res.under_unresolved_branch) begin
                        // it was issued on the kill cycle and is wrong-path:
                        // "FU pipes + holds: clear killed"
                        hold_q[h].valid <= 1'b0;
                    end else begin
                        hold_q[h] <= incoming[h];
                        if (clear_i)       // branch resolved correct this cycle
                            hold_q[h].res.under_unresolved_branch <= 1'b0;
                    end
                end else if (leave[h]) begin
                    hold_q[h].valid <= 1'b0;          // granted or dropped
                end else if (clear_i) begin
                    hold_q[h].res.under_unresolved_branch <= 1'b0;   // still waiting
                end
            end
        end
    end

`ifndef SYNTHESIS
    always_ff @(posedge clk_i) if (rst_ni && !flush_i) begin
        for (int h = 0; h < NUM_HOLDS; h++)
            assert (!incoming[h].valid || hold_free_o[h])
                else $error("backend: result hold overwritten before consumption");
    end
`endif

endmodule
