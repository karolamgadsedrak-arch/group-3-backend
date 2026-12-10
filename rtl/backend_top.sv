// =============================================================================
// FILE: rtl/backend_top.sv
// WHAT: The backend's top level.  Instantiates every block from page 1 of
//       the sketch, wires them together, and contains the RECOVERY CONTROL
//       (branch resolve-once register + kill / clear / flush signals).
//
// Page 1 of the sketch, as wired in this file:
//
//   FRONTEND --(2 renamed uops + tags)--> [backend_iq: dispatch + capture] <-- [backend_prf]
//                                                  |
//                                   CENTRALIZED IQ (16 entries)
//                                                  |
//                                     global oldest-ready select
//            |         |         |               |                      |
//          ALU0      ALU1      ALU2     branch / CSR control     memory issue -> LSU
//            |         |         |          |          |                |
//          [hold]    [hold]    [hold]     [hold]     [hold]           [hold]
//            A0        A1        A2         BR        CSR              LSU
//                          \______ validate + fair arbiter (max 2) ______/
//                                    |               |             |
//                           FE ROB completion   PRF writes     IQ wakeup
//
// The external ports are the three SHARED interfaces from common/:
//   fe  : frontend_backend_if.backend   (dispatch in, completions + resolve out)
//   mem : backend_memory_if.backend     (memory uops out, LSU results in)
//   acc : csr_accelerator_if.csr        (accelerator CSRs out, done/error in)
//
// -----------------------------------------------------------------------------
// RECOVERY CONTROL  (page 3 + page 4 "reset / recovery controller")
// -----------------------------------------------------------------------------
// Cycle t   : the branch unit computes "actual next PC" and compares it to
//             predicted_next_pc.  We REGISTER that answer at the end of t.
// Cycle t+1 : the registered answer is broadcast ONCE:
//               fe.branch_resolve_valid = 1
//               fe.branch_mispredict    = 1 if wrong
//               fe.branch_result_tag / branch_result_pc
//             During t+1:
//               * dispatch_accept_count is forced to 0 (the interface asserts this)
//               * mispredict -> "kill" = 1  -> every block throws away everything
//                                             with branch bit = 1
//               * correct    -> "clear" = 1 -> every block sets branch bit = 0
//             The frontend does its own kill/restore at the SAME clock edge.
//
// "KILL BEFORE writeback / completion / wakeup": the kill signal goes into
// the completion stage's validation in the same cycle, so a killed result can
// never be granted on the very cycle it is being killed.
//
// FULL FLUSH: the sketch says "general full-flush request needs agreed
// interface hook".  There is no such signal in the shared interface yet, so it
// is a plain input port flush_i.  Tie it to 0 until the group agrees on one.
// =============================================================================
module backend_top
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
(
    input  logic clk_i,
    input  logic rst_ni,                        // active-LOW reset
    input  logic flush_i,                       // full-flush hook (tie to 0 for now)

    frontend_backend_if.backend fe,
    backend_memory_if.backend   mem,
    csr_accelerator_if.csr      acc
);

    // =========================================================================
    // 1. RECOVERY CONTROL SIGNALS
    // =========================================================================
    // The registered branch resolution (filled in at the bottom of this file).
    logic            resolve_valid_q;        // 1 for exactly one cycle per branch
    logic            resolve_mispredict_q;   // was it wrong?
    rob_tag_t        resolve_tag_q;          // which branch
    logic [XLEN-1:0] resolve_pc_q;           // the correct next PC

    logic kill;            // mispredict this cycle: squash branch-bit = 1
    logic clear;           // correct prediction this cycle: clear branch bits
    logic block_dispatch;  // don't accept new uops this cycle

    assign kill           = resolve_valid_q &&  resolve_mispredict_q && !flush_i;
    assign clear          = resolve_valid_q && !resolve_mispredict_q && !flush_i;
    assign block_dispatch = resolve_valid_q || flush_i;

    // Branch resolution goes straight out to the frontend.
    assign fe.branch_resolve_valid = rst_ni && !flush_i && resolve_valid_q;
    assign fe.branch_mispredict    = fe.branch_resolve_valid && resolve_mispredict_q;
    assign fe.branch_result_tag    = resolve_tag_q;
    assign fe.branch_result_pc     = resolve_pc_q;

    // =========================================================================
    // 2. INTERNAL WIRES
    // =========================================================================
    // PRF read ports (driven by the IQ at dispatch)
    phys_reg_t        prf_raddr  [NUM_RPORTS];
    logic [XLEN-1:0]  prf_rdata  [NUM_RPORTS];
    logic             prf_rready [NUM_RPORTS];
    rob_tag_t         prf_rowner [NUM_RPORTS];

    // PRF scoreboard owner view (used by the completion stage to validate writebacks)
    logic             owner_valid[PHYS_REG_COUNT];
    rob_tag_t         owner      [PHYS_REG_COUNT];

    alloc_t            alloc [2];                 // dispatch allocations
    bcast_t            bcast [NUM_BCAST];         // the 2 authorized broadcasts
    execution_result_t comp  [NUM_BCAST];         // same 2 results, in the shared format
    live_entry_t       live  [ROB_ENTRY_COUNT];   // live table contents
    issue_pkt_t        issue_events [NUM_ISSUE];
    logic              csr_ready;
    logic              mem_pending_q, mem_poison_q;
    rob_tag_t          mem_tag_q;
    logic              mem_request_fire, mem_response_fire, lsu_expected;
    logic              lsu_capture_ready, lsu_capture_valid;

    logic             hold_free [NUM_HOLDS];      // "result space reserved" per hold
    logic             alu_free  [NUM_ALU];

    // Issue packets leaving the IQ, and results leaving the execution units
    issue_pkt_t       alu_issue [NUM_ALU];
    issue_pkt_t       brcsr_issue;                // the shared branch/CSR port
    issue_pkt_t       br_issue, csr_issue;        // same port, split by uop type
    issue_pkt_t       mem_issue;
    fu_result_t       alu_res   [NUM_ALU];
    fu_result_t       br_res, csr_res;

    // Branch unit's (unregistered) resolution
    logic             br_resolve_valid, br_mispredict;
    logic [XLEN-1:0]  br_actual_pc;

    // Debug / testbench visibility
    logic [IQ_CNT_W-1:0] iq_occupancy;
    logic                holds_empty;

    // An ALU may issue only if its hold has room this cycle.
    assign alu_free[0] = hold_free[H_ALU0];
    assign alu_free[1] = hold_free[H_ALU1];
    assign alu_free[2] = hold_free[H_ALU2];

    // =========================================================================
    // 3. PRF + SCOREBOARD   ("PRF 64 x 32 / 4R + 2W, ready[64] + producer owner")
    // =========================================================================
    backend_prf u_prf (
        .clk_i, .rst_ni,                  // ".clk_i" alone = connect to the same-named signal
        .flush_i,
        .kill_i        (kill),
        .clear_i       (clear),
        .raddr_i       (prf_raddr),
        .rdata_o       (prf_rdata),
        .rready_o      (prf_rready),
        .rowner_o      (prf_rowner),
        .wr_i          (bcast),           // the 2 authorized broadcasts are the 2 write ports
        .alloc_i       (alloc),
        .owner_valid_o (owner_valid),
        .owner_o       (owner)
    );

    // =========================================================================
    // 4. LIVE TABLE   ("live[ROB index] keeps full tag until retire or squash")
    // =========================================================================
    backend_live_table u_live (
        .clk_i, .rst_ni,
        .flush_i,
        .kill_i         (kill),
        .clear_i        (clear),
        .alloc_i        (alloc),
        .issue_i        (issue_events),
        .done_i         (bcast),
        .retire_valid_i (fe.retire_valid),
        .retire_tag_i   (fe.retire_tag),
        .live_o         (live)
    );

    // =========================================================================
    // 5. DISPATCH + CENTRALIZED IQ + OLDEST-READY SELECT
    // =========================================================================
    backend_iq u_iq (
        .clk_i, .rst_ni,
        .flush_i,
        .kill_i                  (kill),
        .clear_i                 (clear),
        .block_dispatch_i        (block_dispatch),
        .dispatch_count_i        (fe.dispatch_count),
        .dispatch_bundle_i       (fe.dispatch_bundle),
        .dispatch_accept_count_o (fe.dispatch_accept_count),
        .prf_raddr_o             (prf_raddr),
        .prf_rdata_i             (prf_rdata),
        .prf_rready_i            (prf_rready),
        .prf_rowner_i            (prf_rowner),
        .alloc_o                 (alloc),
        .bcast_i                 (bcast),
        .rob_head_tag_i          (fe.rob_head_tag),
        .alu_free_i              (alu_free),
        .br_free_i               (hold_free[H_BR]),
        .csr_free_i              (hold_free[H_CSR] && csr_ready),
        .mem_ready_i             (mem.issue_ready && !flush_i && !mem_pending_q),
        .alu_issue_o             (alu_issue),
        .brcsr_issue_o           (brcsr_issue),
        .mem_issue_o             (mem_issue),
        .occupancy_o             (iq_occupancy)
    );

    // =========================================================================
    // 6. EXECUTION UNITS
    // =========================================================================
    // Three identical ALUs.  "for genvar" makes 3 copies named
    // g_alu[0].u_alu, g_alu[1].u_alu, g_alu[2].u_alu.
    for (genvar a = 0; a < NUM_ALU; a++) begin : g_alu
        backend_alu u_alu (
            .issue_i  (alu_issue[a]),
            .result_o (alu_res[a])
        );
    end

    // The sketch has ONE "branch / CSR control" issue port.  Split it here:
    // same packet goes to both units, but only one of them sees valid = 1.
    always_comb begin
        br_issue        = brcsr_issue;
        csr_issue       = brcsr_issue;
        br_issue.valid  = brcsr_issue.valid && !is_csr_uop(brcsr_issue.uop.decoded);
        csr_issue.valid = brcsr_issue.valid &&  is_csr_uop(brcsr_issue.uop.decoded);
    end

    backend_branch_unit u_br (
        .issue_i          (br_issue),
        .result_o         (br_res),
        .resolve_valid_o  (br_resolve_valid),
        .mispredict_o     (br_mispredict),
        .actual_next_pc_o (br_actual_pc)
    );

    backend_csr_unit u_csr (
        .clk_i, .rst_ni,
        .flush_i,
        .retire_valid_i        (fe.retire_valid),
        .retire_tag_i          (fe.retire_tag),
        .ready_o               (csr_ready),
        .issue_i               (csr_issue),
        .result_o              (csr_res),
        .acc_activate_o        (acc.activate),
        .acc_memory_location_o (acc.memory_location),
        .acc_length_o          (acc.length),
        .acc_done_i            (acc.done),
        .acc_error_i           (acc.error)
    );

    // "memory issue -> LSU": we don't execute loads/stores ourselves.  The
    // memory team's LSU does.  We hand it the uop and both operand values.
    // The IQ only lets a memory uop out when it's the ROB head and not under
    // the unresolved branch, so the LSU never sees a wrong-path access.
    assign mem.issue_valid  = rst_ni && mem_issue.valid && !flush_i && !mem_pending_q;
    assign mem.issue_uop    = mem_issue.uop;
    assign mem.source_1     = mem_issue.src1;     // base address register value
    assign mem.source_2     = mem_issue.src2;     // store data
    assign mem.rob_head_tag = fe.rob_head_tag;

    assign mem_request_fire  = mem.issue_valid && mem.issue_ready;
    assign mem_response_fire = mem.result_valid && mem.result_ready;
    assign lsu_expected = (mem_pending_q && mem.result.rob_tag == mem_tag_q) ||
                          (mem_request_fire && mem.result.rob_tag == mem_issue.uop.rob_tag);
    assign lsu_capture_valid = mem.result_valid && lsu_expected &&
                               !mem_poison_q && !flush_i;
    // A cancelled or unsolicited response must be drained, never authorized
    // against a newly allocated instruction that happens to reuse the tag.
    assign mem.result_ready = rst_ni &&
        ((flush_i || mem_poison_q || !lsu_expected) ? 1'b1 : lsu_capture_ready);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            mem_pending_q <= 1'b0;
            mem_poison_q <= 1'b0;
            mem_tag_q <= '0;
        end else begin
            if (flush_i && mem_pending_q) mem_poison_q <= 1'b1;
            if (mem_request_fire) begin
                mem_pending_q <= 1'b1;
                mem_poison_q <= 1'b0;
                mem_tag_q <= mem_issue.uop.rob_tag;
            end
            if (mem_response_fire && lsu_expected) begin
                mem_pending_q <= 1'b0;
                mem_poison_q <= 1'b0;
            end
        end
    end

    always_comb begin
        for (int a = 0; a < NUM_ALU; a++) issue_events[a] = alu_issue[a];
        issue_events[NUM_ALU] = brcsr_issue;
        issue_events[NUM_ALU+1] = mem_issue;
        issue_events[NUM_ALU+1].valid = mem_request_fire;
    end

    // =========================================================================
    // 7. 6 RESULT HOLDS + VALIDATE + FAIR ARBITER (max 2)
    // =========================================================================
    backend_completion u_comp (
        .clk_i, .rst_ni,
        .flush_i,
        .kill_i        (kill),
        .clear_i       (clear),
        .alu_res_i     (alu_res),
        .br_res_i      (br_res),
        .csr_res_i     (csr_res),
        .lsu_valid_i   (lsu_capture_valid),
        .lsu_res_i     (mem.result),
        .lsu_ready_o   (lsu_capture_ready),
        .live_i        (live),
        .owner_valid_i (owner_valid),
        .owner_i       (owner),
        .hold_free_o   (hold_free),
        .bcast_o       (bcast),
        .comp_o        (comp),
        .holds_empty_o (holds_empty)
    );

    // "FE ROB completion 0 / 1" -- no completion-ready signal: the frontend
    // must accept whatever we send.
    assign fe.completion_valid_0 = bcast[0].valid;
    assign fe.completion_valid_1 = bcast[1].valid;
    assign fe.completion_0       = comp[0];
    assign fe.completion_1       = comp[1];

    // =========================================================================
    // 8. RESOLVE ONCE  (separate from the completion arbiter)
    // =========================================================================
    // The branch's normal result (JAL/JALR's rd = pc+4) goes into the BR hold
    // like any other result.  Its RESOLUTION is separate: it gets registered
    // here and goes out on the branch_* signals exactly one cycle later,
    // whether or not the arbiter has granted the BR hold yet.
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            resolve_valid_q      <= 1'b0;
            resolve_mispredict_q <= 1'b0;
            resolve_tag_q        <= '0;
            resolve_pc_q         <= '0;
        end else if (flush_i) begin
            resolve_valid_q      <= 1'b0;          // a flush cancels a pending resolve
        end else begin
            resolve_valid_q      <= br_resolve_valid;   // a 1-cycle pulse
            if (br_resolve_valid) begin
                resolve_mispredict_q <= br_mispredict;
                resolve_tag_q        <= br_issue.uop.rob_tag;
                resolve_pc_q         <= br_actual_pc;
            end
        end
    end

`ifndef SYNTHESIS
    // =========================================================================
    // 9. SIMULATION-ONLY SANITY CHECKS
    // =========================================================================
    // These never get built into hardware.  They shout in the simulator log
    // if something that should be impossible happens.
    always_ff @(posedge clk_i) if (rst_ni && !flush_i) begin
        // Only one unresolved branch exists, so two resolutions in a row means a bug.
        assert (!(resolve_valid_q && br_resolve_valid))
            else $error("backend: two branch resolutions back to back");
        // The two completion channels must never carry the same instruction.
        assert (!(bcast[0].valid && bcast[1].valid && bcast[0].tag == bcast[1].tag))
            else $error("backend: duplicate completion in one cycle");
        // Two writes to the same physical register in one cycle is a bug.
        assert (!(bcast[0].wb && bcast[1].wb && bcast[0].pdst == bcast[1].pdst))
            else $error("backend: two writebacks to the same pdst in one cycle");
    end
`endif

endmodule
