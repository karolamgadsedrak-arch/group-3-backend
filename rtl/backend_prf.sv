// =============================================================================
// FILE: rtl/backend_prf.sv
// WHAT: "PRF 64 x 32 / 4R + 2W, ready[64] + producer owner"   (page 1)
//
// Two parts:
//   DATA       64 registers x 32 bits.
//              4 read ports  -> dispatch reads 2 lanes x 2 sources (combinational)
//              2 write ports -> the 2 authorized completion broadcasts
//
//   SCOREBOARD per physical register p:
//              ready[p]        1 = regs[p] holds the final value
//              owner[p]        ROB tag of the ONE instruction allowed to write p
//              owner_valid[p]  owner[p] means something
//              owner_bb[p]     the owner is under the unresolved branch
//
// Rules from the sketches, and where they live in this file:
//   * dispatch            -> ready[pdst] = 0, owner[pdst] = new ROB tag
//   * "new allocation wins over old writeback"
//                         -> the allocation code is LAST in the always_ff,
//                            and in SystemVerilog the last non-blocking
//                            assignment to the same bit wins
//   * writeback allowed only when "owner valid + matching ROB tag"
//                         -> checked in backend_completion BEFORE the grant;
//                            this file just performs granted writes
//   * mispredict          -> "PRF scoreboard: clear killed owner + ready;
//                            match owner before clearing; preserve older mappings"
//                            -> only registers whose OWNER has bb = 1 are touched
//   * correct prediction  -> clear owner_bb everywhere
//   * full flush          -> forget all in-flight owners; values stay
//                            ("full flush keeps committed PRF")
//   * reset               -> all registers 0 and ready.  Whatever initial
//                            mapping the frontend picks for x0..x31, those
//                            registers read 0, which is correct at reset.
// =============================================================================
module backend_prf
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
(
    input  logic            clk_i,
    input  logic            rst_ni,

    // ---- recovery ----
    input  logic            flush_i,
    input  logic            kill_i,     // mispredict: squash owners with bb = 1
    input  logic            clear_i,    // correct prediction: bb = 0 everywhere

    // ---- 4 read ports (dispatch operand read) ----
    input  phys_reg_t       raddr_i     [NUM_RPORTS],
    output logic [XLEN-1:0] rdata_o     [NUM_RPORTS],
    output logic            rready_o    [NUM_RPORTS],
    output rob_tag_t        rowner_o    [NUM_RPORTS],

    // ---- 2 write ports (authorized completion broadcasts) ----
    input  bcast_t          wr_i        [NUM_BCAST],

    // ---- 2 dispatch allocations ----
    input  alloc_t          alloc_i     [2],

    // ---- scoreboard view for writeback authorization (completion stage) ----
    output logic            owner_valid_o [PHYS_REG_COUNT],
    output rob_tag_t        owner_o       [PHYS_REG_COUNT]
);

    // ---- storage ----
    logic [XLEN-1:0] regs_q        [PHYS_REG_COUNT];
    logic            ready_q       [PHYS_REG_COUNT];
    rob_tag_t        owner_q       [PHYS_REG_COUNT];
    logic            owner_valid_q [PHYS_REG_COUNT];
    logic            owner_bb_q    [PHYS_REG_COUNT];

    // =========================================================================
    // READS (combinational: same cycle as the address)
    // =========================================================================
    always_comb begin
        for (int r = 0; r < NUM_RPORTS; r++) begin
            rdata_o[r]  = regs_q[raddr_i[r]];
            rready_o[r] = ready_q[raddr_i[r]];
            rowner_o[r] = owner_q[raddr_i[r]];
        end
        for (int p = 0; p < PHYS_REG_COUNT; p++) begin
            owner_valid_o[p] = owner_valid_q[p];
            owner_o[p]       = owner_q[p];
        end
    end

    // =========================================================================
    // DATA ARRAY: written only by authorized broadcasts
    // =========================================================================
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            for (int p = 0; p < PHYS_REG_COUNT; p++)
                regs_q[p] <= '0;
        end else if (!flush_i) begin
            for (int w = 0; w < NUM_BCAST; w++)
                if (wr_i[w].valid && wr_i[w].wb &&
                    owner_valid_q[wr_i[w].pdst] && owner_q[wr_i[w].pdst] == wr_i[w].tag &&
                    !(kill_i && owner_bb_q[wr_i[w].pdst]))
                    regs_q[wr_i[w].pdst] <= wr_i[w].value;
        end
    end

    // =========================================================================
    // SCOREBOARD
    // =========================================================================
    // ORDER MATTERS in this block: later non-blocking assignments to the same
    // bit win.  Order: writeback -> recovery -> allocation (wins).
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            for (int p = 0; p < PHYS_REG_COUNT; p++) begin
                ready_q[p]       <= 1'b1;
                owner_q[p]       <= '0;
                owner_valid_q[p] <= 1'b0;
                owner_bb_q[p]    <= 1'b0;
            end
        end else begin
            // ---- writeback: the value is now present ----
            for (int w = 0; w < NUM_BCAST; w++)
                if (!flush_i && wr_i[w].valid && wr_i[w].wb &&
                    owner_valid_q[wr_i[w].pdst] && owner_q[wr_i[w].pdst] == wr_i[w].tag &&
                    !(kill_i && owner_bb_q[wr_i[w].pdst]))
                    ready_q[wr_i[w].pdst] <= 1'b1;

            if (flush_i) begin
                // ---- full flush: no in-flight owners survive ----
                for (int p = 0; p < PHYS_REG_COUNT; p++) begin
                    owner_valid_q[p] <= 1'b0;
                    owner_bb_q[p]    <= 1'b0;
                end
            end else begin
                // ---- mispredict: only registers OWNED by a killed uop ----
                if (kill_i) begin
                    for (int p = 0; p < PHYS_REG_COUNT; p++)
                        if (owner_valid_q[p] && owner_bb_q[p]) begin
                            owner_valid_q[p] <= 1'b0;
                            ready_q[p]       <= 1'b0;
                        end
                end
                // ---- correct prediction: nobody is speculative anymore ----
                if (clear_i) begin
                    for (int p = 0; p < PHYS_REG_COUNT; p++)
                        owner_bb_q[p] <= 1'b0;
                end
                // ---- dispatch allocation: LAST, so it wins ----
                for (int a = 0; a < 2; a++)
                    if (alloc_i[a].valid && alloc_i[a].has_dst) begin
                        ready_q[alloc_i[a].pdst]       <= 1'b0;
                        owner_q[alloc_i[a].pdst]       <= alloc_i[a].tag;
                        owner_valid_q[alloc_i[a].pdst] <= 1'b1;
                        owner_bb_q[alloc_i[a].pdst]    <= alloc_i[a].bb;
                    end
            end
        end
    end

endmodule
