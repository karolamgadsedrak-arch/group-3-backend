// =============================================================================
// FILE: rtl/backend_iq.sv
// WHAT: Three boxes from page 1 in one module, because they share the IQ array:
//         (a) "dispatch + operand capture"
//         (b) "CENTRALIZED IQ (16 entries)"  + wakeup
//         (c) "global oldest-ready select"
//
// -----------------------------------------------------------------------------
// (a) DISPATCH  (page 2, left side)
// -----------------------------------------------------------------------------
// Every cycle the frontend offers up to 2 renamed uops (lane0 is older than
// lane1).  We answer with dispatch_accept_count = 0, 1 or 2:
//     0 = took nothing, 1 = took lane0 only, 2 = took both.
// We can never take lane1 without lane0 (that would reorder the program).
// We accept as many as there are FREE IQ slots (and 0 during a resolve cycle).
//
// For each source of each accepted uop we decide, IN THIS ORDER:
//   1. unused source or x0              -> ready, value 0
//   2. lane1 reads lane0's pdst         -> NOT ready, wait for lane0's ROB tag
//      (lane0 hasn't even executed yet; PRF would give a stale answer)
//   3. a broadcast this same cycle      -> ready, take the broadcast value
//      writes that register              ("same-cycle authorized WB can supply source")
//   4. PRF says ready                   -> ready, take the PRF value
//   5. otherwise                        -> NOT ready, wait for the PRF's owner tag
//
// "Read sources before marking own pdst busy": the PRF read is combinational
// on the OLD state; the new busy bit only appears after the clock edge.  So a
// uop that reads and writes the same architectural register (add x1,x1,x2)
// still reads the old value.  (Renaming gives it a different pdst anyway.)
//
// -----------------------------------------------------------------------------
// (b) WAKEUP  (page 2, bottom)
// -----------------------------------------------------------------------------
// Each cycle up to 2 results are broadcast.  A waiting source wakes up when
//   broadcast.pdst == my psrc   AND   broadcast.tag == my expected producer
// It captures the value and becomes ready.  It can be SELECTED NEXT CYCLE
// (the ready bit is a flip-flop).
//
// -----------------------------------------------------------------------------
// (c) SELECT  (page 1)
// -----------------------------------------------------------------------------
// An entry is ELIGIBLE when both sources are ready AND:
//   ALU uop    : (any ALU whose hold is free)
//   branch uop : BR hold free, and its own branch bit is 0
//   CSR uop    : CSR hold free, it is the ROB head, branch bit 0
//   memory uop : it is the ROB head, branch bit 0 (LSU gives issue_ready)
// Among eligible entries, OLDER wins (age = distance from the ROB head).
// ALUs: the oldest eligible ALU uop goes to the first free ALU, the 2nd
//       oldest to the 2nd free ALU, the 3rd to the 3rd.
// Branch/CSR and memory: the single oldest eligible one.
//
// "Issue once when accepted + result space reserved": an entry is removed
// from the IQ on the cycle it issues, and it only issues if its hold has
// room, so it can never issue twice and its result always has a place to go.
// =============================================================================
module backend_iq
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
(
    input  logic             clk_i,
    input  logic             rst_ni,

    // ---- recovery (from backend_top) ----
    input  logic             flush_i,            // drop everything
    input  logic             kill_i,             // mispredict: drop branch-bit = 1
    input  logic             clear_i,            // correct: clear branch bits
    input  logic             block_dispatch_i,   // accept nothing this cycle

    // ---- dispatch, straight from frontend_backend_if ----
    input  lane_count_t      dispatch_count_i,
    input  renamed_bundle_t  dispatch_bundle_i,
    output lane_count_t      dispatch_accept_count_o,

    // ---- PRF read ports. index = lane*2 + (source-1):
    //      0 = lane0 src1, 1 = lane0 src2, 2 = lane1 src1, 3 = lane1 src2
    output phys_reg_t        prf_raddr_o  [NUM_RPORTS],
    input  logic [XLEN-1:0]  prf_rdata_i  [NUM_RPORTS],
    input  logic             prf_rready_i [NUM_RPORTS],
    input  rob_tag_t         prf_rowner_i [NUM_RPORTS],

    // ---- to PRF scoreboard + live table: "these uops were just accepted" ----
    output alloc_t           alloc_o      [2],

    // ---- the 2 authorized broadcasts (wakeup + same-cycle capture) ----
    input  bcast_t           bcast_i      [NUM_BCAST],

    // ---- oldest instruction in the machine (age + head-only issue) ----
    input  rob_tag_t         rob_head_tag_i,

    // ---- is there result space this cycle? ----
    input  logic             alu_free_i   [NUM_ALU],
    input  logic             br_free_i,
    input  logic             csr_free_i,
    input  logic             mem_ready_i,        // backend_memory_if.issue_ready

    // ---- the 5 issue ports ----
    output issue_pkt_t       alu_issue_o  [NUM_ALU],
    output issue_pkt_t       brcsr_issue_o,
    output issue_pkt_t       mem_issue_o,

    output logic [IQ_CNT_W-1:0] occupancy_o       // how many entries are valid
);

    // The IQ itself: 16 entries.  iq_q = current (flip-flops),
    // iq_d = what they become at the next clock edge.
    iq_entry_t iq_q [IQ_DEPTH];
    iq_entry_t iq_d [IQ_DEPTH];

    // =========================================================================
    // HELPER: decide one source's starting state at dispatch (steps 1-5 above)
    // =========================================================================
    function automatic iq_src_t capture_src(
        input logic            uses,          // does this uop use this source?
        input arch_reg_t       areg,          // architectural register (to spot x0)
        input phys_reg_t       psrc,          // physical register
        input logic            intra_hit,     // lane1 source == lane0 pdst
        input rob_tag_t        intra_tag,     // lane0's ROB tag
        input logic [XLEN-1:0] prf_data,
        input logic            prf_ready,
        input rob_tag_t        prf_owner,
        input bcast_t          b0,
        input bcast_t          b1
    );
        iq_src_t s;
        s = '0;
        if (!uses || areg == '0) begin
            // 1. unused source or x0: always ready, value 0
            s.ready = 1'b1;
            s.value = '0;
        end else if (intra_hit) begin
            // 2. depends on lane0 in the same bundle: wait for lane0's tag
            s.ready    = 1'b0;
            s.producer = intra_tag;
        end else if (b0.valid && b0.wb && b0.pdst == psrc && b0.tag == prf_owner) begin
            // 3. the producer is completing RIGHT NOW on channel 0
            s.ready = 1'b1;
            s.value = b0.value;
        end else if (b1.valid && b1.wb && b1.pdst == psrc && b1.tag == prf_owner) begin
            // 3. ... or on channel 1
            s.ready = 1'b1;
            s.value = b1.value;
        end else if (prf_ready) begin
            // 4. value is already in the PRF
            s.ready = 1'b1;
            s.value = prf_data;
        end else begin
            // 5. not produced yet: remember WHO will produce it
            s.ready    = 1'b0;
            s.producer = prf_owner;
        end
        return s;
    endfunction

    // =========================================================================
    // HELPER: wake one waiting source if a broadcast matches it
    // =========================================================================
    function automatic iq_src_t wake_src(
        input iq_src_t   s,
        input phys_reg_t psrc,
        input bcast_t    b0,
        input bcast_t    b1
    );
        iq_src_t r;
        r = s;                                  // default: no change
        if (!s.ready) begin
            // "match psrc AND expected producer ROB"
            if (b0.valid && b0.wb && b0.pdst == psrc && b0.tag == s.producer) begin
                r.ready = 1'b1;
                r.value = b0.value;
            end else if (b1.valid && b1.wb && b1.pdst == psrc && b1.tag == s.producer) begin
                r.ready = 1'b1;
                r.value = b1.value;
            end
        end
        return r;
    endfunction

    // =========================================================================
    // (a) DISPATCH
    // =========================================================================
    logic                slot_found [2];   // did we find a 1st / 2nd free slot?
    logic [IQ_IDX_W-1:0] slot       [2];   // which slot numbers
    lane_count_t         accept;           // 0, 1 or 2
    iq_entry_t           new_entry  [2];   // the entries we would write
    renamed_uop_t        lane       [2];   // lane0 / lane1 as an array (easier loops)

    assign lane[0] = dispatch_bundle_i.lane0;
    assign lane[1] = dispatch_bundle_i.lane1;

    // ---- find the first two free IQ slots, then decide how many to accept ----
    always_comb begin
        slot_found[0] = 1'b0; slot_found[1] = 1'b0;
        slot[0] = '0;         slot[1] = '0;
        for (int i = 0; i < IQ_DEPTH; i++) begin
            if (!iq_q[i].valid) begin
                if (!slot_found[0]) begin
                    slot_found[0] = 1'b1;
                    slot[0]       = IQ_IDX_W'(i);
                end else if (!slot_found[1]) begin
                    slot_found[1] = 1'b1;
                    slot[1]       = IQ_IDX_W'(i);
                end
            end
        end

        // "accept only 0 / lane0 / both"
        if (block_dispatch_i || !rst_ni)
            accept = 2'd0;                                   // resolve cycle / flush / reset
        else if (dispatch_count_i >= 2'd2 && slot_found[1])
            accept = 2'd2;                                   // room for both
        else if (dispatch_count_i >= 2'd1 && slot_found[0])
            accept = 2'd1;                                   // room for lane0 (or only 1 offered)
        else
            accept = 2'd0;                                   // IQ full or nothing offered
    end

    assign dispatch_accept_count_o = accept;

    // ---- PRF read addresses: read all 4 sources every cycle ----
    assign prf_raddr_o[0] = lane[0].psrc1;
    assign prf_raddr_o[1] = lane[0].psrc2;
    assign prf_raddr_o[2] = lane[1].psrc1;
    assign prf_raddr_o[3] = lane[1].psrc2;

    // ---- build the new entries + the allocation messages ----
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            logic hit1, hit2;
            // Only lane1 can depend on lane0 within the same bundle.
            hit1 = (l == 1) && lane[0].has_destination &&
                   (lane[0].pdst == lane[1].psrc1);
            hit2 = (l == 1) && lane[0].has_destination &&
                   (lane[0].pdst == lane[1].psrc2);

            new_entry[l].valid = 1'b1;
            new_entry[l].uop   = lane[l];       // tags are stored unchanged
            new_entry[l].src1  = capture_src(lane[l].decoded.uses_rs1, lane[l].decoded.rs1,
                                             lane[l].psrc1, hit1, lane[0].rob_tag,
                                             prf_rdata_i[2*l], prf_rready_i[2*l],
                                             prf_rowner_i[2*l], bcast_i[0], bcast_i[1]);
            new_entry[l].src2  = capture_src(lane[l].decoded.uses_rs2, lane[l].decoded.rs2,
                                             lane[l].psrc2, hit2, lane[0].rob_tag,
                                             prf_rdata_i[2*l+1], prf_rready_i[2*l+1],
                                             prf_rowner_i[2*l+1], bcast_i[0], bcast_i[1]);

            // Tell the PRF scoreboard + live table about every ACCEPTED uop.
            alloc_o[l].valid   = (l == 0) ? (accept >= 2'd1) : (accept == 2'd2);
            alloc_o[l].tag     = lane[l].rob_tag;
            alloc_o[l].has_dst = lane[l].has_destination;
            alloc_o[l].pdst    = lane[l].pdst;
            alloc_o[l].bb      = lane[l].under_unresolved_branch;
        end
    end

    // =========================================================================
    // (c) SELECT: global oldest-ready
    // =========================================================================
    rob_tag_flat_t       age      [IQ_DEPTH];   // 0 = oldest
    logic                elig_alu [IQ_DEPTH];   // could go to an ALU now
    logic                elig_bc  [IQ_DEPTH];   // could go to branch/CSR now
    logic                elig_mem [IQ_DEPTH];   // could go to the LSU now
    logic [NUM_ALU-1:0]  alu_sel  [IQ_DEPTH];   // one-hot: which ALU picked this entry
    logic                bc_sel   [IQ_DEPTH];   // picked for branch/CSR
    logic                mem_sel  [IQ_DEPTH];   // picked for memory
    logic                issued   [IQ_DEPTH];   // leaves the IQ this cycle

    always_comb begin
        // ---------------- step 1: who is eligible? ----------------
        for (int i = 0; i < IQ_DEPTH; i++) begin
            logic      ops_ready, at_head, bb;
            fu_class_e cls;
            age[i]    = age_of(iq_q[i].uop.rob_tag, rob_head_tag_i);
            ops_ready = rst_ni && !flush_i && iq_q[i].valid &&
                        !(kill_i && iq_q[i].uop.under_unresolved_branch) &&
                        iq_q[i].src1.ready && iq_q[i].src2.ready;
            at_head   = (iq_q[i].uop.rob_tag == rob_head_tag_i);
            bb        = iq_q[i].uop.under_unresolved_branch;
            cls       = fu_class_of(iq_q[i].uop.decoded);

            elig_alu[i] = ops_ready && (cls == FU_ALU);
            // "memory + CSR: ready non-spec ROB head"
            elig_mem[i] = ops_ready && (cls == FU_MEM) && at_head && !bb;
            if (is_csr_uop(iq_q[i].uop.decoded))
                elig_bc[i] = ops_ready && (cls == FU_BRCSR) && at_head && !bb && csr_free_i;
            else
                // "one unresolved branch": a branch never issues under another one
                elig_bc[i] = ops_ready && (cls == FU_BRCSR) && !bb && br_free_i;
        end

        // ---------------- step 2: ALUs ----------------
        // rank = how many eligible ALU uops are OLDER than me.
        // rank 0 -> 1st free ALU, rank 1 -> 2nd free ALU, rank 2 -> 3rd free ALU.
        begin
            int unsigned rank_alu   [NUM_ALU];  // rank r goes to ALU number rank_alu[r]
            logic        rank_valid [NUM_ALU];  // is there an r-th free ALU?
            int unsigned k;
            k = 0;
            for (int r = 0; r < NUM_ALU; r++) begin
                rank_alu[r]   = 0;
                rank_valid[r] = 1'b0;
            end
            // List the free ALUs in order: e.g. if ALU1 is busy -> {ALU0, ALU2}
            for (int a = 0; a < NUM_ALU; a++)
                if (alu_free_i[a]) begin
                    rank_alu[k]   = a;
                    rank_valid[k] = 1'b1;
                    k++;
                end

            for (int i = 0; i < IQ_DEPTH; i++) begin
                int unsigned rank;
                rank       = 0;
                alu_sel[i] = '0;
                for (int j = 0; j < IQ_DEPTH; j++)
                    if (j != i && elig_alu[j] && age[j] < age[i])
                        rank++;
                if (elig_alu[i] && rank < NUM_ALU) begin
                    if (rank_valid[rank])
                        alu_sel[i][rank_alu[rank]] = 1'b1;
                end
            end
        end

        // ---------------- step 3: branch/CSR and memory ----------------
        // Exactly one winner each: an eligible entry with nobody older eligible.
        for (int i = 0; i < IQ_DEPTH; i++) begin
            logic older_bc, older_mem;
            older_bc  = 1'b0;
            older_mem = 1'b0;
            for (int j = 0; j < IQ_DEPTH; j++) begin
                if (j != i && elig_bc[j]  && age[j] < age[i]) older_bc  = 1'b1;
                if (j != i && elig_mem[j] && age[j] < age[i]) older_mem = 1'b1;
            end
            bc_sel[i]  = elig_bc[i]  && !older_bc;
            mem_sel[i] = elig_mem[i] && !older_mem;
        end

        // ---------------- step 4: build the 5 issue packets ----------------
        for (int a = 0; a < NUM_ALU; a++) alu_issue_o[a] = '0;
        brcsr_issue_o = '0;
        mem_issue_o   = '0;
        for (int i = 0; i < IQ_DEPTH; i++) begin
            for (int a = 0; a < NUM_ALU; a++)
                if (alu_sel[i][a]) begin
                    alu_issue_o[a].valid = 1'b1;
                    alu_issue_o[a].uop   = iq_q[i].uop;
                    alu_issue_o[a].src1  = iq_q[i].src1.value;
                    alu_issue_o[a].src2  = iq_q[i].src2.value;
                end
            if (bc_sel[i]) begin
                brcsr_issue_o.valid = 1'b1;
                brcsr_issue_o.uop   = iq_q[i].uop;
                brcsr_issue_o.src1  = iq_q[i].src1.value;
                brcsr_issue_o.src2  = iq_q[i].src2.value;
            end
            if (mem_sel[i]) begin
                mem_issue_o.valid = 1'b1;
                mem_issue_o.uop   = iq_q[i].uop;
                mem_issue_o.src1  = iq_q[i].src1.value;
                mem_issue_o.src2  = iq_q[i].src2.value;
            end
        end

        // ---------------- step 5: who actually leaves the IQ? ----------------
        // ALU and branch/CSR always accept.  Memory leaves only if the LSU
        // said issue_ready (valid/ready handshake); otherwise it stays and
        // tries again next cycle.
        for (int i = 0; i < IQ_DEPTH; i++)
            issued[i] = (alu_sel[i] != '0) || bc_sel[i] || (mem_sel[i] && mem_ready_i);
    end

    // =========================================================================
    // NEXT STATE OF EVERY ENTRY
    // =========================================================================
    always_comb begin
        for (int i = 0; i < IQ_DEPTH; i++) begin
            iq_d[i] = iq_q[i];                                   // default: keep
            if (iq_q[i].valid) begin
                if ((kill_i && iq_q[i].uop.under_unresolved_branch) || issued[i]) begin
                    // killed by a mispredict, or issued -> free the slot
                    iq_d[i].valid = 1'b0;
                end else begin
                    // (b) wakeup
                    iq_d[i].src1 = wake_src(iq_q[i].src1, iq_q[i].uop.psrc1, bcast_i[0], bcast_i[1]);
                    iq_d[i].src2 = wake_src(iq_q[i].src2, iq_q[i].uop.psrc2, bcast_i[0], bcast_i[1]);
                    // correct prediction: "clear branch bit on ALL survivors"
                    if (clear_i)
                        iq_d[i].uop.under_unresolved_branch = 1'b0;
                end
            end
        end
        // new uops go into the free slots we found
        if (accept >= 2'd1) iq_d[slot[0]] = new_entry[0];
        if (accept == 2'd2) iq_d[slot[1]] = new_entry[1];
    end

    // ---- the flip-flops ----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            for (int i = 0; i < IQ_DEPTH; i++) iq_q[i] <= '0;
        end else if (flush_i) begin
            // full flush: "logical invalidation is enough" -- just clear valid
            for (int i = 0; i < IQ_DEPTH; i++) iq_q[i].valid <= 1'b0;
        end else begin
            for (int i = 0; i < IQ_DEPTH; i++) iq_q[i] <= iq_d[i];
        end
    end

    // ---- occupancy counter (testbench / debug) ----
    always_comb begin
        occupancy_o = '0;
        for (int i = 0; i < IQ_DEPTH; i++)
            occupancy_o = occupancy_o + IQ_CNT_W'(iq_q[i].valid);
    end

endmodule
