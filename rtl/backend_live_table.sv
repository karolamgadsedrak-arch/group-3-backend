// =============================================================================
// FILE: rtl/backend_live_table.sv
// WHAT: live[ROB index] -- which instructions are in flight right now.
//
// Sketch quotes:
//   page 2: "live[ROB index] keeps full tag until retire or squash"
//   page 3: "live valid + full ROB tag match; issued; not squashed;
//            not completed; if WB: pdst == live destination"
//   page 4: "live table: drop killed full ROB tags"
//
// Why do we need this?
//   Every result sitting in a hold gets checked against this table before it
//   may complete.  If the instruction was squashed, or its ROB slot now
//   belongs to a NEWER instruction (same index, different generation), the
//   lookup fails and the stale result is dropped instead of corrupting state.
//
// "no second backend ROB counter": we never count ROB slots ourselves.  We
// only index this table with the tags the frontend gives us.
//
// Lifetime of one entry:
//   dispatch   -> valid = 1, completed = 0, remember tag/pdst/bb
//   completion -> completed = 1  (still live: "done != retired")
//   retire     -> valid = 0
//   mispredict -> valid = 0 if bb = 1
//   reuse an index only after retirement or squash (asserted below)
// =============================================================================
module backend_live_table
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
(
    input  logic        clk_i,
    input  logic        rst_ni,

    input  logic        flush_i,
    input  logic        kill_i,
    input  logic        clear_i,

    input  alloc_t      alloc_i  [2],          // newly dispatched uops
    input  issue_pkt_t  issue_i  [NUM_ISSUE],  // execution handshakes
    input  bcast_t      done_i   [NUM_BCAST],  // the 2 completion grants
    input  logic        retire_valid_i,        // from the frontend's ROB
    input  rob_tag_t    retire_tag_i,

    output live_entry_t live_o   [ROB_ENTRY_COUNT]
);

    live_entry_t live_q [ROB_ENTRY_COUNT];

    // Everyone can look at the whole table.
    always_comb
        for (int i = 0; i < ROB_ENTRY_COUNT; i++)
            live_o[i] = live_q[i];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            for (int i = 0; i < ROB_ENTRY_COUNT; i++)
                live_q[i] <= '0;
        end else if (flush_i) begin
            for (int i = 0; i < ROB_ENTRY_COUNT; i++)
                live_q[i].valid <= 1'b0;
        end else begin
            for (int k = 0; k < NUM_ISSUE; k++)
                if (issue_i[k].valid && live_q[issue_i[k].uop.rob_tag.index].valid &&
                    live_q[issue_i[k].uop.rob_tag.index].tag == issue_i[k].uop.rob_tag)
                    live_q[issue_i[k].uop.rob_tag.index].issued <= 1'b1;
            // ---- completion: mark done (but keep it live until retire) ----
            for (int k = 0; k < NUM_BCAST; k++)
                if (done_i[k].valid && live_q[done_i[k].tag.index].valid &&
                    live_q[done_i[k].tag.index].tag == done_i[k].tag)
                    live_q[done_i[k].tag.index].completed <= 1'b1;

            // ---- retire: the ROB says this tag left the machine ----
            // Full-tag check, so an old retire can't free a new instruction.
            if (retire_valid_i && live_q[retire_tag_i.index].valid &&
                live_q[retire_tag_i.index].tag == retire_tag_i)
                live_q[retire_tag_i.index].valid <= 1'b0;

            // ---- recovery ----
            for (int i = 0; i < ROB_ENTRY_COUNT; i++) begin
                if (kill_i && live_q[i].bb)
                    live_q[i].valid <= 1'b0;       // squash wrong path
                if (clear_i)
                    live_q[i].bb <= 1'b0;          // branch was right
            end

            // ---- dispatch: LAST, so a new uop always wins its slot ----
            for (int a = 0; a < 2; a++)
                if (alloc_i[a].valid) begin
                    live_q[alloc_i[a].tag.index].valid     <= 1'b1;
                    live_q[alloc_i[a].tag.index].tag       <= alloc_i[a].tag;
                    live_q[alloc_i[a].tag.index].issued    <= 1'b0;
                    live_q[alloc_i[a].tag.index].completed <= 1'b0;
                    live_q[alloc_i[a].tag.index].has_dst   <= alloc_i[a].has_dst;
                    live_q[alloc_i[a].tag.index].pdst      <= alloc_i[a].pdst;
                    live_q[alloc_i[a].tag.index].bb        <= alloc_i[a].bb;
                end
        end
    end

`ifndef SYNTHESIS
    always_ff @(posedge clk_i) if (rst_ni && !flush_i) begin
        for (int a = 0; a < 2; a++) if (alloc_i[a].valid)
            assert (!live_q[alloc_i[a].tag.index].valid ||
                    (retire_valid_i && retire_tag_i == live_q[alloc_i[a].tag.index].tag))
                else $error("backend: dispatch overwrote a live ROB identity");
    end
`endif

endmodule
