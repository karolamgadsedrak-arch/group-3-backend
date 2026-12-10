// =============================================================================
// FILE: rtl/backend_pkg.sv
// WHAT: Backend-internal types, sizes and tiny helper functions.
//
// READ THIS FILE FIRST.  Every other backend file imports it.
//
// Big picture
// -----------
// The course gives us rv32_ooo_pkg (in common/).  That package is the SHARED
// CONTRACT between teams: tag widths, the renamed uop the frontend sends us,
// the execution_result_t we send back, etc.  We are NOT allowed to change it.
//
// This file is OUR package.  Nothing in here leaves the backend.  It only
// describes the boxes drawn in the "backend 3" sketches:
//
//   page 1: centralized 16-entry IQ, oldest-ready select, 5 issue ports,
//           6 result holds, 2-grant arbiter, recovery control
//   page 2: what one IQ entry holds, expected-producer wakeup,
//           2 authorized broadcasts
//   page 3: hold validation, resolve-once, kill-before-writeback
//   page 4: flush every place (IQ, pipes/holds, live table, PRF scoreboard)
//
// SystemVerilog refresher used all over this project
// ---------------------------------------------------
//   typedef struct packed { ... } name_t;
//       A bundle of signals that is really one long bit-vector.  You can
//       read/write fields with a dot (entry.valid) and copy the whole thing
//       in one assignment (a = b).
//   typedef enum logic [1:0] { A, B, C } name_e;
//       Named constants.  A = 0, B = 1, C = 2.
//   function automatic ... endfunction
//       Pure combinational helper.  "automatic" = every call gets its own
//       local variables (safe to call from many places).
// =============================================================================
package backend_pkg;

    // Pull in all the shared names (rob_tag_t, renamed_uop_t, XLEN, ...).
    import rv32_ooo_pkg::*;

    // =========================================================================
    // SIZES
    // =========================================================================
    // The sketch: "16-entry IQ is our proposal".  The package gives us a
    // 16-entry ROB, so a 16-entry IQ can hold every in-flight instruction.
    localparam int unsigned IQ_DEPTH   = 16;
    localparam int unsigned IQ_IDX_W   = $clog2(IQ_DEPTH);      // 4 bits picks 1 of 16 slots
    localparam int unsigned IQ_CNT_W   = $clog2(IQ_DEPTH + 1);  // 5 bits counts 0..16

    // The project spec requires 3 integer ALUs, 1 memory unit, 1 branch unit.
    localparam int unsigned NUM_ALU    = 3;

    // Page 1/3: "6 result holds: A0 / A1 / A2 / BR / LSU / CSR".
    // A "hold" is a 1-entry register at the output of each execution unit.
    // A finished result waits there until the arbiter lets it complete.
    localparam int unsigned NUM_HOLDS  = 6;

    // Page 1: "fair arbiter (max 2)" -> at most 2 completions per cycle,
    // which matches the 2 completion channels in frontend_backend_if.
    localparam int unsigned NUM_BCAST  = 2;

    // Page 1: "PRF 64 x 32 / 4R + 2W".  4 reads = 2 dispatch lanes x 2 sources.
    localparam int unsigned NUM_RPORTS = 4;
    localparam int unsigned NUM_ISSUE  = NUM_ALU + 2;

    // =========================================================================
    // HOLD NUMBERING
    // =========================================================================
    // Each hold gets a fixed number.  The arbiter goes around 0,1,2,3,4,5
    // in this order (round robin), so the numbering also sets fairness order.
    localparam int unsigned H_ALU0 = 0;
    localparam int unsigned H_ALU1 = 1;
    localparam int unsigned H_ALU2 = 2;
    localparam int unsigned H_BR   = 3;
    localparam int unsigned H_LSU  = 4;
    localparam int unsigned H_CSR  = 5;

    // =========================================================================
    // WHICH ISSUE PORT DOES AN INSTRUCTION USE?
    // =========================================================================
    // Page 1 draws 5 arrows leaving "global oldest-ready select":
    //   ALU0, ALU1, ALU2, "branch / CSR control", "memory issue -> LSU".
    // Branch and CSR SHARE one arrow, so they are one class here.
    typedef enum logic [1:0] {
        FU_ALU,     // goes to one of ALU0 / ALU1 / ALU2
        FU_BRCSR,   // goes to the shared branch/CSR port
        FU_MEM      // goes out to the memory team's LSU
    } fu_class_e;

    // Decide the issue class from the decoded uop.
    //
    // Special case: an ILLEGAL instruction or a FETCH ERROR must not do
    // anything (no memory access, no CSR write, no branch).  But the ROB still
    // needs a "completion" for it, or it would wait forever.  So we send it
    // down an ALU, which has no side effects, and the ALU marks it as
    // "no writeback".  The ROB raises the exception at retire from its own
    // copy of decoded.illegal / decoded.fetch_error.
    function automatic fu_class_e fu_class_of(input decoded_uop_t d);
        if (d.illegal || d.fetch_error)
            return FU_ALU;
        case (d.uop_class)
            UOP_BRANCH, UOP_JUMP, UOP_CSR: return FU_BRCSR;
            UOP_LOAD,   UOP_STORE:         return FU_MEM;
            default:                       return FU_ALU;   // UOP_ALU, UOP_INVALID
        endcase
    endfunction

    // True only for real (legal) CSR instructions.  Used to split the shared
    // branch/CSR port into "this goes to the CSR unit" vs "branch unit".
    function automatic logic is_csr_uop(input decoded_uop_t d);
        return (d.uop_class == UOP_CSR) && !d.illegal && !d.fetch_error;
    endfunction

    // =========================================================================
    // AGE
    // =========================================================================
    // "Oldest-ready" select needs to know which instruction is older.
    // The ROB hands out tags in program order, and the ROB head is the oldest
    // instruction still alive.  So the distance from the head tells us age:
    //   distance 0 = the head itself (oldest), 1 = next oldest, ...
    // rob_tag_distance() comes from the shared package and does the
    // wrap-around (modular) subtraction for us.
    function automatic rob_tag_flat_t age_of(input rob_tag_t tag, input rob_tag_t head);
        return rob_tag_distance(tag, head);
    endfunction

    // =========================================================================
    // ONE SOURCE OPERAND INSIDE AN IQ ENTRY  (page 2)
    // =========================================================================
    // The sketch says each source has: psrc / expected producer ROB / ready / value
    //   - psrc is already inside renamed_uop_t (psrc1 / psrc2), so not repeated
    //   - ready    : 1 = we already have the value
    //   - producer : if not ready, the ROB tag of the instruction that will
    //                produce this value (we wait for THAT exact tag)
    //   - value    : the captured 32-bit value once ready
    //
    // Why remember the producer tag and not just psrc?  Because physical
    // registers get reused.  A late, stale broadcast for the same psrc but from
    // a different (squashed) instruction must NOT wake us up.  Matching psrc
    // AND producer tag rejects an old identity; exact tag reuse still requires
    // cancellation/draining before the finite generation field can repeat.
    typedef struct packed {
        logic            ready;
        rob_tag_t        producer;
        logic [XLEN-1:0] value;
    } iq_src_t;

    // =========================================================================
    // ONE IQ ENTRY  (page 2: "ONE centralized IQ entry")
    // =========================================================================
    //   valid | uop | ROB tag | branch bit | destination pdst | src1 | src2
    //
    // The renamed uop from the frontend already carries ROB tag, pdst, psrc1,
    // psrc2 and the branch bit (uop.under_unresolved_branch), so we just keep
    // the whole renamed uop and add the two captured sources.
    //
    // "Branch bit" = 1 means "this instruction is younger than the one branch
    // that hasn't resolved yet".  If that branch mispredicts, everything with
    // branch bit = 1 is wrong-path and gets killed.
    typedef struct packed {
        logic         valid;
        renamed_uop_t uop;
        iq_src_t      src1;
        iq_src_t      src2;
    } iq_entry_t;

    // =========================================================================
    // ISSUE PACKET
    // =========================================================================
    // What leaves the IQ and goes into ONE execution unit on the cycle it
    // issues: the uop plus both operand VALUES (we capture operands in the IQ,
    // so the execution unit never reads the PRF itself).
    typedef struct packed {
        logic            valid;
        renamed_uop_t    uop;
        logic [XLEN-1:0] src1;
        logic [XLEN-1:0] src2;
    } issue_pkt_t;

    // =========================================================================
    // FU RESULT
    // =========================================================================
    // What an execution unit produces, on its way into that unit's hold.
    // execution_result_t is the SHARED type that eventually goes to the ROB:
    //   rob_tag, writeback_valid, writeback_pdst, value, under_unresolved_branch
    typedef struct packed {
        logic              valid;
        execution_result_t res;
    } fu_result_t;

    // =========================================================================
    // AUTHORIZED BROADCAST  (page 2: "2 authorized broadcasts")
    // =========================================================================
    // When the arbiter grants a hold, that ONE result is used 4 ways at once:
    //   1. FE ROB completion   (mark the ROB entry done)
    //   2. PRF write           (only if wb = 1)
    //   3. IQ wakeup           (only if wb = 1)
    //   4. live table          (mark completed)
    // "Authorized" = it already passed validation, so it is safe to use.
    typedef struct packed {
        logic            valid;   // a completion was granted on this channel
        rob_tag_t        tag;     // which instruction
        logic            wb;      // does it write a physical register?
        phys_reg_t       pdst;    // which physical register
        logic [XLEN-1:0] value;   // the result
    } bcast_t;

    // =========================================================================
    // DISPATCH ALLOCATION
    // =========================================================================
    // When the IQ accepts a uop from the frontend, it also tells:
    //   - the PRF scoreboard: "pdst is now busy, owned by this ROB tag"
    //   - the live table:     "this ROB tag is now in flight"
    typedef struct packed {
        logic      valid;
        rob_tag_t  tag;
        logic      has_dst;
        phys_reg_t pdst;
        logic      bb;        // branch bit
    } alloc_t;

    // =========================================================================
    // LIVE TABLE ENTRY  (pages 2, 3, 4)
    // =========================================================================
    // One per ROB index (16).  "live[ROB index] keeps full tag until retire or
    // squash."  The completion stage checks every result against this table
    // before letting it through, so stale or killed results get dropped.
    //   valid     : this ROB index holds a live instruction
    //   tag       : the FULL tag (generation + index) that lives here
    //   completed : already sent its completion ("done != retired")
    //   has_dst   : it writes a register
    //   pdst      : which register it is allowed to write
    //   bb        : branch bit
    typedef struct packed {
        logic      valid;
        rob_tag_t  tag;
        logic      issued;
        logic      completed;
        logic      has_dst;
        phys_reg_t pdst;
        logic      bb;
    } live_entry_t;

endpackage
