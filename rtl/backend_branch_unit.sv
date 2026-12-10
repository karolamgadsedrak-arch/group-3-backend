// =============================================================================
// FILE: rtl/backend_branch_unit.sv
// WHAT: "BR: actual next PC vs predicted_next_pc"   (page 3)
//
// Combinational, 1 cycle.  It produces TWO separate things:
//
//   1. result_o -> goes into the BR hold like any other result.
//      Only JAL / JALR write a register (rd = pc + 4, the return address).
//      Conditional branches complete with writeback_valid = 0.
//
//   2. resolve_valid_o / mispredict_o / actual_next_pc_o
//      -> backend_top REGISTERS these and broadcasts them ONCE to the
//         frontend next cycle ("resolve ONCE, separate from completion arbiter").
//
// How the actual next PC is found:
//   taken?  BEQ ==, BNE !=, BLT <s, BGE >=s, BLTU <u, BGEU >=u, JAL/JALR always
//   target  JALR: (rs1 + imm) with bit 0 cleared (RISC-V rule)
//           others: pc + imm
//   next    taken ? target : pc + 4
// Mispredict = (actual next PC != predicted_next_pc from the frontend).
// Comparing the full next PC catches both a wrong direction and a wrong target.
// =============================================================================
module backend_branch_unit
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
(
    input  issue_pkt_t      issue_i,         // valid only for branch/jump uops
    output fu_result_t      result_o,
    output logic            resolve_valid_o,
    output logic            mispredict_o,
    output logic [XLEN-1:0] actual_next_pc_o
);

    decoded_uop_t    d;
    logic            taken;
    logic [XLEN-1:0] target, link;

    assign d = issue_i.uop.decoded;

    always_comb begin
        // ---- direction ----
        case (d.branch_op)
            BR_BEQ:  taken = (issue_i.src1 == issue_i.src2);
            BR_BNE:  taken = (issue_i.src1 != issue_i.src2);
            BR_BLT:  taken = ($signed(issue_i.src1) <  $signed(issue_i.src2));
            BR_BGE:  taken = ($signed(issue_i.src1) >= $signed(issue_i.src2));
            BR_BLTU: taken = (issue_i.src1 <  issue_i.src2);
            BR_BGEU: taken = (issue_i.src1 >= issue_i.src2);
            BR_JAL,
            BR_JALR: taken = 1'b1;                       // jumps always go
            default: taken = 1'b0;
        endcase

        // ---- target ----
        if (d.branch_op == BR_JALR)
            target = (issue_i.src1 + d.immediate) & ~32'd1;  // clear bit 0
        else
            target = d.pc + d.immediate;

        // ---- actual next PC and the comparison ----
        link             = d.pc + 32'd4;                 // fall-through / return address
        actual_next_pc_o = taken ? target : link;

        resolve_valid_o  = issue_i.valid && is_control_flow(d);  // helper from rv32_ooo_pkg
        mispredict_o     = (actual_next_pc_o != d.predicted_next_pc);

        // ---- normal result for the BR hold ----
        result_o.valid                       = issue_i.valid;
        result_o.res.rob_tag                 = issue_i.uop.rob_tag;
        result_o.res.writeback_valid         = issue_i.uop.has_destination &&
                                               (d.branch_op == BR_JAL || d.branch_op == BR_JALR);
        result_o.res.writeback_pdst          = issue_i.uop.pdst;
        result_o.res.value                   = link;
        result_o.res.under_unresolved_branch = issue_i.uop.under_unresolved_branch;
    end

endmodule
