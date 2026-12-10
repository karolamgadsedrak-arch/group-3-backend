// =============================================================================
// FILE: rtl/backend_alu.sv
// WHAT: One integer ALU.  backend_top makes 3 copies (ALU0 / ALU1 / ALU2).
//
// Purely combinational: the issue packet comes in, the result comes out in
// the SAME cycle, and the ALU's hold (in backend_completion) registers it at
// the clock edge.  So ALU latency = 1 cycle.
//
// The frontend's decoder already told us everything ("decode expresses
// intent"), so we don't look at opcode bits at all:
//   operand_a_sel : ZERO / RS1 / PC
//   operand_b_sel : ZERO / RS2 / IMM / FOUR
//   alu_op        : what to do with A and B
// Examples:
//   add  x1,x2,x3   -> A = RS1, B = RS2, ADD
//   addi x1,x2,5    -> A = RS1, B = IMM, ADD
//   lui  x1,0x12345 -> A = ZERO, B = IMM, ADD      (0 + imm)
//   auipc x1,0x10   -> A = PC,   B = IMM, ADD      (pc + imm)
//
// Illegal / fetch-error uops also come here (see backend_pkg::fu_class_of).
// They "complete" with writeback_valid = 0 so they change nothing.
// =============================================================================
module backend_alu
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
(
    input  issue_pkt_t issue_i,
    output fu_result_t result_o
);

    logic [XLEN-1:0] a, b, y;   // operand A, operand B, result
    decoded_uop_t    d;         // shorthand for the decoded fields

    assign d = issue_i.uop.decoded;

    always_comb begin
        // ---- operand A mux ----
        case (d.operand_a_sel)
            OPA_RS1: a = issue_i.src1;          // captured rs1 value
            OPA_PC:  a = d.pc;
            default: a = '0;                    // OPA_ZERO
        endcase

        // ---- operand B mux ----
        case (d.operand_b_sel)
            OPB_RS2:  b = issue_i.src2;         // captured rs2 value
            OPB_IMM:  b = d.immediate;          // already sign-extended by decode
            OPB_FOUR: b = 32'd4;
            default:  b = '0;                   // OPB_ZERO
        endcase

        // ---- the operation ----
        // Shifts use only the low 5 bits of B (RV32I rule).
        // $signed() makes the comparison / shift treat the bits as signed.
        case (d.alu_op)
            ALU_ADD:    y = a + b;
            ALU_SUB:    y = a - b;
            ALU_SLL:    y = a << b[4:0];
            ALU_SLT:    y = {31'b0, $signed(a) < $signed(b)};
            ALU_SLTU:   y = {31'b0, a < b};
            ALU_XOR:    y = a ^ b;
            ALU_SRL:    y = a >> b[4:0];                       // logical: fill with 0
            ALU_SRA:    y = $unsigned($signed(a) >>> b[4:0]);  // arithmetic: fill with sign
            ALU_OR:     y = a | b;
            ALU_AND:    y = a & b;
            ALU_PASS_A: y = a;
            ALU_PASS_B: y = b;
            default:    y = '0;
        endcase

        // ---- package the result in the SHARED format ----
        result_o.valid                       = issue_i.valid;
        result_o.res.rob_tag                 = issue_i.uop.rob_tag;
        // write a register only if the uop has one AND it is a legal instruction
        result_o.res.writeback_valid         = issue_i.uop.has_destination &&
                                               !d.illegal && !d.fetch_error;
        result_o.res.writeback_pdst          = issue_i.uop.pdst;
        result_o.res.value                   = y;
        result_o.res.under_unresolved_branch = issue_i.uop.under_unresolved_branch;
    end

endmodule
