// =============================================================================
// FILE: rtl/backend_csr_unit.sv
// WHAT: Executes CSR instructions (csrrw/csrrs/csrrc and their "i" versions)
//       and owns the accelerator's CSRs on csr_accelerator_if.
//
// WHEN does a CSR instruction run?
//   Sketch: "memory + CSR: ready non-spec ROB head".  The IQ only issues a CSR
//   uop when its ROB tag == rob_head_tag and its branch bit is 0. The old
//   value completes normally; a tagged pending update commits only on the
//   matching retirement. A full flush cancels that uncommitted update.
//
// What goes to rd?
//   The OLD value of the CSR (RISC-V rule).  It travels through the CSR hold
//   and completes like any other result.
//
// The three CSR commands (src = rs1 value, or the 5-bit zero-extended uimm):
//   CSR_RW : new = src                 (always writes)
//   CSR_RS : new = old | src  (set)    (no write if rs1 = x0 / uimm = 0)
//   CSR_RC : new = old & ~src (clear)  (no write if rs1 = x0 / uimm = 0)
//
// Implemented CSRs (addresses from common/accelerator_pkg.sv):
//   0x7C0 ACTIVATE        bit0 = requested/running (hardware clears it when done)
//                         bit1 = sticky error (read-only to software)
//                         a write while idle uses bit0 and clears the error
//   0x7C1 MEMORY_LOCATION
//   0x7C2 LENGTH
//   0xC00 / 0xC80 cycle / cycleh  (read-only 64-bit cycle counter, for IPC tests)
//   Writes are ignored while a job is running.  Any other address reads 0.
//
// Accelerator handshake (csr_accelerator_if):
//   activate = our ACTIVATE bit0.  The accelerator raises done (and maybe
//   error) when finished and "done stays high until activate clears".  When
//   we see done, we clear bit0 and record error.
// =============================================================================
module backend_csr_unit
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
(
    input  logic            clk_i,
    input  logic            rst_ni,
    input  logic            flush_i,
    input  logic            retire_valid_i,
    input  rob_tag_t        retire_tag_i,
    output logic            ready_o,

    input  issue_pkt_t      issue_i,          // valid only for CSR uops
    output fu_result_t      result_o,

    // ---- csr_accelerator_if.csr ----
    output logic            acc_activate_o,
    output logic [31:0]     acc_memory_location_o,
    output logic [31:0]     acc_length_o,
    input  logic            acc_done_i,
    input  logic            acc_error_i
);

    // ---- CSR addresses ----
    localparam logic [11:0] A_ACT  = accelerator_pkg::CSR_ACC_ACTIVATE;         // 0x7C0
    localparam logic [11:0] A_LOC  = accelerator_pkg::CSR_ACC_MEMORY_LOCATION;  // 0x7C1
    localparam logic [11:0] A_LEN  = accelerator_pkg::CSR_ACC_LENGTH;           // 0x7C2
    localparam logic [11:0] A_CYC  = 12'hC00;
    localparam logic [11:0] A_CYCH = 12'hC80;

    // ---- the CSR registers ----
    logic        activate_q;    // ACTIVATE bit0
    logic        error_q;       // ACTIVATE bit1
    logic [31:0] loc_q;         // MEMORY_LOCATION
    logic [31:0] len_q;         // LENGTH
    logic [63:0] cycle_q;       // free-running cycle counter
    logic pending_valid_q, pending_write_q;
    rob_tag_t pending_tag_q;
    logic [11:0] pending_addr_q;
    logic [31:0] pending_value_q;
    logic commit_pending;

    // Wait for done to deassert before another command can restart the job.
    assign ready_o = rst_ni && !flush_i && !pending_valid_q && !acc_done_i;
    assign commit_pending = pending_valid_q && retire_valid_i &&
                            pending_tag_q == retire_tag_i && !flush_i;

    decoded_uop_t d;
    logic [31:0]  src;          // rs1 value or zero-extended uimm
    logic [31:0]  old_val;      // current CSR value -> goes to rd
    logic [31:0]  new_val;      // value to write
    logic         do_write;     // does this instruction write the CSR?

    assign d = issue_i.uop.decoded;

    // =========================================================================
    // COMBINATIONAL: read old value, compute new value, build the result
    // =========================================================================
    always_comb begin
        src = d.csr_uses_immediate ? {27'b0, d.csr_immediate} : issue_i.src1;

        // ---- read ----
        case (d.csr_address)
            A_ACT:   old_val = {30'b0, error_q, activate_q};
            A_LOC:   old_val = loc_q;
            A_LEN:   old_val = len_q;
            A_CYC:   old_val = cycle_q[31:0];
            A_CYCH:  old_val = cycle_q[63:32];
            default: old_val = '0;
        endcase

        // ---- modify ----
        case (d.csr_cmd)
            CSR_RW: begin
                new_val  = src;
                do_write = 1'b1;
            end
            CSR_RS: begin
                new_val  = old_val | src;
                do_write = d.csr_uses_immediate ? (d.csr_immediate != '0) : (d.rs1 != '0);
            end
            CSR_RC: begin
                new_val  = old_val & ~src;
                do_write = d.csr_uses_immediate ? (d.csr_immediate != '0) : (d.rs1 != '0);
            end
            default: begin
                new_val  = old_val;
                do_write = 1'b0;
            end
        endcase

        // ---- result for the CSR hold: rd gets the OLD value ----
        result_o.valid                       = issue_i.valid && ready_o;
        result_o.res.rob_tag                 = issue_i.uop.rob_tag;
        result_o.res.writeback_valid         = issue_i.uop.has_destination;
        result_o.res.writeback_pdst          = issue_i.uop.pdst;
        result_o.res.value                   = old_val;
        result_o.res.under_unresolved_branch = issue_i.uop.under_unresolved_branch;
    end

    // =========================================================================
    // SEQUENTIAL: the CSR registers themselves
    // =========================================================================
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            activate_q <= 1'b0;
            error_q    <= 1'b0;
            loc_q      <= '0;
            len_q      <= '0;
            cycle_q    <= '0;
            pending_valid_q <= 1'b0;
            pending_write_q <= 1'b0;
            pending_tag_q <= '0;
            pending_addr_q <= '0;
            pending_value_q <= '0;
        end else begin
            cycle_q <= cycle_q + 64'd1;

            if (flush_i) pending_valid_q <= 1'b0;
            else begin
                if (commit_pending) pending_valid_q <= 1'b0;
                if (result_o.valid) begin
                    pending_valid_q <= 1'b1;
                    pending_write_q <= do_write;
                    pending_tag_q <= issue_i.uop.rob_tag;
                    pending_addr_q <= d.csr_address;
                    pending_value_q <= new_val;
                end
            end

            // ---- accelerator finished: hardware clears bit0, records error ----
            if (activate_q && acc_done_i) begin
                activate_q <= 1'b0;
                error_q    <= acc_error_i;
            end

            // Architectural side effects occur once, on matching retirement.
            if (commit_pending && pending_write_q && !activate_q && !acc_done_i) begin
                case (pending_addr_q)
                    A_ACT: begin
                        activate_q <= pending_value_q[0]; // only bit0 is writable
                        error_q    <= 1'b0;         // "an idle write ... clears error"
                    end
                    A_LOC:   loc_q <= pending_value_q;
                    A_LEN:   len_q <= pending_value_q;
                    default: ;                      // read-only or unknown: ignore
                endcase
            end
        end
    end

    // ---- drive the accelerator interface ----
    assign acc_activate_o        = activate_q;
    assign acc_memory_location_o = loc_q;
    assign acc_length_o          = len_q;

endmodule
