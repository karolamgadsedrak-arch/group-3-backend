// Flat external ports give lint a complete integration boundary without
// suppressing undriven-signal diagnostics inside the backend.
module backend_lint_top
    import rv32_ooo_pkg::*;
(
    input logic clk_i, rst_ni, flush_i,
    input lane_count_t dispatch_count_i,
    input renamed_bundle_t dispatch_bundle_i,
    input rob_tag_t head_i, retire_tag_i,
    input logic retire_valid_i, mem_ready_i, mem_busy_i, mem_valid_i, done_i, error_i,
    input execution_result_t mem_result_i,
    output lane_count_t accept_o,
    output logic cv0_o, cv1_o, resolve_o, mispredict_o, mem_issue_o, mem_ready_o, activate_o,
    output execution_result_t c0_o, c1_o,
    output rob_tag_t branch_tag_o,
    output logic [31:0] pc_o, src1_o, src2_o, location_o, length_o,
    output renamed_uop_t mem_uop_o
);
    frontend_backend_if fe(clk_i,rst_ni);
    backend_memory_if mem();
    csr_accelerator_if acc();
    assign fe.dispatch_count=dispatch_count_i;
    assign fe.dispatch_bundle=dispatch_bundle_i;
    assign fe.rob_head_tag=head_i;
    assign fe.retire_valid=retire_valid_i;
    assign fe.retire_tag=retire_tag_i;
    assign mem.issue_ready=mem_ready_i;
    assign mem.busy=mem_busy_i;
    assign mem.result_valid=mem_valid_i;
    assign mem.result=mem_result_i;
    assign acc.done=done_i;
    assign acc.error=error_i;
    assign accept_o=fe.dispatch_accept_count;
    assign cv0_o=fe.completion_valid_0;
    assign cv1_o=fe.completion_valid_1;
    assign c0_o=fe.completion_0;
    assign c1_o=fe.completion_1;
    assign resolve_o=fe.branch_resolve_valid;
    assign mispredict_o=fe.branch_mispredict;
    assign branch_tag_o=fe.branch_result_tag;
    assign pc_o=fe.branch_result_pc;
    assign mem_issue_o=mem.issue_valid;
    assign mem_uop_o=mem.issue_uop;
    assign src1_o=mem.source_1;
    assign src2_o=mem.source_2;
    assign mem_ready_o=mem.result_ready;
    assign activate_o=acc.activate;
    assign location_o=acc.memory_location;
    assign length_o=acc.length;
    backend_top dut(.clk_i,.rst_ni,.flush_i,.fe,.mem,.acc);
endmodule
