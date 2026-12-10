// =============================================================================
// FILE: tb/tb_backend.sv
// WHAT: Self-checking testbench for backend_top.  NOT hardware.
//
// The backend can't run alone: it needs a frontend, an LSU and an
// accelerator.  This testbench pretends to be all of them:
//
//   FAKE FRONTEND  generates random RV32I uops, renames them (RAT + free
//                  list), hands out ROB tags with generations, keeps a ROB,
//                  takes a checkpoint at every branch, restores it on a
//                  mispredict, retires in order and frees old registers.
//   REFERENCE      runs every correct-path instruction IN ORDER the moment it
//   MODEL          is generated, so each ROB entry already knows the right
//                  answer before the backend computes it.
//   LSU MODEL      on backend_memory_if, with random latency and random
//                  backpressure (plus a 40-cycle stall every 600 cycles).
//   ACCELERATOR    on csr_accelerator_if: raises done 20 cycles after activate.
//
// After a mispredicted branch the frontend feeds 0-6 WRONG-PATH junk uops
// (ALU / load / store / CSR) with branch bit = 1.  They must be killed.
//
// CHECKS (matches the spec's backend verification list):
//   - every completion: tag is live, not completed twice, writeback flag,
//     pdst and value all correct
//   - every branch resolution: right tag, mispredict flag and next PC
//   - wrong-path uops: never complete after the kill, never retire, never
//     reach the LSU, never change a CSR
//   - memory and CSR uops only issue at the ROB head
//   - end of test: registers (through the final RAT), memory and CSRs equal
//     the reference; IQ and holds empty; accelerator handshake worked
//   - interface assertions (ENABLE_PROTOCOL_ASSERTIONS in frontend_backend_if)
//
// HOW TIME WORKS HERE
//   Everything happens in ONE "always @(posedge clk)" block.  At the clock
//   edge we read the backend's outputs (their values from the cycle that just
//   ended), update our models with BLOCKING (=) assignments, then drive the
//   next cycle's inputs with NON-BLOCKING (<=) assignments, which behave like
//   flip-flops.  One block = the order of model updates is always the same.
//
// Run options:  +N=<number of instructions>   (default 5000)
//               +verilator+seed+<n>           (different random program)
// =============================================================================
`timescale 1ns/1ps

module tb_backend;

    import rv32_ooo_pkg::*;

    // =========================================================================
    // KNOBS
    // =========================================================================
    int unsigned N_INSTR = 5000;       // correct-path instructions to run
    int unsigned TIMEOUT = 400000;     // cycles before we call it a deadlock
    initial begin
        if ($value$plusargs("N=%d", N_INSTR))
            $display("[tb] N_INSTR = %0d", N_INSTR);
    end
    initial begin
        string trace_path;
        if ($value$plusargs("TRACE=%s", trace_path)) begin
            $dumpfile(trace_path);
            $dumpvars(0, tb_backend);
        end
    end

    // =========================================================================
    // CLOCK, RESET, DUT
    // =========================================================================
    logic clk   = 1'b0;
    logic rst_n = 1'b0;
    always #5 clk = ~clk;              // 10 ns period

    initial begin
        repeat (5) @(posedge clk);     // hold reset for 5 cycles
        @(negedge clk) rst_n = 1'b1;   // release between edges (no race)
    end

    // The three shared interfaces
    frontend_backend_if fe  (.clk_i(clk), .rst_ni(rst_n));
    backend_memory_if   mem ();
    csr_accelerator_if  acc ();

    // DUT = "device under test"
    backend_top dut (
        .clk_i   (clk),
        .rst_ni  (rst_n),
        .flush_i (1'b0),
        .fe      (fe),
        .mem     (mem),
        .acc     (acc)
    );

    // =========================================================================
    // TYPES
    // =========================================================================
    // One "fetched" instruction waiting to be dispatched.
    typedef struct packed {
        decoded_uop_t d;
        logic         wrong;      // wrong-path junk (no expected answer)
        logic         is_br;      // control-flow instruction
        logic         exp_wb;     // should it write a register?
        logic [31:0]  exp_val;    // expected result value
        logic         exp_mis;    // expected mispredict flag
        logic [31:0]  exp_next;   // expected actual next PC
    } fq_t;

    // One entry of the testbench's ROB.
    typedef struct packed {
        logic        valid;
        rob_tag_t    tag;
        logic        done;
        logic        wrong;
        logic        has_dst;
        phys_reg_t   pdst;
        phys_reg_t   old_pdst;    // freed when this instruction retires
        logic        exp_wb;
        logic [31:0] exp_val;
        logic        is_br;
        logic        exp_mis;
        logic [31:0] exp_next;
    } rob_e_t;

    // =========================================================================
    // STATE
    // =========================================================================
    // ---- reference model (the "right answer") ----
    logic [31:0] ref_x   [32];     // architectural registers x0..x31
    logic [7:0]  ref_mem [256];    // 256 bytes of data memory
    logic [31:0] ref_csr_act, ref_csr_loc, ref_csr_len;
    logic [31:0] ref_pc;

    // ---- memory as the LSU model sees it (must end equal to ref_mem) ----
    logic [7:0]  dut_mem [256];

    // ---- rename + ROB (the fake frontend) ----
    phys_reg_t   rat    [32];      // architectural -> physical map
    phys_reg_t   ck_rat [32];      // checkpoint copy taken at a branch
    phys_reg_t   fl     [64];      // free list, circular FIFO
    int unsigned fl_rd, fl_wr, ck_fl_rd;
    rob_tag_t    head, tail, ck_tail, br_tag;
    logic        br_unresolved;    // is there a branch in flight?
    rob_e_t      rob    [ROB_ENTRY_COUNT];

    // ---- instruction supply ----
    fq_t          fq [$];          // fetch queue (program order)
    decoded_uop_t dq [$];          // directed instructions to inject
    int unsigned  gen_count;       // random correct-path instructions made so far
    logic         wrong_mode;      // currently fetching down a wrong path
    int unsigned  wrong_left;      // how much more junk to fetch

    // ---- what we offered on dispatch this cycle ----
    renamed_uop_t offered [2];
    lane_count_t  offered_cnt;

    // ---- LSU model ----
    logic              lsu_busy;
    int unsigned       lsu_lat;
    execution_result_t lsu_res;

    // ---- accelerator model ----
    int unsigned acc_cnt;
    logic        acc_seen_active;

    // ---- test phases + stats ----
    int unsigned phase, phase_wait;
    int unsigned errors, cycles, retired, mispredicts, resolves, completions,
                 max_iq, lsu_ops, csr_ops, killed;

    // =========================================================================
    // SMALL HELPERS
    // =========================================================================
    function automatic void err(input string s);
        errors++;
        if (errors <= 25) $display("[%0t] ERROR: %s", $time, s);
    endfunction

    // Only x0..x7 are used -> lots of register dependencies (RAW hazards).
    function automatic arch_reg_t rand_reg();
        return arch_reg_t'($urandom_range(7, 0));
    endfunction

    // Destination: mostly x1..x7, sometimes x0 (which must be ignored).
    function automatic arch_reg_t rand_rd();
        if ($urandom_range(9, 0) == 0) return '0;
        return arch_reg_t'($urandom_range(7, 1));
    endfunction

    function automatic logic [31:0] rand_imm12();
        logic [11:0] r;
        r = 12'($urandom());
        return {{20{r[11]}}, r};          // sign-extend 12 -> 32 bits
    endfunction

    // Branch offset: a multiple of 4, never 4 (so taken != fall-through).
    function automatic logic [31:0] rand_br_off();
        logic [31:0] v;
        v = 32'($urandom_range(16, 2)) * 32'd4;
        return ($urandom_range(1, 0) == 1) ? (32'd0 - v) : v;
    endfunction

    function automatic logic [31:0] read_x(input arch_reg_t r);
        return (r == '0) ? 32'd0 : ref_x[r];
    endfunction

    function automatic void write_x(input arch_reg_t r, input logic [31:0] v);
        if (r != '0) ref_x[r] = v;        // x0 stays 0
    endfunction

    // Reference ALU -- written separately from the RTL on purpose.
    function automatic logic [31:0] ref_alu(input alu_op_e op,
                                            input logic [31:0] a,
                                            input logic [31:0] b);
        case (op)
            ALU_ADD:    return a + b;
            ALU_SUB:    return a - b;
            ALU_SLL:    return a << b[4:0];
            ALU_SLT:    return ($signed(a) < $signed(b)) ? 32'd1 : 32'd0;
            ALU_SLTU:   return (a < b) ? 32'd1 : 32'd0;
            ALU_XOR:    return a ^ b;
            ALU_SRL:    return a >> b[4:0];
            ALU_SRA:    return 32'($signed(a) >>> b[4:0]);
            ALU_OR:     return a | b;
            ALU_AND:    return a & b;
            ALU_PASS_A: return a;
            ALU_PASS_B: return b;
            default:    return 32'd0;
        endcase
    endfunction

    // ---- byte-addressed little-endian loads/stores, reference memory ----
    function automatic logic [31:0] ref_load(input logic [31:0] addr,
                                             input mem_size_e sz, input logic uns);
        logic [7:0] a;
        a = addr[7:0];
        case (sz)
            MEM_BYTE: return uns ? {24'b0, ref_mem[a]} : {{24{ref_mem[a][7]}}, ref_mem[a]};
            MEM_HALF: return uns ? {16'b0, ref_mem[a+8'd1], ref_mem[a]}
                                 : {{16{ref_mem[a+8'd1][7]}}, ref_mem[a+8'd1], ref_mem[a]};
            default:  return {ref_mem[a+8'd3], ref_mem[a+8'd2], ref_mem[a+8'd1], ref_mem[a]};
        endcase
    endfunction

    function automatic void ref_store(input logic [31:0] addr,
                                      input mem_size_e sz, input logic [31:0] v);
        logic [7:0] a;
        a = addr[7:0];
        ref_mem[a] = v[7:0];
        if (sz != MEM_BYTE) ref_mem[a+8'd1] = v[15:8];
        if (sz == MEM_WORD) begin
            ref_mem[a+8'd2] = v[23:16];
            ref_mem[a+8'd3] = v[31:24];
        end
    endfunction

    // ---- same thing for the LSU model's memory ----
    function automatic logic [31:0] dut_load(input logic [31:0] addr,
                                             input mem_size_e sz, input logic uns);
        logic [7:0] a;
        a = addr[7:0];
        case (sz)
            MEM_BYTE: return uns ? {24'b0, dut_mem[a]} : {{24{dut_mem[a][7]}}, dut_mem[a]};
            MEM_HALF: return uns ? {16'b0, dut_mem[a+8'd1], dut_mem[a]}
                                 : {{16{dut_mem[a+8'd1][7]}}, dut_mem[a+8'd1], dut_mem[a]};
            default:  return {dut_mem[a+8'd3], dut_mem[a+8'd2], dut_mem[a+8'd1], dut_mem[a]};
        endcase
    endfunction

    function automatic void dut_store(input logic [31:0] addr,
                                      input mem_size_e sz, input logic [31:0] v);
        logic [7:0] a;
        a = addr[7:0];
        dut_mem[a] = v[7:0];
        if (sz != MEM_BYTE) dut_mem[a+8'd1] = v[15:8];
        if (sz == MEM_WORD) begin
            dut_mem[a+8'd2] = v[23:16];
            dut_mem[a+8'd3] = v[31:24];
        end
    endfunction

    // ---- reference CSRs ----
    function automatic logic [31:0] ref_csr_read(input logic [11:0] a);
        case (a)
            12'h7C0: return ref_csr_act;
            12'h7C1: return ref_csr_loc;
            12'h7C2: return ref_csr_len;
            default: return 32'd0;
        endcase
    endfunction

    function automatic void ref_csr_write(input logic [11:0] a, input logic [31:0] v);
        case (a)
            12'h7C0: ref_csr_act = {31'b0, v[0]};
            12'h7C1: ref_csr_loc = v;
            12'h7C2: ref_csr_len = v;
            default: ;
        endcase
    endfunction

    // A uop needs a new physical register if it writes a non-x0 register.
    function automatic logic has_dst(input decoded_uop_t d);
        return d.writes_rd && (d.rd != '0);
    endfunction

    // =========================================================================
    // DECODE BUILDERS -- produce what the frontend's decoder would produce
    // =========================================================================
    // A blank "nop-like" uop at a given PC.
    function automatic decoded_uop_t base_uop(input logic [31:0] pc);
        decoded_uop_t d;
        d                   = '0;
        d.pc                = pc;
        d.instruction       = 32'h0000_0013;   // encoding of "nop" (cosmetic only)
        d.predicted_next_pc = pc + 32'd4;
        d.uop_class         = UOP_ALU;
        d.alu_op            = ALU_ADD;
        d.operand_a_sel     = OPA_RS1;
        d.operand_b_sel     = OPB_IMM;
        d.branch_op         = BR_NONE;
        d.mem_cmd           = MEM_NONE;
        d.mem_size          = MEM_WORD;
        d.csr_cmd           = CSR_NONE;
        return d;
    endfunction

    function automatic alu_op_e pick_r();       // R-type operations
        case ($urandom_range(9, 0))
            0: return ALU_ADD;  1: return ALU_SUB;  2: return ALU_SLL;
            3: return ALU_SLT;  4: return ALU_SLTU; 5: return ALU_XOR;
            6: return ALU_SRL;  7: return ALU_SRA;  8: return ALU_OR;
            default: return ALU_AND;
        endcase
    endfunction

    function automatic alu_op_e pick_i();       // I-type operations
        case ($urandom_range(8, 0))
            0: return ALU_ADD;  1: return ALU_SLT;  2: return ALU_SLTU;
            3: return ALU_XOR;  4: return ALU_OR;   5: return ALU_AND;
            6: return ALU_SLL;  7: return ALU_SRL;
            default: return ALU_SRA;
        endcase
    endfunction

    // R-type, I-type, LUI or AUIPC.
    function automatic decoded_uop_t make_alu(input decoded_uop_t din);
        decoded_uop_t d;
        int unsigned  form;
        d           = din;
        d.uop_class = UOP_ALU;
        d.rd        = rand_rd();
        d.writes_rd = 1'b1;
        form = $urandom_range(9, 0);
        if (form <= 4) begin                                  // R-type: rd = rs1 op rs2
            d.rs1 = rand_reg(); d.rs2 = rand_reg();
            d.uses_rs1 = 1'b1;  d.uses_rs2 = 1'b1;
            d.operand_a_sel = OPA_RS1; d.operand_b_sel = OPB_RS2;
            d.alu_op = pick_r();
        end else if (form <= 7) begin                         // I-type: rd = rs1 op imm
            d.rs1 = rand_reg(); d.uses_rs1 = 1'b1;
            d.operand_a_sel = OPA_RS1; d.operand_b_sel = OPB_IMM;
            d.alu_op = pick_i();
            if (d.alu_op == ALU_SLL || d.alu_op == ALU_SRL || d.alu_op == ALU_SRA)
                d.immediate = 32'($urandom_range(31, 0));     // shift amount
            else
                d.immediate = rand_imm12();
        end else if (form == 8) begin                         // LUI: rd = imm
            d.operand_a_sel = OPA_ZERO; d.operand_b_sel = OPB_IMM;
            d.alu_op = ALU_ADD;
            d.immediate = {20'($urandom()), 12'b0};
        end else begin                                        // AUIPC: rd = pc + imm
            d.operand_a_sel = OPA_PC; d.operand_b_sel = OPB_IMM;
            d.alu_op = ALU_ADD;
            d.immediate = {20'($urandom()), 12'b0};
        end
        return d;
    endfunction

    // Load or store, byte/half/word, aligned address 0..255 (base = x0).
    function automatic decoded_uop_t make_mem(input decoded_uop_t din);
        decoded_uop_t d;
        int unsigned  bytes;
        d = din;
        case ($urandom_range(2, 0))
            0:       begin d.mem_size = MEM_BYTE; bytes = 1; end
            1:       begin d.mem_size = MEM_HALF; bytes = 2; end
            default: begin d.mem_size = MEM_WORD; bytes = 4; end
        endcase
        d.rs1 = '0; d.uses_rs1 = 1'b1;
        d.operand_a_sel = OPA_RS1; d.operand_b_sel = OPB_IMM; d.alu_op = ALU_ADD;
        d.immediate = 32'($urandom_range(255, 0)) & ~32'(bytes - 1);   // aligned
        if ($urandom_range(1, 0) == 1) begin                  // store: mem = rs2
            d.uop_class = UOP_STORE; d.mem_cmd = MEM_STORE;
            d.rs2 = rand_reg(); d.uses_rs2 = 1'b1;
            d.rd = '0; d.writes_rd = 1'b0;
        end else begin                                        // load: rd = mem
            d.uop_class = UOP_LOAD; d.mem_cmd = MEM_LOAD;
            d.rd = rand_rd(); d.writes_rd = 1'b1;
            d.load_unsigned = (bytes != 4) && ($urandom_range(1, 0) == 1);
        end
        return d;
    endfunction

    // CSR read/set/clear on MEMORY_LOCATION or LENGTH.
    function automatic decoded_uop_t make_csr(input decoded_uop_t din);
        decoded_uop_t d;
        d = din;
        d.uop_class   = UOP_CSR;
        d.csr_address = ($urandom_range(1, 0) == 1) ? 12'h7C1 : 12'h7C2;
        case ($urandom_range(2, 0))
            0:       d.csr_cmd = CSR_RW;
            1:       d.csr_cmd = CSR_RS;
            default: d.csr_cmd = CSR_RC;
        endcase
        d.csr_uses_immediate = ($urandom_range(1, 0) == 1);
        if (d.csr_uses_immediate) begin
            d.csr_immediate = 5'($urandom());
            d.rs1 = '0; d.uses_rs1 = 1'b0;
        end else begin
            d.rs1 = rand_reg(); d.uses_rs1 = 1'b1;
        end
        d.rd = rand_rd(); d.writes_rd = 1'b1;
        return d;
    endfunction

    // JAL (10%), JALR (10%) or a conditional branch (80%).
    function automatic decoded_uop_t make_branch(input decoded_uop_t din);
        decoded_uop_t d;
        int unsigned  k;
        d = din;
        k = $urandom_range(9, 0);
        if (k == 0) begin                                     // JAL
            d.uop_class = UOP_JUMP; d.branch_op = BR_JAL;
            d.rd = rand_rd(); d.writes_rd = 1'b1;
            d.immediate = rand_br_off();
            d.operand_a_sel = OPA_PC; d.operand_b_sel = OPB_FOUR;
        end else if (k == 1) begin                            // JALR
            d.uop_class = UOP_JUMP; d.branch_op = BR_JALR;
            d.rs1 = rand_reg(); d.uses_rs1 = 1'b1;
            d.rd = rand_rd(); d.writes_rd = 1'b1;
            d.immediate = rand_imm12();
            d.operand_a_sel = OPA_PC; d.operand_b_sel = OPB_FOUR;
        end else begin                                        // BEQ..BGEU
            d.uop_class = UOP_BRANCH;
            case ($urandom_range(5, 0))
                0: d.branch_op = BR_BEQ;  1: d.branch_op = BR_BNE;
                2: d.branch_op = BR_BLT;  3: d.branch_op = BR_BGE;
                4: d.branch_op = BR_BLTU; default: d.branch_op = BR_BGEU;
            endcase
            d.rs1 = rand_reg(); d.rs2 = rand_reg();
            d.uses_rs1 = 1'b1; d.uses_rs2 = 1'b1;
            d.immediate = rand_br_off();
        end
        return d;
    endfunction

    // =========================================================================
    // REFERENCE EXECUTION of one correct-path instruction (in program order)
    // =========================================================================
    // Computes the expected answer, updates ref_x / ref_mem / ref CSRs /
    // ref_pc, and for branches also PLAYS BRANCH PREDICTOR (right ~70%).
    function automatic fq_t exec_ref(input decoded_uop_t din);
        fq_t          e;
        decoded_uop_t d;
        logic [31:0]  a, b, v, addr, old, src, nw, target, actual, pred;
        logic         taken, do_wr;
        d = din;
        e = '0;
        e.exp_wb = has_dst(d);
        case (d.uop_class)
            UOP_LOAD: begin
                addr = read_x(d.rs1) + d.immediate;
                v = ref_load(addr, d.mem_size, d.load_unsigned);
                e.exp_val = v;
                write_x(d.rd, v);
                ref_pc = ref_pc + 32'd4;
            end
            UOP_STORE: begin
                addr = read_x(d.rs1) + d.immediate;
                ref_store(addr, d.mem_size, read_x(d.rs2));
                e.exp_wb = 1'b0;
                ref_pc = ref_pc + 32'd4;
            end
            UOP_CSR: begin
                src = d.csr_uses_immediate ? {27'b0, d.csr_immediate} : read_x(d.rs1);
                old = ref_csr_read(d.csr_address);
                do_wr = 1'b1;
                nw    = src;
                if (d.csr_cmd == CSR_RS) nw = old | src;
                if (d.csr_cmd == CSR_RC) nw = old & ~src;
                if (d.csr_cmd != CSR_RW)
                    do_wr = d.csr_uses_immediate ? (d.csr_immediate != '0) : (d.rs1 != '0);
                if (do_wr) ref_csr_write(d.csr_address, nw);
                e.exp_val = old;                       // rd gets the OLD value
                write_x(d.rd, old);
                ref_pc = ref_pc + 32'd4;
            end
            UOP_BRANCH, UOP_JUMP: begin
                a = read_x(d.rs1);
                b = read_x(d.rs2);
                case (d.branch_op)
                    BR_BEQ:  taken = (a == b);
                    BR_BNE:  taken = (a != b);
                    BR_BLT:  taken = ($signed(a) <  $signed(b));
                    BR_BGE:  taken = ($signed(a) >= $signed(b));
                    BR_BLTU: taken = (a <  b);
                    BR_BGEU: taken = (a >= b);
                    default: taken = 1'b1;             // JAL / JALR
                endcase
                target = (d.branch_op == BR_JALR) ? ((a + d.immediate) & ~32'd1)
                                                  : (d.pc + d.immediate);
                actual = taken ? target : (d.pc + 32'd4);

                // fake branch predictor: right 70% of the time
                if ($urandom_range(99, 0) < 70)
                    pred = actual;
                else if (actual == d.pc + 32'd4)
                    pred = (d.branch_op == BR_JALR) ? d.pc + 32'd8 : d.pc + d.immediate;
                else
                    pred = d.pc + 32'd4;
                d.predicted_next_pc = pred;

                e.is_br    = 1'b1;
                e.exp_next = actual;
                e.exp_mis  = (pred != actual);
                if (d.uop_class == UOP_JUMP) begin
                    e.exp_val = d.pc + 32'd4;          // link address
                    write_x(d.rd, d.pc + 32'd4);
                end else begin
                    e.exp_wb = 1'b0;                   // conditional: no rd
                end
                ref_pc = actual;
            end
            default: begin                             // ALU
                case (d.operand_a_sel)
                    OPA_RS1: a = read_x(d.rs1);
                    OPA_PC:  a = d.pc;
                    default: a = 32'd0;
                endcase
                case (d.operand_b_sel)
                    OPB_RS2:  b = read_x(d.rs2);
                    OPB_IMM:  b = d.immediate;
                    OPB_FOUR: b = 32'd4;
                    default:  b = 32'd0;
                endcase
                v = ref_alu(d.alu_op, a, b);
                e.exp_val = v;
                write_x(d.rd, v);
                ref_pc = ref_pc + 32'd4;
            end
        endcase
        e.d = d;
        return e;
    endfunction

    // Wrong-path junk: NOT executed by the reference (it must never count).
    function automatic fq_t gen_wrong();
        decoded_uop_t d;
        fq_t          e;
        int unsigned  k;
        d = base_uop(32'hBAD0_0000 + 32'($urandom_range(255, 0)) * 4);
        k = $urandom_range(99, 0);
        if (k < 60)      d = make_alu(d);
        else if (k < 85) d = make_mem(d);
        else             d = make_csr(d);
        e        = '0;
        e.d      = d;
        e.wrong  = 1'b1;
        e.exp_wb = has_dst(d);
        return e;
    endfunction

    // One random correct-path instruction: 55% ALU, 17% mem, 5% CSR, 23% branch.
    function automatic void gen_correct();
        decoded_uop_t d;
        fq_t          e;
        int unsigned  k;
        d = base_uop(ref_pc);
        k = $urandom_range(99, 0);
        if (k < 55)      d = make_alu(d);
        else if (k < 72) d = make_mem(d);
        else if (k < 77) d = make_csr(d);
        else             d = make_branch(d);
        e = exec_ref(d);
        fq.push_back(e);
        if (e.is_br && e.exp_mis) begin
            // after a mispredicted branch, "fetch" goes down the wrong path
            wrong_mode = 1'b1;
            wrong_left = $urandom_range(6, 0);
        end
    endfunction

    // Keep about 4 instructions in the fetch queue.
    function automatic void refill_fq();
        decoded_uop_t d;
        while (fq.size() < 4) begin
            if (wrong_mode) begin
                if (wrong_left == 0) break;      // wait for the resolve to redirect us
                fq.push_back(gen_wrong());
                wrong_left--;
            end else if (dq.size() > 0) begin
                d = dq.pop_front();              // directed instruction
                d.pc = ref_pc;
                d.predicted_next_pc = ref_pc + 32'd4;
                fq.push_back(exec_ref(d));
            end else if (gen_count < N_INSTR) begin
                gen_correct();
                gen_count++;
            end else begin
                break;                           // program finished
            end
        end
    endfunction

    // =========================================================================
    // FAKE FRONTEND: offer up to 2 renamed uops
    // =========================================================================
    // The rename here is TENTATIVE (temp copies).  It only becomes real in
    // commit_lane() for the lanes the backend actually accepts.
    function automatic void build_bundle();
        phys_reg_t    trat [32];
        int unsigned  tfl, count;
        rob_tag_t     ttail;
        logic         tbb, need;
        renamed_uop_t u;
        fq_t          e;

        offered[0]  = '0;
        offered[1]  = '0;
        offered_cnt = 2'd0;
        trat  = rat;
        tfl   = fl_rd;
        ttail = tail;
        tbb   = br_unresolved;
        count = int'(rob_tag_distance(tail, head));     // ROB occupancy

        if ($urandom_range(99, 0) < 8) return;          // random frontend bubble

        for (int l = 0; l < 2; l++) begin
            if (l >= fq.size()) break;                   // nothing fetched
            e = fq[l];
            if (count + l >= ROB_ENTRY_COUNT) break;     // ROB full
            if (e.is_br && tbb) break;                   // one unresolved branch
            need = has_dst(e.d);
            if (need && (fl_wr == tfl)) break;           // out of free registers

            u                 = '0;
            u.decoded         = e.d;
            u.rob_tag         = ttail;
            u.psrc1           = trat[e.d.rs1];
            u.psrc2           = trat[e.d.rs2];
            u.has_destination = need;
            if (need) begin
                u.pdst = fl[tfl % 64];
                tfl++;
                trat[e.d.rd] = u.pdst;                   // lane1 sees lane0's rename
            end
            u.under_unresolved_branch = tbb;             // branch itself has 0
            if (e.is_br) tbb = 1'b1;                     // everything after it has 1

            offered[l]  = u;
            offered_cnt = offered_cnt + 2'd1;
            ttail       = increment_rob_tag(ttail, 2'd1);
        end
    endfunction

    // Make one accepted lane real: update RAT, free list, ROB, checkpoint.
    function automatic void commit_lane(input int l);
        fq_t          e;
        renamed_uop_t u;
        rob_e_t       r;
        e = fq.pop_front();
        u = offered[l];
        if (u.rob_tag != tail) err("commit: tag is not the ROB tail");

        r          = '0;
        r.valid    = 1'b1;
        r.tag      = u.rob_tag;
        r.wrong    = e.wrong;
        r.has_dst  = u.has_destination;
        r.pdst     = u.pdst;
        r.exp_wb   = e.exp_wb;
        r.exp_val  = e.exp_val;
        r.is_br    = e.is_br;
        r.exp_mis  = e.exp_mis;
        r.exp_next = e.exp_next;
        if (u.has_destination) begin
            r.old_pdst  = rat[e.d.rd];       // freed when this retires
            rat[e.d.rd] = u.pdst;
            fl_rd++;
        end
        rob[u.rob_tag.index] = r;
        tail = increment_rob_tag(tail, 2'd1);

        if (e.is_br) begin                   // checkpoint right after the branch
            br_unresolved = 1'b1;
            br_tag        = u.rob_tag;
            ck_rat        = rat;
            ck_fl_rd      = fl_rd;
            ck_tail       = tail;
        end
    endfunction

    // Check one completion against the testbench ROB.
    function automatic void check_completion(input execution_result_t c);
        rob_e_t r;
        r = rob[c.rob_tag.index];
        completions++;
        if (!r.valid || r.tag != c.rob_tag) begin
            err($sformatf("completion for non-live tag {%0d,%0d}",
                          c.rob_tag.generation, c.rob_tag.index));
            return;
        end
        if (r.done) begin
            err($sformatf("double completion for tag {%0d,%0d}",
                          c.rob_tag.generation, c.rob_tag.index));
            return;
        end
        rob[c.rob_tag.index].done = 1'b1;
        if (r.wrong) return;                 // wrong path may complete BEFORE the kill
        if (c.writeback_valid != r.exp_wb)
            err($sformatf("tag {%0d,%0d}: writeback_valid=%0b expected %0b",
                          c.rob_tag.generation, c.rob_tag.index, c.writeback_valid, r.exp_wb));
        else if (r.exp_wb) begin
            if (c.writeback_pdst != r.pdst)
                err($sformatf("tag {%0d,%0d}: pdst p%0d expected p%0d",
                              c.rob_tag.generation, c.rob_tag.index, c.writeback_pdst, r.pdst));
            if (c.value != r.exp_val)
                err($sformatf("tag {%0d,%0d}: value %h expected %h",
                              c.rob_tag.generation, c.rob_tag.index, c.value, r.exp_val));
        end
    endfunction

    // Branch resolution: check it, and on a mispredict restore the checkpoint.
    function automatic void handle_resolve();
        rob_e_t   r;
        rob_tag_t t;
        resolves++;
        if (!br_unresolved || fe.branch_result_tag != br_tag) begin
            err("branch resolve for a tag that is not the unresolved branch");
            return;
        end
        r = rob[br_tag.index];
        if (fe.branch_mispredict != r.exp_mis)
            err($sformatf("branch {%0d,%0d}: mispredict=%0b expected %0b",
                          br_tag.generation, br_tag.index, fe.branch_mispredict, r.exp_mis));
        if (fe.branch_result_pc != r.exp_next)
            err($sformatf("branch {%0d,%0d}: next pc %h expected %h",
                          br_tag.generation, br_tag.index, fe.branch_result_pc, r.exp_next));
        if (fe.branch_mispredict) begin
            mispredicts++;
            // squash every ROB entry younger than the branch
            t = increment_rob_tag(br_tag, 2'd1);
            while (t != tail) begin
                if (!rob[t.index].wrong) err("mispredict squashed a correct-path instruction");
                rob[t.index].valid = 1'b0;
                killed++;
                t = increment_rob_tag(t, 2'd1);
            end
            // restore RAT / free list / ROB tail
            tail  = ck_tail;
            rat   = ck_rat;
            fl_rd = ck_fl_rd;
            // throw away the wrong-path fetch queue
            foreach (fq[i])
                if (!fq[i].wrong) err("fetch queue held correct path after a mispredict");
            fq.delete();
            wrong_mode = 1'b0;
            wrong_left = 0;
        end
        br_unresolved = 1'b0;
    endfunction

    // Is everything finished and empty?
    function automatic logic drained();
        return (fq.size() == 0) && (dq.size() == 0) && !wrong_mode && !br_unresolved &&
               (head == tail) && (gen_count >= N_INSTR);
    endfunction

    // End-of-test comparison against the reference model.
    // "dut.u_prf.regs_q" reaches INSIDE the design (hierarchical reference).
    function automatic void final_checks();
        $display("[tb] ---- final checks ----");
        for (int i = 1; i < 32; i++)
            if (dut.u_prf.regs_q[rat[i]] !== ref_x[i])
                err($sformatf("x%0d (p%0d) = %h expected %h",
                              i, rat[i], dut.u_prf.regs_q[rat[i]], ref_x[i]));
        for (int i = 0; i < 256; i++)
            if (dut_mem[i] !== ref_mem[i])
                err($sformatf("mem[%0d] = %h expected %h", i, dut_mem[i], ref_mem[i]));
        if (dut.u_csr.loc_q !== ref_csr_loc) err("CSR 0x7C1 mismatch (speculative CSR write?)");
        if (dut.u_csr.len_q !== ref_csr_len) err("CSR 0x7C2 mismatch (speculative CSR write?)");
        if (dut.iq_occupancy != '0)          err("IQ not empty at end of test");
        if (!dut.holds_empty)                err("result holds not empty at end of test");
        for (int i = 0; i < ROB_ENTRY_COUNT; i++)
            if (dut.live[i].valid) err("live identity leaked after retirement");
        if (fl_wr - fl_rd != PHYS_REG_COUNT - ARCH_REG_COUNT)
            err("free list leak in the testbench model");
    endfunction

    // =========================================================================
    // THE CLOCKED MODEL -- everything, once per cycle, in a fixed order
    // =========================================================================
    always @(posedge clk) begin
        if (!rst_n) begin
            // ---------------- reset the whole model ----------------
            for (int i = 0; i < 32; i++) begin ref_x[i] = '0; rat[i] = phys_reg_t'(i); end
            for (int i = 0; i < 256; i++) begin ref_mem[i] = '0; dut_mem[i] = '0; end
            for (int i = 0; i < 64; i++) fl[i] = '0;
            for (int i = 0; i < 32; i++) fl[i] = phys_reg_t'(32 + i);   // p32..p63 free
            fl_rd = 0; fl_wr = 32;
            for (int i = 0; i < ROB_ENTRY_COUNT; i++) rob[i] = '0;
            head = '0; tail = '0; br_unresolved = 1'b0; br_tag = '0;
            ref_pc = RESET_PC; ref_csr_act = '0; ref_csr_loc = '0; ref_csr_len = '0;
            fq.delete(); dq.delete();
            gen_count = 0; wrong_mode = 1'b0; wrong_left = 0;
            offered[0] = '0; offered[1] = '0; offered_cnt = '0;
            lsu_busy = 1'b0; lsu_lat = 0; lsu_res = '0;
            acc_cnt = 0; acc_seen_active = 1'b0;
            phase = 0; phase_wait = 0;
            errors = 0; cycles = 0; retired = 0; mispredicts = 0; resolves = 0;
            completions = 0; max_iq = 0; lsu_ops = 0; csr_ops = 0; killed = 0;

            fe.dispatch_count  <= '0;
            fe.dispatch_bundle <= '0;
            fe.rob_head_tag    <= '0;
            fe.retire_valid    <= 1'b0;
            fe.retire_tag      <= '0;
            mem.issue_ready    <= 1'b0;
            mem.busy           <= 1'b0;
            mem.result_valid   <= 1'b0;
            mem.result         <= '0;
            acc.done           <= 1'b0;
            acc.error          <= 1'b0;
        end else begin
            int unsigned  n_acc;
            logic         ret_v;
            rob_tag_t     ret_t;

            cycles++;
            if (int'(dut.iq_occupancy) > max_iq) max_iq = int'(dut.iq_occupancy);

            // ---------- 1. dispatch handshake: commit what was accepted ----------
            n_acc = int'(fe.dispatch_accept_count);
            if (n_acc > int'(offered_cnt)) err("accepted more uops than offered");
            if (fe.branch_resolve_valid && n_acc != 0) err("dispatch accepted during resolve");
            for (int l = 0; l < 2; l++)
                if (l < n_acc) commit_lane(l);

            // ---------- 2. completions ----------
            if (fe.completion_valid_0) check_completion(fe.completion_0);
            if (fe.completion_valid_1) check_completion(fe.completion_1);

            // ---------- 3. branch resolution (same edge as the backend) ----------
            if (fe.branch_resolve_valid) handle_resolve();

            // ---------- 4. LSU model ----------
            if (mem.result_valid && mem.result_ready) lsu_busy = 1'b0;   // result taken
            if (mem.issue_valid && mem.issue_ready) begin                // new request
                renamed_uop_t u;
                logic [31:0]  addr;
                u = mem.issue_uop;
                lsu_ops++;
                if (u.rob_tag != fe.rob_head_tag) err("memory uop issued before reaching the ROB head");
                if (!rob[u.rob_tag.index].valid || rob[u.rob_tag.index].wrong)
                    err("wrong-path memory uop reached the LSU");
                addr = mem.source_1 + u.decoded.immediate;
                lsu_res = '0;
                lsu_res.rob_tag = u.rob_tag;
                lsu_res.under_unresolved_branch = u.under_unresolved_branch;
                if (u.decoded.mem_cmd == MEM_STORE) begin
                    dut_store(addr, u.decoded.mem_size, mem.source_2);
                end else begin
                    lsu_res.writeback_valid = u.has_destination;
                    lsu_res.writeback_pdst  = u.pdst;
                    lsu_res.value = dut_load(addr, u.decoded.mem_size, u.decoded.load_unsigned);
                end
                lsu_busy = 1'b1;
                lsu_lat  = $urandom_range(4, 0);                         // 0-4 extra cycles
            end else if (lsu_busy && lsu_lat > 0) begin
                lsu_lat--;
            end
            mem.result_valid <= lsu_busy && (lsu_lat == 0);
            mem.result       <= lsu_res;
            mem.busy         <= lsu_busy;
            // backpressure: random 20%, plus a 40-cycle stall every 600 cycles
            mem.issue_ready  <= !lsu_busy && ($urandom_range(4, 0) != 0) &&
                                ((cycles % 600) >= 40);

            // CSR uops must also be head-only and never wrong-path
            if (dut.csr_issue.valid) begin
                csr_ops++;
                if (dut.csr_issue.uop.rob_tag != fe.rob_head_tag)
                    err("CSR uop issued before reaching the ROB head");
                if (rob[dut.csr_issue.uop.rob_tag.index].wrong)
                    err("wrong-path CSR uop executed");
            end

            // The shared interface carries exactly one retirement identity per cycle.
            ret_v = 1'b0;
            ret_t = '0;
            for (int n = 0; n < 1; n++) begin
                if (head != tail && rob[head.index].valid && rob[head.index].done) begin
                    if (rob[head.index].wrong) err("wrong-path instruction retired");
                    if (rob[head.index].is_br && br_unresolved && br_tag == head)
                        err("branch completed before it resolved");
                    if (rob[head.index].has_dst) begin
                        fl[fl_wr % 64] = rob[head.index].old_pdst;   // free the OLD mapping
                        fl_wr++;
                    end
                    rob[head.index].valid = 1'b0;
                    if (!ret_v) begin ret_v = 1'b1; ret_t = head; end
                    head = increment_rob_tag(head, 2'd1);
                    retired++;
                end else begin
                    break;
                end
            end
            fe.retire_valid <= ret_v;
            fe.retire_tag   <= ret_t;
            fe.rob_head_tag <= head;

            // ---------- 6. accelerator model ----------
            if (acc.activate) acc_seen_active = 1'b1;
            if (acc.activate && !acc.done) begin
                acc_cnt++;
                if (acc_cnt == 20) begin
                    acc.done  <= 1'b1;
                    acc.error <= 1'b0;
                end
            end else if (!acc.activate) begin
                acc_cnt = 0;
                acc.done <= 1'b0;              // done drops once activate clears
            end

            // ---------- 7. test phases ----------
            //   0: random program   1: start accelerator   2: read it back + finish
            case (phase)
                0: if (drained()) begin
                       decoded_uop_t d;
                       $display("[tb] random phase done at cycle %0d", cycles);
                       // CSRRWI x0, 0x7C0, 1  -> start the accelerator
                       d = base_uop(ref_pc);
                       d.uop_class = UOP_CSR; d.csr_cmd = CSR_RW; d.csr_address = 12'h7C0;
                       d.csr_uses_immediate = 1'b1; d.csr_immediate = 5'd1;
                       d.rd = '0; d.writes_rd = 1'b0;
                       dq.push_back(d);
                       phase = 1;
                   end
                1: if (drained() && acc_seen_active && !acc.activate) begin
                       decoded_uop_t d;
                       ref_csr_act = '0;          // hardware cleared bit0
                       // CSRRS x5, 0x7C0, x0  -> must read 0
                       d = base_uop(ref_pc);
                       d.uop_class = UOP_CSR; d.csr_cmd = CSR_RS; d.csr_address = 12'h7C0;
                       d.rs1 = '0; d.uses_rs1 = 1'b1;
                       d.rd = 5'd5; d.writes_rd = 1'b1;
                       dq.push_back(d);
                       phase = 2;
                       phase_wait = 0;
                   end else if (drained()) begin
                       phase_wait++;
                       if (phase_wait > 1000) begin
                           err("accelerator handshake never completed");
                           phase = 2;
                           phase_wait = 0;
                       end
                   end
                // Wait for completion/PRF and retirement NBA updates to settle.
                2: if (drained() && phase_wait >= 3) begin
                       final_checks();
                       $display("[tb] cycles=%0d retired=%0d IPC=%0d.%02d",
                                cycles, retired, retired / cycles, (retired * 100 / cycles) % 100);
                       $display("[tb] completions=%0d resolves=%0d mispredicts=%0d killed=%0d",
                                completions, resolves, mispredicts, killed);
                       $display("[tb] lsu_ops=%0d csr_ops=%0d max_iq_occupancy=%0d",
                                lsu_ops, csr_ops, max_iq);
                       if (errors == 0) begin
                           $display("[tb] TEST PASSED");
                           $finish;
                       end else begin
                           $display("[tb] TEST FAILED with %0d errors", errors);
                           $fatal(1, "tb_backend failed");
                       end
                   end else if (drained()) phase_wait++;
                default: ;
            endcase

            // ---------- deadlock guard ----------
            if (cycles > TIMEOUT) begin
                $display("[tb] TIMEOUT: retired=%0d head={%0d,%0d} tail={%0d,%0d} fq=%0d",
                         retired, head.generation, head.index, tail.generation, tail.index,
                         fq.size());
                $fatal(1, "tb_backend timeout (deadlock?)");
            end

            // ---------- 8. offer the next dispatch bundle ----------
            refill_fq();
            build_bundle();
            fe.dispatch_count  <= offered_cnt;
            fe.dispatch_bundle <= '{lane0: offered[0], lane1: offered[1]};
        end
    end

endmodule
