`timescale 1ns/1ps
module tb_backend_directed;
    import rv32_ooo_pkg::*;
    import backend_pkg::*;
    logic clk=0, rst_n=0, flush=0;
    frontend_backend_if fe(clk,rst_n);
    backend_memory_if mem();
    csr_accelerator_if acc();
    backend_top dut(.clk_i(clk),.rst_ni(rst_n),.flush_i(flush),.fe,.mem,.acc);

    issue_pkt_t arithmetic_issue;
    fu_result_t arithmetic_result, branch_result;
    logic branch_valid, branch_miss;
    logic [31:0] branch_pc;
    backend_alu arithmetic(.issue_i(arithmetic_issue),.result_o(arithmetic_result));
    backend_branch_unit branch_check(.issue_i(arithmetic_issue),.result_o(branch_result),
        .resolve_valid_o(branch_valid),.mispredict_o(branch_miss),.actual_next_pc_o(branch_pc));

    // Isolated completion inputs allow malformed/stale responses to be tested.
    fu_result_t ua[NUM_ALU], ub, uc;
    logic ulvalid, ulready, ukill, uclear, uflush, uempty;
    execution_result_t ulres, ucomp[NUM_BCAST];
    live_entry_t ulive[ROB_ENTRY_COUNT];
    logic uowner_valid[PHYS_REG_COUNT], ufree[NUM_HOLDS];
    rob_tag_t uowner[PHYS_REG_COUNT];
    bcast_t ubcast[NUM_BCAST];
    backend_completion completion_check(.clk_i(clk),.rst_ni(rst_n),.flush_i(uflush),
        .kill_i(ukill),.clear_i(uclear),.alu_res_i(ua),.br_res_i(ub),.csr_res_i(uc),
        .lsu_valid_i(ulvalid),.lsu_res_i(ulres),.lsu_ready_o(ulready),.live_i(ulive),
        .owner_valid_i(uowner_valid),.owner_i(uowner),.hold_free_o(ufree),
        .bcast_o(ubcast),.comp_o(ucomp),.holds_empty_o(uempty));

    // Isolated IQ with blocked execution resources exercises true full capacity.
    lane_count_t qcount, qaccept;
    renamed_bundle_t qbundle;
    phys_reg_t qaddr[NUM_RPORTS];
    logic [31:0] qdata[NUM_RPORTS];
    logic qready[NUM_RPORTS], qalu_free[NUM_ALU];
    rob_tag_t qowner[NUM_RPORTS];
    alloc_t qalloc[2];
    bcast_t qbcast[NUM_BCAST];
    issue_pkt_t qalu[NUM_ALU], qbc, qmem;
    logic [IQ_CNT_W-1:0] qoccupancy;
    backend_iq queue_check(.clk_i(clk),.rst_ni(rst_n),.flush_i(flush),.kill_i(1'b0),
        .clear_i(1'b0),.block_dispatch_i(flush),.dispatch_count_i(qcount),
        .dispatch_bundle_i(qbundle),.dispatch_accept_count_o(qaccept),.prf_raddr_o(qaddr),
        .prf_rdata_i(qdata),.prf_rready_i(qready),.prf_rowner_i(qowner),.alloc_o(qalloc),
        .bcast_i(qbcast),.rob_head_tag_i(rob_tag_t'('0)),.alu_free_i(qalu_free),
        .br_free_i(1'b0),.csr_free_i(1'b0),.mem_ready_i(1'b0),.alu_issue_o(qalu),
        .brcsr_issue_o(qbc),.mem_issue_o(qmem),.occupancy_o(qoccupancy));

    int seen[64], useen[64], max_parallel_alu, checks, resolves;
    logic [31:0] values[64];
    always @(posedge clk) if(rst_n) begin
        int n;
        n=0;
        for(int a=0;a<NUM_ALU;a++) if(dut.alu_issue[a].valid) n++;
        if(n>max_parallel_alu) max_parallel_alu=n;
        if(fe.completion_valid_0) begin
            seen[flatten_rob_tag(fe.completion_0.rob_tag)]++;
            values[flatten_rob_tag(fe.completion_0.rob_tag)]=fe.completion_0.value;
        end
        if(fe.completion_valid_1) begin
            seen[flatten_rob_tag(fe.completion_1.rob_tag)]++;
            values[flatten_rob_tag(fe.completion_1.rob_tag)]=fe.completion_1.value;
        end
        for(int b=0;b<NUM_BCAST;b++) if(ubcast[b].valid) useen[flatten_rob_tag(ubcast[b].tag)]++;
        if(fe.branch_resolve_valid) resolves++;
    end

    task automatic tick;
        #4;clk=1;#1;clk=0;#5;
    endtask
    task automatic check(input logic condition,input string what);
        checks++;
        if(condition!==1'b1) $fatal(1,"DIRECTED FAIL: %s",what);
    endtask
    function automatic rob_tag_t tag(input int n);
        return rob_tag_t'(6'(n));
    endfunction
    function automatic renamed_uop_t alu(input int id,input int dst,input int imm,input int src=0);
        renamed_uop_t u;
        u='0;u.rob_tag=tag(id);u.has_destination=1;u.pdst=phys_reg_t'(dst);
        u.psrc1=phys_reg_t'(src);u.decoded.pc=32'h100+32'(id)*4;
        u.decoded.uop_class=UOP_ALU;u.decoded.alu_op=ALU_ADD;
        u.decoded.operand_a_sel=OPA_RS1;u.decoded.operand_b_sel=OPB_IMM;
        u.decoded.uses_rs1=1;u.decoded.rs1=src==0 ? 5'd0 : 5'd1;
        u.decoded.rd=5'd1;u.decoded.writes_rd=1;u.decoded.immediate=32'(imm);
        return u;
    endfunction
    function automatic renamed_uop_t load_uop(input int id,input int dst);
        renamed_uop_t u;
        u=alu(id,dst,0);u.decoded.uop_class=UOP_LOAD;
        u.decoded.mem_cmd=MEM_LOAD;u.decoded.mem_size=MEM_WORD;
        return u;
    endfunction
    function automatic renamed_uop_t csr_uop(input int id,input logic[11:0] addr,input int value);
        renamed_uop_t u;
        u=alu(id,8,0);u.has_destination=0;u.decoded.rd=0;
        u.decoded.uop_class=UOP_CSR;u.decoded.csr_cmd=CSR_RW;
        u.decoded.csr_address=addr;u.decoded.csr_uses_immediate=1;
        u.decoded.csr_immediate=5'(value);
        return u;
    endfunction
    task automatic reset_all;
        rst_n=0;flush=0;
        fe.dispatch_count=0;fe.dispatch_bundle='0;fe.rob_head_tag='0;
        fe.retire_valid=0;fe.retire_tag='0;
        mem.issue_ready=0;mem.busy=0;mem.result_valid=0;mem.result='0;
        acc.done=0;acc.error=0;arithmetic_issue='0;
        for(int a=0;a<NUM_ALU;a++) begin ua[a]='0;qalu_free[a]=0;end
        ub='0;uc='0;ulvalid=0;ulres='0;ukill=0;uclear=0;uflush=0;
        for(int l=0;l<ROB_ENTRY_COUNT;l++) ulive[l]='0;
        for(int r=0;r<PHYS_REG_COUNT;r++) begin uowner_valid[r]=0;uowner[r]='0;seen[r]=0;useen[r]=0;values[r]=0;end
        qcount=0;qbundle='0;
        for(int r=0;r<NUM_RPORTS;r++) begin qdata[r]=0;qready[r]=0;qowner[r]='0;end
        for(int b=0;b<NUM_BCAST;b++) qbcast[b]='0;
        max_parallel_alu=0;resolves=0;
        tick();tick();rst_n=1;#1;
    endtask
    task automatic send(input renamed_uop_t a,input renamed_uop_t b,input int count);
        fe.dispatch_bundle='{lane0:a,lane1:b};fe.dispatch_count=lane_count_t'(count);
        #1;check(fe.dispatch_accept_count==lane_count_t'(count),"ordered dispatch acceptance");
        tick();fe.dispatch_count=0;fe.dispatch_bundle='0;#1;
    endtask
    task automatic retire(input int id);
        fe.retire_tag=tag(id);fe.retire_valid=1;tick();fe.retire_valid=0;#1;
    endtask
    task automatic memory_result(input int id,input int dst,input logic [31:0] value);
        mem.result='0;mem.result.rob_tag=tag(id);mem.result.writeback_valid=1;
        mem.result.writeback_pdst=phys_reg_t'(dst);mem.result.value=value;mem.result_valid=1;
        #1;check(mem.result_ready,"memory response accepted or safely drained");tick();mem.result_valid=0;#1;
    endtask
    function automatic fu_result_t unit_result(input int id,input int dst);
        fu_result_t r;
        r='0;r.valid=1;r.res.rob_tag=tag(id);r.res.writeback_valid=1;
        r.res.writeback_pdst=phys_reg_t'(dst);r.res.value=32'(100+id);
        return r;
    endfunction
    task automatic unit_live(input int id,input int dst);
        ulive[id%16]='0;ulive[id%16].valid=1;ulive[id%16].tag=tag(id);
        ulive[id%16].issued=1;ulive[id%16].has_dst=1;ulive[id%16].pdst=phys_reg_t'(dst);
        uowner_valid[dst]=1;uowner[dst]=tag(id);
    endtask

    initial begin : tests
        renamed_uop_t a,b;
        logic [31:0] expect_alu[12];
        logic [31:0] expected;
        branch_op_e ops[8];
        logic taken[8];
        checks=0;
        reset_all();
        expect_alu='{32'hfffffff3,32'hffffffed,32'hffffff80,32'd1,32'd0,32'hfffffff3,
                     32'h1ffffffe,32'hfffffffe,32'hfffffff3,32'd0,32'hfffffff0,32'd3};
        arithmetic_issue.valid=1;arithmetic_issue.uop=alu(0,8,0);
        arithmetic_issue.src1=32'hfffffff0;arithmetic_issue.src2=3;
        arithmetic_issue.uop.decoded.operand_b_sel=OPB_RS2;
        for(int op=0;op<12;op++) begin
            arithmetic_issue.uop.decoded.alu_op=alu_op_e'(op);#1;
            check(arithmetic_result.res.value==expect_alu[op],$sformatf("ALU operation %0d",op));
        end
        arithmetic_issue.uop.decoded.alu_op=ALU_ADD;
        arithmetic_issue.uop.decoded.operand_a_sel=OPA_PC;arithmetic_issue.uop.decoded.operand_b_sel=OPB_FOUR;
        #1;check(arithmetic_result.res.value==32'h104,"PC operand mux");
        arithmetic_issue.uop.decoded.illegal=1;#1;
        check(!arithmetic_result.res.writeback_valid,"illegal instruction has no writeback");
        arithmetic_issue.uop.decoded.illegal=0;
        ops='{BR_BEQ,BR_BNE,BR_BLT,BR_BGE,BR_BLTU,BR_BGEU,BR_JAL,BR_JALR};
        taken='{0,1,1,0,0,1,1,1};
        for(int i=0;i<8;i++) begin
            arithmetic_issue.uop.decoded.branch_op=ops[i];arithmetic_issue.uop.decoded.immediate=16;
            expected=taken[i] ? (i==7 ? 32'h0 : 32'h110) : 32'h104;
            arithmetic_issue.uop.decoded.predicted_next_pc=expected;#1;
            check(branch_valid && !branch_miss && branch_pc==expected,$sformatf("branch operation %0d",i));
        end
        arithmetic_issue.src1=32'h101;arithmetic_issue.uop.decoded.immediate=4;
        arithmetic_issue.uop.decoded.predicted_next_pc=32'h100;#1;
        check(branch_pc==32'h104 && branch_miss && branch_result.res.value==32'h104,"JALR low-bit clearing and link");
        $display("[directed] ALU and branch vectors passed");

        reset_all();
        a=alu(0,32,17);b=alu(1,33,5,32);send(a,b,2);
        repeat(7) tick();
        check(seen[0]==1 && seen[1]==1 && values[1]==22,"same-bundle RAW and exactly-once wakeup");
        check(dut.u_prf.regs_q[33]==22,"dependent PRF value");
        retire(0);retire(1);
        check(!dut.live[0].valid && !dut.live[1].valid,"all retirement identities cleaned up");
        $display("[directed] dispatch, RAW, forwarding and retirement passed");

        reset_all();
        a=load_uop(0,32);send(a,'0,1);
        a=alu(1,33,1,32);b=alu(2,34,2,32);send(a,b,2);
        a=alu(3,35,3,32);b=alu(4,36,4,32);send(a,b,2);
        #1;check(mem.issue_valid,"memory valid is independent of ready");
        a=mem.issue_uop;repeat(3) begin tick();check(mem.issue_valid && mem.issue_uop==a,"stalled memory request remains stable");end
        mem.issue_ready=1;tick();mem.issue_ready=0;
        memory_result(0,32,10);repeat(10) tick();
        check(max_parallel_alu==3,"three oldest ready ALUs issue in parallel");
        for(int i=1;i<=4;i++) check(seen[i]==1 && values[i]==32'(10+i),"wakeup fanout and contention");
        $display("[directed] LSU stall, variable latency and ALU contention passed");

        reset_all();
        for(int i=0;i<7;i++) begin
            qbundle='{lane0:alu(2*i,32+2*i,0),lane1:alu(2*i+1,33+2*i,0)};qcount=2;
            #1;check(qaccept==2,"IQ accepts two while space exists");tick();
        end
        qbundle='{lane0:alu(14,46,0),lane1:alu(15,47,0)};qcount=1;tick();
        qbundle='{lane0:alu(15,47,0),lane1:alu(16,48,0)};
        qcount=2;#1;check(qaccept==1,"one free IQ slot accepts lane zero only");tick();
        #1;check(qoccupancy==16 && qaccept==0,"full IQ backpressures dispatch");
        qcount=0;flush=1;#1;check(qaccept==0,"flush blocks dispatch");tick();flush=0;
        check(qoccupancy==0,"flush empties all IQ entries");
        qowner[0]=tag(2);qbcast[0]='{valid:1,tag:tag(3),wb:1,pdst:phys_reg_t'(32),value:32'hbad};
        qbundle='{lane0:alu(0,33,1,32),lane1:'0};qcount=1;tick();qcount=0;
        check(!queue_check.iq_q[0].src1.ready && queue_check.iq_q[0].src1.producer==tag(2),
              "dispatch bypass rejects matching physical ID with wrong producer tag");
        qbcast[0].tag=tag(2);qbcast[0].value=77;tick();
        check(queue_check.iq_q[0].src1.ready && queue_check.iq_q[0].src1.value==77,
              "matching producer wakes the waiting source");
        $display("[directed] IQ full, prefix acceptance and flush passed");

        reset_all();
        for(int i=0;i<6;i++) unit_live(i,16+i);
        for(int i=0;i<3;i++) ua[i]=unit_result(i,16+i);
        ub=unit_result(3,19);uc=unit_result(4,20);ulvalid=1;ulres=unit_result(5,21).res;
        tick();for(int i=0;i<3;i++) ua[i]='0;ub='0;uc='0;ulvalid=0;
        repeat(4) tick();
        for(int i=0;i<6;i++) check(useen[i]==1,"six simultaneous results retained and arbitrated exactly once");
        check(uempty,"all result holds drained");
        for(int mode=0;mode<4;mode++) begin
            reset_all();unit_live(0,16);ua[0]=unit_result(0,16);
            if(mode==0) ulive[0].issued=0;
            if(mode==1) ulive[0].tag=tag(16);
            if(mode==2) uowner[16]=tag(1);
            if(mode==3) begin ulive[0].bb=1;ukill=1;end
            tick();ua[0]='0;repeat(2) tick();
            check(useen[0]==0,$sformatf("reject unissued/stale/misowned/killed result mode %0d",mode));
        end
        $display("[directed] six-result arbitration and stale-result validation passed");

        reset_all();a=alu(0,8,0);a.has_destination=0;
        a.decoded.uop_class=UOP_BRANCH;a.decoded.branch_op=BR_BEQ;
        a.decoded.immediate=16;a.decoded.predicted_next_pc=a.decoded.pc+4;
        b=alu(1,9,77);b.under_unresolved_branch=1;send(a,b,2);
        repeat(6) tick();
        check(resolves==1 && seen[0]==1 && seen[1]==0,"resolve once and kill before same-cycle writeback");
        check(!dut.owner_valid[9] && !dut.u_prf.ready_q[9],"killed ownership and readiness invalidated");
        reset_all();a.decoded.predicted_next_pc=a.decoded.pc+16;send(a,b,2);
        repeat(6) tick();
        check(resolves==1 && seen[1]==1 && !dut.live[1].bb && !dut.u_prf.owner_bb_q[9],"correct prediction clears all surviving branch metadata");
        $display("[directed] misprediction and correct-prediction recovery passed");

        reset_all();send(alu(0,8,42),alu(1,9,1,8),2);
        a=alu(2,10,0);a.has_destination=0;a.decoded.uop_class=UOP_BRANCH;
        a.decoded.branch_op=BR_BEQ;a.decoded.immediate=16;a.decoded.predicted_next_pc=a.decoded.pc+4;
        b=alu(3,10,77);b.under_unresolved_branch=1;send(a,b,2);repeat(8) tick();
        check(seen[0]==1 && seen[1]==1 && values[1]==43 && seen[3]==0,
              "older writeback and captured operands survive a later branch mispredict");

        reset_all();send(alu(0,8,42),'0,1);tick();
        #1;check(fe.completion_valid_0 || fe.completion_valid_1,"result is waiting to publish");
        flush=1;#1;
        check(!fe.completion_valid_0 && !fe.completion_valid_1 && !fe.branch_resolve_valid,"flush suppresses publication immediately");
        tick();flush=0;repeat(2) tick();
        check(seen[0]==0 && dut.u_prf.regs_q[8]==0,"flush prevents PRF and completion side effects");

        reset_all();send(csr_uop(0,12'h7c1,7),'0,1);repeat(4) tick();
        check(seen[0]==1 && acc.memory_location==0,"CSR result precedes committed side effect");
        retire(0);check(acc.memory_location==7,"CSR side effect commits at matching retirement");
        fe.rob_head_tag=tag(1);send(csr_uop(1,12'h7c2,9),'0,1);repeat(4) tick();
        flush=1;tick();flush=0;retire(1);
        check(acc.length==0 && acc.memory_location==7,"flush cancels pending CSR and preserves committed CSR");
        reset_all();send(csr_uop(0,12'h7c1,7),'0,1);flush=1;#1;
        check(!dut.csr_issue.valid,"flush blocks a not-yet-issued CSR");tick();flush=0;retire(0);
        check(acc.memory_location==0,"flushed CSR cannot create an architectural side effect");
        $display("[directed] full-flush gating and retirement-driven CSR commit passed");

        reset_all();send(csr_uop(0,12'h7c0,1),'0,1);repeat(4) tick();
        check(!acc.activate,"accelerator start waits for retirement");retire(0);
        check(acc.activate,"committed start reaches accelerator");
        acc.done=1;acc.error=1;tick();
        check(!acc.activate && dut.u_csr.error_q,"completion clears activate and captures sticky error");
        repeat(2) tick();acc.done=0;acc.error=0;
        fe.rob_head_tag=tag(1);a=csr_uop(1,12'h7c0,0);
        a.decoded.csr_uses_immediate=0;a.decoded.csr_cmd=CSR_RS;
        a.decoded.uses_rs1=1;a.decoded.rs1=0;a.has_destination=1;a.pdst=8;
        send(a,'0,1);repeat(4) tick();retire(1);
        check(values[1]==2 && dut.u_csr.error_q,"CSRRS x0 reads status without clearing sticky error");
        fe.rob_head_tag=tag(2);a=csr_uop(2,12'h7c0,0);
        a.decoded.csr_uses_immediate=0;a.decoded.csr_cmd=CSR_RS;
        a.decoded.uses_rs1=1;a.decoded.rs1=1;a.psrc1=1;
        send(a,'0,1);repeat(4) tick();retire(2);
        check(!dut.u_csr.error_q,"nonzero rs1 register holding zero still performs CSR write");
        fe.rob_head_tag=tag(3);send(csr_uop(3,12'h7c0,1),'0,1);repeat(4) tick();retire(3);
        check(acc.activate,"second accelerator job starts after done deasserts");
        fe.rob_head_tag=tag(4);send(csr_uop(4,12'h7c1,9),'0,1);repeat(4) tick();retire(4);
        check(acc.memory_location==0,"configuration writes while busy are ignored");
        acc.done=1;tick();acc.done=0;tick();
        check(!acc.activate,"second job completion handshake clears activate");
        $display("[directed] CSR suppression, sticky error and repeated jobs passed");

        reset_all();send(load_uop(0,8),'0,1);mem.issue_ready=1;tick();mem.issue_ready=0;
        check(dut.mem_pending_q,"LSU request tracked");
        flush=1;tick();flush=0;
        check(dut.mem_poison_q,"outstanding LSU request poisoned by flush");
        send(alu(0,8,55),'0,1);
        memory_result(0,8,32'hbad0bad0);repeat(5) tick();
        check(seen[0]==1 && values[0]==55 && dut.u_prf.regs_q[8]==55,
              "late LSU response cannot corrupt reused identical ROB tag and pdst");
        check(!dut.mem_pending_q && !dut.mem_poison_q,"poisoned response fully drained");
        $display("[directed] stale LSU response after exact-identity reuse passed");
        $display("DIRECTED TESTS PASSED: %0d checks",checks);
        $finish;
    end
endmodule
