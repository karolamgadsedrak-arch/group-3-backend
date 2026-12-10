# Verification record

Executed locally for the November 30, 2026 working-copy revision with Verilator 5.052 and assertions enabled. Logs are in `results/`.

## Results

| Check | Result | Evidence |
| --- | --- | --- |
| Structural RTL lint | Pass | `lint.log` |
| Directed suite | 104 checks passed | `directed.log` |
| Random seed 1 | 10,002 retired; 19,410 cycles | `random_seed_1.log` |
| Random seed 2 | 10,002 retired; 19,158 cycles | `random_seed_2.log` |
| Random seed 3 | 10,002 retired; 19,299 cycles | `random_seed_3.log` |
| Random seed 4 | 10,002 retired; 19,122 cycles | `random_seed_4.log` |
| Random seed 5 | 10,002 retired; 19,306 cycles | `random_seed_5.log` |
| Waveform run, seed 17 | 502 retired; 1,099 cycles | `random_seed_17.log`, `wave_seed_17.vcd.gz` |

The random runs request 10,000 generated instructions plus two setup instructions. The retirement and cycle totals describe the testbench workload, not benchmark IPC for the integrated processor. Seeds 1–5 exercised 11,575 branch resolutions, 3,384 mispredictions, 8,363 LSU operations, and 2,489 CSR operations in total.

## What the directed suite checks

- Fixed expected results for all 12 ALU operations; signed and unsigned comparisons; PC/immediate selection; all eight supported branch/jump operations; JALR target alignment and link value.
- Two-lane RAW dependence, producer-tag dispatch forwarding, delayed operand wakeup, three simultaneous ALU issues, and live-table cleanup after retirement.
- A full 16-entry IQ, prefix acceptance when capacity is limited, flush, and stable memory request payload while ready is low.
- Six simultaneous held results, two completion grants per cycle, exactly-once completion, and rejection of stale generations, unissued instructions, incorrect ownership, and killed results with misleading returned branch flags.
- Mispredict resolve-once behavior, kill-before-writeback, correct-prediction clearing, and progress for older instructions across a mispredict.
- Full-flush suppression at the completion/PRF boundary; CSR completion before retirement, commit on matching retirement, cancellation of uncommitted writes, and preservation of committed CSR state.
- Accelerator start at retirement, repeated jobs, sticky error, CSRRS write suppression based on the architectural source register, and ignored configuration writes while busy.
- A delayed LSU result after full flush, with identical full ROB tag and physical destination reused by a new ALU instruction. The old result must drain without changing the new value.

The random suite checks results and branch outcomes against a software model, models variable-latency LSU responses, checks architectural values at retirement, and verifies that the IQ, result holds, and live table drain. Directed tests supply the full-flush and accelerator-side-effect coverage beyond that original randomized model.

## Demo flow

1. Run `make lint` and `make test N=10000`. Show the pass lines and `results/summary_test.json`.
2. Decompress `results/wave_seed_17.vcd.gz` and open the resulting VCD in a waveform viewer. Useful signals include `fe.dispatch_accept_count`, `dut.iq_occupancy`, `dut.alu_issue`, `mem.issue_valid`, `mem.issue_ready`, the two `fe.completion_valid_*` signals, `fe.branch_resolve_valid`, `fe.branch_mispredict`, and `fe.retire_valid`.
3. Explain one dependency chain: accept a dependent uop, capture its expected producer, broadcast the validated result, set the operand ready, then issue exactly once.
4. Show the directed log sections for full flush, CSR retirement, and stale LSU responses. These are real simulation results, not a claim of full processor or FPGA integration.

## Limits

No frontend/LSU/accelerator RTL from the other teams was connected in these runs. No synthesis, resource, timing, FPGA, cache/BRRIP, or end-to-end exception test was run. The integration agreements in `README.md` must be resolved and exercised with the real neighboring modules. Actual authorship of project portions should be recorded by the team; this revision does not assign personal implementation credit.
