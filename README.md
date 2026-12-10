# Backend Group 3

ECE 180DA out-of-order processor backend by Group 3 (Karol Sedrak and Dylan Brandt). The backend uses a centralized issue queue with operand capture and six result holds.

## Run the checks

Requires Python 3, GNU Make, a C++ compiler, and Verilator 5.052 on `PATH`.

```sh
make lint
make test N=10000
make wave N=500 SEED=17
```

`make test` runs the directed suite and randomized seeds 1–5. `make sim N=5000 SEED=1` runs one seed; `make directed` runs the targeted cases. The runner stages sources in a temporary directory without spaces because Verilator's generated build does not support the current project path. Logs and optional VCD traces are written to `results/`. `make clean` removes only the temporary build cache.

## Evidence from this revision

Locally verified with Verilator 5.052, assertions enabled:

- RTL lint passed. Width, latch, combinational loop, and multiple driver warnings remain fatal.
- **104 directed checks passed**, including branch recovery, dispatch bypass, delayed wakeup, six-result arbitration, full-flush suppression, retirement-driven CSR updates, and a delayed LSU response after exact tag reuse.
- **Five randomized runs passed**, each requesting 10,000 instructions. Each retired 10,002 instructions including the two setup instructions: **50,010 retirements total**.
- Seed 17, 500 requested instructions, passed. Its recorded waveform is stored as `results/wave_seed_17.vcd.gz`.

See [verification results](VERIFICATION.md) and the [recorded logs](results/). These are subsystem simulations with modeled frontend, LSU, and accelerator neighbors. Full processor integration, synthesis, timing closure, and FPGA operation have not been verified.

## Design and fixes

| Block | Behavior / change |
| --- | --- |
| Dispatch and IQ | One centralized 16-entry IQ; accept an in-order prefix of up to two renamed uops. Capture ready operands or their expected producer tags. Lane 1 can depend on lane 0. A dispatch bypass must match both physical register and producer identity. |
| Issue | Select oldest eligible uops for three ALUs, one branch/CSR port, and one memory port. Free IQ slots on accepted issue. Memory and CSR issue only at the non-speculative ROB head. |
| PRF | 64 × 32, four reads and two writes. A write must match the current producer owner; flush and killed owners cannot write. A new allocation has priority for scoreboard ownership. |
| Live table | Track full ROB tag, destination, branch bit, **issued**, and completed status until retirement or squash. Issued status prevents an unissued instruction from accepting a result. |
| Completion | Six one-entry result holds; round-robin arbitration grants at most two results per cycle. Full tag, issued status, completion status, live branch metadata, and destination ownership authorize broadcasts. |
| Recovery | Mispredict kills dependent state before completion/writeback/wakeup; correct resolution clears branch bits. Full flush suppresses same-cycle broadcasts and clears speculative metadata. |
| LSU | Hold request valid/payload under backpressure. Track one outstanding request. A full flush poisons its response and drains it before another memory request, preventing stale data from matching a reused tag. |
| CSR | Return the old CSR value through completion; apply the pending side effect only at matching retirement. Flush cancels uncommitted writes and preserves committed state. Accelerator start is therefore retirement-driven. |
| Verification/build | Fix the testbench to retire once per cycle, matching the single shared retirement channel, and wait for final sequential updates before checking drain. Add directed tests, protocol assertions, trace output, a portable runner, and a CI workflow. |

## Integration agreements still needed

1. Use the five unchanged `common/` contracts from the course repository. The frontend owns rename, ROB tags, retirement, and mapping recovery. It must send every retirement on the one available retirement channel and accept both completion channels without backpressure.
2. The shared interface has no general flush/trap signal. `backend_top.flush_i` is an extra hook; coordinate it with frontend mapping restoration and memory cancellation/drain. A flush cannot undo an already accepted store or a committed accelerator command. Establish a precise boundary before using this hook for architectural exceptions.
3. The LSU must return exactly one response per accepted operation and eventually respond even if a backend-only flush occurs. If the LSU cancels instead, add a coordinated cancellation acknowledgement; otherwise the backend deliberately waits for the response. Reset the backend and its neighbors together.
4. Illegal/fetch-error uops produce a side-effect-free completion; frontend retirement must handle the saved flags. End-to-end trap handling needs an agreed contract because the current execution-result interface has no exception payload.
5. This package covers the supplied backend code. It contains no BRRIP cache implementation or cache verification.

## Source provenance

The supplied nine RTL modules, random testbench, and Makefile came from the all-tabs export of the private copy. The five shared source files were fetched unchanged from `nader-sehat/UCLA-ECE-180DA-DW-2026`, commit `eb7a00383a64e4057426ba8b511319bb684b2ed3`. `SOURCE_MANIFEST.json` records content hashes. `CHANGES.patch` shows changes against the exported code and includes newly added files; generated evidence is excluded from the patch.

Use the `.sv` files and Makefile in this folder for builds. Google Docs is a review copy; its page wrapping is not a source-code line break.
