# What the proof covers on Linux: the realization map

Status: draft, 2026-12-23. Owner: play 142 manager. Rows R2 to R6 follow nros
241's reading of `answer_sound` (2026-12-23). The model's premises are collected
in ros-contract's `proofs/docs/premises.md` (main 31c2b06); the Lean docstrings
stay the authority.

## 1. Why this exists

A bound can be sound without being proved. On 2026-12-23 play_launch nearly
shipped certificates for threads of equal priority in an encoding where each
thread counts the other as more urgent. That arithmetic is the textbook,
pessimistic way to handle ties, so the numbers were safe. But ros-contract's
`answer_sound` proves bounds for a model of the scheduler, and no Linux run
behaves like that encoding. Lean would have accepted each certificate, and none
of them would have said anything about the run. play 118 caught it by reading
the theorem's hypotheses. The certificates now use the encoding nros 241
confirmed: one level, distinct slots, rank 0 (`ahead`/`hold`).

The general rule this note fixes in place: **a verdict is proved only when the
run satisfies the model's premises.** Being pessimistic does not make an
encoding proved. Neither does Lean accepting a certificate: Lean checks the
certificate against the model, and only the premises connect the model to the
run.

## 2. Three kinds of verdict

`check --explain` will say which kind each response time is:

| Kind | Meaning | What backs it |
|---|---|---|
| **proved** | a certificate Lean checked, for a configuration whose row in section 4 names a theorem, with every premise of that row shown to hold | `answer_sound` (or the row's theorem) and the premise checks of section 5 |
| **bounded** | sound by standard response-time analysis, not proved | `ros-launch-rt-engine`'s arithmetic, tested against simulators and the textbook busy period (`tests/attack*.rs`, `tests/bounded.rs`) |
| **NOT BOUNDED** | a fact is missing, or the configuration is not analysed | the missing fact or the unanalysed row, named |

Today every bound prints the same way, so a reader cannot tell the first two
kinds apart. A premise that fails at run time moves a verdict from proved to
bounded and names the premise. It never moves anything to "proved".

## 3. Where premises are checked

| Premise | Checked by | Today |
|---|---|---|
| Policy and priority as planned | the read-back after apply (`sched::deviations`) and `sched_audit` every 5 s | yes |
| Priorities as planned on each CPU, distinct or tied as the row has them | the read-back, over all planned threads (`premises.json`: `priorities`) | yes, since 5.3 |
| No CPU budget (`budgeted = false`): RT throttling off, or shown not to engage | `host_model.json`: `rt_runtime_us = -1` (`premises.json`: `throttling`); statically, the busy windows found stay below the throttle's slack | yes, since 5.3; a run cannot show that throttling never engaged, so it fails where throttling is on |
| No suspension in a callback (`suspends = false`) | `interception/callbacks.json`: callbacks that blocked (`premises.json`: `suspension`) | yes, since 5.3; unknown without interception |
| A run of a callback releases a subscriber once | `interception/callbacks.json`: runs that published several messages (`premises.json`: `single_publish`) | yes (#393); unknown without interception; not seen from another thread or inside one process |
| A sender's messages are taken in the order sent (for `Analysis::shorter` only, no proof) | `interception/callbacks.json` (`premises.json`: `message_order`) | yes (#359); unknown without interception, or once events were lost |
| PREEMPT_RT, kernel release | `host_model.json` | yes (the analysis refuses otherwise) |
| One CPU per thread | the read-back of the affinity mask | yes |
| The executor dispatches as the model says | the ranked executor's design (W6), tests on each distribution | by test, not monitored |

## 4. The map

One row for each configuration a plan can produce. "Theorem" names what covers
it, with its premises. "Standard" means sound by standard analysis only.

| # | Configuration | Covered by | Kind today |
|---|---|---|---|
| R1 | `SCHED_FIFO`, distinct priorities, one CPU per thread, single-threaded executor, throttling off | `answer_sound`, encoding with one task per level | proved, once #102's certificates run |
| R2 | `SCHED_FIFO`, equal priorities on one CPU (FIFO among equals) | `answer_sound`, encoding (a): one level, distinct slots, rank 0. `Obeys.hold` with `threshold ≤ level`: inside a level a started job runs to completion, which Linux gives a FIFO thread (one preempted by a higher priority stays at the head of its list). Premise: no job suspends or calls `sched_yield` mid-job (either sends it to the tail) | proved, once #102's certificates run |
| R3 | `SCHED_RR`, equal priorities (the mapper's `rr_policy_for_ties`) | standard only. A slice expiry requeues a running thread behind its equals, which breaks `hold`. The textbook fix (count equals as interference) is sound for any work-conserving tie-break, but the run then does not obey the modified core's `start`/`preempt`, so `answer_sound` still does not apply. A theorem with `hold` relaxed for equal levels would cover it; nros 241 offered to write one if needed | bounded |
| R4 | any of R1 to R3 with RT throttling on (kernels before 6.12, as `sched_rt_runtime_us` = 950000) | not `answer_sound`: throttling is a budget (`budgeted`) | bounded (the throttle is charged) |
| R5 | 6.12+ with the fair server, not ruled out by the host reads | the server is a budget (`budgeted`), so not `answer_sound` | bounded (charged as a load above all threads) |
| R6 | `SCHED_DEADLINE` reservations in a partition | `cluster::global_edf` (GFB density test, less the interrupts); a reservation is a budget, so not `answer_sound` | bounded |
| R6b | `SCHED_OTHER` (`Priority::Default`, nice-only) | nothing | not analysed (no response time) |
| R7 | several CPUs per thread (from #39, #98) | `cluster::global_fp` (Bertogna-Cirinei) | standard |
| R8 | the ranked executor (W6), composables on one container thread | `answer_sound` with callback ranks inside a level: one level, a rank and a slot per callback. The executor looks at everything ready before each callback, so none waits one more pass (`waits` false), and it takes one message at a time (`bursts` false). A less urgent callback that is running is the claim's blocking | proved where every callback is periodic and no other thread has the container's priority; otherwise bounded |
| R9 | multi-threaded executors | nothing | NOT BOUNDED |
| R10 | a callback that blocks (a lock, a synchronous call) | nothing (`suspends`) | NOT BOUNDED, unless a stated bounding protocol (`middleware_locks`) |
| R10b | a timer, set by an executor that sleeps for the time left (`rcl_wait`, #336) | `analyse_timers`: what more urgent work can do between the clock's reading and the sleep is release jitter. `answer_sound` takes every release on the CPU as given, and nothing in it shows a run keeps that jitter | bounded, on every callback of the CPU; proved again where every node's `sleep_setup` is 0 (a sleep until a point in time) |
| R11 | hybrid CPUs (P-cores and E-cores) | the analysis assumes one speed per thread; sound only if a thread's CPU set is all one core type and its costs were measured there | depends on the plan; `check --host` warns where a node's CPUs differ (`core-types-mixed`), not where the costs were measured |
| R12 | SMT siblings both running | interference from the sibling is not modelled | not covered; take siblings offline or keep them idle. `check --host` warns where one is online (`core-shared`) |

## 5. What changes

1. **Verdict kinds.** `sched_rta` gives each verdict its kind from its row and
   from the premise checks; `check --explain` prints it, and `--format json`
   carries it. The ledger's P1 note names rows, not "one core".
2. **Plans that land in proved rows.** The mapper never derives `SCHED_RR`:
   every tie runs under `SCHED_FIFO` (R2, proved with encoding (a)) and is
   reported as an unmitigated priority tie (ros-contract draft PR #114, for the
   tag after the cut). Ties are NOT broken into distinct priorities: that would
   reverse ros-contract design issue #53, since an exact tie has no order but the node
   name, which would make renaming a node change who preempts whom. A tie is
   not unsound under FIFO, so nothing needs breaking. Breaking ties by a real
   ordering fact (criticality, deadline, chain position) would be a new design
   issue in ros-contract. An explicit `SCHED_RR` override is still honoured, and shown
   as bounded.
3. **Premise checks.** The three "no" or "partly" rows of section 3 become
   comparisons: distinct priorities in the read-back, throttling from the host
   model, suspension from `callbacks.json`. A failed premise is a Health issue
   and lowers the verdict in the run's report.
4. **Hardware rows** (#113, done). R11 and R12 are `check` warnings when the host model
   shows a hybrid CPU or online SMT siblings on a real-time CPU.
5. **A review rule.** Every new encoding or analysis term names the theorem
   that covers it, or says "standard analysis, unproved". The question at
   review is: which theorem, under which premises, and does the run meet them?

## 6. Order

1. nros 241's answer on R3: given, standard only. The mapper change (5.2) is ros-contract PR #114.
2. Verdict kinds and the ledger rows (play 142 manager).
3. Premise checks, then the mapper's tie-breaking if R3 is standard only
   (play 118, after #98).
4. Hardware rows, with play msi's hybrid laptop as the first host that needs
   them.
