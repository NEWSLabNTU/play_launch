# Real-time work on a laptop: what the host adds, and what bounds it

Measured from 2026-12-23 to 25. The question: how late can a real-time node be on
this machine, and can `play_launch check --explain` give a bound for it?

**In short**

- With three CPUs reserved and the graphics chip kept awake, no wake-up on 14
  CPUs was later than 80 us in an hour under load. Before that, 121 were later
  than 1 ms, the longest 1877 us.
- The 1 ms delays came mainly from the Intel graphics chip waking from power
  saving. CPU isolation did not stop them.
- The demo's chain is still `NOT BOUNDED`. One fact is missing: how long the
  DDS library holds a lock (#124).
- A CPU partition made by play_launch and `isolcpus` showed no difference in the
  worst case in two runs per method, for `cyclictest` and for real nodes
  (section 5).
- play_launch's own parameter check was the largest burst of middleware work on
  the real-time CPU. It no longer runs beside real-time nodes (#159).

These are the largest values seen, not proven limits. It is one machine.

## The machine

| | |
|---|---|
| CPU | Intel i9-13900H: 6 performance cores (CPUs 0-11), 8 efficiency cores (12-19) |
| Kernel | 6.8.1-1069-realtime (Ubuntu 24.04, PREEMPT_RT) |
| ROS | Jazzy, Fast DDS |
| Reserved CPUs | 4, 6, 8 |
| Boot options | `isolcpus=managed_irq,domain,4-9 irqaffinity=0-3,10-19 rcu_nocbs=4-9` |
| Tuning, lost at reboot | SMT off, turbo off, C2 and C3 off, `performance` governor |
| Tuning, kept | graphics chip held awake by a udev rule |
| Real-time throttling | left on: `sched_rt_runtime_us` 950000 |
| Load | `stress-ng --cpu 14 --io 2 --vm 2 --vm-bytes 1G --hdd 1` |

SMT off means that CPUs 1, 3, 5, 7, 9 and 11 are offline. A node pinned to one
of them is refused with `EINVAL`.

## 1. Wake-up latency

`cyclictest`, one thread per CPU, priority 95, 1 ms period, one hour under load.

| | Before | After |
|---|---|---|
| Wake-ups later than 1 ms | 121 | 0 |
| Longest, any CPU | 1877 us | 80 us |
| Longest, CPUs 4 / 6 / 8 | 1717 / 53 / 1382 us | 23 / 24 / 20 us |
| Longest, efficiency cores | 1660 us | 80 us |

Both runs had SMT, turbo and the deep idle states off. "After" adds the boot
options and the graphics chip held awake
([before](data/cyclictest-before.txt), [after](data/cyclictest-after.txt)).

`rtla` for 15 minutes each on the reserved CPUs
([timerlat](data/timerlat.txt), [osnoise](data/osnoise.txt)):

| CPU | Latest thread wake-up | Most interference in 10 ms |
|---|---|---|
| 4 | 19 us | 105 us |
| 6 | 18 us | 428 us |
| 8 | 20 us | 60 us |

CPU 6's 428 us was not traced further.

### The cause of the 1 ms delays

They came on one CPU at a time, 20 to 39 s apart. A trace of one shows
`gnome-shell` waking the graphics chip: the `i915` driver reloads the chip's
firmware (`intel_dmc_load_program`) and holds that CPU for 1.08 ms.

| Graphics power saving | Time | Later than 1 ms |
|---|---|---|
| `auto`, the default | 5 min | 10 |
| `on`, held awake | 10 min | 0 |

([auto](data/igpu-auto.txt), [on](data/igpu-on.txt))

The fix is `on` in `/sys/bus/pci/devices/0000:00:02.0/power/control`.

**Not explained**: a timer interrupt 0.995 ms late on CPU 2, traced while SMT and
turbo were on, and single delays of 879, 683 and 380 us on CPUs 15, 19 and 2 in
the 10-minute run. None came back in the hour that followed.

### Interrupts

`irqaffinity` did not move all of them. Nine Wi-Fi queues stayed on CPUs 4, 6
and 8 until they were moved by hand through `/proc/irq/<n>/smp_affinity_list`,
which a reboot undoes.

## 2. Middleware threads

The CPU time of the nodes' threads other than their executors, on CPU 4, with
`examples/rt_av_demo`'s three nodes there. 15 minutes of `sched_switch`, no
event lost. The most in any sliding window:

| Window | With the parameter check | Without |
|---|---|---|
| 10 ms | 1666 us | 375 us |
| 20 ms | 2037 us | 441 us |
| 50 ms | 3627 us | 618 us |
| 100 ms | 3882 us | 889 us |
| 200 ms | 4099 us | 1479 us |

([with](data/middleware-with-check.txt), [without](data/middleware-without-check.txt);
computed by [`middleware_cost.py`](middleware_cost.py))

The left column is set by one burst of about 40 ms. It came when play_launch
asked every node for its parameters, which it does 15 s after startup completes
and every 10 minutes after that. The second run put the later checks off past its
end. It also had swap off and the Wi-Fi interrupts moved, so the check is the
likely cause and not an isolated one. The burst came when the check was due, to
within a second, and was mostly in the threads that receive DDS traffic.

play_launch no longer makes this check in a run with real-time nodes (#159), so
the right column applies since that fix. Neither run covers the first check, and
the trace was not repeated with the fix.

## 3. Response times

`just bound` runs the demo and compares each response with the analysis. Its host
terms are **assumed**, not measured. 60 s per run, CPUs 4 and 6
([output](data/bound.txt)):

| | Observed | Analysed |
|---|---|---|
| detect | 9.25 ms | 19.30 ms |
| brake | 3.21 ms | 12.20 ms |
| chain | 12.46 ms | 31.50 ms |

With a more urgent node added, every response stayed within its new analysed time,
and the analysis that did not know about that node was exceeded, as it must be.

With the **measured** terms, `check --explain` gives `NOT BOUNDED`. What the known
facts give for the chain, against its limit of 200 ms:

| `middleware_threads` | Chain |
|---|---|
| 1666 us in 10 ms | two nodes `OVERLOADED` |
| 3882 us in 100 ms, the same trace | 97.52 ms |
| 441 us in 20 ms, without the check | 31.51 ms |

Any of these pairs is safe to state, since the analysis charges the whole cost at
once. They differ in how tight the result is; #161 would combine them.

The missing fact is `middleware_locks`. Fast DDS and Cyclone DDS use plain
mutexes, so a thread that holds one can be preempted by any other, and the wait
has no limit (#124).

## 4. Found on the way

| | |
|---|---|
| #135, #132 | An E2E-protected node crashed at start on Jazzy. Fixed |
| #143 | `strict` failed a node after one slow attempt to schedule it |
| #125 | Real-time nodes ran with unlocked memory unless play_launch was started from the repository root. Fixed |
| #159 | The parameter check interfered with real-time nodes. Fixed |
| #144 | A test that needs contention a quiet host does not give |
| #145 | Everything about Jazzy |

## 5. A CPU partition against `isolcpus`

Both keep other programs off the real-time CPUs. `isolcpus` is a boot option. The
partition is made by play_launch for the run (`play_launch setcap
--partition-cpus`). The boot options were otherwise the same, with nouveau and
Docker off.

**Wake-up latency.** `cyclictest`, priority 95, two runs of one hour per method,
3.6 million wake-ups per CPU and run. In us, CPU 4 / 6 / 8:

| Run | p99.99 | Longest |
|---|---|---|
| partition 1 | 20 / 20 / 20 | 32 / 28 / 34 |
| partition 2 | 21 / 21 / 21 | 29 / 26 / 31 |
| `isolcpus` 1 | 15 / 14 / 14 | 22 / 23 / 17 |
| `isolcpus` 2 | 21 / 15 / 15 | 34 / 33 / 31 |

**Real nodes.** The chain of `rt_av_demo` (lidar, detect, brake) on CPU 4, two
runs of 20 minutes per method, about 59,700 scans each
([output](data/partition-nodes.txt)). In ms, p50 / p99 / p99.9 / longest:

| Run | Data age at `brake_cmd` | Response of detect | Response of brake |
|---|---|---|---|
| partition 1 | 11.124 / 11.248 / 11.402 / 11.949 | 8.076 / 8.164 / 8.304 / 8.610 | 3.048 / 3.084 / 3.111 / 3.339 |
| partition 2 | 11.132 / 11.370 / 11.418 / 11.591 | 8.084 / 8.294 / 8.329 / 8.360 | 3.048 / 3.077 / 3.096 / 3.510 |
| `isolcpus` 1 | 11.128 / 11.374 / 11.438 / 11.486 | 8.081 / 8.294 / 8.348 / 8.396 | 3.047 / 3.083 / 3.102 / 3.202 |
| `isolcpus` 2 | 11.123 / 11.324 / 11.425 / 11.890 | 8.076 / 8.257 / 8.329 / 9.129 | 3.047 / 3.084 / 3.109 / 3.152 |

The longest data age differs by 0.06 ms between the methods, and by 0.36 and
0.40 ms between two runs of the same method. So these runs show no difference in
the worst case. The longest response of brake was higher in both partition runs,
by 0.14 to 0.36 ms; two runs per method do not show whether that is the method.

What to know about these runs:

- play_launch was at 96a5cb72, the same source as 0690374e on `main`, in all
  four node runs. In that build the thread that judges the contract used more CPU
  time the longer a run lasted (#201, fixed by #203). It ran on other CPUs than
  the chain.
- CPU 4 took about 1070 interrupts a second in the partition runs and 860 in the
  others.
- Threads outside the plan ran more on CPU 4 in the partition. Ordinary ones, which
  cannot preempt the chain, ran for 1.5 s of the 20 minutes against about 1 ms. The
  kernel's `rcuc/4` ran for 0.8 to 0.9 s against 0.14 s, never longer than 30 us at
  a stretch.
- In partition 1, real-time threads that `rt_cpus.json` had no room to name ran on
  CPU 4 for 1.9 s in all, against 0.02 to 0.04 s in the other runs. They were very
  likely the demo's own nodes. The CPU watch learns the plan at its second reading,
  5 s after the start, and until then counts the nodes' threads as unplanned; its
  table was full. Eight short launches under the same load, with the same watch,
  gave 1894 ms once, 773 ms once and 7 to 15 ms in the others. In four launches
  read for 20 s, without the load, the time did not grow after that reading. With
  #219, which enlarges the table, a 20-minute partition run (96e54459) left no time
  unnamed: beside the nodes, only the kernel's own threads ran on CPU 4 at a
  real-time priority. Its longest data age was 11.545 ms.
- The partition held CPU 4 only. `isolcpus` held CPUs 4 to 9.
- It is one laptop, and these are the largest values seen, not limits.

**What the Health page reported.** `premises: held` in the output is the demo's own
check: no callback went over its budget or gave up the CPU. play_launch checks
more, and reported:

| Issue | Runs | What it was |
|---|---|---|
| `premise_failed` | all | The premise is `throttling`: `sched_rt_runtime_us` was left at 950000, so the kernel may hold real-time threads back on any CPU, CPU 4 included. It did not on CPU 4: `rt_cpus.json` counts no planned thread displaced by ordinary work (`planned_displaced: 0`) in any run. The other two premises, `priorities` and `suspension`, held |
| `swapping` | all | The load's memory: 2 to 4 MiB of swap in use. It is a figure for the whole host. The nodes' memory was locked, and play_launch reported neither unlocked memory (`rt_memory_not_locked`) nor a wait for the disk after startup (`rt_disk_fault`) for any of them, so no sign that it reached the chain |
| `rt_foreign_thread` | `isolcpus` 1 | The Wi-Fi interrupt thread `irq/176-s-iwlwifi:queue_2`, priority 50, ran on CPU 4 for up to 108 us at a stretch and 19 ms in all. It can delay the chain by that much. In `isolcpus` 2, another Wi-Fi queue ran there for up to 16 us, below the limit for a report |
| `monitor_late` | all | One or two checks of the contract in about 120,000 came later than 50 ms, by 2 to 35 ms. The likely cause is #201: a 20-minute partition run with the fix (b58fe1d6) had none, its longest wait was 14 ms, and the monitor used 3.6 s of CPU time against 335 to 374 s |

## To repeat it

1. Set the boot options and the tuning above. Check
   `/sys/devices/system/cpu/isolated` and `.../online`.
2. `cyclictest -q -m -p 95 -i 1000 -D 60m -t 14 -a 0,2,4,6,8,10,12-19 -h 1000`
3. `rtla timerlat hist -c 4,6,8 -p 1000 -P f:95 -d 15m --no-aa`
4. `rtla osnoise top -q -c 4,6,8 -p 10000 -r 9000 -P f:1 -d 15m`
5. `just --set bound_cpus 4,6 bound` in `examples/rt_av_demo`
6. The middleware trace, as in the real-time guide, section 2.10, then
   `trace-cmd report trace.dat | middleware_cost.py <threads.txt> <events.jsonl> 10 20 50 100 200`

An hour of this load writes about 700 GB to the disk.
