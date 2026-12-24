# Real-time work on a laptop: what the host adds, and what bounds it

Measured on 2026-12-23 and 24. The question: how late can a real-time node be on
this machine, and can `play_launch check --explain` give a bound for it?

**In short**

- With three CPUs reserved and the graphics chip kept awake, no wake-up on 14
  CPUs was later than 80 us in an hour under load. Before that, 121 were later
  than 1 ms, the longest 1877 us.
- The 1 ms delays came mainly from the Intel graphics chip waking from power
  saving. CPU isolation did not stop them.
- The demo's chain is still `NOT BOUNDED`. One fact is missing: how long the
  DDS library holds a lock (#124).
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
