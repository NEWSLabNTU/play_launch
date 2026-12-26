# Real-time ROS 2 on Linux: what was measured, and what it means

**Dates:** 2026-08-05 to 2026-12-25. **Place to look first** for any number about
play_launch and real-time Linux.
**Covers:** the measurements on the PREEMPT_RT laptop, the earlier scheduling
comparisons on other hosts, and what each says for the design.
**Not here:** kernel mechanisms and theory
([linux-realization-survey.md](linux-realization-survey.md)), how to configure a
system ([guide](../guide/rt-scheduling.md)), and what is proved
([linux-realization-map.md](../design/linux-realization-map.md)).
Raw output is in [`docs/reports/rt-laptop/data/`](../reports/rt-laptop/data/).

**When you add a measurement, add it here**, with its date, build, boot options and
raw output. Every "longest" below is the largest value seen, never a proven limit.

## 1. In short

| Question | Answer | Section |
|---|---|---|
| How late does this laptop wake a real-time thread? | At most 34 us on CPUs kept for it, over four hours under load | 3, 4 |
| What caused delays above 1 ms? | Mostly the Intel graphics chip leaving power saving. CPU isolation did not stop them; keeping the chip awake did | 3 |
| Is a CPU partition as good as `isolcpus`? | No difference in the worst case, in two runs per method | 4 |
| How old is the data at the end of a three-node ROS chain? | At most 11.95 ms, with 13 ms of work in it, of which 11 ms count | 5 |
| Can that be guaranteed? | Not yet. One fact is missing: how long the middleware can hold a lock | 6, 9 |
| Is a node safe from best-effort programs once it has its own CPU? | Not with Fast DDS's shared memory: up to 27 ms late. With `UDPv4`, at most 0.05 ms | 6 |
| `SCHED_FIFO` or `SCHED_DEADLINE`? | `SCHED_FIFO`. Reservations gave up most of the benefit on stock `rclcpp` | 8 |
| Does play_launch disturb the nodes it watches? | It did, three times. All three were found by these measurements and fixed | 7 |
| What makes a large launch heavy on a small computer? | The number of processes, not how fast they are started | 8 |
| Do the built-in priority rules find a schedule that works? | Not always: each fails a small system that the other schedules. `response_time` kept every limit of both for 20 minutes, and of two more on several CPUs | 8 |
| Is a calculated response time always above the measured one? | Not until 2026-12-26: 36 of 91,450 jobs passed one by up to 0.85 ms. A timer can be set late, which was not counted | 8 |

## 2. The laptop

| | |
|---|---|
| CPU | Intel i9-13900H: 6 performance cores (CPUs 0-11, two threads each), 8 efficiency cores (12-19) |
| Kernel | 6.8.1-1069-realtime (Ubuntu 24.04, PREEMPT_RT). Its throttle is `sched_rt_runtime_us` = 950000, left on |
| ROS | Jazzy, Fast DDS 2.14.8; Cyclone DDS 0.10.5 where named |
| CPUs for real-time work | 4, 6, 8, performance cores whose sibling threads are offline |
| Tuning | SMT off, turbo off, idle states C2 and C3 off, governor `performance`, on mains power |
| Graphics | Intel chip held awake; `nouveau` off for every comparison after 2026-12-24 12:00 |
| Load | `stress-ng --cpu 14 --io 2 --vm 2 --vm-bytes 1G --hdd 1` |

**The setup to use** (chosen 2026-12-25): no `isolcpus`; `irqaffinity=0-3,10-19
rcu_nocbs=4-9`; the tuning on at every boot; Docker off while measuring.

SMT off takes CPUs 1, 3, 5, 7, 9 and 11 offline. A node pinned to one of them is
refused with `EINVAL`.

## 3. What delays a real-time thread

### Wake-up latency, before and after tuning

`cyclictest`, one thread a CPU, priority 95, period 1 ms, one hour under load
([before](../reports/rt-laptop/data/cyclictest-before.txt),
[after](../reports/rt-laptop/data/cyclictest-after.txt)). Both runs had SMT, turbo
and the deep idle states off. "After" adds the boot options (with `isolcpus`) and
the graphics chip held awake.

| | Before | After |
|---|---|---|
| Later than 1 ms | 121 | 0 |
| Longest, any CPU | 1877 us | 80 us |
| Longest, CPUs 4 / 6 / 8 | 1717 / 53 / 1382 us | 23 / 24 / 20 us |
| Longest, efficiency cores | 1660 us | 80 us |

### The graphics chip

The delays above 1 ms hit one CPU at a time, 20 to 39 s apart. A trace of one shows
the desktop waking the graphics chip: the `i915` driver reloads its firmware
(`intel_dmc_load_program`) and holds that CPU for 1.08 ms.

| Power saving | Time | Later than 1 ms |
|---|---|---|
| `auto`, the default | 5 min | 10 |
| `on`, held awake | 10 min | 0 |

([auto](../reports/rt-laptop/data/igpu-auto.txt),
[on](../reports/rt-laptop/data/igpu-on.txt)). The fix is `on` in
`/sys/bus/pci/devices/0000:00:02.0/power/control`, from a udev rule.

### The kernel on the reserved CPUs

`rtla`, 15 minutes each ([timerlat](../reports/rt-laptop/data/timerlat.txt),
[osnoise](../reports/rt-laptop/data/osnoise.txt)):

| CPU | Latest thread wake-up | Most interference in 10 ms |
|---|---|---|
| 4 | 19 us | 105 us |
| 6 | 18 us | 428 us |
| 8 | 20 us | 60 us |

### Interrupts

`irqaffinity` does not move all of them. Nine Wi-Fi queues stayed on CPUs 4, 6 and 8
until moved by hand through `/proc/irq/<n>/smp_affinity_list`, which a reboot
undoes. The largest effect seen: a Wi-Fi interrupt thread (priority 50, above the
nodes) ran on CPU 4 for up to 108 us at a stretch.

## 4. Keeping other programs off a CPU: partition or `isolcpus`

`isolcpus` is a boot option. A partition is a cgroup that play_launch makes for one
run, with a helper that holds `CAP_DAC_OVERRIDE`.

### What the kernel allows (tested on 6.8.1)

- A top-level partition needs only `CAP_DAC_OVERRIDE`. One inside the user's own
  cgroup was refused ([one of the test runs](../reports/rt-laptop/data/partition-capabilities.txt)).
- **Writing `partition` can succeed and still give no partition.** Read it back:
  `root invalid` means no isolation at all.
- A CPU isolated by `isolcpus=domain` cannot join a partition on this kernel.
- **Turning the cpuset controller on undoes `isolcpus`** for ordinary programs until
  the next reboot. So use one or the other.
- `SCHED_DEADLINE` is accepted in a `root` partition for a thread on all of its CPUs,
  and refused for one on some of them.

### Wake-up latency

`cyclictest`, two one-hour runs per method, 3.6 million wake-ups per CPU and run
([output](../reports/rt-laptop/data/partition-cyclictest.txt)). In us,
CPU 4 / 6 / 8:

| Run | p99.99 | Longest |
|---|---|---|
| partition 1 | 20 / 20 / 20 | 32 / 28 / 34 |
| partition 2 | 21 / 21 / 21 | 29 / 26 / 31 |
| `isolcpus` 1 | 15 / 14 / 14 | 22 / 23 / 17 |
| `isolcpus` 2 | 21 / 15 / 15 | 34 / 33 / 31 |

`isolcpus` is about 5 us lower at p99.99 on five of six CPU-runs. The longest are the
same, 34 us.

### Real nodes

The chain of `rt_av_demo` on CPU 4, two 20-minute runs per method, about 59,700 scans
each ([output](../reports/rt-laptop/data/partition-nodes.txt)). In ms, p50 / p99 /
p99.9 / longest:

| Run | Data age at `brake_cmd` | Response of detect | Response of brake |
|---|---|---|---|
| partition 1 | 11.124 / 11.248 / 11.402 / 11.949 | 8.076 / 8.164 / 8.304 / 8.610 | 3.048 / 3.084 / 3.111 / 3.339 |
| partition 2 | 11.132 / 11.370 / 11.418 / 11.591 | 8.084 / 8.294 / 8.329 / 8.360 | 3.048 / 3.077 / 3.096 / 3.510 |
| `isolcpus` 1 | 11.128 / 11.374 / 11.438 / 11.486 | 8.081 / 8.294 / 8.348 / 8.396 | 3.047 / 3.083 / 3.102 / 3.202 |
| `isolcpus` 2 | 11.123 / 11.324 / 11.425 / 11.890 | 8.076 / 8.257 / 8.329 / 9.129 | 3.047 / 3.084 / 3.109 / 3.152 |

Two later partition runs, on builds with #203 and with #219, had a longest data age of
11.483 and 11.545 ms ([output](../reports/rt-laptop/data/partition-nodes-later-builds.txt)).

The longest data age differs by 0.06 ms between the methods, and by 0.36 and 0.40 ms
between two runs of one method. So: **no difference in the worst case in two runs per
method.** The longest response of brake was 0.14 to 0.36 ms higher in both partition
runs above; of the two later ones, one was in the range of `isolcpus` (3.123 ms) and
one was not (3.302 ms). Whether that is the method is open.

What differed between the arms:

- **Boot options.** The hour-long partition runs still had `isolcpus=managed_irq,4-9`,
  which steers managed interrupts and isolates nothing else. The partition runs with
  real nodes had no `isolcpus`. The `isolcpus` runs had `managed_irq,domain,4-9`
  throughout.
- **CPUs held.** With real nodes the partition held CPU 4 only, `isolcpus` CPUs 4-9.
- **Other work on CPU 4.** In the partition, about 1070 interrupts a second against
  860; ordinary threads for 1.5 s of 20 minutes against 1 ms; the kernel's `rcuc/4`
  for 0.8 to 0.9 s against 0.14 s, never longer than 30 us at a stretch.

Health reported issues in these runs. None shows that a run is unusable:

| Issue | What it was |
|---|---|
| `premise_failed` | throttling was on. No planned thread was displaced by ordinary work on CPU 4 in any run, so it did not engage there |
| `swapping` | 2 to 4 MiB from the load, a figure for the whole host. The nodes' memory was locked, and no disk wait after startup was reported for them |
| `rt_foreign_thread` | in one `isolcpus` run, the Wi-Fi interrupt thread of section 3 |
| `monitor_late` | play_launch's own fault, #201 (section 7) |

## 5. Observed against analysed

`just bound` in `examples/rt_av_demo` runs the chain and compares each response with
the analysis. Its host terms are **assumed**. 60 s a run
([output](../reports/rt-laptop/data/bound.txt)):

| ms | Observed | Analysed |
|---|---|---|
| detect | 9.25 | 19.30 |
| brake | 3.21 | 12.20 |
| chain | 12.46 | 31.50 |

With a more urgent node that runs for 10 ms, 2.7 times a second, on the same CPU
(2026-12-26, [output](../reports/rt-laptop/data/bound-busy.txt)):

| ms | Observed | Analysed |
|---|---|---|
| detect | 20.79 | 226.80 |
| brake | 15.18 | 98.60 |
| chain | 23.84 | 325.40 |

The bounds hold and are about ten times too long. The calculation counted the time a
message is on its way as CPU time, and `brake` both waits for `detect` and delays it. With
20 ms instead of 10 it gave no figure at all, although the work and the kernel's limit
leave a tenth of the CPU free.

**Since #359 the runs of a callback are counted one by one.** While `detect` waits, `brake`
can run only for messages that `detect` has sent. The same chain and a node of 20 ms, 120 s
a run (2026-12-26, [output](../reports/rt-laptop/data/bound-run-by-run.txt)):

| ms | Alone, observed | Analysed | With the 20 ms node, observed | Analysed | Before |
|---|---|---|---|---|---|
| detect | 8.23 | 14.60 | 30.38 | 59.50 | no figure |
| brake | 3.07 | 12.20 | 25.19 | 57.40 | no figure |
| chain | 11.29 | 26.80 | 33.44 | 116.90 | no figure |

The analysis still counts the rare node once for how late the scan is and once for
`detect`, which is why the chain is 3.5 times the longest seen.

All five systems of `just mapper` (section 8) ran again with these figures. `response_time`
chose the same plans, and those with an order and CPUs of its own missed nothing.

The same on another host (Neoverse-N1, 5.15, not real-time, 2026-12-21):

| Chain, ms | Observed | Analysed |
|---|---|---|
| three nodes, CPU 80% busy | 15.0 | 29.7 |
| with a more urgent node, 85% busy | 33.9 | 248.3 |
| that run against an analysis that does not know the node | 33.9 | 29.7, exceeded as it must be |

Every bound held where the analysis knew the whole system. It loosens fast as the CPU
fills, because `rclcpp` may run any ready callback first.

**One broken premise is worth more than a millisecond of analysis.** On the N1 one chain
took 700 ms: a node had waited 692 ms for the disk inside a `printf`. The callback
monitor had reported it.

### What a callback costs after its publish

`play_launch measure` took the CPU time from a take to the publish as the cost of a
callback that a message triggers. The callback returns after that and the executor
rebuilds its wait set, on the same thread. In 40 s of `just measure` (2026-12-25, #280,
[output](../reports/rt-laptop/data/callback-whole-cost.txt); rclcpp's own executor,
ordinary scheduling, the interceptor recording):

| CPU time, ms | p50 | p99 | max | n |
|---|---|---|---|---|
| brake, up to the publish | 3.00 | 3.03 | 3.04 | 1980 |
| brake, up to the executor's next wait | 3.03 | 3.08 | 3.17 | 1980 |
| detect, up to the publish | 7.98 | 8.00 | 8.00 | 1980 |
| detect, up to the executor's next wait | 8.02 | 8.07 | 8.09 | 1980 |

So these nodes' budgets were 0.09 to 0.13 ms too low. These callbacks do nothing after
their publish; one that does was low by all of that too. The figures hold the publish
call itself and the interceptor's own work. The wait's CPU time and the picking of the
next callback are not in them; the next section has those.

### What an executor costs between two callbacks

The CPU time from the start of the executor's wait to the start of the next callback. No
budget held it before #280 (2026-12-25,
[output](../reports/rt-laptop/data/executor-overhead.txt)). One container at `SCHED_FIFO`
20 on CPU 4, with nodes that have four timers each and callbacks that only publish; 40 s
a run:

| Nodes in the container | play_launch's executor: p50, p99, max (us) | rclcpp's: p50, p99, max (us) |
|---|---|---|
| 1 | 48, 58, 88 | 51, 57, 67 |
| 4 | 69, 84, 116 | 71, 89, 112 |
| 10 | 111, 133, 161 | 122, 142, 182 |

- **It is not small.** Each callback costs that much more than its budget says. In a
  container of ten nodes whose callbacks take 1 ms, that is about a tenth.
- **It grows with the container,** by about 7 us for each node, since either executor
  visits every timer, subscription and service each time.
- **Choosing by rank costs nothing extra** against rclcpp's executor.
- `play_launch measure`, which adds this to a budget since then, found at most 70, 105 and
  153 us for the same three containers in runs of their own.
- In nearly every one of these waits the thread slept first, so the figures hold going to
  sleep and waking. What it costs when the next callback is already waiting was seen once
  (81 us, ten nodes). They also hold a part of the interceptor's own work.

**A wake-up that runs no callback** is in no budget and in no response time, and since #280
each run counts them (2026-12-26, [output](../reports/rt-laptop/data/empty-wakes.txt)). In
60 s of `just bound` none occurred, in 29,694 callbacks of seven processes with rclcpp's
executor, start-up included. To show that the count works, a rclpy node was made to wake up
every 50 ms: 388 such wake-ups in 20 s, for 104 us of CPU time on average and 228 us at
most. So one costs about as much as a callback that does nothing.

### How late a timer starts

An executor that waits through `rcl_wait` reads the clock, and then sleeps for the time
left. What a more urgent thread runs in between makes the timer late. play_launch's executor
did the same until #344. Since then a second thread of the container wakes it at the timer's
time (2026-12-26, [output](../reports/rt-laptop/data/timer-alarm.txt)). A 50 ms timer at
`SCHED_FIFO` 20, and bursts of 20 ms at 30, aimed at the moment the executor goes to sleep,
2,398 of them for each:

| | Starts more than 1 ms late | Latest start | Executor's CPU time a tick | The thread's |
|---|---|---|---|---|
| Sleeps for the time left | 36 | 20.07 ms | 23 us | |
| Is woken at the time | 0 | 0.08 ms | 25 us | 1 us |

- **The delay is as long as the burst,** and rare: only a burst that starts within the few
  microseconds before the sleep causes it. These were aimed there and hit it 1.5% of the time.
- **The thread rarely has to act.** In a container with four timers and no burst it rang
  654 times for 12,426 timer callbacks: mostly the executor wakes by itself first.
- **One wake-up took at most 13 us,** and the executor's round with nothing to run after it
  32 us. The analysis charges both for every timer.

## 6. The middleware

### Its threads

The CPU time of the nodes' threads other than their executors, on CPU 4, three nodes, 15
minutes. The most in any sliding window
([with](../reports/rt-laptop/data/middleware-with-check.txt),
[without](../reports/rt-laptop/data/middleware-without-check.txt), computed by
[`middleware_cost.py`](../reports/rt-laptop/middleware_cost.py)):

| Window | With play_launch's parameter check | Without |
|---|---|---|
| 10 ms | 1666 us | 375 us |
| 20 ms | 2037 us | 441 us |
| 50 ms | 3627 us | 618 us |
| 100 ms | 3882 us | 889 us |
| 200 ms | 4099 us | 1479 us |

The second run also had swap off and the Wi-Fi interrupts moved, so the check is the
likely cause and not an isolated one. It no longer runs beside real-time nodes (#159).

**Which window you state decides the result.** The same trace, for the chain's limit of
200 ms: as 1666 us in 10 ms two nodes are `OVERLOADED`; as 3882 us in 100 ms the known
facts give 97.52 ms; without the check, 441 us in 20 ms gives 31.51 ms. Since #161 a
term can state several windows, and the analysis takes the least.

### Its locks

The longest holds seen, one full run per DDS, in us
([everything](../reports/rt-laptop/data/middleware-locks.md)):

| | Startup | Steady | Nodes join and leave |
|---|---|---|---|
| Fast DDS | 334202 | 216 | 9981 |
| Cyclone DDS, its own library | 130 | 130 | 164 |

- Both protect their data with plain mutexes: no priority inheritance, no ceiling. A
  holder can be preempted by any other thread, so **the wait has no limit** (#124). This
  one fact keeps every ROS chain here at `NOT BOUNDED`.
- A value from steady state is far too low once a node joins or leaves.
- A 333 ms hold came in 2 of 5 Fast DDS startups. The holder used under 6 ms of CPU, so
  it was off the CPU. It was asleep, not preempted (2026-12-25, below). What it waited for
  is not known.
- A way around part of it: threads of one process, on one CPU and at one priority, do not
  find a process-private mutex held, if no holder sleeps
  ([mapper design](../design/linux-rt-mapper.md), section 2).

**Shared locks, and holders that sleep** (2026-12-25,
[everything](../reports/rt-laptop/data/lock-kinds.txt),
[the tool](../reports/rt-laptop/data/lock-kinds.patch)). `rt_av_demo` in steady state for
45 s, counted in every lock call:

| | Locks | Holds | Asked for while held | Holder slept |
|---|---|---|---|---|
| Fast DDS, a CPU per node | private | 3927179 | 0 | 4 |
| | shared between processes | 51294 | 0 | 0 |
| Fast DDS, one CPU | private | 3927193 | 0 | 0 |
| | shared between processes | 51231 | **4530** | **4530** |
| Fast DDS, one CPU, no shared memory | private | 3478037 | 0 | 2 |
| Cyclone DDS, a CPU per node | private | 826443 | 0 | 0 |
| Cyclone DDS, one CPU | private | 755492 | 0 | 0 |

- **Only Fast DDS's shared-memory transport has locks shared between processes.** They are
  plain: no priority inheritance.
- **With several nodes on one CPU those locks invert priorities**, about once per message.
  The sender wakes a more urgent receiver while it holds the port's inner lock. The
  receiver preempts it, takes the port's outer lock, asks for the inner one, and waits
  for the less urgent sender. The longest wait was 62 us. **That is not a bound**: a node
  of a priority between the two would hold the sender off for as long as it runs. The
  order of the locks is from Fast DDS's source (`RobustInterprocessCondition.hpp`); the
  counts agree with it, 2265 preempted senders to 2265 waits on each hop.
- **`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` removes them.** No shared lock was left. For its
  cost see below.
- **Within one process nothing waited** in steady state, on one CPU or on three, as the
  argument above says. (Not counted: taking a mutex again after a condition wait.)
- **Holders do sleep, rarely.** In all 11 runs together, 7 of 30 million steady holds of
  private locks, in the middleware's event threads, up to 191 us. On PREEMPT_RT a wait for
  a lock inside the kernel counts as sleep, so this may be that. While nodes join or
  leave it is common: up to 338 ms.
- The 216 us hold every 3 s (the participant announcement) is not a sleep. With a CPU per
  node, 1 of 145 such holds slept and none was preempted, though each has some 100 us
  that the thread's CPU clock does not count. Probably that is interrupt work charged to
  the kernel; not checked.

**A best-effort sender stops real-time nodes that have a CPU each** (2026-12-25,
[everything](../reports/rt-laptop/data/shm-best-effort.txt),
[the program](../reports/rt-laptop/data/shm-best-effort.cpp)). `send` (`SCHED_FIFO` 21,
CPU 4) and `recv` (22, CPU 8) run alone on their CPUs. `busy`, a best-effort node, sends
to `recv` too, from CPU 12, which it shares with eight `stress-ng` programs. The time
`send` spends inside `publish()`, in us:

| | Messages | Median | 99.9% | Longest | Over 1 ms |
|---|---|---|---|---|---|
| no `busy`, 100 Hz, two runs | 5950 | 17 | 35 | 62 | 0 |
| `busy`, 100 Hz, two runs | 5926 | 18 | 70 and 1628 | **17710** | 4 |
| `busy`, no shared memory, 100 Hz, two runs | 5958 | 20 | 41 | 44 | 0 |
| no `busy`, 1000 Hz | 29713 | 20 | 35 | 39 | 0 |
| `busy`, 1000 Hz | 49668 | 12 | 32 | **27036** | 7 |
| `busy`, no shared memory, 1000 Hz | 49801 | 23 | 42 | 49 | 0 |

- **A CPU of its own does not protect a real-time node.** `busy` is preempted while it
  holds a lock of `recv`'s port, and `send`, which needs the same lock, waits until the
  busy CPU runs `busy` again. The wait was seen in the lock itself: up to 12.4 ms in
  `send` and 12.8 ms in `recv`. It has no limit.
- It is rare, about once in 7000 messages at 1000 Hz, so a short test can miss it.
- While `send` waits, it holds private locks of its own, and its other threads waited for
  those (up to 12.5 ms). So the argument above for private locks fails too as soon as
  such a shared lock exists.
- With `busy` on a CPU without other work, nothing was over 0.05 ms in one run. Only its
  preemption does harm.
- play_launch's own node and any `ros2` command use the same transport. Whether they take
  the locks of a real-time node's port in steady state was not measured.

**What `UDPv4` costs**, one run each, one sender and one receiver, 100 Hz, medians:

| | Shared memory | `UDPv4` |
|---|---|---|
| 1 KB: latency / in `publish()` | 71 / 21 us | 74 / 26 us |
| 1 MB: latency / in `publish()` | 405 / 287 us | 486 / 374 us |
| 1 MB: CPU time of sender + receiver in 35 s | 2.54 s | 2.98 s |

So about 5 us for a small message, and a fifth more latency and CPU for a large one.
Several receivers of one large message were not measured, and are where shared memory
should help most. No message was missing in these runs, as far as the counts show.

## 7. What play_launch itself cost

| | Cost | State |
|---|---|---|
| Parameter check, every 10 minutes | a burst of 1666 us in 10 ms on the real-time CPU | off beside real-time nodes (#159) |
| Contract monitor | grew from 2% to about 45% of a core in 20 minutes at constant traffic; 1 or 2 late checks, up to 85 ms | fixed (#201, #203): 0.4% throughout, 3.6 s of CPU in 20 minutes against 335 to 374 s, longest wait 14 ms ([output](../reports/rt-laptop/data/partition-nodes-later-builds.txt)) |
| CPU watch's table of threads | could fill at startup, and an unplanned thread was then not reported | fixed (#217, #219) |

**The CPU watch, per context switch** on this kernel, as it is since #229 (`756c403a`),
median of 15 alternating rounds
([output](../reports/rt-laptop/data/cpu-watch-switch-cost-229.txt)); a switch takes about
2 us without it:

| | Ordinary threads | Unplanned real-time threads |
|---|---|---|
| CPU watched | 48 ns | 64 ns |
| CPU watched, table full (the worst case) | - | 372 ns |
| another CPU watched | 22 ns | 20 ns |

With a cold cache, ordinary threads: 161 ns and 94 ns. The build before it (#219,
[output](../reports/rt-laptop/data/cpu-watch-switch-cost.txt)) cost the same except with a
full table, 316 ns: #229 unrolled the search so that Linux 5.15 loads it. A build older
than both was in both runs and read within 9 ns warm, so the two can be compared.

On another host the same change cost more (Threadripper 7960X, 6.8, not real-time, warm
cache, [source](../design/linux-guarantee-chain.md)): 77 ns for ordinary threads and
142 ns for unplanned real-time ones on the watched CPU, 30 ns and 96 ns with another CPU
watched. That run did not have the 1 s pause described in section 10, so its baseline may
read slow and the added cost low.

**The CPU watch counts a node's first 5 s as unplanned**, since it learns the plan at its
second reading. That explained 1.9 s of unnamed real-time work in one partition run,
which looked like a leak in the partition and was very likely the nodes themselves: 8
short launches under load gave 1894 and 773 ms, the long runs 1919 and 772 ms
([output](../reports/rt-laptop/data/cpu-watch-startup.txt)).

**The kernel lends priority.** A kernel worker ran once on CPU 4 at the lidar node's
priority, for 2.6 us. So a kernel thread at a node's priority is not by itself a sign of
a wrong plan.

**Recording lock holds** costs 33 to 36 ns per lock in wall time, about 750 ns with CPU
time.

## 8. Choosing the schedule

### Real-time scheduling against none

The demo's chain with a 60 ms limit, all work on one CPU of a 32-thread host, not
real-time (2026-08-05, [report](../reports/rt-mixed-criticality/)):

| | Off | `SCHED_FIFO` |
|---|---|---|
| Past the limit | 272 of 1013 | 0 of 1039 |
| p99 | 106.6 ms | 13.3 ms |

It cost 26 to 37% of the ordinary work's throughput. On a host with a CPU to spare there
was nothing to improve: no load tried made the chain late.

### Reservations

Three arms in one container (2026-08-11,
[result](../reports/rt-mixed-criticality/reservations-result.md)):

| | Past the limit | p99 | Ordinary work |
|---|---|---|---|
| Off | 217 of 1013 | 155.0 ms | - |
| `SCHED_FIFO` | 9 of 1030 | 19.9 ms | -16% |
| `SCHED_DEADLINE` | 42 of 1038 | 148.6 ms | -5% |

Larger budgets made it worse (59 late). The likely reason is that a reservation expects a
periodic task, and an `rclcpp` executor is an event loop. One run per arm.

### Which order

`check --explain` on two systems of four nodes on one CPU, host terms assumed
([output](../reports/rt-laptop/data/mapper-two-systems.txt)). Analysed, not run:

| ms | `chain_aware` | `deadline_monotonic` | Allowed |
|---|---|---|---|
| A: a 100 Hz controller beside a chain with room to spare | **53.2** | 2.9 | 10 |
| B: a tight chain beside another node | 33.7 | **84.1** | 70 |

Each rule breaks a system that the other schedules. `priority_assignment:
response_time` searches for an order that keeps every limit
([linux-rt-mapper.md](../design/linux-rt-mapper.md)).

**The same comparison with real nodes** (2026-12-25, four nodes at `SCHED_FIFO` on CPU 4,
Fast DDS with `UDPv4`, 20 minutes a run, `just mapper` in `examples/rt_av_demo`,
[output](../reports/rt-laptop/data/mapper-on-nodes.txt)). Longest response in ms, with
the calculated one in brackets:

| | Other node | Its limit | Chain | Its limit | Missed |
|---|---|---|---|---|---|
| A, `chain_aware` | **32.8** (52.8) | 10 | 35.3 (43.3) | 200 | 47,540 of 118,850 |
| A, `response_time` | 2.1 (2.2) | 10 | 45.6 (61.4) | 200 | 0 |
| B, `deadline_monotonic` | 14.3 (14.8) | 60 | **49.6** (110.2) | 45 | 4,753 of 11,882 |
| B, `chain_aware` and `response_time` | 39.4 (54.6) | 60 | 25.3 (32.6) | 45 | 0 |

- **`response_time` missed nothing in either system.** Each of the other rules broke one.
  In B it gives `chain_aware`'s plan, so the two were run once.
- **It pays with the chain.** In A the chain takes 10 ms longer than with `chain_aware`,
  and has 200 ms.
- **B is not the B of the table above.** There the other node runs at 10 Hz, as the chain
  does, so it delays the chain at most once a period: at most 37 ms of the 70, in an exact
  simulation. The 84 ms is an upper bound that never occurs. Here the other node runs at
  33 Hz with 60 ms allowed, and the chain has 45 ms.
- **No job took longer than calculated.** Those figures leave out facts of the host that
  were not stated, so they are no guarantee.
- The first 10 s and the last 1 s of every run are left out alike. While the nodes start,
  single jobs took up to 139 ms.

### Several CPUs

2026-12-26, 09:11 to 11:11: nodes at `SCHED_FIFO`, Fast DDS with `UDPv4`, 20 minutes a run,
`just mapper c d e` in `examples/rt_av_demo`, a branch on 0.45.0 (0f3a3d70)
([output](../reports/rt-laptop/data/mapper-several-cpus.txt)). Longest response in ms, with
the one calculated before the run in brackets, the host's interrupts and wake-up included:

| C: two controllers and a planner, CPUs 4 and 6 | steer | brake | plan | Missed |
|---|---|---|---|---|
| Limit | 11 | 12 | 18 | |
| `chain_aware`, all on both CPUs | 4.9 (5.3) | 4.9 (5.3) | **23.6** (none) | 29,727 |
| `response_time`, its own CPUs | 4.6 (5.7) | **11.77 (10.92)** | 15.2 (16.9) | 0 |

| D: two camera chains, a planner, a controller, CPUs 4, 6 and 8 | left | right | plan | ctrl | Missed |
|---|---|---|---|---|---|
| Limit | 65 | 65 | 60 | 10 | |
| `chain_aware`, CPUs by hand | 40.2 (182) | **82.4** (2499) | 15.1 (16.9) | 2.1 (3.1) | 3,564 |
| `response_time`, CPUs by hand | 42.2 (149) | **82.5** (556) | 15.1 (16.9) | 2.1 (3.1) | 5,941 |
| `response_time`, its own CPUs | 51.8 (57.7) | 40.2 (44.1) | 55.2 (59.6) | 2.1 (3.1) | 0 |

| E: C with less work, CPUs 4 and 6 | steer | brake | plan | Missed |
|---|---|---|---|---|
| Limit | 11 | 12 | 19 | |
| `chain_aware`, all on both CPUs | 3.1 (3.7) | 3.1 (3.7) | 11.9 (17.6) | 0 |

- **With CPUs of its own choice, `response_time` missed nothing.** In D the CPUs decide:
  with a CPU for each subsystem no order is good enough.
- **The script printed 10 misses for C with `response_time`. They are not real.** The test
  node took a release from two readings, the clock and the time left until the next timer.
  `steer` ran between the two, and the release came out 4.53 ms too early. Timed from the
  timer's grid, these ten jobs took 9.07 to 9.09 ms. The node now reads both again when it was
  stopped between them. A run of 150 s after that printed none.
- **36 jobs of `brake` did take longer than calculated**, though none missed its limit of
  12 ms. In each of them `steer` was released within 2 us of the end of brake's previous job.
  There brake's executor has read the clock and is about to sleep for the time left. It sleeps
  that long after `steer` has run, so it wakes up to 4.5 ms late. The mechanism is read from
  the source of `rcl_wait` and fits all 36; the sleep itself was not traced. No analysis term
  held this. One does since then (`sleep_setup`, #336), and gives `brake` 21.5 ms.
- **The calculated figures are no guarantee.** The middleware's threads and locks are not
  stated here. For all nodes on one set of CPUs the analysis has no term for interrupts, so
  each budget got them by hand. C's planner has no figure: it outlasts its period.
- **Not run:** that two nodes which may share Fast DDS's memory never get one CPU. With its
  default transports these systems need more CPUs than there are.

**With the timers' delay in the plan** (#344, 2026-12-26,
[output](../reports/rt-laptop/data/mapper-sleep-setup.txt)). Every node states `sleep_setup:
88us`, and all five systems ran again, 2 minutes for each rule. The plans that `response_time`
makes with an order and CPUs of its own, longest response in ms with the calculated one in
brackets, without the host's terms:

| System | Nodes with a limit | Chains | Missed |
|---|---|---|---|
| A | ctrl 2.1 (2.3) of 10 | 45.4 (61.4) of 200 | 0 |
| B | ctrl 39.4 (46.5) of 60 | 25.3 (37.0) of 45 | 0 |
| C | steer 4.6 (4.9) of 11, brake 11.8 (**14.5**) of 12, plan 15.1 (15.7) of 18 | | 0 |
| D | plan 15.1 (15.7) of 60, ctrl 2.1 (2.3) of 10 | left 50.3 (54.7) and right 55.2 (57.1) of 65 | 0 |

- **No job took longer than calculated.** One of C's `brake` took 11.76 ms, which the
  calculation before #336 put at 10.92.
- **A figure that is too high can choose a worse plan.** The first try used the calculation
  of #345. There a more urgent run counted twice: once for making the timer late, and once
  for delaying the job after it. `ctrl` of B got 168 ms where it takes 39. So no order met
  every limit, and the search took the one with the fewest limits missed on paper. On the
  nodes that plan missed the chain's limit in 217 of 1,083 runs, while `chain_aware` missed
  none. The two effects are counted together now, `ctrl` gets 69.5 ms under `chain_aware`,
  and the search finds an order that meets every limit.

**One cost for a node, or one for each callback** (#291, 2026-12-26,
[output](../reports/rt-laptop/data/budgets-per-path.txt)). `brake_controller` of the demo
has two callbacks: one for each message, and a watchdog's timer. In `just fault` they took
at most 3.26 and 0.14 ms. Each node has a CPU of its own here, and some facts of the
middleware are not stated, so the calculated figures are lower limits, in ms:

| | One `budget` of 3.39 | `budgets` for each path |
|---|---|---|
| `brake` | 14.9 | 4.3 |
| `emergency_stop` | 15.8 | 5.2 |
| chain, limit 20 | **24.0** | 13.4 |

With one figure the watchdog counts as 3.39 ms at each of its ticks, and the chain is past
its limit on paper although nothing is wrong with it.

### How many processes start at once

Autoware on an AGX Orin (12 cores, 64 GiB), 84 composables, 2026-08-16
([phase 61](../roadmap/phase-61-edge-startup-storm.md),
[guide](../guide/edge-machines.md)):

| | `isolated`: a process per composable | `observable`: a process per container |
|---|---|---|
| Processes | 144 | 60 |
| Startup | 10.7 s | 8.4 s |
| Most tasks ready to run | 506 | 128 |
| Highest load average (1 min) | 190 | 45 |
| Memory taken | 3.5 GiB | 1.4 GiB |

The launch that was first reproduced reached 484 ready tasks and a load of 203, and used
85% of all 12 cores for 49 s. Starting the processes 12 at a time did not help: it took
23.8 s instead of 10.6 s for 10% fewer ready tasks. The number of processes is what costs.
`isolated` buys fault containment for that price: a crash takes down one composable and not
its whole container. No real-time latency was measured here.

## 9. What stands between this and a guarantee

1. **Middleware locks** (section 6). The only missing fact for `rt_av_demo` once the
   others are measured.
2. **Throttling.** With `sched_rt_runtime_us` at 950000 no plan is *proved* where the limit
   can engage. It is on here by choice, so that a runaway node cannot freeze the machine.
3. **Measured is not bounded.** The host terms are the largest values of some runs.
4. **Proofs.** rlm's checker covers more than play_launch writes certificates for
   ([mapper design](../design/linux-rt-mapper.md), section 2).

## 10. How to measure without fooling yourself

Each of these went wrong here once.

- **Repeat each arm.** After one `isolcpus` run it looked clearly better; the second run
  made it a tie.
- **A baseline that beats the treated arm is a broken baseline.** The switch cost first
  came out negative: the untreated arm started while the kernel was still removing the
  previous helper, and read about 50 ns slow. A pause of 1 s fixed it.
- **Hold everything but one thing constant, and write down what you could not.** See the
  boot options in section 4.
- **Do not rebuild between arms**, and record the commit. A build also drops the helpers'
  capabilities.
- **Reproduce the conditions, load included.** The unnamed time of section 7 did not come
  back in 13 launches without load, and came back twice in 8 with it.
- **A zero may be a blind counter.** Waits for a lock were first counted in
  `pthread_mutex_lock` alone, and read 0 where there were thousands: Fast DDS takes its
  shared locks with `pthread_mutex_timedlock`. Test the counter on the call that is used.
- **Read the premises before the numbers.** A swap, a throttle or a blocked callback
  explains more than a percentile.
- **Look at the kernel log of the run.** `nouveau` logged 64 errors in one second of one
  hour, whose longest delays were 46 us on a reserved CPU and 392 us elsewhere. That hour
  is not used in section 4.
- **Two clock readings are one only if nothing runs between them.** Ten jobs read as late
  because a more urgent node ran between two lines of the test node (section 8). Check a
  surprising time against something it cannot change, here the timer's grid.
- **Name what is running.** The first explanation of the unnamed threads (a kernel thread
  with a borrowed priority) was plausible and wrong.

## 11. Open

| | |
|---|---|
| Single delays of 306 to 869 us on CPUs that are not reserved | one or two in one hour of each method; the kernel log shows nothing. Not on a reserved CPU |
| A timer interrupt 0.995 ms late | once, on CPU 2, with SMT and turbo on |
| CPU 6's 428 us of interference in 10 ms | not traced |
| What a Fast DDS start waits for in its 333 ms lock hold | it sleeps; section 6 |
| `UDPv4` with several receivers of large messages | not measured; section 6 |
| Whether play_launch's own node takes a real-time node's shared-memory locks | not measured; section 6 |
| Brake's longest response in a partition | section 4 |
| Wake-ups that run no callback, with subscriptions added and removed or services called | none in 60 s of `just bound`; section 5, #280 |
| An executor's work between callbacks when the next one is already waiting, with many subscriptions, and without the interceptor | not measured; section 5, #280 |
| How long an executor takes from reading the clock to its sleep | not measured alone; the 88 us of section 5 hold it |
| The NVIDIA driver, SMT on, 6.12 or later (fair server), reservations inside a partition | not measured |
| Any other machine | everything in sections 3, 4, 6 and 7 is one laptop |

## 12. Bugs these measurements found

#125 (memory unlocked unless started from the repository root), #132 and #135 (a protected
node crashed on Jazzy), #143 (`strict` failed a node after one slow attempt), #159, #199
(a wrong wording), #201, #217, #280 (a measured budget ended at the publish), #336 (a timer set late was not
counted), #295 (the placement left no room for a wider limit),
and the test problems #144 and #197. #145 lists what fails
on Jazzy.

## 13. To repeat it

1. Set the boot options and tuning of section 2. Check
   `/sys/devices/system/cpu/isolated` and `.../online`, and `/proc/cmdline`.
2. `cyclictest -q -m -p 95 -i 1000 -D 60m -t 14 -a 0,2,4,6,8,10,12-19 -h 1000`
3. `rtla timerlat hist -c 4,6,8 -p 1000 -P f:95 -d 15m --no-aa`
4. `rtla osnoise top -q -c 4,6,8 -p 10000 -r 9000 -P f:1 -d 15m`
5. `just --set bound_cpus 4,6 bound` in `examples/rt_av_demo`; `just ab` for section 8
6. `just --set bound_cpus 4 --set duration 1200 mapper` there for the comparison of orders,
   and `just --set bound_cpus 4,6,8 --set duration 1200 mapper c d e` for several CPUs
7. The middleware trace of the [guide](../guide/rt-scheduling.md), section 2.10, then
   `trace-cmd report trace.dat | middleware_cost.py <threads.txt> <events.jsonl> 10 20 50 100 200`
8. `scripts/bpf_switch_cost/drive.py` for the CPU watch

An hour of this load writes about 700 GB to the disk.
