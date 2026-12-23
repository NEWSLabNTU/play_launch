---
id: 129
title: "A sound analysis for multi-core clusters"
status: resolved
type: enhancement
severity: medium
---

# 0129 - A sound analysis for multi-core clusters

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

A task set spread over a cluster of cores (global or clustered
scheduling, `SCHED_DEADLINE` partitions, a multi-threaded executor) is
`Unanalysable` today (note §11). This issue adds a sound analysis for the
cases the note admits (`GlobalEdf` for `SCHED_DEADLINE` partitions,
`SCHED_FIFO` cpusets under its caveat), in the library of #0124, with the
premises it rests on as `Term`s. Arbitrary affinity stays `Unanalysable`.

## Resolution (2026-12-23)

`ros-launch-rt-engine::cluster` has both analyses the note admits, each with
the premise it rests on in its verdict:

- `global_fp`: Bertogna and Cirinei's response-time analysis for threads
  scheduled by fixed priority on `m` CPUs, with release jitter in the
  carry-in workload. A thread whose response time plus jitter passes its
  period leaves the whole cluster without a bound. Premise: Linux's push and
  pull balancing approximates global fixed priority. Attacked with a
  simulation of global scheduling (`tests/attack_cluster.rs`): no response
  passes its bound over 400 random sets, and halving the costs or leaving
  out jitter is noticed.
- `global_edf`: Goossens, Funk and Baruah's density test for the
  `SCHED_DEADLINE` servers of a partition; a server that passes serves a
  thread whose run fits its runtime and comes at most once a period within
  its deadline.

`sched_rta` analyses reserved nodes with `global_edf`, on the partition's
CPUs from the run's host model (the probe's new fact
`reservation_partition_cpus`) or a `terms.reservation_partition` term, and
charges each reservation to the fixed-priority threads as its runtime per
period, above them. They used to be NOT BOUNDED by construction, and to make
every fixed-priority thread NOT BOUNDED too, since a reserved node roamed as
a load of unknown work.

Not wired: `global_fp`, since no plan can give a thread a CPU set of several
CPUs until #0137 carries `cpus` into the model. Arbitrary affinity stays
without a bound, as the note says.
