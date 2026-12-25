## Longest lock holds per call site, on x86_64 with PREEMPT_RT (part (a))

**In steady state the longest hold is 216 us on Fast DDS and 130 us on Cyclone DDS. On both it is in the middleware's own threads. When nodes start, or join and leave, Fast DDS holds locks for milliseconds, and in 2 of 5 runs for about 333 ms.**

These are the largest holds seen in a few runs, not bounds.

### Setup

- `rt_av_demo` with `interception.locks: cpu`. `lidar_driver`, `obstacle_detector` and `brake_controller` ran under `SCHED_FIFO` 20, 21 and 22, through overrides in the platform file, each on its own P-core (4, 6, 8). All 16 threads of each node (13 on Cyclone) were read back as `SCHED_FIFO` on that CPU.
- Jazzy, kernel 6.8.1-1069-realtime, Fast DDS 2.14.8, Cyclone DDS 0.10.5, `play_launch` at 66c4c3d9.
- One full run per DDS: startup is 0 to 20 s, steady state 20 to 140 s, and from 140 to 169 s a separate talker joined and left every 2 s ("churn").
- `locks.json` gives one maximum per lock for the whole run. To separate the periods and name the call site, I used a local copy of `locks.c` that also keeps a maximum per return address and period. It is not in the repository.

### Longest hold per library, in us (wall time / longest CPU time in the same row)

"Node" is the node's main thread; "middleware" is a thread the DDS library made.

| DDS | Library | Thread | Startup | Steady | Churn |
|---|---|---|---|---|---|
| Fast DDS | Fast DDS | middleware | 334202 / 5555 | 216 / 105 | 9981 / 1081 |
| Fast DDS | Fast DDS | node | 321501 / 3236 | 54 / 55 | 1140 / 202 |
| Fast DDS | rmw_fastrtps_cpp | node | 9189 / 9126 | none held | none held |
| Fast DDS | rclcpp | node | 3542 / 3535 | 8 / 7 | 9 / 7 |
| Fast DDS | rmw_dds_common | node | 3357 / 3351 | none held | 2 / 4 |
| Cyclone | Cyclone DDS | middleware | 130 / 85 | 130 / 59 | 164 / 126 |
| Cyclone | Cyclone DDS | node | 13 / 15 | 13 / 16 | 13 / 16 |
| Cyclone | rclcpp | node | 786 / 784 | 9 / 11 | 10 / 11 |
| Cyclone | rmw_dds_common | node | 28 / 28 | none held | 15 / 16 |
| Cyclone | rmw_cyclonedds_cpp | node | 16 / 16 | 2 / 2 | under 1 |

### Longest sites, Fast DDS

Names are the nearest exported symbol before the return address, so a site in a non-exported function can carry its neighbour's name.

| Period | Site (`libfastrtps.so.2.14`) | Thread | Wall us | CPU us |
|---|---|---|---|---|
| Startup | `ReceiverResource::OnDataReceived` (+320ef0) | `dds.udp` | 334202 | 5555 |
| Startup | `EDPSimpleSUBListener::onNewCacheChangeAdded` (+4dd43d) | `dds.udp` | 334117 | 1690 |
| Startup | `StatefulWriter::matched_reader_add` (+2d8a2c) | `dds.udp` | 333215 | 896 |
| Startup | `DataWriterImpl::perform_create_new_change` (+36516f) | node | 321501 | 3236 |
| Steady | `PDPStatelessWriter::reschedule_all_samples` (+4c7f16) | `dds.ev` | 216 | 114 |
| Steady | `ReceiverResource::OnDataReceived` (+320ef0) | `dds.shm` | 106 | 107 |
| Steady | `SharedMemWatchdog` thread (+5de47c) | `dds.shm.wdog` | 94 | 96 |
| Steady | `StatefulWriter::process_acknack` (+2da972) | `dds.shm` | 73 | 73 |
| Steady | `WaitSetImpl::wait` (+4b0cc0) | node | 54 | 55 |
| Churn | `FlowControllerImpl` thread (+50f386) | `dds.asyn` | 9981 | 1186 |
| Churn | `EDPSimpleSUBListener::onNewCacheChangeAdded` (+4dd43d) | `dds.udp` | 2653 | 399 |

The 216 us steady hold comes 40 times per node in 120 s, every 3 s, and every one of those holds spent more than 20 us off the CPU. The symbol is in participant discovery (PDP), so it is probably the periodic announcement.

**Cyclone** takes its locks through its own wrapper `ddsrt_mutex_lock`, so every Cyclone lock has the same call site and I can't tell them apart. The longest were in its timed-event thread, `tev`.

### The 333 ms hold

- It appeared 1.2 s after the node started, in `lidar_driver` in one run and `brake_controller` in another (334 ms and 334 ms). Three other Fast DDS startups had a longest hold of 8, 13 and 20 ms. The one Cyclone startup I ran had none.
- The holder used under 6 ms of CPU in it, so it was preempted or waiting. The node's main thread and a `dds.udp` thread each held locks for that long at the same moment.
- **I don't know the cause.** The measurement can't tell preemption from waiting.

### What this means for #124

- A `longest` taken from steady state would be far too low once a node joins or leaves on Fast DDS: 216 us against 9981 us here.
- Many of the long holds include time off the CPU, so they break the "no hold suspends" premise in the design study.
- CPU mode adds about 750 ns per lock and unlock, so holds with other locks nested inside read slightly long.

Written with Claude Code (AI), for the play_launch RT host session.

