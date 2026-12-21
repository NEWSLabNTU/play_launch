# E2E protection for stock publishers

A safety island that checks every message it takes needs each message to
carry a Data ID, a sequence counter, a timestamp and a CRC. Stock ROS 2
publishers send none of these. play_launch can add them without changing a
line of the publishing nodes: name the topics to protect, and every publisher
of one of them gets a companion topic that carries each message, framed.
Every subscriber of one, in the same run, checks the frames and learns, for
each sample it takes, whether it was protected (see
[Receiving](#receiving)).

## Turning it on

Add an `e2e` section to the file you pass with `--config`:

```yaml
e2e:
  config: e2e_topics.yaml   # relative paths are taken from this file's directory
```

and list the topics, by their resolved names, in that file:

```yaml
companion_prefix: /si/e2e          # optional; this is the default
topics:
  /planning/scenario_planning/trajectory: 0x0101
  /localization/kinematic_state: 0x0103
  /perception/object_recognition/objects: 0x010A
```

Each value is the topic's Data ID (0 to 0xFFFF, unique). A topic is named as
its publisher resolves it: namespace and remaps applied, with a leading `/`.

`play_launch launch` and `play_launch run` then put `libplay_launch_e2e.so`
into every node's and container's `LD_PRELOAD`. A composable is covered in
every container mode: under `isolated` its own process inherits the library
from the container. If the topic table does not parse, or the library cannot
be found, the launch is refused before anything starts, because a receiver
that expects frames would otherwise see silence. `e2e.library: <path>` names
the library explicitly; by default it is the one shipped beside play_launch.

## From the contract

A launch with contracts can state the protection there instead, where the
receiver's side reads it too. The contract says which topics are protected
and under which Data ID:

```yaml
topics:
  /planning/scenario_planning/trajectory:
    type: autoware_planning_msgs/msg/Trajectory
    e2e: { data_id: 0x0101 }
```

and a subscriber that must take only protected samples says so with
`e2e: required`. How a target carries the protection belongs to that
target's platform file, not to the contract:

```yaml
realization:
  topics:
    /planning/scenario_planning/trajectory: { e2e: { carrier: companion } }
```

`companion` is the companion topic this page describes, and the only carrier
play_launch can realize. `native`, the transport's own E2E header, is for
targets whose middleware has one; a launch whose platform file names it is
refused, as is a protected topic whose carrier the platform file does not
state. `play_launch check` reports both, plus a Data ID given to two topics
(`e2e-data-id-duplicate`) and a required subscriber on an unprotected topic
(`e2e-required-undeclared`).

`play_launch launch` and `play_launch up` then need no `e2e:` section: the
contracts' protected topics are the table. With a section too, the two are
merged, and a topic both name must have the same Data ID in each. The table
the run used is written to `play_log/<timestamp>/e2e_topics.yaml`.

## What goes on the wire

For a publisher of `/x`, a publisher of `<companion_prefix>/x` is created on
the same node, as `std_msgs/msg/UInt8MultiArray` (empty layout), with the
original's QoS, so a transient-local topic keeps its late-joiner behaviour.
After each message the original publishes, the companion publishes one frame
in `data`:

| offset | field     | type | big-endian | meaning                                   |
|--------|-----------|------|------------|-------------------------------------------|
| 0      | data_id   | u16  | yes        | the topic's Data ID                       |
| 2      | counter   | u8   |            | 0 first, +1 per frame, wraps at 255       |
| 3      | length    | u32  | yes        | bytes of CDR that follow the header       |
| 7      | timestamp | u64  | yes        | `CLOCK_REALTIME`, ns since the Unix epoch |
| 15     | crc       | u32  | yes        | CRC-32/ISO-HDLC over bytes 0..15, then the CDR |
| 19     | CDR       |      |            | the message as `rmw_serialize` returns it, encapsulation header included, with every alignment pad zero and nothing after the last member |

The CRC is the Ethernet CRC (polynomial 0x04C11DB7, reflected, initial value
and final XOR 0xFFFFFFFF; check value 0xCBF43926). The counter belongs to the
companion publisher, so two publishers of one topic have two counters, and a
receiver keys its sequence state by the companion publisher. The timestamp is
the wall clock even under `use_sim_time`, because a receiver compares it with
its own wall clock. It is UTC: a device that keeps gPTP (TAI) time must
convert, or every frame reads 37 s off. A stamp before 2020 says the
sender's clock is not set, and a receiver reads its age as unknown. Nothing about the original topic changes: other
subscribers see it as before.

Fast DDS and zenoh leave the pads in `rmw_serialize`'s output uninitialized
(and add bytes past the end after a trailing empty `float64[]`), so the
library rewrites the pads as zeros and drops what follows the last member,
from the message's introspection data. That is the bytes Cyclone DDS and
nano-ros write, so a frame of one message is the same from any of them. A
receiver decodes the CDR with its own codec after checking the CRC over
exactly the bytes it received.

## Cost

Measured on x86_64 with native `rmw_serialize` and a CRC over the result:

| message                                | size      | serialize   | CRC     |
|----------------------------------------|-----------|-------------|---------|
| trajectory, 250 points                 | 21.5 KiB  | 12-15 µs    | 1.6 µs  |
| predicted objects, 100 × 3 paths × 20  | 448 KiB   | 140-290 µs  | 32 µs   |

The companion doubles the bytes on the wire for a protected topic.

## What it does not cover

- A message rclcpp delivers intra-process only never reaches `rcl_publish`
  and gets no frame. That happens under `observable` (or `stock`) when the
  container enables `use_intra_process_comms` and nothing outside the process
  subscribes to the original topic. Run such publishers under `isolated`, or
  keep a subscriber outside the process.
- The frame protects the message from the publish call onward. Like AUTOSAR
  E2E, it says nothing about whether the publishing software computed the
  right message.

## With the interceptor

When interception is on as well, its library comes first in `LD_PRELOAD` and
the E2E library second. The interceptor then observes each original
publisher and never the companions, so a contract's endpoint checks
(`graph-deviation-runtime`, an endpoint allowlist) are not affected by them.

## Receiving

In the same run, every subscription to a protected topic gets a companion
subscription on its node, and each sample the node takes gets a verdict:

- `valid`: a frame carrying this sample's CDR passed every check. It can
  still be `late` (older than the topic's `max_latency`, or of unknown age
  under one; an unknown age is also flagged `age_unknown`: the receiver's
  clock unknown, a stamp before 2020, or a stamp further ahead than
  `max_latency`, one second with none),
  `repeated` (a counter from the past), follow `lost` frames (a gap in the
  counter), or start a new publisher's sequence.
- `refused`: no valid frame matched, and a frame was refused since the last
  take: `short_header`, `length_mismatch`, `crc_mismatch` or
  `wrong_data_id` (nano-ros's names and order).
- `no_frame`: no frame matched and none was refused.

The sample itself is delivered either way, as stock ROS 2 delivers it; the
node decides what to do with an unprotected one. It reads the verdict:

- in C or C++, with `play_launch_e2e_last_verdict()` from
  `share/play_launch_e2e/include/play_launch_e2e.h` (declared weak: a node
  built with it still runs without play_launch), in the callback;
- in Python, the same function through `ctypes.CDLL(None)`;
- in Rust (rclrs), with the `play_launch_e2e_sys` crate's
  `verdict_of(&info.publisher_gid.data, stamp_ns,
  info.publication_sequence_number)` in a callback that takes
  `rclrs::MessageInfo`, since rclrs runs a callback after its take;
- without changing the node, on `/si/e2e_status`: one JSON object
  (`std_msgs/msg/String`, `"v": 1`) per verdict that is not plain `valid`,
  and a summary per subscription at most once a second.

A take whose frame has not arrived yet waits for it, at most `match_wait`
(200 µs by default), and only when nothing matching is queued; after a
sample with no frame, the subscription does not wait again until a frame
arrives. The table takes the receiving side's settings:

```yaml
topics:
  /cmd: { data_id: 0x0102, max_latency: 50ms, match_wait: 100us }
receiver: on                   # off: subscribers check nothing
status_topic: /si/e2e_status   # '': no status topic
match_wait: 200us              # for topics that do not set their own
```

From a contract, a protected topic's `max_latency` is the tightest its
subscribers state. Design: `docs/design/e2e-receiver.md`.

## Testing a receiver

The release ships `lib/libplay_launch_e2e_fault.so` beside the library: the
same library built with the `fault-injection` feature (`cargo build
--release --features fault-injection` in `src/play_launch_e2e`), which
corrupts chosen frames on purpose. Name it with `e2e.library` and set
`PLAY_LAUNCH_E2E_FAULT=crc|data_id|counter|truncate|stale`: with
`PLAY_LAUNCH_E2E_FAULT_EVERY=<n>` (default 10) it faults frame `k` of each
companion when `(k + 1) % n == 0`. The default library refuses the variable
with a warning. See
`src/play_launch_e2e/src/fault.rs` for what each mode does to a frame.
