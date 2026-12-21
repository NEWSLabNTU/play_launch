# E2E protection: the receiving side

Status: implemented, 2026-12-21 (`src/play_launch_e2e/src/{check,matcher,cdr,
introspect,receiver}.rs`, `include/play_launch_e2e.h`, the
`play_launch_e2e_sys` crate). Requested by AUO (the L4 safety island team),
who reviewed this design; the rules are copied from nano-ros
(`nros_rmw::companion`), so that one contract means the same thing on both
runtimes.

The sending side (`docs/guide/e2e-protection.md`) gives each publisher of a
protected topic `/x` a companion `/si/e2e/x` that carries one frame per
message. Until now only an outside receiver (the safety island, or the test
checker) read the frames. This design adds a receiver to the same preload
library, so a stock ROS 2 subscriber of `/x`, written in C++, Python or Rust,
learns whether each sample it takes was protected, and how.

## What the node sees

Nothing changes in the node's code path: its callback still gets the
sample from `/x`, as stock ROS 2 delivers it. Next to it, the library
records a **verdict** for that sample, which the node can read in four
ways.

1. **`play_launch_e2e_last_verdict()`**, a C function the preload library
   exports. Called on the thread that took the sample (in the callback), it
   returns the verdict of the last protected sample taken on that thread.
   This is right for rclcpp and rclpy, which run a callback on the thread
   that took its sample, right after. A header, `play_launch_e2e.h`,
   declares it weak, so a node built against it still runs, and reads "no
   verdict", without the library loaded. Python reaches it through
   `ctypes.CDLL(None)`.
2. **`play_launch_e2e_verdict_of(gid, source_timestamp_ns,
   publication_sequence_number)`**: the verdict of the sample whose message
   info carried these, of the last 4096. rclrs takes a sample on its
   executor thread and runs the callback later, after it may have taken
   others, so a thread's last verdict is not the callback's (measured: every
   rclrs callback read "no verdict" on its own thread); a callback that takes
   `rclrs::MessageInfo` asks by that. Rust has no weak extern on stable, so
   the crate `play_launch_e2e_sys` looks both functions up with
   `dlsym(RTLD_DEFAULT, ...)` and returns `None` without the library
   (`verdict_of`, `last_verdict`; `src/play_launch/examples/
   e2e_rclrs_listener.rs` is the example).
3. **A status topic**, on by default: every verdict that is not `valid`,
   plus a summary once a second per subscription, on `/si/e2e_status`
   (`std_msgs/msg/String`, one JSON object per message, each with
   `"v": 1`; field names are kept across releases, and a change to them
   raises `v`). Nothing in the node has to change to use it. It is for
   monitoring and replay; a safety decision reads the verdict in the
   callback.
4. **The node's stderr**: each subscription's counts (samples, valid,
   refused, without a frame, late, lost, repeated, unclaimed frames) are
   printed when it is finalized.

A refused sample is DELIVERED, with its verdict, as AUO asked. This is the
one point where play_launch differs from nano-ros, which calls the callback
with no message for a refused frame: under play_launch the sample reaches
the node over the original topic, which the library does not own, and
withholding it would change what a stock node does. A node that must not
act on an unprotected sample reads the verdict first.

## The verdict

```c
typedef struct play_launch_e2e_verdict {
  uint32_t size;            /* sizeof, set by the caller */
  int32_t  kind;            /* PL_E2E_VALID, ..._REFUSED, ..._NO_FRAME */
  int32_t  fault;           /* when REFUSED: SHORT_HEADER, LENGTH_MISMATCH,
                               CRC_MISMATCH, WRONG_DATA_ID */
  uint16_t data_id;         /* carried (the frame's), when a frame matched */
  uint8_t  counter;
  uint8_t  flags;           /* LATE, REPEATED, PUBLISHER_CHANGED, AGE_UNKNOWN */
  uint32_t lost;            /* frames missing before this one (counter gap) */
  uint32_t refused_so_far;  /* refused frames on this subscription */
  uint64_t stamp_ns;        /* the frame's CLOCK_REALTIME timestamp */
  int64_t  age_ns;          /* receive time minus stamp; 0 when unknown */
  uint8_t  publisher_gid[24];
  const char *topic;        /* the protected topic; valid while the node runs */
} play_launch_e2e_verdict;

int play_launch_e2e_last_verdict(play_launch_e2e_verdict *out);
int play_launch_e2e_verdict_of(const uint8_t gid[24], int64_t source_timestamp_ns,
                               uint64_t publication_sequence_number,
                               play_launch_e2e_verdict *out);
```

Both return 0 when `out` was filled, -1 when there is no such verdict, -2
when `out` is null or `out->size` is too small.

The names follow nano-ros's (`Refusal`, `FrameFault`, `refused_so_far`,
`publisher_changed`), and the four faults are its `FrameFault` variants in
its order. `kind`:

- `VALID`: a frame carrying this sample's CDR (see the next section for
  what "the same CDR" means) passed every check. `flags` and `lost` say what the sequence and the clock saw:
  `lost` is the counter gap before it, `REPEATED` a counter from the past
  (its payload still matched), `LATE` an age over the subscription's
  `max_latency` or an unknown age under one, `AGE_UNKNOWN` an age that could
  not be judged (kept apart from `LATE` so a diagnosis can tell lost clock
  sync from a frame measured late; the status JSON carries `age_unknown` and
  `age_ns: null`).
- `REFUSED`: no valid frame matched this sample, and a frame that arrived
  since the last take failed a check. The oldest such refusal is attached;
  `fault` says which check, in nano-ros's order (short header, length,
  CRC, Data ID). A refusal does not move the counter.
- `NO_FRAME`: no frame matched and none was refused: the companion is
  silent, late beyond the wait below, or the sample was published without
  one (an intra-process publish, see the guide).

## How a sample meets its frame

The library hooks `rcl_subscription_init`: for a subscription to a listed
topic it creates a companion SUBSCRIPTION on the same node
(`UInt8MultiArray`, the original's subscription options and so its QoS). It
hooks the take paths (`rcl_take`, `rcl_take_serialized_message` and
`rcl_take_loaned_message`; `rcl_take_sequence` is not hooked, and no client
library on Humble calls it): after the original take succeeds, it

1. serializes the taken message with `rmw_serialize` (the serialized path
   already has the bytes);
2. takes every frame waiting on the companion, without blocking, and runs
   each through the checker in ARRIVAL order: a refused frame goes to the
   refusal queue, a valid one to the pending set with its sequence verdict;
3. looks for a pending frame whose payload equals the sample's CDR (oldest
   first, so two equal messages match their own frames in order);
4. if none, waits for one, polling the companion, up to `match_wait`,
   since the frame is published after the original and the two travel on
   different DDS writers. The wait is paid only when no matching frame is
   pending; a queued frame matches at once. After a `NO_FRAME`, the
   subscription does not wait again until a frame arrives on its companion,
   so a publisher that never sends frames costs one wait, not one per take.
   The default is 200 µs, per topic in the table, `0` for never;
5. records the verdict, thread-local and by message info, and publishes it
   on the status topic when it is not plain `valid`.

**What "the same CDR" means.** Two serializations of one message are NOT
always the same bytes. Measured on Humble with nano-ros's encoder as a
fourth producer (vectors from nros 139, `tests/vectors/nano_ros_cdr.json`,
checked by `tests/cdr_equivalence.py`): Fast DDS and zenoh (which uses Fast
CDR) leave alignment padding UNINITIALIZED (a `Float64MultiArray`'s four pad
bytes read `ds_:` or `fast`), and add 4 bytes after a trailing empty
`float64[]`; Cyclone DDS and nano-ros write zeros and nothing after the last
member. So the comparison is on a normal form (`cdr.rs`): the message walked
by its introspection data, every pad written as zero, nothing kept after the
last member. Raw equality is tried first; the normal form is computed only
when it misses. Where the form cannot be built (no introspection, `wchar`,
`wstring`, `long double`), only raw equality matches. An empty sequence is
not aligned by any of the four, mid-message (`test_msgs/UnboundedSequences`
and `sensor_msgs/MultiDOFJointState`, measured; an earlier report that the
RMWs align it was a miscount of mine, filed and closed as play_launch#28).

The sending side writes its frames in the same normal form, so a frame no
longer carries the uninitialized bytes Fast DDS left in its buffer, and two
frames of one message from any RMW are equal. The CRC covers the normal
form.
A pending frame no sample claims within one second (the subscription's queue
dropped the sample, or the sample was never sent to this subscriber) is
counted as unclaimed and dropped.

Sequence state is per companion publisher (its GID, from the take's message
info), as nano-ros keys it: the first frame from a publisher, or a frame
from a different one when both GIDs are known, is accepted with no gap and
`PUBLISHER_CHANGED`. `d = counter - expected (mod 256)`: 0 in order;
1..=127 `lost = d`, expected = counter + 1; 128..=255 `REPEATED`, expected
unchanged. Age is the receiver's `CLOCK_REALTIME` minus the stamp, both UTC.
It is unknown when the receiver's clock is unknown, when the stamp is below
2020-01-01T00:00:00Z (`STAMP_FLOOR_NS`: the sender's clock is not set, as
nano-ros's `FRESHNESS_STAMP_FLOOR_NS`), or when the stamp is further ahead
than `max_latency` (one second with no bound): a sender whose clock jumped
ahead must not read as fresh. A stamp ahead by less is skew, age 0. Late is
an age over `max_latency`, or an unknown age when `max_latency` is set; with
no bound nothing is late. An unknown age is never a refusal. Agreed with L4
and nano-ros on 2026-12-21. The committed vectors
(`tests/vectors/e2e_companion.json`, shared with nano-ros) are the oracle
for all of it.

## Configuration

The topic table gains an optional form per topic:

```yaml
topics:
  /chatter: 0x0101                       # as before
  /cmd: { data_id: 0x0102, max_latency: 50ms, match_wait: 100us }
receiver: on          # on (default) | off
status_topic: /si/e2e_status   # empty to turn it off
match_wait: 200us     # the default for topics that do not set one
```

From a contract, `max_latency` is the subscriber's
(`topics.<t>.sub.<e>.max_latency`), so `e2e::with_model` writes it into the
table with the Data ID.

When several subscribers of one topic state different `max_latency`, the
table carries the tightest, since it holds one bound per topic.

## Fault injection beside the release

The release payload ships a second library,
`lib/libplay_launch_e2e_fault.so`, built with `fault-injection`, so a
receiver can be tested against corrupted frames without building
play_launch, and the header, `share/play_launch_e2e/include/
play_launch_e2e.h`. The fault library is never loaded unless `e2e.library`
names it. The default library still refuses `PLAY_LAUNCH_E2E_FAULT`.

## Tests

- Unit: the checker against all 69 frames of the committed vectors (v2, sha256 583492b5…a5ce)
  (`tests/vectors.rs`); the matcher; the normal form against Fast DDS,
  Cyclone DDS, zenoh and nano-ros bytes (`cdr.rs`).
- Integration (`tests/tests/e2e_receiver.rs`): every process under the
  fault library with a CRC fault on every 5th frame; an rclpy listener
  (`last_verdict` through ctypes), an rclrs listener (`verdict_of`) and the
  stock C++ listener (through the status topic) must call exactly the
  faulted samples `REFUSED CRC_MISMATCH`, the next one `VALID` with
  `lost = 1`, and every other `VALID`. Run under Fast DDS, Cyclone DDS and
  `rmw_zenoh_cpp` (each skipped when not installed; the rclrs listener when
  not built, which `just test-all` does).

## Not covered

- A sample rclcpp delivers intra-process never reaches `rcl_take`.
- `verdict_of` keys on Humble's message info layout (the 24-byte GID);
  Jazzy's GID is 16 bytes, and is not yet handled.
- The wait in step 4 runs on the executor thread: `match_wait` is the
  worst case a take pays, and only when its frame has not arrived yet. A
  path budget of a few milliseconds needs it set well under that budget.
