/* play_launch E2E protection: the verdict for the sample a subscription
 * callback is handling (docs/design/e2e-receiver.md in play_launch).
 *
 *   play_launch_e2e_verdict v = { .size = sizeof v };
 *   if (play_launch_e2e_last_verdict && play_launch_e2e_last_verdict(&v) == 0
 *       && v.kind == PL_E2E_VALID && !(v.flags & PL_E2E_LATE)) {
 *     ... act on the sample ...
 *   }
 *
 * The function is in libplay_launch_e2e.so, which play_launch loads with
 * LD_PRELOAD. It is declared weak here, so a node built with this header
 * still runs without the library: the function's address is then null.
 * The struct's layout is part of the interface and only grows at the end.
 */
#ifndef PLAY_LAUNCH_E2E_H
#define PLAY_LAUNCH_E2E_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  PL_E2E_VALID = 1,     /* a frame carrying this sample's CDR passed every check */
  PL_E2E_REFUSED = 2,   /* no valid frame matched; a frame was refused since the last take */
  PL_E2E_NO_FRAME = 3,  /* no frame matched and none was refused */
};

/* fault, when kind is PL_E2E_REFUSED: nano-ros's FrameFault, in its order */
enum {
  PL_E2E_SHORT_HEADER = 1,
  PL_E2E_LENGTH_MISMATCH = 2,
  PL_E2E_CRC_MISMATCH = 3,
  PL_E2E_WRONG_DATA_ID = 4,
};

/* flags */
enum {
  PL_E2E_LATE = 1,               /* age over max_latency, or unknown with max_latency set */
  PL_E2E_REPEATED = 2,           /* a counter from the past */
  PL_E2E_PUBLISHER_CHANGED = 4,  /* a frame from another publisher restarted the sequence */
  PL_E2E_AGE_UNKNOWN = 8,        /* age not judged: receiver clock unknown, stamp before 2020
                                    (sender clock not set), or stamp further ahead than
                                    max_latency (1 s with none); age_ns is then 0 */
};

typedef struct play_launch_e2e_verdict {
  uint32_t size;            /* set by the caller: sizeof(play_launch_e2e_verdict) */
  int32_t kind;
  int32_t fault;
  uint16_t data_id;         /* the frame's (on WRONG_DATA_ID, the one it carried) */
  uint8_t counter;
  uint8_t flags;
  uint32_t lost;            /* frames missing before this one */
  uint32_t refused_so_far;  /* refused frames on this subscription */
  uint64_t stamp_ns;        /* the frame's CLOCK_REALTIME stamp */
  int64_t age_ns;           /* receive time minus stamp, both UTC; 0 for skew ahead */
  uint8_t publisher_gid[24];  /* rmw_gid_t.data, then zeros where that is shorter */
  const char * topic;       /* the protected topic; never freed */
} play_launch_e2e_verdict;

/* 0: filled. -1: this thread has taken no protected sample. -2: out is
 * null or out->size too small. */
__attribute__((weak)) int play_launch_e2e_last_verdict(play_launch_e2e_verdict * out);

/* The verdict of the sample whose message info carried this publisher GID
 * (rmw_gid_t.data, RMW_GID_STORAGE_SIZE bytes), source timestamp and publication sequence number, for a client
 * library that runs a callback after taking other samples. The last 4096
 * verdicts are kept. 0: filled. -1: no kept verdict has that key. -2: gid
 * or out is null, or out->size too small. */
__attribute__((weak)) int play_launch_e2e_verdict_of(const uint8_t * gid,
                                                    int64_t source_timestamp_ns,
                                                    uint64_t publication_sequence_number,
                                                    play_launch_e2e_verdict * out);

#ifdef __cplusplus
}
#endif

#endif /* PLAY_LAUNCH_E2E_H */
