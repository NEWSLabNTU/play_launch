// How long the middleware holds its locks (play_launch #124, part (a)).
//
// Wrappers for the pthread mutex, read-write lock and condition-wait entry
// points. They measure only; they never change how a lock behaves, which
// protocol it has, or who gets it. Each hold is attributed to the library
// that took the lock, by the caller's return address: `std::mutex::lock` is
// inlined into its user, so a Fast DDS lock is called from libfastrtps
// itself. A hold that a library takes through code of another (a lock inside
// libstdc++.so, say) is attributed to that one or not seen.
//
// Off until the interceptor calls `pl_locks_enable`, which it finds by
// name in the process: then each wrapper costs one relaxed load beyond the
// call it forwards. Measuring costs about 35 ns per lock and unlock pair in
// wall time alone, about 750 ns with the holder's CPU time (two system
// calls), measured by this crate's test.
//
// What is kept: per lock, the number of holds, how many spent more than
// `PL_OFF_CPU_NS` off the CPU (preempted or suspended; the two cannot be told
// apart without a system call per hold), and, since the table was last read,
// the longest in wall time with the call site that took it and the longest in
// the holder's CPU time. A reading takes the longest and starts it anew, so
// the reader can tell in which part of the run a hold ended (play_launch
// #174). Nothing is a bound: the consumer reports the largest seen.

#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

#define PL_SLOTS 16384
#define PL_CALLERS 4096
#define PL_DEPTH 32
#define PL_OFF_CPU_NS 20000
// `longest` holds wall ns << PL_SITE_BITS | site, so that one atomic maximum
// keeps a hold and the site that took it together. Site 0 is unknown, else
// 1 + the caller's index.
#define PL_SITE_BITS 13
_Static_assert(PL_CALLERS < (1 << PL_SITE_BITS), "a site fits its bits");

enum { LIB_OTHER = 0, LIB_FASTDDS = 1, LIB_CYCLONE = 2, LIB_RMW = 3, LIB_ICEORYX = 4, LIB_RCL = 5 };
enum { KIND_MUTEX = 1, KIND_RWLOCK = 2 };

struct pl_lock_slot {
    _Atomic uintptr_t key;
    _Atomic uint8_t lib;
    _Atomic uint8_t kind;
    _Atomic uint64_t holds;
    _Atomic uint64_t off_cpu;
    _Atomic uint64_t longest;
    _Atomic uint64_t max_cpu;
};

static struct pl_lock_slot slots[PL_SLOTS];
static _Atomic uint64_t lost; // holds with no free slot
// Bits: 1 on, 2 every caller (tests), 4 also the holder's CPU time. Reading
// the thread's CPU clock is a system call (about 350 ns each, measured), so
// it is asked for, never the default.
static _Atomic int on;

struct caller_slot {
    _Atomic uintptr_t addr;
    _Atomic uint8_t lib; // lib + 1, 0 while unknown
};
static struct caller_slot callers[PL_CALLERS];

struct held {
    const void *lock;
    uint64_t wall;
    uint64_t cpu;
    uint16_t site;
    uint8_t lib;
    uint8_t kind;
};
static __thread struct held stack[PL_DEPTH] __attribute__((tls_model("initial-exec")));
static __thread int depth __attribute__((tls_model("initial-exec")));
static __thread int inside __attribute__((tls_model("initial-exec")));

typedef int (*mutex_fn)(pthread_mutex_t *);
typedef int (*mutex_timed_fn)(pthread_mutex_t *, const struct timespec *);
typedef int (*mutex_clock_fn)(pthread_mutex_t *, clockid_t, const struct timespec *);
typedef int (*rw_fn)(pthread_rwlock_t *);
typedef int (*cond_fn)(pthread_cond_t *, pthread_mutex_t *);
typedef int (*cond_timed_fn)(pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
typedef int (*cond_clock_fn)(pthread_cond_t *, pthread_mutex_t *, clockid_t, const struct timespec *);

static _Atomic(mutex_fn) r_lock, r_trylock, r_unlock;
static _Atomic(mutex_timed_fn) r_timedlock;
static _Atomic(mutex_clock_fn) r_clocklock;
static _Atomic(rw_fn) r_rdlock, r_wrlock, r_tryrdlock, r_trywrlock, r_rwunlock;
static _Atomic(cond_fn) r_wait;
static _Atomic(cond_timed_fn) r_timedwait;
static _Atomic(cond_clock_fn) r_clockwait;

// The condition-wait calls exist in two ABI versions on x86_64 (2.2.5, the
// LinuxThreads one, and 2.3.2), and `dlsym` can return the old one, which
// deadlocks on a condition variable the new one initialized. They are taken
// by version; aarch64 has only its base version.
#if defined(__x86_64__)
#define COND_VERSION "GLIBC_2.3.2"
#elif defined(__aarch64__)
#define COND_VERSION "GLIBC_2.17"
#else
#error "locks.c: no condition-wait symbol version for this architecture"
#endif

#define REAL_COND(var, name)                                                     \
    ({                                                                           \
        __typeof__(atomic_load_explicit(&var, memory_order_relaxed)) f =         \
            atomic_load_explicit(&var, memory_order_relaxed);                    \
        if (!f) {                                                                \
            f = (__typeof__(f))dlvsym(RTLD_NEXT, name, COND_VERSION);            \
            if (!f) f = (__typeof__(f))dlsym(RTLD_NEXT, name);                   \
            atomic_store_explicit(&var, f, memory_order_relaxed);                \
        }                                                                        \
        f;                                                                       \
    })

#define REAL(var, name)                                                          \
    ({                                                                           \
        __typeof__(atomic_load_explicit(&var, memory_order_relaxed)) f =         \
            atomic_load_explicit(&var, memory_order_relaxed);                    \
        if (!f) {                                                                \
            f = (__typeof__(f))dlsym(RTLD_NEXT, name);                           \
            atomic_store_explicit(&var, f, memory_order_relaxed);                \
        }                                                                        \
        f;                                                                       \
    })

static inline uint64_t ns(clockid_t c) {
    struct timespec t;
    clock_gettime(c, &t);
    return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
}

static uint8_t classify(const char *path) {
    if (!path) return LIB_OTHER;
    if (strstr(path, "libfastrtps") || strstr(path, "libfastdds") || strstr(path, "libfastcdr"))
        return LIB_FASTDDS;
    if (strstr(path, "libddsc")) return LIB_CYCLONE;
    if (strstr(path, "librmw")) return LIB_RMW;
    if (strstr(path, "libiceoryx")) return LIB_ICEORYX;
    if (strstr(path, "librcl")) return LIB_RCL; // rcl, rclcpp, rcl_* libraries
    return LIB_OTHER;
}

// The library a caller address is in, cached by address, and its site.
static uint8_t lib_of(const void *caller, uint16_t *site) {
    uintptr_t a = (uintptr_t)caller;
    size_t i = (a >> 4) % PL_CALLERS;
    *site = 0;
    for (size_t n = 0; n < 16; n++, i = (i + 1) % PL_CALLERS) {
        uintptr_t k = atomic_load_explicit(&callers[i].addr, memory_order_acquire);
        if (k == a) {
            uint8_t l = atomic_load_explicit(&callers[i].lib, memory_order_acquire);
            *site = (uint16_t)(i + 1);
            if (l) return l - 1;
            break;
        }
        if (k == 0) {
            uintptr_t z = 0;
            if (!atomic_compare_exchange_strong(&callers[i].addr, &z, a) && z != a) continue;
            *site = (uint16_t)(i + 1);
            break;
        }
    }
    Dl_info info;
    uint8_t lib = dladdr(caller, &info) ? classify(info.dli_fname) : LIB_OTHER;
    if (*site)
        atomic_store_explicit(&callers[i].lib, lib + 1, memory_order_release);
    return lib;
}

static struct pl_lock_slot *slot_of(const void *lock) {
    uintptr_t a = (uintptr_t)lock;
    size_t i = (a >> 3) % PL_SLOTS;
    for (size_t n = 0; n < 64; n++, i = (i + 1) % PL_SLOTS) {
        uintptr_t k = atomic_load_explicit(&slots[i].key, memory_order_acquire);
        if (k == a) return &slots[i];
        if (k == 0) {
            uintptr_t z = 0;
            if (atomic_compare_exchange_strong(&slots[i].key, &z, a) || z == a) return &slots[i];
        }
    }
    return 0;
}

static inline void fetch_max(_Atomic uint64_t *v, uint64_t x) {
    uint64_t cur = atomic_load_explicit(v, memory_order_relaxed);
    while (x > cur && !atomic_compare_exchange_weak_explicit(v, &cur, x, memory_order_relaxed,
                                                             memory_order_relaxed)) {
    }
}

static void taken(const void *lock, const void *caller, uint8_t kind) {
    int mode = atomic_load_explicit(&on, memory_order_relaxed);
    if (!mode || inside || depth >= PL_DEPTH) return;
    inside = 1;
    uint16_t site;
    uint8_t lib = lib_of(caller, &site);
    if (lib != LIB_OTHER || (mode & 2)) {
        uint64_t cpu = (mode & 4) ? ns(CLOCK_THREAD_CPUTIME_ID) : 0;
        stack[depth++] = (struct held){lock, ns(CLOCK_MONOTONIC), cpu, site, lib, kind};
    }
    inside = 0;
}

static void given(const void *lock) {
    if (!depth || inside) return;
    int i = depth - 1;
    while (i >= 0 && stack[i].lock != lock) i--;
    if (i < 0) return;
    inside = 1;
    struct held h = stack[i];
    memmove(&stack[i], &stack[i + 1], (size_t)(depth - i - 1) * sizeof stack[0]);
    depth--;
    uint64_t wall = ns(CLOCK_MONOTONIC) - h.wall;
    int with_cpu = atomic_load_explicit(&on, memory_order_relaxed) & 4;
    uint64_t cpu = with_cpu ? ns(CLOCK_THREAD_CPUTIME_ID) - h.cpu : 0;
    struct pl_lock_slot *s = slot_of(lock);
    if (s) {
        atomic_store_explicit(&s->lib, h.lib, memory_order_relaxed);
        atomic_store_explicit(&s->kind, h.kind, memory_order_relaxed);
        atomic_fetch_add_explicit(&s->holds, 1, memory_order_relaxed);
        if (with_cpu && wall > cpu + PL_OFF_CPU_NS)
            atomic_fetch_add_explicit(&s->off_cpu, 1, memory_order_relaxed);
        fetch_max(&s->longest, wall << PL_SITE_BITS | h.site);
        if (with_cpu) fetch_max(&s->max_cpu, cpu);
    } else {
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
    }
    inside = 0;
}

// ---- wrappers ----
//
// This library is preloaded only into the processes `interception.locks`
// names (play_launch sets PLAY_LAUNCH_INTERCEPTION_LOCKS and puts it in
// LD_PRELOAD together), so no other process has these calls interposed.

int pthread_mutex_lock(pthread_mutex_t *m) {
    int r = REAL(r_lock, "pthread_mutex_lock")(m);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_mutex_trylock(pthread_mutex_t *m) {
    int r = REAL(r_trylock, "pthread_mutex_trylock")(m);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_mutex_timedlock(pthread_mutex_t *m, const struct timespec *t) {
    int r = REAL(r_timedlock, "pthread_mutex_timedlock")(m, t);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_mutex_clocklock(pthread_mutex_t *m, clockid_t c, const struct timespec *t) {
    int r = REAL(r_clocklock, "pthread_mutex_clocklock")(m, c, t);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_mutex_unlock(pthread_mutex_t *m) {
    given(m);
    return REAL(r_unlock, "pthread_mutex_unlock")(m);
}

int pthread_rwlock_rdlock(pthread_rwlock_t *l) {
    int r = REAL(r_rdlock, "pthread_rwlock_rdlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK);
    return r;
}

int pthread_rwlock_wrlock(pthread_rwlock_t *l) {
    int r = REAL(r_wrlock, "pthread_rwlock_wrlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK);
    return r;
}

int pthread_rwlock_tryrdlock(pthread_rwlock_t *l) {
    int r = REAL(r_tryrdlock, "pthread_rwlock_tryrdlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK);
    return r;
}

int pthread_rwlock_trywrlock(pthread_rwlock_t *l) {
    int r = REAL(r_trywrlock, "pthread_rwlock_trywrlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK);
    return r;
}

int pthread_rwlock_unlock(pthread_rwlock_t *l) {
    given(l);
    return REAL(r_rwunlock, "pthread_rwlock_unlock")(l);
}

// A condition wait gives its mutex up while it waits: the hold ends at the
// wait and a new one begins when it returns, so a wait is never a hold.
int pthread_cond_wait(pthread_cond_t *c, pthread_mutex_t *m) {
    given(m);
    int r = REAL_COND(r_wait, "pthread_cond_wait")(c, m);
    taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_cond_timedwait(pthread_cond_t *c, pthread_mutex_t *m, const struct timespec *t) {
    given(m);
    int r = REAL_COND(r_timedwait, "pthread_cond_timedwait")(c, m, t);
    taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_cond_clockwait(pthread_cond_t *c, pthread_mutex_t *m, clockid_t k,
                           const struct timespec *t) {
    given(m);
    int r = REAL(r_clockwait, "pthread_cond_clockwait")(c, m, k, t);
    taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

// ---- for the Rust side ----

void pl_locks_enable(int mode) { atomic_store(&on, mode); }

struct pl_lock_row {
    uint64_t lock;
    uint64_t holds;
    uint64_t off_cpu;
    uint64_t max_wall;
    uint64_t max_cpu;
    uint32_t site;
    uint8_t lib;
    uint8_t kind;
};

// Reads slot `i`, when it holds a lock that was held; returns 0 past the end.
// `holds` and `off_cpu` count from the start; `max_wall`, its `site` and
// `max_cpu` are those of the holds since this slot was last read, 0 if none.
int pl_locks_take(size_t i, struct pl_lock_row *out) {
    if (i >= PL_SLOTS) return 0;
    struct pl_lock_slot *s = &slots[i];
    out->lock = atomic_load_explicit(&s->key, memory_order_acquire);
    out->holds = atomic_load_explicit(&s->holds, memory_order_relaxed);
    out->off_cpu = atomic_load_explicit(&s->off_cpu, memory_order_relaxed);
    uint64_t longest = atomic_exchange_explicit(&s->longest, 0, memory_order_relaxed);
    out->max_wall = longest >> PL_SITE_BITS;
    out->site = (uint32_t)(longest & ((1u << PL_SITE_BITS) - 1));
    out->max_cpu = atomic_exchange_explicit(&s->max_cpu, 0, memory_order_relaxed);
    out->lib = atomic_load_explicit(&s->lib, memory_order_relaxed);
    out->kind = atomic_load_explicit(&s->kind, memory_order_relaxed);
    return 1;
}

// The return address a site stands for, 0 when unknown.
const void *pl_locks_site(uint32_t site) {
    if (site == 0 || site > PL_CALLERS) return 0;
    return (const void *)atomic_load_explicit(&callers[site - 1].addr, memory_order_acquire);
}

uint64_t pl_locks_lost(void) { return atomic_load(&lost); }

// The forwarded calls, for measuring the wrappers' own cost.
int pl_real_mutex_lock(pthread_mutex_t *m) { return REAL(r_lock, "pthread_mutex_lock")(m); }
int pl_real_mutex_unlock(pthread_mutex_t *m) { return REAL(r_unlock, "pthread_mutex_unlock")(m); }
