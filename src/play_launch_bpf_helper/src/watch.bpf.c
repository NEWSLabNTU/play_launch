/* Runs at every context switch and adds up what the plan does not have on the
 * CPUs real-time nodes use. It never sends an event: play_launch reads totals,
 * so nothing is lost when a buffer fills.
 *
 * Adds about 60 ns to a switch with a warm cache and 150 ns with a cold one
 * (docs/design/linux-guarantee-chain.md, section 3). Measure again after a
 * change.
 *
 * The struct layouts below are read by src/watch.rs.
 */
typedef int s32;
typedef unsigned int u32;
typedef unsigned long long u64;

#define SEC(name) __attribute__((section(name), used))
#define __uint(name, value) int(*name)[value]
#define __type(name, value) typeof(value) *name

#define BPF_MAP_TYPE_ARRAY 2
#define BPF_F_MMAPABLE (1U << 10)

static void *(*bpf_map_lookup_elem)(void *map, const void *key) = (void *)1;
static u64 (*bpf_ktime_get_ns)(void) = (void *)5;
static u32 (*bpf_get_smp_processor_id)(void) = (void *)8;

/* Fields are found by name in the running kernel's BTF. */
struct task_struct {
	int pid;
	int tgid;
	int prio;
	unsigned int __state;
} __attribute__((preserve_access_index));

/* Below this a priority is real-time or deadline (MAX_RT_PRIO). */
#define FIRST_ORDINARY_PRIO 100
#define SLOTS 32
#define PROBES 8

/* A real-time thread that is not in the plan. */
struct slot {
	u32 tid;
	u32 tgid;
	s32 prio;
	u32 runs;
	u64 ns;
	u64 max_ns;
};

struct cpu {
	u32 watched;
	/* The unplanned thread on the CPU now; 0 for a planned one or idle. */
	u32 tid;
	u32 tgid;
	s32 prio;
	u64 since;
	u64 ordinary_ns;
	/* Real-time time of threads that found no slot. */
	u64 lost_ns;
	/* A planned real-time thread was ready, and an ordinary one or idle ran:
	 * the kernel's real-time throttling. */
	u64 displaced_since;
	u64 displaced_ns;
	u64 displaced;
	struct slot slots[SLOTS];
};

/* src/watch.rs asserts the same numbers. */
_Static_assert(sizeof(struct slot) == 32, "struct slot changed");
_Static_assert(sizeof(struct cpu) == 64 + 32 * SLOTS, "struct cpu changed");

struct {
	__uint(type, BPF_MAP_TYPE_ARRAY);
	__uint(max_entries, 1024);
	__uint(map_flags, BPF_F_MMAPABLE);
	__type(key, u32);
	__type(value, struct cpu);
} cpus SEC(".maps");

/* One bit per process id the kernel can give (PID_MAX_LIMIT is 2^22). */
struct {
	__uint(type, BPF_MAP_TYPE_ARRAY);
	__uint(max_entries, 1 << 16);
	__uint(map_flags, BPF_F_MMAPABLE);
	__type(key, u32);
	__type(value, u64);
} planned SEC(".maps");

static __attribute__((always_inline)) int is_planned(u32 tgid)
{
	u32 word = tgid >> 6;
	u64 *bits = bpf_map_lookup_elem(&planned, &word);

	return bits && (*bits >> (tgid & 63)) & 1;
}

static __attribute__((always_inline)) void add_run(struct cpu *c, u64 ns)
{
	u32 i;

	if (c->prio >= FIRST_ORDINARY_PRIO) {
		c->ordinary_ns += ns;
		return;
	}
	for (i = 0; i < PROBES; i++) {
		struct slot *s = &c->slots[(c->tid + i) & (SLOTS - 1)];

		if (s->tid && (s->tid != c->tid || s->tgid != c->tgid))
			continue;
		s->tgid = c->tgid;
		s->prio = c->prio;
		s->runs++;
		s->ns += ns;
		if (ns > s->max_ns)
			s->max_ns = ns;
		s->tid = c->tid;
		return;
	}
	c->lost_ns += ns;
}

SEC("tp_btf/sched_switch")
int watch(u64 *ctx)
{
	int preempted = (int)ctx[0];
	struct task_struct *prev = (void *)ctx[1];
	struct task_struct *next = (void *)ctx[2];
	u32 id = bpf_get_smp_processor_id();
	struct cpu *c = bpf_map_lookup_elem(&cpus, &id);
	int next_ordinary;
	u64 now;

	if (!c)
		return 0;
	if (!c->watched)
		return 0;

	now = bpf_ktime_get_ns();
	if (c->tid && c->since)
		add_run(c, now - c->since);

	next_ordinary = next->prio >= FIRST_ORDINARY_PRIO;
	if (c->displaced_since && !next_ordinary) {
		c->displaced_ns += now - c->displaced_since;
		c->displaced_since = 0;
	}
	if (next_ordinary && prev->prio < FIRST_ORDINARY_PRIO &&
	    (preempted || !prev->__state) && is_planned(prev->tgid)) {
		c->displaced++;
		c->displaced_since = now;
	}

	c->tid = next->pid && !is_planned(next->tgid) ? next->pid : 0;
	c->tgid = next->tgid;
	c->prio = next->prio;
	c->since = now;
	return 0;
}

char LICENSE[] SEC("license") = "GPL";
