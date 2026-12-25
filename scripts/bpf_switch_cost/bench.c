// Two threads on one CPU wake each other over a pipe; prints ns per switch.
// Driven by drive.py beside it (docs/design/linux-guarantee-chain.md, section 3).
// Driven through a command FIFO: "<rounds> <cold 0|1> <fill>\n" -> result file
// line. With <fill> above 0, that many threads first run once on the CPU and end,
// and both timed threads are created after them, so a helper whose thread table
// they filled has no place for either.
// argv[1] = work dir (cmd, result files), argv[2] = cpu, argv[3] = "fifo" to
// wait until the process runs SCHED_FIFO (set from outside) first.
#define _GNU_SOURCE
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static int p1[2], p2[2], cpu, cold;
static long rounds;
static char *buf_a, *buf_b;
#define COLD_BYTES (4 << 20)

static void pin(void) {
  cpu_set_t s;
  CPU_ZERO(&s);
  CPU_SET(cpu, &s);
  sched_setaffinity(0, sizeof s, &s);
}
static void touch(char *b) {
  for (long i = 0; i < COLD_BYTES; i += 64) b[i]++;
}
static void *pong(void *arg) {
  (void)arg;
  pin();
  char c;
  for (long i = 0; i < rounds; i++) {
    if (read(p1[0], &c, 1) != 1) exit(3);
    if (cold) touch(buf_b);
    if (write(p2[1], &c, 1) != 1) exit(3);
  }
  return 0;
}
static double now(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec * 1e9 + t.tv_nsec;
}
static double run(void) {
  pthread_t t;
  char c = 'x';
  if (pipe(p1) || pipe(p2)) exit(3);
  pthread_create(&t, 0, pong, 0);
  double start = now();
  for (long i = 0; i < rounds; i++) {
    if (write(p1[1], &c, 1) != 1) exit(3);
    if (read(p2[0], &c, 1) != 1) exit(3);
    if (cold) touch(buf_a);
  }
  double ns = (now() - start) / (2.0 * rounds);
  pthread_join(t, 0);
  close(p1[0]); close(p1[1]); close(p2[0]); close(p2[1]);
  return ns;
}
static void *once(void *arg) { return arg; }
static void *timed(void *arg) {
  *(double *)arg = run();
  return 0;
}
static double run_full(int fill) {
  pthread_t t;
  double ns;
  for (int i = 0; i < fill; i++) {
    if (pthread_create(&t, 0, once, 0)) exit(3);
    pthread_join(t, 0);
  }
  if (pthread_create(&t, 0, timed, &ns)) exit(3);
  pthread_join(t, 0);
  return ns;
}
int main(int argc, char **argv) {
  if (argc < 4) return 2;
  cpu = atoi(argv[2]);
  if (!strcmp(argv[3], "fifo")) {
    for (int i = 0; sched_getscheduler(0) != SCHED_FIFO; i++) {
      if (i > 600) return 4;
      usleep(100000);
    }
  }
  pin();
  buf_a = calloc(1, COLD_BYTES);
  buf_b = calloc(1, COLD_BYTES);
  char cmd[512], res[512], ready[512];
  snprintf(cmd, sizeof cmd, "%s/cmd", argv[1]);
  snprintf(res, sizeof res, "%s/result", argv[1]);
  snprintf(ready, sizeof ready, "%s/ready", argv[1]);
  fclose(fopen(ready, "w"));
  for (;;) {
    FILE *f = fopen(cmd, "r");
    if (!f) return 5;
    char line[128];
    while (fgets(line, sizeof line, f)) {
      if (!strncmp(line, "quit", 4)) return 0;
      int fill;
      if (sscanf(line, "%ld %d %d", &rounds, &cold, &fill) != 3) continue;
      double ns = fill ? run_full(fill) : run();
      FILE *o = fopen(res, "a");
      fprintf(o, "%.1f\n", ns);
      fclose(o);
    }
    fclose(f);
  }
}
