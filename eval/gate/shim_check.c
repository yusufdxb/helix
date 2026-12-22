/* Checks clock_step_shim.c: a wait with a wall-clock deadline in 0.3 s, and a step of 0.5 s after 0.1 s.
 * Back: the wait must take 0.8 s. Forward: 0.1 s. A monotonic deadline must not care: 0.3 s.
 * Run by tests/graph/test_gate_graph.py. Prints one line per call, exit status 1 on any wrong time. */
#define _GNU_SOURCE
#include <fcntl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define MS 1000000LL
static long long now(clockid_t c) { struct timespec t; clock_gettime(c, &t); return t.tv_sec * 1000000000LL + t.tv_nsec; }
static struct timespec ts(long long n) { struct timespec t = {n / 1000000000LL, n % 1000000000LL}; return t; }

static pthread_mutex_t held = PTHREAD_MUTEX_INITIALIZER, m = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t c = PTHREAD_COND_INITIALIZER, cm;
static sem_t s;
static long long *steps;

static void wait_with(int i) {
  const clockid_t clk = i % 2 ? CLOCK_MONOTONIC : CLOCK_REALTIME;
  const struct timespec d = ts(now(clk) + 300 * MS);
  switch (i / 2) {
    case 0: pthread_mutex_lock(&m); pthread_cond_timedwait(clk == CLOCK_MONOTONIC ? &cm : &c, &m, &d); pthread_mutex_unlock(&m); break;
    case 1: pthread_mutex_lock(&m); pthread_cond_clockwait(&c, &m, clk, &d); pthread_mutex_unlock(&m); break;
    case 2: sem_clockwait(&s, clk, &d); break;
    case 3: pthread_mutex_clocklock(&held, clk, &d); break;
    case 4: sem_timedwait(&s, &d); break;
    case 5: pthread_mutex_timedlock(&held, &d); break;
  }
}

static void *hold(void *x) { pthread_mutex_lock(&held); sem_post(x); pause(); return 0; }

int main(void) {
  static const char *names[] = {"cond_timedwait", "cond_clockwait", "sem_clockwait", "mutex_clocklock", "sem_timedwait", "mutex_timedlock"};
  int bad = 0, fd = open(getenv("CLOCK_STEPS_FILE"), O_RDWR);
  steps = mmap(0, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (steps == MAP_FAILED) return 2;
  pthread_condattr_t a;
  pthread_condattr_init(&a);
  pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
  pthread_cond_init(&cm, &a);
  sem_init(&s, 0, 0);
  sem_t ready;
  sem_init(&ready, 0, 0);
  pthread_t t;
  pthread_create(&t, 0, hold, &ready);
  sem_wait(&ready);
  for (int i = 0; i < 12; ++i) {
    if (i >= 8 && i % 2) continue; /* these two have no choice of clock */
    for (int sign = -1; sign <= 1; ++sign) {
      steps[1] = now(CLOCK_MONOTONIC) + 100 * MS, steps[2] = sign * 500 * MS;
      __atomic_store_n(&steps[0], 1, __ATOMIC_RELEASE);
      const long long t0 = now(CLOCK_MONOTONIC);
      wait_with(i);
      const double took = (now(CLOCK_MONOTONIC) - t0) / 1e6, want = i % 2 || !sign ? 300 : sign < 0 ? 800 : 100;
      /* late is the machine, early is the shim */
      const int wrong = took < want - 5 || took > want + 190;
      printf("%-16s %-9s step %+d: %.0f ms, expected %.0f%s\n", names[i / 2], i % 2 ? "monotonic" : "wall", sign, took, want, wrong ? " WRONG" : "");
      bad |= wrong;
      __atomic_store_n(&steps[0], 0, __ATOMIC_RELEASE);
    }
  }
  /* every way to read the clock sees the same step */
  steps[1] = 1, steps[2] = -3600 * 1000 * MS, steps[0] = 1;
  struct timeval tv;
  gettimeofday(&tv, 0);
  const long long a1 = now(CLOCK_REALTIME) / 1000000000LL;
  bad |= llabs(a1 - tv.tv_sec) > 1 || llabs(a1 - time(0)) > 1;
  steps[0] = 0;
  bad |= llabs(now(CLOCK_REALTIME) / 1000000000LL - a1 - 3600) > 1;
  return bad;
}
