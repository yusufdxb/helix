/* LD_PRELOAD shim: shifts CLOCK_REALTIME by the int64 nanoseconds stored in $CLOCKSHIM_FILE.
 * Rewriting the file steps the wall clock of every process that has it loaded, with no privileges
 * and without touching the machine. Monotonic clocks are left alone, as in a real NTP step.
 *
 * Waits with a CLOCK_REALTIME deadline run on the kernel's clock, which this shim cannot step, so they
 * are re-evaluated every 10 ms against the shifted clock. A pending wait then ends early after a step
 * forward and late after a step back, exactly as it does when the real clock steps. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

static int64_t offset(void) {
  static volatile int64_t *p;
  if (!p) {
    const char *f = getenv("CLOCKSHIM_FILE");
    int fd = f ? open(f, O_RDONLY) : -1;
    if (fd < 0) return 0;
    void *m = mmap(NULL, sizeof(int64_t), PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED) return 0;
    p = m;
  }
  return *p;
}

int clock_gettime(clockid_t id, struct timespec *ts) {
  static int (*real)(clockid_t, struct timespec *);
  if (!real) real = dlsym(RTLD_NEXT, "clock_gettime");
  const int rc = real(id, ts);
  if (rc == 0 && (id == CLOCK_REALTIME || id == CLOCK_REALTIME_COARSE)) {
    const int64_t t = (int64_t)ts->tv_sec * 1000000000LL + ts->tv_nsec + offset();
    ts->tv_sec = t / 1000000000LL;
    ts->tv_nsec = t % 1000000000LL;
  }
  return rc;
}

int gettimeofday(struct timeval *restrict tv, void *restrict tz) {
  (void)tz;
  struct timespec ts;
  const int rc = clock_gettime(CLOCK_REALTIME, &ts);
  tv->tv_sec = ts.tv_sec;
  tv->tv_usec = ts.tv_nsec / 1000;
  return rc;
}

time_t time(time_t *out) {
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  if (out) *out = ts.tv_sec;
  return ts.tv_sec;
}

static int64_t ns(const struct timespec *t) { return (int64_t)t->tv_sec * 1000000000LL + t->tv_nsec; }

/* Next kernel-clock deadline of a sliced wait until the shifted-clock time `abs`; 0 when it has passed. */
static int slice(const struct timespec *abs, struct timespec *out) {
  struct timespec now;
  clock_gettime(CLOCK_REALTIME, &now);
  int64_t left = ns(abs) - ns(&now);
  if (left <= 0) return 0;
  if (left > 10000000LL) left = 10000000LL;
  const int64_t t = ns(&now) - offset() + left;
  out->tv_sec = t / 1000000000LL;
  out->tv_nsec = t % 1000000000LL;
  return 1;
}

int pthread_cond_timedwait(pthread_cond_t *restrict c, pthread_mutex_t *restrict m, const struct timespec *restrict abs) {
  static int (*real)(pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
  if (!real) real = dlvsym(RTLD_NEXT, "pthread_cond_timedwait", "GLIBC_2.3.2");
  if (abs->tv_sec < 1000000000) return real(c, m, abs); /* a condvar on the monotonic clock */
  struct timespec t;
  while (slice(abs, &t)) {
    const int rc = real(c, m, &t);
    if (rc != ETIMEDOUT) return rc;
  }
  return ETIMEDOUT;
}

int sem_timedwait(sem_t *restrict s, const struct timespec *restrict abs) {
  static int (*real)(sem_t *, const struct timespec *);
  if (!real) real = dlsym(RTLD_NEXT, "sem_timedwait");
  struct timespec t;
  while (slice(abs, &t)) {
    if (real(s, &t) == 0) return 0;
    if (errno != ETIMEDOUT) return -1;
  }
  errno = ETIMEDOUT;
  return -1;
}
