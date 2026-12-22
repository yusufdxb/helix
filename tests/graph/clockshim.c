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
#include <linux/futex.h>
#include <stdarg.h>
#include <fcntl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <sys/time.h>
#include <sys/timerfd.h>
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

/* Waits until the shifted-clock time `abs` in 10 ms slices. `call` is the real wait with the kernel-clock
 * deadline t and evaluates to 0 or an error number. */
#define SLICED(abs, call)                                  \
  struct timespec t;                                       \
  for (;;) {                                               \
    struct timespec now;                                   \
    clock_gettime(CLOCK_REALTIME, &now);                   \
    int64_t left = ns(abs) - ns(&now);                     \
    const int last = left <= 0;                            \
    if (last) left = 0; /* still try once, as the kernel does */ \
    if (left > 10000000LL) left = 10000000LL;              \
    const int64_t at = ns(&now) - offset() + left;         \
    t.tv_sec = at / 1000000000LL;                          \
    t.tv_nsec = at % 1000000000LL;                         \
    const int rc = (call);                                 \
    if (rc != ETIMEDOUT || last) return rc;                \
  }

#define REAL(ret, name, ...)          \
  static ret (*real)(__VA_ARGS__);    \
  if (!real) real = dlsym(RTLD_NEXT, #name)

typedef const struct timespec TS;

int pthread_cond_timedwait(pthread_cond_t *restrict c, pthread_mutex_t *restrict m, TS *restrict abs) {
  static int (*real)(pthread_cond_t *, pthread_mutex_t *, TS *);
  if (!real) real = dlvsym(RTLD_NEXT, "pthread_cond_timedwait", "GLIBC_2.3.2"); /* not the pre-NPTL version */
  if (abs->tv_sec < 1000000000) return real(c, m, abs); /* a condvar on the monotonic clock */
  SLICED(abs, real(c, m, &t))
}

int pthread_cond_clockwait(pthread_cond_t *c, pthread_mutex_t *m, clockid_t id, TS *abs) {
  REAL(int, pthread_cond_clockwait, pthread_cond_t *, pthread_mutex_t *, clockid_t, TS *);
  if (id != CLOCK_REALTIME) return real(c, m, id, abs);
  SLICED(abs, real(c, m, id, &t))
}

int pthread_mutex_timedlock(pthread_mutex_t *restrict m, TS *restrict abs) {
  REAL(int, pthread_mutex_timedlock, pthread_mutex_t *, TS *);
  SLICED(abs, real(m, &t))
}

int pthread_mutex_clocklock(pthread_mutex_t *m, clockid_t id, TS *abs) {
  REAL(int, pthread_mutex_clocklock, pthread_mutex_t *, clockid_t, TS *);
  if (id != CLOCK_REALTIME) return real(m, id, abs);
  SLICED(abs, real(m, id, &t))
}

static int sem_until(sem_t *s, TS *abs) {
  REAL(int, sem_timedwait, sem_t *, TS *);
  SLICED(abs, real(s, &t) == 0 ? 0 : errno)
}

static int as_errno(int rc) {
  if (rc == 0) return 0;
  errno = rc;
  return -1;
}

int sem_timedwait(sem_t *restrict s, TS *restrict abs) { return as_errno(sem_until(s, abs)); }

int sem_clockwait(sem_t *s, clockid_t id, TS *abs) {
  REAL(int, sem_clockwait, sem_t *, clockid_t, TS *);
  return id == CLOCK_REALTIME ? as_errno(sem_until(s, abs)) : real(s, id, abs);
}

/* The remaining ways to wait for a wall-clock time are not emulated. The middlewares import them, so a use
 * must end the process rather than quietly run on the unshifted clock. */
static void unsupported(const char *what) {
  fprintf(stderr, "clockshim: %s on CLOCK_REALTIME is not emulated\n", what);
  abort();
}

int timerfd_settime(int fd, int flags, const struct itimerspec *new, struct itimerspec *old) {
  REAL(int, timerfd_settime, int, int, const struct itimerspec *, struct itimerspec *);
  if ((flags & TFD_TIMER_ABSTIME) && new->it_value.tv_sec >= 1000000000) unsupported("timerfd_settime");
  return real(fd, flags, new, old);
}

int timer_settime(timer_t id, int flags, const struct itimerspec *restrict new, struct itimerspec *restrict old) {
  REAL(int, timer_settime, timer_t, int, const struct itimerspec *, struct itimerspec *);
  if ((flags & TIMER_ABSTIME) && new->it_value.tv_sec >= 1000000000) unsupported("timer_settime");
  return real(id, flags, new, old);
}

int clock_nanosleep(clockid_t id, int flags, TS *req, struct timespec *rem) {
  REAL(int, clock_nanosleep, clockid_t, int, TS *, struct timespec *);
  if (id == CLOCK_REALTIME && (flags & TIMER_ABSTIME)) unsupported("clock_nanosleep");
  return real(id, flags, req, rem);
}

long syscall(long n, ...) {
  REAL(long, syscall, long, ...);
  va_list v;
  va_start(v, n);
  long a[6];
  for (int i = 0; i < 6; ++i) a[i] = va_arg(v, long);
  va_end(v);
  if (n == SYS_futex && (a[1] & FUTEX_CLOCK_REALTIME) && a[3]) unsupported("futex");
  return real(n, a[0], a[1], a[2], a[3], a[4], a[5]);
}
