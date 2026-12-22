/* LD_PRELOAD shim: steps the wall clock of one process on a schedule.
 *
 * Stepping the real clock needs root and would affect the whole machine.
 * CLOCK_STEPS="<monotonic seconds>:<wall offset in seconds>,..." sets the
 * offset that applies from each moment on. CLOCK_MONOTONIC is untouched.
 *
 * A wait with an absolute CLOCK_REALTIME deadline ends when the wall clock
 * reaches the deadline, so a step back during the wait prolongs it by the size
 * of the step. The kernel does that for a real step; here such waits are cut
 * into short slices that check the stepped clock.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdlib.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define MAX_STEPS 16
#define NS 1000000000LL
#define SLICE_NS 5000000LL

static struct { long long at_ns, offset_ns; } steps[MAX_STEPS];
static int step_count;

typedef int (*cond_timedwait_fn)(pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
typedef int (*cond_clockwait_fn)(
  pthread_cond_t *, pthread_mutex_t *, clockid_t, const struct timespec *);
typedef int (*sem_timedwait_fn)(sem_t *, const struct timespec *);
static cond_timedwait_fn real_cond_timedwait;
static cond_clockwait_fn real_cond_clockwait;
static sem_timedwait_fn real_sem_timedwait;

static long long raw_ns(clockid_t id)
{
  struct timespec ts;
  syscall(SYS_clock_gettime, id, &ts);
  return ts.tv_sec * NS + ts.tv_nsec;
}

static struct timespec to_timespec(long long ns)
{
  struct timespec ts = {ns / NS, ns % NS};
  return ts;
}

__attribute__((constructor)) static void init(void)
{
  /* dlsym() alone may return the pre-2.3.2 condition variable on x86-64. */
  real_cond_timedwait = (cond_timedwait_fn)dlvsym(
    RTLD_NEXT, "pthread_cond_timedwait", "GLIBC_2.3.2");
  if (!real_cond_timedwait) {
    real_cond_timedwait = (cond_timedwait_fn)dlsym(RTLD_NEXT, "pthread_cond_timedwait");
  }
  real_cond_clockwait = (cond_clockwait_fn)dlsym(RTLD_NEXT, "pthread_cond_clockwait");
  real_sem_timedwait = (sem_timedwait_fn)dlsym(RTLD_NEXT, "sem_timedwait");

  const char *spec = getenv("CLOCK_STEPS");
  while (spec && *spec && step_count < MAX_STEPS) {
    char *end;
    steps[step_count].at_ns = (long long)(strtod(spec, &end) * 1e9);
    if (*end != ':') {
      abort();
    }
    steps[step_count++].offset_ns = (long long)(strtod(end + 1, &end) * 1e9);
    spec = *end == ',' ? end + 1 : end;
  }
}

static long long offset_ns(void)
{
  long long offset = 0, now = step_count ? raw_ns(CLOCK_MONOTONIC) : 0;
  for (int i = 0; i < step_count && now >= steps[i].at_ns; ++i) {
    offset = steps[i].offset_ns;
  }
  return offset;
}

int clock_gettime(clockid_t id, struct timespec *ts)
{
  int rc = syscall(SYS_clock_gettime, id, ts);
  if (rc == 0 && id == CLOCK_REALTIME) {
    *ts = to_timespec(ts->tv_sec * NS + ts->tv_nsec + offset_ns());
  }
  return rc;
}

/* End of the next slice on the real clock, or 0 once the deadline has passed. */
static int next_slice(const struct timespec *deadline, struct timespec *slice)
{
  long long now = raw_ns(CLOCK_REALTIME);
  long long left = deadline->tv_sec * NS + deadline->tv_nsec - (now + offset_ns());
  if (left <= 0) {
    return 0;
  }
  *slice = to_timespec(now + (left < SLICE_NS ? left : SLICE_NS));
  return 1;
}

/* A signal between slices is not lost: the caller's mutex is held there. */
static int sliced_cond_wait(
  pthread_cond_t *cond, pthread_mutex_t *mutex, const struct timespec *deadline)
{
  struct timespec slice;
  while (next_slice(deadline, &slice)) {
    int rc = real_cond_clockwait(cond, mutex, CLOCK_REALTIME, &slice);
    if (rc != ETIMEDOUT) {
      return rc;
    }
  }
  return ETIMEDOUT;
}

int pthread_cond_timedwait(
  pthread_cond_t *restrict cond, pthread_mutex_t *restrict mutex,
  const struct timespec *restrict deadline)
{
  /* glibc keeps the clock chosen with pthread_condattr_setclock() here. */
  int monotonic = cond->__data.__wrefs & 2;
  return monotonic ? real_cond_timedwait(cond, mutex, deadline)
                   : sliced_cond_wait(cond, mutex, deadline);
}

int pthread_cond_clockwait(
  pthread_cond_t *restrict cond, pthread_mutex_t *restrict mutex, clockid_t clock,
  const struct timespec *restrict deadline)
{
  return clock == CLOCK_REALTIME ? sliced_cond_wait(cond, mutex, deadline)
                                 : real_cond_clockwait(cond, mutex, clock, deadline);
}

int sem_timedwait(sem_t *restrict sem, const struct timespec *restrict deadline)
{
  struct timespec slice;
  while (next_slice(deadline, &slice)) {
    int rc = real_sem_timedwait(sem, &slice);
    if (rc == 0 || errno != ETIMEDOUT) {
      return rc;
    }
  }
  errno = ETIMEDOUT;
  return -1;
}
