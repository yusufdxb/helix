/* LD_PRELOAD shim: steps the wall clock of one process on a schedule.
 *
 * Stepping the real clock needs root and would affect the whole machine.
 * CLOCK_STEPS_FILE names a file of native 64-bit integers: a count, then that
 * many pairs of (CLOCK_MONOTONIC time, wall offset from then on), both in ns.
 * It starts zeroed and is mapped, so the schedule can be set once every
 * process is ready; the count is written last. CLOCK_MONOTONIC is untouched.
 *
 * A wait with an absolute CLOCK_REALTIME deadline ends when the wall clock
 * reaches the deadline, so a step back during the wait prolongs it by the size
 * of the step. The kernel does that for a real step; here such waits are cut
 * into short slices that check the stepped clock.
 *
 * Every wall-clock call must be covered. One that is missed compares stepped
 * deadlines with the real clock and invents faults: an earlier version missed
 * gettimeofday() and pthread_mutex_timedlock(), and FastDDS seemed to break.
 *
 * Covered: clock_gettime, gettimeofday, time, pthread_cond_timedwait and
 * _clockwait, pthread_mutex_timedlock and _clocklock, sem_timedwait and
 * _clockwait. That is every call with a wall-clock reading or deadline that
 * FastDDS, CycloneDDS, their RMW layers, rcl, rclcpp and rclpy import.
 *
 * Not covered:
 * - futex() through syscall(), which libstdc++ uses for std::future deadlines.
 *   FastDDS and rclcpp import it; HELIX's nodes and twist_mux made no such call
 *   with a deadline when counted;
 * - mq_timedsend and mq_timedreceive, and timer_settime, which only iceoryx
 *   imports; ROS 2 Humble's CycloneDDS leaves it off by default;
 * - timerfd: FastDDS (Asio) creates it on CLOCK_MONOTONIC, so it needs nothing;
 * - sigtimedwait, select, poll, epoll_wait and nanosleep take relative times.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define NS 1000000000LL
#define SLICE_NS 5000000LL

static struct schedule {
  long long count;
  struct { long long at_ns, offset_ns; } steps[16];
} empty, *schedule = &empty;

typedef int (*cond_timedwait_fn)(pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
typedef int (*cond_clockwait_fn)(
  pthread_cond_t *, pthread_mutex_t *, clockid_t, const struct timespec *);
typedef int (*sem_timedwait_fn)(sem_t *, const struct timespec *);
typedef int (*sem_clockwait_fn)(sem_t *, clockid_t, const struct timespec *);
typedef int (*mutex_timedlock_fn)(pthread_mutex_t *, const struct timespec *);
typedef int (*mutex_clocklock_fn)(pthread_mutex_t *, clockid_t, const struct timespec *);
static cond_timedwait_fn real_cond_timedwait;
static cond_clockwait_fn real_cond_clockwait;
static sem_timedwait_fn real_sem_timedwait;
static sem_clockwait_fn real_sem_clockwait;
static mutex_timedlock_fn real_mutex_timedlock;
static mutex_clocklock_fn real_mutex_clocklock;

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
  real_sem_clockwait = (sem_clockwait_fn)dlsym(RTLD_NEXT, "sem_clockwait");
  real_mutex_timedlock = (mutex_timedlock_fn)dlsym(RTLD_NEXT, "pthread_mutex_timedlock");
  real_mutex_clocklock = (mutex_clocklock_fn)dlsym(RTLD_NEXT, "pthread_mutex_clocklock");

  int fd = open(getenv("CLOCK_STEPS_FILE"), O_RDONLY);
  void *map = mmap(NULL, sizeof(empty), PROT_READ, MAP_SHARED, fd, 0);
  if (map == MAP_FAILED) {
    abort();
  }
  close(fd);
  schedule = map;
}

static long long offset_ns(void)
{
  long long count = __atomic_load_n(&schedule->count, __ATOMIC_ACQUIRE);
  long long offset = 0, now = count ? raw_ns(CLOCK_MONOTONIC) : 0;
  for (int i = 0; i < count && now >= schedule->steps[i].at_ns; ++i) {
    offset = schedule->steps[i].offset_ns;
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

/* FastDDS computes some deadlines with gettimeofday(). Every way to read the
 * wall clock has to agree: if one lags behind a forward step, deadlines made
 * with it are always in the past and the waiting threads spin. */
int gettimeofday(struct timeval *restrict tv, void *restrict tz)
{
  (void)tz;
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  tv->tv_sec = ts.tv_sec;
  tv->tv_usec = ts.tv_nsec / 1000;
  return 0;
}

time_t time(time_t *out)
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  if (out) {
    *out = ts.tv_sec;
  }
  return ts.tv_sec;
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

int sem_clockwait(
  sem_t *restrict sem, clockid_t clock, const struct timespec *restrict deadline)
{
  return clock == CLOCK_REALTIME ? sem_timedwait(sem, deadline)
                                 : real_sem_clockwait(sem, clock, deadline);
}

/* The first attempt does not look at the clock, as in glibc. */
int pthread_mutex_timedlock(
  pthread_mutex_t *restrict mutex, const struct timespec *restrict deadline)
{
  struct timespec slice;
  int rc = pthread_mutex_trylock(mutex);
  while (rc == EBUSY || rc == ETIMEDOUT) {
    if (!next_slice(deadline, &slice)) {
      return ETIMEDOUT;
    }
    rc = real_mutex_timedlock(mutex, &slice);
  }
  return rc;
}

int pthread_mutex_clocklock(
  pthread_mutex_t *restrict mutex, clockid_t clock, const struct timespec *restrict deadline)
{
  return clock == CLOCK_REALTIME ? pthread_mutex_timedlock(mutex, deadline)
                                 : real_mutex_clocklock(mutex, clock, deadline);
}
