/* LD_PRELOAD shim: lets one test process step its own wall clock.
 *
 * Stepping the real clock needs root and would affect the whole machine. Only
 * CLOCK_REALTIME moves; CLOCK_MONOTONIC keeps running, as in a real step.
 */
#define _GNU_SOURCE
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

static volatile long offset_sec;

void clock_step_set(long seconds) { offset_sec = seconds; }

int clock_gettime(clockid_t id, struct timespec *ts)
{
  int rc = syscall(SYS_clock_gettime, id, ts);
  if (rc == 0 && id == CLOCK_REALTIME) {
    ts->tv_sec += offset_sec;
  }
  return rc;
}
