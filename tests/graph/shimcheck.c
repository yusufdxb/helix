/* Prints how long each absolute-time wait of 0.2 s takes on the monotonic clock. With an argument, steps the
 * wall clock by that many seconds 0.1 s into each wait. */
#define _GNU_SOURCE
#include <fcntl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

static pthread_mutex_t held = PTHREAD_MUTEX_INITIALIZER, own = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
static sem_t sem;
static double step;

static double mono(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + t.tv_nsec * 1e-9;
}

static void set(double s) {
  const int64_t v = (int64_t)(s * 1e9);
  const int fd = open(getenv("CLOCKSHIM_FILE"), O_WRONLY);
  if (pwrite(fd, &v, sizeof v, 0) != sizeof v) abort();
  close(fd);
}

static void *stepper(void *x) {
  (void)x;
  usleep(100000);
  set(step);
  return NULL;
}

static void *waiter(void *kind) {
  struct timespec t;
  clock_gettime(CLOCK_REALTIME, &t);
  t.tv_nsec += 200000000;
  if (t.tv_nsec >= 1000000000) t.tv_sec++, t.tv_nsec -= 1000000000;
  pthread_mutex_lock(&own);
  switch (*(int *)kind) {
    case 0: pthread_mutex_timedlock(&held, &t); break;
    case 1: pthread_mutex_clocklock(&held, CLOCK_REALTIME, &t); break;
    case 2: pthread_cond_timedwait(&cond, &own, &t); break;
    case 3: pthread_cond_clockwait(&cond, &own, CLOCK_REALTIME, &t); break;
    case 4: sem_timedwait(&sem, &t); break;
    case 5: sem_clockwait(&sem, CLOCK_REALTIME, &t); break;
  }
  pthread_mutex_unlock(&own);
  return NULL;
}

int main(int argc, char **argv) {
  if (argc > 1) step = atof(argv[1]);
  sem_init(&sem, 0, 0);
  pthread_mutex_lock(&held);
  for (int k = 0; k < 6; ++k) {
    pthread_t w, s;
    const double t0 = mono();
    pthread_create(&w, NULL, waiter, &k);
    if (argc > 1) pthread_create(&s, NULL, stepper, NULL);
    pthread_join(w, NULL);
    printf("%.3f\n", mono() - t0);
    if (argc > 1) pthread_join(s, NULL), set(0);
  }
  return 0;
}
