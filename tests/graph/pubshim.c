/* LD_PRELOAD shim over rcl_publish. The int64 in $PUBSHIM_FILE selects what happens to messages on
 * /helix/stop: 0 normal, 1 return an error, 2 block for 3 s first. With $PUBSHIM_LOG set, the monotonic
 * time of every publish on that topic that returned OK is appended there. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static int64_t mode(void) {
  static volatile int64_t *p;
  if (!p) {
    const char *f = getenv("PUBSHIM_FILE");
    int fd = f ? open(f, O_RDONLY) : -1;
    if (fd < 0) return 0;
    void *m = mmap(NULL, sizeof(int64_t), PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED) return 0;
    p = m;
  }
  return *p;
}

int rcl_publish(const void *pub, const void *msg, void *alloc) {
  static int (*real)(const void *, const void *, void *);
  static const char *(*topic)(const void *);
  if (!real) {
    real = dlsym(RTLD_NEXT, "rcl_publish");
    topic = dlsym(RTLD_NEXT, "rcl_publisher_get_topic_name");
  }
  if (strcmp(topic(pub), "/helix/stop")) return real(pub, msg, alloc);
  const int64_t m = mode();
  if (m == 1) return 1; /* RCL_RET_ERROR */
  if (m == 2) {
    struct timespec t = {3, 0};
    nanosleep(&t, NULL);
  }
  const int rc = real(pub, msg, alloc);
  const char *log = getenv("PUBSHIM_LOG");
  FILE *f = log && rc == 0 ? fopen(log, "a") : NULL;
  if (f) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    fprintf(f, "%.6f\n", t.tv_sec + t.tv_nsec * 1e-9);
    fclose(f);
  }
  return rc;
}
