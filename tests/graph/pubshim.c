/* LD_PRELOAD shim over rcl_publish. The int64 in $PUBSHIM_FILE selects what happens to messages on
 * /helix/stop: 0 normal, 1 return an error, 2 block for 3 s first. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdint.h>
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
  const int64_t m = mode();
  if (m && !strcmp(topic(pub), "/helix/stop")) {
    if (m == 1) return 1; /* RCL_RET_ERROR */
    struct timespec t = {3, 0};
    nanosleep(&t, NULL);
  }
  return real(pub, msg, alloc);
}
