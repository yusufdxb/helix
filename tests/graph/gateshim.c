/* LD_PRELOAD shim that holds up one gate at the worst moment. The mode is the int64 in $GATESHIM_FILE:
 *   1  the ROS graph does not know the name of any reader (lasts until the mode changes)
 *   2  the gate stalls for 0.4 s after it has read a command that asks for motion, before it goes on
 *   3  the gate stalls for 0.4 s inside the sending of a command that asks for motion
 * 2 and 3 happen once and reset the mode. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include "rmw/get_topic_endpoint_info.h"
#include "rmw/rmw.h"

static volatile int64_t *mode(void) {
  static volatile int64_t *p;
  if (!p) {
    int fd = open(getenv("GATESHIM_FILE"), O_RDWR);
    p = mmap(NULL, sizeof *p, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (p == MAP_FAILED) abort();
  }
  return p;
}
static void stall(void) {
  struct timespec t = {0, 400000000};
  *mode() = 0;
  nanosleep(&t, NULL);
}

rmw_ret_t rmw_take_with_info(const rmw_subscription_t *s, void *msg, bool *taken, rmw_message_info_t *info, rmw_subscription_allocation_t *a) {
  static rmw_ret_t (*real)(const rmw_subscription_t *, void *, bool *, rmw_message_info_t *, rmw_subscription_allocation_t *);
  static int moving;
  if (!real) real = dlsym(RTLD_NEXT, "rmw_take_with_info");
  const rmw_ret_t rc = real(s, msg, taken, info, a);
  if (rc == RMW_RET_OK && strcmp(s->topic_name, "/cmd_vel_in") == 0) {
    if (*taken) moving = *(double *)msg != 0; /* geometry_msgs/Twist starts with linear.x */
    else if (moving) { /* the queue is empty: the gate has dealt with the command and is about to send it */
      moving = 0;
      if (*mode() == 2) stall();
    }
  }
  return rc;
}

rmw_ret_t rmw_publish(const rmw_publisher_t *p, const void *msg, rmw_publisher_allocation_t *a) {
  static rmw_ret_t (*real)(const rmw_publisher_t *, const void *, rmw_publisher_allocation_t *);
  if (!real) real = dlsym(RTLD_NEXT, "rmw_publish");
  if (*mode() == 3 && strcmp(p->topic_name, "/cmd_vel") == 0 && *(const double *)msg != 0) stall();
  return real(p, msg, a);
}

rmw_ret_t rmw_get_subscriptions_info_by_topic(const rmw_node_t *n, rcutils_allocator_t *al, const char *t, bool m, rmw_topic_endpoint_info_array_t *out) {
  static rmw_ret_t (*real)(const rmw_node_t *, rcutils_allocator_t *, const char *, bool, rmw_topic_endpoint_info_array_t *);
  if (!real) real = dlsym(RTLD_NEXT, "rmw_get_subscriptions_info_by_topic");
  const rmw_ret_t rc = real(n, al, t, m, out);
  for (size_t i = 0; rc == RMW_RET_OK && *mode() == 1 && i < out->size; ++i) {
    al->deallocate((char *)out->info_array[i].node_name, al->state);
    char *u = al->allocate(32, al->state);
    strcpy(u, "_NODE_NAME_UNKNOWN_");
    out->info_array[i].node_name = u;
  }
  return rc;
}
