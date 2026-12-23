# Heartbeat of the gate's watcher, 20 Hz. The gate does not pass commands without it.
uint64 epoch
uint64 seq
uint64 gate       # epoch of the gate that is watched, 0 = none heard yet; a gate ignores beats that name another
int64 boot_ns     # CLOCK_BOOTTIME when sent
bool fired        # the watcher believes the gate is gone and sends stops itself
