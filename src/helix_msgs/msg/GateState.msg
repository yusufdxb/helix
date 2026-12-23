# What the command gate is doing. Sent at 20 Hz; it is also the gate's heartbeat for its watcher.
uint64 epoch      # random, new for every gate process
uint64 seq
int64 boot_ns     # CLOCK_BOOTTIME when sent: only comparable on the same computer
bool latched      # nothing passes until ReleaseStop succeeds
bool passing      # a command was passed on within the command timeout
string causes     # why it latched, comma separated
string blocking   # what refuses a release now; empty = a release would be accepted
string token      # quote this in ReleaseStop; it changes with every new cause and every restart
