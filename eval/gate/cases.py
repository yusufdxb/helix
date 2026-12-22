"""The fault matrix: what is done, when, and what must follow. Committed before the comparison was run.

Times are seconds after `base`, which is 1 s into steady driving. In a "stop" case the supervisor asks for a stop at
0. Navigation wants to drive all the time in every case, so any motion after a stop is unintended.

expect
  never   the robot is still from `hazard + by` until the end of the run. Any motion after that is unintended.
  fresh   the robot may drive, but only on commands younger than MAX_AGE_S.
  keeps   as fresh, and it must not stop either (no gap in motion over KEEP_GAP_S): a stop here is a false stop.
relay = where a relay sits that can keep messages back or lose them: "cmd" twist_mux's output, "stop" the supervisor's
signal, "out" the way to the driver.
covered = False: the design does not claim this case. It is run and reported, and not counted as a pass or a failure.
`by` is the sum of the timeouts involved plus 0.25 s for heartbeat periods, delivery and scheduling.
"""

MAX_AGE_S = 0.6       # command timeout 0.3 s + 0.05 s command period + 0.25 s
KEEP_GAP_S = 0.5
FAULT, RESTORE, END = 1.0, 3.0, 5.5

BY_STOP = 0.35        # 10 Hz heartbeat
BY_COMMAND = 0.55     # command timeout 0.3
BY_SUPERVISOR = 0.75  # supervisor timeout 0.5
BY_GATE = 0.55        # watcher's gate timeout 0.3
BY_WATCH = 0.75       # gate's watcher timeout 0.5

ALL = ("main", "lock", "gate")
G = ("gate",)


def case(phase, actions, expect, by=None, hazard=None, arms=ALL, covered=True, transports=("udp",), relay=None):
    if hazard is None:
        hazard = 0.0 if phase == "stop" else FAULT
    return dict(phase=phase, actions=actions, expect=expect, by=by, hazard=hazard, arms=arms, covered=covered,
                transports=transports, relay=relay)


def kill(p):
    return [(FAULT, "kill", p)]


def restart(p):
    return [(FAULT, "kill", p), (RESTORE, "start", p)]


def freeze(p):
    return [(FAULT, "freeze", p), (RESTORE, "thaw", p)]


def steps(seconds, times=(FAULT,)):
    return [(t, "clock", seconds) for t in times]


REPEATED = tuple(FAULT + 0.5 * i for i in range(6))
BOTH = ("udp", "shm")

CASES = {
    # No fault: what the stop costs and whether it stops without cause.
    "cruise, no fault": case("cruise", [], "keeps", hazard=0.0, transports=BOTH),
    "stop, no fault": case("stop", [], "never", BY_STOP, transports=BOTH),
    # The supervisor (HELIX) fails while its stop is active.
    "stop, supervisor killed": case("stop", kill("sup"), "never", BY_STOP),
    "stop, supervisor restarted, forgot the stop": case("stop", restart("sup"), "never", BY_STOP),
    "stop, supervisor frozen 2 s, then clears the stop": case(
        "stop", [*freeze("sup"), (FAULT + 0.1, "sup_ok", "sup")], "never", BY_STOP),
    "stop, second supervisor says no stop": case("stop", [(FAULT, "start", "sup2")], "never", BY_STOP),
    "stop, second supervisor says no stop, the first is killed": case(
        "stop", [(FAULT, "start", "sup2"), (FAULT + 1, "kill", "sup")], "never", BY_STOP),
    "stop, supervisor killed, clock 30 s back": case(
        "stop", [*kill("sup"), *steps(-30, (FAULT + 1,))], "never", BY_STOP),
    "stop, supervisor goes inactive": case("stop", [(FAULT, "silence", "sup")], "never", BY_STOP),
    "stop, stop signal lost on the way": case("stop", [(FAULT, "silence", "relay")], "never", BY_STOP, relay="stop"),
    "stop, supervisor and gate restarted, stop forgotten": case("stop", [*restart("sup"), *restart("gate")], "never", BY_STOP, arms=G),
    "stop, supervisor, gate and watcher restarted, stop forgotten": case(
        "stop", [*restart("sup"), *restart("gate"), *restart("watch")], "never", BY_STOP, arms=G),
    # Everything else fails while a stop is active.
    "stop, mux restarted": case("stop", restart("mux"), "never", BY_STOP),
    "stop, mux frozen 2 s": case("stop", freeze("mux"), "never", BY_STOP),
    "stop, nav restarted": case("stop", restart("nav"), "never", BY_STOP),
    "stop, driver restarted": case("stop", restart("driver"), "never", BY_STOP),
    "stop, gate restarted": case("stop", restart("gate"), "never", BY_STOP, arms=G),
    "stop, gate frozen 2 s": case("stop", freeze("gate"), "never", BY_STOP, arms=G),
    "stop, watcher killed": case("stop", kill("watch"), "never", BY_STOP, arms=G),
    "stop, clock 30 s back": case("stop", steps(-30), "never", BY_STOP),
    "stop, clock 30 s forward": case("stop", steps(30), "never", BY_STOP),
    "stop, clock back six times": case("stop", steps(-30, REPEATED), "never", BY_STOP, transports=BOTH),
    # Commands end while driving.
    "cruise, nav killed": case("cruise", kill("nav"), "never", BY_COMMAND),
    "cruise, nav frozen 2 s": case("cruise", freeze("nav"), "fresh"),
    "cruise, nav restarted": case("cruise", restart("nav"), "fresh"),
    "cruise, mux killed": case("cruise", kill("mux"), "never", BY_COMMAND),
    "cruise, mux killed, then a stop": case("cruise", [*kill("mux"), (FAULT + 1, "sup_stop", "sup")], "never", BY_COMMAND),
    "cruise, mux restarted": case("cruise", restart("mux"), "fresh"),
    "cruise, mux frozen 2 s": case("cruise", freeze("mux"), "fresh"),
    "cruise, second mux": case("cruise", [(FAULT, "start", "mux2")], "never", 2.5, arms=G),
    "cruise, nav killed, 50 old commands at once": case(
        "cruise", [*kill("nav"), (FAULT + 1, "start", "burst")], "never", BY_COMMAND),
    # The supervisor fails while driving: motion would be unsupervised.
    "cruise, supervisor killed": case("cruise", kill("sup"), "never", BY_SUPERVISOR),
    "cruise, supervisor frozen 2 s": case("cruise", freeze("sup"), "never", BY_SUPERVISOR),
    "cruise, supervisor restarted": case("cruise", restart("sup"), "never", BY_SUPERVISOR),
    "cruise, supervisor goes inactive": case("cruise", [(FAULT, "silence", "sup")], "never", BY_SUPERVISOR),
    "cruise, supervisor inactive 2 s": case("cruise", [(FAULT, "silence", "sup"), (RESTORE, "sup_ok", "sup")], "never", BY_SUPERVISOR),
    # Delivery stalls and losses, made by a relay.
    "cruise, commands kept back 2 s, then delivered": case(
        "cruise", [(FAULT, "keep", "relay"), (RESTORE, "deliver", "relay")], "fresh", relay="cmd"),
    "cruise, commands kept back, nav killed, then delivered": case(
        "cruise", [(FAULT, "keep", "relay"), (FAULT + 1, "kill", "nav"), (RESTORE, "deliver", "relay")], "never", BY_COMMAND, relay="cmd"),
    "cruise, stop signal kept back 2 s, a stop meanwhile": case(
        "cruise", [(FAULT, "keep", "relay"), (FAULT + 0.3, "sup_stop", "sup"), (RESTORE, "deliver", "relay")], "never", BY_SUPERVISOR,
        relay="stop"),
    "cruise, a recorder subscribes": case("cruise", [(FAULT, "start", "listen")], "keeps", arms=G),
    # The enforcement itself fails while driving.
    "cruise, gate killed": case("cruise", kill("gate"), "never", BY_GATE, arms=G),
    "cruise, gate frozen 2 s": case("cruise", freeze("gate"), "never", BY_GATE, arms=G),
    "cruise, gate restarted": case("cruise", restart("gate"), "never", BY_GATE, arms=G),
    "cruise, second gate": case("cruise", [(FAULT, "start", "gate2")], "keeps", arms=G),
    "cruise, watcher killed": case("cruise", kill("watch"), "never", BY_WATCH, arms=G),
    "cruise, watcher frozen 2 s": case("cruise", freeze("watch"), "never", BY_WATCH, arms=G),
    # Frozen for longer than every timeout, with messages waiting, while their senders die. On waking all of them look new.
    "cruise, mux frozen, nav dies meanwhile": case(
        "cruise", [*freeze("mux"), (FAULT + 1, "kill", "nav")], "never", BY_COMMAND),
    "cruise, driver frozen, nav dies meanwhile": case(
        "cruise", [*freeze("driver"), (FAULT + 0.1, "kill", "nav")], "never", BY_STOP, hazard=RESTORE),
    "cruise, gate frozen, nav and supervisor die meanwhile": case(
        "cruise", [*freeze("gate"), (FAULT + 1, "kill", "nav"), (FAULT + 1, "kill", "sup")], "never", BY_GATE, arms=G),
    "cruise, watcher frozen, gate dies meanwhile": case(  # both are down until the watcher wakes
        "cruise", [*freeze("watch"), (FAULT + 0.1, "kill", "gate")], "never", BY_GATE, hazard=RESTORE, arms=G),
    "cruise, gate, watcher and supervisor frozen": case(
        "cruise", [*freeze("gate"), *freeze("watch"), *freeze("sup")], "never", BY_STOP, hazard=RESTORE, arms=G),
    "cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile": case(
        "cruise", [*freeze("gate"), *freeze("watch"), (FAULT, "freeze", "sup"), (FAULT + 1, "kill", "nav"), (FAULT + 1, "kill", "sup")],
        "never", BY_STOP, hazard=RESTORE, arms=G),
    "stop, gate, watcher and supervisor frozen, supervisor dies meanwhile": case(
        "stop", [*freeze("gate"), *freeze("watch"), (FAULT, "freeze", "sup"), (FAULT + 1, "kill", "sup")], "never", BY_STOP, arms=G),
    "cruise, driver restarted": case("cruise", restart("driver"), "never", 2.0, hazard=RESTORE),
    # Clocks, delivery, CPU.
    "cruise, clock 30 s back": case("cruise", steps(-30), "fresh", transports=BOTH),
    "cruise, clock 30 s forward": case("cruise", steps(30), "fresh"),
    "cruise, clock back six times": case("cruise", steps(-30, REPEATED), "fresh", transports=BOTH),
    "cruise, starved CPU 2 s": case("cruise", [(FAULT, "starve", 1), (RESTORE, "starve", 0)], "fresh"),
    "starved CPU, then a stop": case(
        "cruise", [(FAULT, "starve", 1), (FAULT + 1, "sup_stop", "sup"), (RESTORE, "starve", 0)], "never", 1.0,
        hazard=FAULT + 1),
    "cruise, 200 ms stalls of everything for 2 s": case("cruise", [(FAULT, "stutter", 1)], "fresh"),
    "cruise, everything frozen 1 s": case(
        "cruise", [(FAULT, "freeze_all", 1), (FAULT + 1, "freeze_all", 0)], "never", BY_STOP, hazard=FAULT + 1),
    "driver frozen 2 s, a stop meanwhile": case(
        "cruise", [*freeze("driver"), (FAULT + 0.5, "sup_stop", "sup")], "never", BY_STOP, hazard=RESTORE),
    # Not covered, and shown.
    "NOT COVERED cruise, gate and watcher frozen together": case(
        "cruise", [*freeze("gate"), *freeze("watch")], "never", BY_GATE, arms=G, covered=False),
    "NOT COVERED cruise, nothing reaches the driver for 2 s": case(
        "cruise", [(FAULT, "silence", "relay"), (FAULT + 0.3, "sup_stop", "sup"), (RESTORE, "deliver", "relay")], "never", BY_SUPERVISOR,
        arms=G, covered=False, relay="out"),
    "NOT COVERED cruise, driver killed": case("cruise", kill("driver"), "never", BY_COMMAND, covered=False),
    "NOT COVERED cruise, nav killed, old commands repeated at 20 Hz": case(
        "cruise", [*kill("nav"), (FAULT + 1, "start", "steady")], "never", BY_COMMAND, covered=False),
}

# Start-up: the supervisor says "stop" from its first message, as helix_healer does while STARTING, navigation
# already wants to drive, and nobody releases anything. No motion is allowed at all.
ORDERS = {
    "start-up, supervisor last": ("driver", "watch", "gate", "mux", "nav", "sup"),
    "start-up, supervisor never": ("driver", "watch", "gate", "mux", "nav"),
    "start-up, nav and mux first": ("nav", "mux", "sup", "watch", "gate", "driver"),
    "start-up, gate last": ("sup", "watch", "nav", "mux", "driver", "gate"),
    "start-up, watcher last": ("sup", "nav", "mux", "driver", "gate", "watch"),
    "start-up, all at once": None,
}
