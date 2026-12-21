From Policy Health Monitor (github.com/yusufdxb/policy-health-monitor) at commit
45bef5ebc9e994cf8f49c4e4e467474cf95f9f1c:

- `PolicyHealthStatus.msg`: unmodified copy of `src/phm_msgs/msg/PolicyHealthStatus.msg`.
- `phm_health_sim.jsonl`: simulated. Six `/phm/health` messages published by the
  real `phm_arbiter` node while a script fed it `DetectorVerdict` messages with
  scores 0.1, 0.3, 0.6, 0.95, then silence (stale), then 0.05. Each line is
  `rosidl_runtime_py.message_to_ordereddict` of one message. No robot or policy ran.
