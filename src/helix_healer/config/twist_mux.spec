# External mux example: HELIX supervises a controller that publishes one mux input, and twist_mux
# (started by someone else, see twist_mux.yaml) is the only publisher of /cmd_vel.
# HELIX never publishes velocity. Its stop reaches the mux as a lock on /helix/stop.
healer startup_grace_s=5 verify_s=5

# The topic the base obeys. HELIX reports any other publisher, and reports a stop that does not silence it.
command /cmd_vel twist_mux

node controller
out controller /nav/cmd_vel 20
exec controller @your_pkg/your_controller --ros-args -r cmd_vel:=/nav/cmd_vel
