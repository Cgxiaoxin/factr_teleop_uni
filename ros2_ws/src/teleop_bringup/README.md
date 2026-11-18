# teleop_bringup

`factr_wbc.launch.py` composes the FACTR leader with `wbc_robot_bridge`.
Pairing YAML under `config/factr_wbc/` owns command mapping and synchronization
calibration (`leader_device=device_a|device_b`). Missing pairing fails before
any nodes start.

By default `sync_remote_clock:=true` SSHes to `remote_clock_host` (Thor) and
aligns wall clocks before nodes start; watch for `[clock-sync]` lines. Set
`TELEOP_REMOTE_SUDO_PASSWORD` if remote `sudo` needs a password. Disable with
`sync_remote_clock:=false`.

`connect_on_startup=false` only skips WBC `switch_control_mode`; leader serial
ports still open. Use `--show-args` or the launch tests for hardware-free checks.

The legacy SDK path (`factr_skye` / `skye_robot_driver`) was removed from this
branch; see `Skye_ROS_Bridge` or git history if needed.
