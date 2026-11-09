# teleop_bringup

`factr_skye.launch.py` composes the current FACTR leader and Skye driver.
`config/factr_skye/{device_a_skye_thor,device_b_skye_orin}.yaml` owns command mapping and synchronization
calibration, not motor calibration or vendor communication settings.
`leader_device=device_a|device_b` selects the physical leader configuration;
`follower_profile=thor|orin` independently selects the Skye controller configuration.
The defaults are Device A and Thor. Without `pairing_config`, the launch loads
`config/factr_skye/{leader_device}_skye_{follower_profile}.yaml`.
Other combinations, including Device A with Orin, require an explicit calibrated
`pairing_config`; a missing file fails before any nodes are started.
Packaged Device A/B configurations include their physical USB serial paths.
Use `left_config`, `right_config`, and `pairing_config` for custom overrides.
Both devices retain their existing trajectory limits; verify them on the actual hardware.

The former combined `hardware_profile` argument has been replaced by these two
arguments; there is no legacy alias.

Launching opens the requested leader serial ports. `connect_on_startup=false`
only disables follower connection; it is not a whole-system simulation switch.
Use `--show-args` or the tests for hardware-free inspection.

`side` selects leader nodes only. The existing Skye SDK driver manages both
follower arms, even when a single leader is selected.

Spirit and Rokae packages and pairings have not been implemented.
