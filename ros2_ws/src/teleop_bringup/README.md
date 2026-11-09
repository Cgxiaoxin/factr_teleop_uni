# teleop_bringup

`factr_skye.launch.py` composes the current FACTR leader and Skye driver.
`config/factr_skye/{thor,orin}.yaml` owns command mapping and synchronization
calibration, not motor calibration or vendor communication settings.
`hardware_profile` selects matching leader and follower hardware defaults.
Use explicit `left_config`, `right_config`, and `pairing_config` overrides for
calibrated deployments. Both profiles contain inherited trajectory limits; verify them on the actual hardware.

Launching opens the requested leader serial ports. `connect_on_startup=false`
only disables follower connection; it is not a whole-system simulation switch.
Use `--show-args` or the tests for hardware-free inspection.

`side` selects leader nodes only. The existing Skye SDK driver manages both
follower arms, even when a single leader is selected.

Spirit and Rokae packages and pairings have not been implemented.
