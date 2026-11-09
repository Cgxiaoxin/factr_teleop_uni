# Third-party notices

## FACTR_Teleop

- Project: `FACTR_Teleop`
- Repository: <https://github.com/JasonJZLiu/FACTR_Teleop.git>
- Reference commit: `7a07ab3629af03a91c0198df7c44a0082dca77ab`
- License: Apache-2.0
- Copyright: Copyright (c) 2025 Jason Jingzhou Liu and Yulong Li

The package layout and metadata were informed by FACTR_Teleop. The stage-3
`factr_leader/control_core.py` control laws and quarter-turn calibration
were adapted from upstream
`src/factr_teleop/factr_teleop/factr_teleop.py` and rewritten as ROS-free,
validated, single-cycle functions. Other runtime-module provenance is tracked
with each implementation task.

The reference commit does not contain a `NOTICE` file.

The upstream `factr_teleop/dynamixel/driver.py`, which is planned as a source
baseline for a later task, states that it is based on the GELLO driver at:
<https://github.com/wuphilipp/gello_software/blob/main/gello/dynamixel/driver.py>.
No GELLO source is included by task 1.1.

Host-installed Python and ROS dependencies are external dependencies, not
copied source, and are therefore not represented as incorporated third-party
code in this notice.

## factr_teleop_uni migration

Source: Skye_ROS_Bridge commit 8c2bdcf6919e9c33887cf2b496413ac9d2a79371,
package skye_factr_teleop. The package/Python namespace and ROS endpoints were
renamed. Optional unused follower-model parameters were removed from leader
profiles. Synchronization conversion now uses teleop_mapping. Historical trial
automation and records not needed by the retained runtime were omitted.
Existing copyright headers and the upstream Apache-2.0 license are retained.
