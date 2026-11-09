# Source and licensing

Migrated from the local Skye_ROS_Bridge repository at commit
`8c2bdcf6919e9c33887cf2b496413ac9d2a79371`.
Its root LICENSE states MIT (Copyright (c) 2026 alex_cg), while the
skye_robot_driver package manifest declares Apache-2.0. Both original notices
are preserved as LICENSE.upstream-MIT and LICENSE; this migration does not
resolve or replace the upstream licensing declarations.

In factr_teleop_uni, SDK-independent mapping functions were extracted into
teleop_mapping without changing their formulas. New packaging, synchronization
conversion and launch code are Apache-2.0. The vendor Gento SDK is an external
dependency, not covered by these project licenses.
