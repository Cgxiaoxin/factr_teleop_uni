# teleop_mapping

This is a library package, not an additional forwarding node.

- C++ `teleop_mapping::JointMapping`: existing seven-axis absolute/relative
  command mappings, continuous-angle handling, soft limits, clutch and bounded
  offset adjustment. The Skye driver calls this library once per command.
- Python `teleop_mapping.JointMapping`: calibrated absolute mapping and its
  inverse. The leader uses the inverse to obtain a synchronization target.

The caller owns ROS transport, feedback freshness, session references, and
hardware limits. The C++ functions expect a validated seven-axis permutation
and signs. Driver parameter validation enforces these preconditions.

Configuration belongs to a leader/follower pairing in `teleop_bringup`.
The migrated pairing uses identity synchronization, preserving the old workflow;
relative command signs (notably Orin wrist signs) are not treated as an absolute
calibration. New hardware requires its own calibration and validation.

This package uses ament_cmake + ament_cmake_python because the retained command
algorithms are C++ while the leader is Python. There is no duplicate SDK or
second command mapping in the leader.
