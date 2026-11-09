# skye_robot_driver

Existing seven-axis Skye/Gento SDK driver with DM4310 and Robotiq gripper backends.
Direct SDK calls and feedback decoding remain here; SDK-independent command
maths are supplied by `teleop_mapping::JointMapping`. Session bookkeeping,
freshness/timeout handling, and final hardware limits remain in this driver.

The standalone launch reads hardware configuration only. Use `teleop_bringup`
for the FACTR pairing so its mapping calibration and topic remaps are loaded.
Robot IP is explicit and connection defaults to false. No old workspace or
machine-profile files are searched. Before connecting, set the actual IP.

The local Gento SDK payload is required to build. CMake accepts
`-DGENTO_SDK_ROOT=/path/to/gento_sdk`; see third_party/gento_sdk/README.md.
No hardware validation has been performed on this migrated project.
