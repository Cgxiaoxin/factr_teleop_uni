# factr_leader

Seven arm joints plus one gripper, using Dynamixel current control.
See the repository README and docs/leader_setup.md for installation and operation.
Follower communication and joint mapping are separate from physical servo signs.
Physical leader configurations live in `config/device_a/` and `config/device_b/`;
select them with `leader_device` (default: `device_a`). See `config/README.md`.
This replaces the former `robot_profile` argument; controller selection belongs
to the follower, independently of the leader device.
The optional legacy force-feedback schema is parsed for compatibility only;
enabling force feedback is rejected because it is not implemented.
