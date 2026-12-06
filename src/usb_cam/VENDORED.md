# usb_cam 0.8.1 + timestamp fix (vendored)

Upstream: https://github.com/ros-drivers/usb_cam, tag `0.8.1` (the version apt installs for humble),
plus one upstream commit, `ee0a2f7` "Keep units as microseconds, not nanoseconds" (on main, in no
release yet).

Why: in 0.8.1, `get_epoch_time_shift_us()` (`include/usb_cam/utils.hpp`) adds `tv_usec / 1000.0`
where it means `tv_usec`. Every image stamp then comes out early by the sub-second part of the wall
clock at the moment usb_cam started: a random 0-1 s, fixed for that launch. At the lab (2026-12-05)
the stamp-to-receive time of `/camera/camera_info` was 149, 232, 593, 601 and 702 ms over five
launches; with this fix 9-11 ms on three. `p6_check stream`'s latency and every `/ball/state` stamp
depend on it.

`colcon build` builds this package and the workspace's install overlays the apt one
(`ros2 pkg prefix usb_cam` must show this workspace). Drop this folder once a usb_cam release with
the fix is in apt.
