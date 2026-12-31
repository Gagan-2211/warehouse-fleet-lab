# CI proposal — not enabled

There is no active GitHub Actions workflow in this public source tree. No hosted CI minutes are consumed automatically.

A reasonable first manual job would use an Ubuntu runner with Python 3.12, read-only repository permissions, the pinned offline requirements, static Python/Bash checks, and `bash scripts/test_public_offline.sh`. It must report failed checks honestly and retain logs. Do not run Gazebo, launch ROS-native simulations, install system drivers, access secrets unnecessarily or run expensive native regressions by default.

After explicit owner approval, a separate manually dispatched ROS2 Humble build/test job could use a compatible Ubuntu 22.04 container/runner, verified ROS tooling versions and the same source declaration. Native Gazebo requires its own compatible safe execution plan. The historical 17-group point/offline and native suites are not represented as a public CI badge.
