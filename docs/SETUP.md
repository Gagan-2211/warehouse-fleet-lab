# Setup and reproducibility

## Supported target

The native evidence was collected on Ubuntu 22.04.5, ROS 2 Humble and Gazebo Classic 11.10.2, with OpenCV 4.5-series, Eigen3, Nav2 and C++17. The source targets Gazebo Classic APIs, not a different simulator release or OS. Do not install a different distro or driver on an existing robotics workstation without planning compatibility.

ROS packages used include `rclcpp`, `rclpy`, `rclcpp_action`, `rclcpp_components`, `nav2_msgs`, `nav_msgs`, `sensor_msgs`, `geometry_msgs`, `tf2_ros`, `tf2_msgs`, `gazebo_ros`, `gazebo_msgs`, `cv_bridge`, `image_transport`, `robot_state_publisher`, and the Nav2 AMCL/map-server/lifecycle-manager/controller/velocity-smoother/regulated-pure-pursuit components. Build dependencies include libgazebo-dev, libeigen3-dev, libopencv-dev, colcon, CMake and a C++17 compiler. Fonts Liberation Sans, Python Pillow, NumPy, SciPy, PyYAML and OpenCV are used by world/reference utilities. Matplotlib and ffmpeg are optional for figures or user-authorized recordings.

For distribution-matched instructions: [ROS 2 Humble](https://docs.ros.org/en/humble/), [Nav2](https://docs.nav2.org/) and [Gazebo Classic](https://classic.gazebosim.org/). Prerequisites are installed separately; no external ROS/model binaries or font files are bundled here.

## Safe first steps

1. Read the lightweight smoke results first. Run the public offline entrypoint using the pinned Python dependencies; it does not require the ROS installation.
2. On the compatible native system, build from the repository root using `bash scripts/build.sh`. This compiles the five ROS packages and generates the local route cache. The existing map/world assets were emitted by the included procedural generators. Do not use an arbitrary serialized route cache from another machine.
3. Before any simulation, verify there is no conflicting Gazebo/ROS run, enough memory/disk, and adequate thermal headroom. The native environment uses private loopback ROS domain 92 and Gazebo port 11492; launch from an isolated session without another project using that domain.
4. Start just one explicitly chosen small scenario. The predeclared suite is viewable with `native_run.sh ... --list` and is not launched automatically. The documented historical test execution used one native simulation at a time, actual CPU85°C/GPU80°C hard stops and source freshness gates. The public source archive does not include that host-specific monitoring infrastructure; do not assume a generic batch runner is a substitute for safe thermal monitoring.
5. The scored outputs are under `results/<name>`; use `scripts/test_stops.py after NAME` after a native run to check cleanup. The dashboard can be opened locally during simulation or on a finished run. Never overwrite an earlier run to improve its result.

## Public packaging limits

The public checkout intentionally omits the private engineering journal, original raw archive bundles, older duplicated project snapshots and absolute-path-dependent historical reports. The old 17-group aggregate harness relied on private historical data. The separate public smoke suite verifies a meaningful subset, and the original historical accepted result summary is preserved in `docs/VALIDATION.md` and the matched benchmark report. The generated cache `maps/routes.pkl` is omitted and should be rebuilt locally; tracked source and geometry are preserved.

No native ROS/Gazebo build or run was performed on the sanitized public packaging. Reproducing native results requires a compatible, authorized machine and the same inputs/acceptance rules. Browser proof and historical native numbers are evidence of the original runs, not promises of identical wall time on a new computer.
