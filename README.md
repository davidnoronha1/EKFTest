# EKFTest: GNSS + IMU Sensor-Fusion Accuracy Simulator

A Dockerised Gazebo Harmonic + ROS 2 Jazzy simulation that answers one
question before you buy hardware: *if I put this IMU and this RTK GNSS
receiver on a car and fuse them with an EKF, how accurate is the position
estimate?*

A simulated car drives a random, smooth route. Its IMU and GNSS sensors
produce noisy readings at the noise levels you set. `robot_localization`
fuses those readings with an Extended Kalman Filter (EKF). The fused pose
is then scored against Gazebo's noise-free ground truth. Each run produces
a CSV, a summary (mean / RMSE / max 2D error), a plot and a rosbag.

<!-- TODO: add a screenshot of the Gazebo window and a sample
     results/run_<timestamp>_plot.png here -->

## Why it's interesting

- **Hardware trade-off study in simulation.** All sensor noise lives in
  `.env` (IMU gyro/accel sigma, rover and base GNSS horizontal/vertical/velocity
  sigma, update rates). Comparing automotive vs consumer MEMS, or RTK-fixed
  vs RTK-float vs standalone GPS, means editing one file. The image does
  not need a rebuild. `config/noise_profiles.yaml` lists reference values
  for each sensor grade.
- **Dual-EKF GPS fusion without wheel odometry.** This uses the standard
  `robot_localization` pattern. An IMU-only `ekf_local` exists only to
  bootstrap `navsat_transform_node`, because it will not publish until it
  sees filtered odometry. `navsat_transform` turns GPS fixes into local ENU
  odometry. A second `ekf_filter_node` fuses IMU and GPS odometry into the
  final `/odometry/filtered`. The reasoning is documented in
  `ws/src/car_sim_bringup/config/ekf.yaml`.
- **Upstream bugs found and worked around:**
  - **`robot_localization` sim-time deadlock.** With `use_sim_time`,
    `ekf_node` and `navsat_transform_node` wait for the clock inside their
    constructors, before their executor spins. Nothing then delivers
    `/clock`, so they wait forever. The Dockerfile builds
    `robot_localization` (`jazzy-devel`) from source and applies the fix
    from upstream PR
    [cra-ros-pkg/robot_localization#955](https://github.com/cra-ros-pkg/robot_localization/pull/955)
    (`docker/robot_localization_955.patch`).
  - **Gazebo NavSat noise in degrees.** Gazebo applies horizontal NavSat
    noise in *degrees* instead of metres
    ([gazebosim/gz-sensors#325](https://github.com/gazebosim/gz-sensors/issues/325)).
    `docker/entrypoint.sh` converts the metre values in `.env` to their
    degree equivalent before rendering the SDF.
  - **Bad UTM zone with a manual datum.** A manual `datum` leaves
    `navsat_transform`'s UTM zone uninitialised, which causes polar-projection
    errors. The config uses the first-fix datum instead.
- **Reproducible random routes.** The trajectory node sends `/cmd_vel` at
  a constant 1.5 m/s. Curvature is a sum of four random-period sinusoids,
  with amplitudes normalised so the yaw rate stays within 0.3 rad/s. The
  route is smooth and never repeats exactly. Set `TRAJECTORY_SEED` to get
  the same route every run. The run ends after `TRAJECTORY_DISTANCE_M`
  metres, and the ground plane is sized to fit the route.
- **Self-terminating runs.** When the analysis node finishes writing
  results, the launch file shuts down the whole graph. `docker compose up`
  therefore works for unattended batch runs, and `HEADLESS=1` runs Gazebo
  without a GUI.

## How RTK is modelled

Gazebo has no carrier-phase RTK model. RTK is therefore modelled only as
a noise level. The rover GNSS uses RTK-fixed noise (about 1.5 cm
horizontal). The static base station publishes standalone-GPS noise
(about 1.5 m) for comparison, and it does **not** send differential
corrections to the rover.

## Tech stack

ROS 2 Jazzy, Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`, DiffDrive,
NavSat/IMU sensors, OdometryPublisher for ground truth),
`robot_localization` (EKF + `navsat_transform`), Python (rclpy, rosbag2_py,
matplotlib), Docker / docker compose, `envsubst`-templated SDF.

## Run it

Requirements: Docker with compose, and an X11 display for the GUI (or set
`HEADLESS=1` in `.env`). The compose file passes through `/dev/dri` for
GPU rendering. Set `LIBGL_ALWAYS_SOFTWARE=1` if no GPU is reachable from
the container.

```bash
xhost +local:docker   # allow the container to open windows on your X display
docker compose up --build
```

Gazebo opens and shows the car driving past the orange base-station mast.
When the car has covered `TRAJECTORY_DISTANCE_M` (default 1300 m), the run
writes these files to `results/`, and then the container exits:

- `run_<timestamp>.csv`: per-sample ground truth, estimate and error
- `run_<timestamp>_summary.txt`: sample count, path length, mean/RMSE/max 2D error
- `run_<timestamp>_plot.png`: trajectory overlay and error over time
- `bag_<timestamp>/`: rosbag of `/clock`, `/tf`, `/imu`, `/navsat/*`,
  `/odometry/*` and ground truth

`RUN_DURATION_S` is a safety cap in case the car stalls.

### Trying different sensor grades

Edit `.env` (using `config/noise_profiles.yaml` as a reference) and run
`docker compose up` again. Use `--build` only if you changed code or
launch files. The SDF sensor definitions are re-rendered from `.env` with
`envsubst` every time the container starts.

### Re-plotting a run from its rosbag

```bash
docker compose run --rm sim bash -c \
  "source /opt/ros/jazzy/setup.bash && source /workspace/ws/install/setup.bash && \
   ros2 run car_sim_analysis plot_bag --bag /workspace/results/bag_<timestamp>"
```

This writes `<timestamp>_bagplot.png` and a matching CSV and summary next
to the bag.

## Project structure

```
.env                         sensor noise, route and run parameters (no secrets)
config/noise_profiles.yaml   reference noise values per sensor grade
docker/
  Dockerfile                 ROS 2 Jazzy desktop + ros_gz + patched robot_localization
  entrypoint.sh              renders SDF templates from .env, NavSat deg/m fix
  robot_localization_955.patch
ws/src/
  car_sim_description/       world, car and base-station SDF templates
  car_sim_bringup/           launch file, ros_gz_bridge map, EKF config
  car_sim_trajectory/        random smooth-path /cmd_vel publisher
  car_sim_analysis/          accuracy_logger (live) and plot_bag (offline)
results/                     outputs (bind-mounted, git-ignored)
```

## Troubleshooting

If `/imu` or `/navsat/...` does not appear on the ROS side, check the real
Gazebo topic names and adjust `ws/src/car_sim_bringup/config/bridge.yaml`:

```bash
docker compose exec sim bash -c "source /opt/ros/jazzy/setup.bash && gz topic -l"
```

## Credits

- `docker/robot_localization_955.patch` is from [cra-ros-pkg/robot_localization#955](https://github.com/cra-ros-pkg/robot_localization/pull/955) ("Fix sim clock deadlock") by [kaidokert](https://github.com/kaidokert). `robot_localization` is BSD-3-Clause licensed.
- Built on [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [Gazebo Harmonic](https://gazebosim.org), [robot_localization](https://github.com/cra-ros-pkg/robot_localization) and [ros_gz](https://github.com/gazebosim/ros_gz).

## License

MIT, see [LICENSE](LICENSE). The bundled upstream patch keeps its BSD-3-Clause license.
