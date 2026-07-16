# Car Sensor Accuracy Simulation

Gazebo (Harmonic) + ROS 2 (Jazzy) simulation of a car fitted with an IMU and
an RTK-grade GNSS receiver, plus a static RTK base station, to evaluate
whether that sensor package is accurate enough before committing to real
hardware.

- The car drives a smooth, randomly generated non-linear path (constant
  forward speed, curvature = a sum of a few random-period sinusoids) for a
  configurable total distance (`TRAJECTORY_DISTANCE_M` in `.env`, default
  1300m), then stops. Set `TRAJECTORY_SEED` to a fixed integer to reproduce
  the same path across runs.
- Its IMU and GNSS report noisy measurements (independent Gaussian noise per
  axis, configured in `.env`).
- `robot_localization`'s `navsat_transform_node` + a dual-EKF chain (see
  `ws/src/car_sim_bringup/config/ekf.yaml`) fuses IMU + rover GNSS into a
  pose estimate (`/odometry/filtered`). The stock ROS 2 Jazzy apt package
  has a startup deadlock with `use_sim_time` (`ekf_node` and
  `navsat_transform_node` block forever on "Waiting for clock to start...",
  since they wait on the clock inside their own constructor, before their
  executor is spinning to deliver the very `/clock` message that wait is
  blocking on). This is fixed upstream but unreleased --
  [cra-ros-pkg/robot_localization#955](https://github.com/cra-ros-pkg/robot_localization/pull/955)
  -- so the Dockerfile builds `robot_localization` from source
  (`jazzy-devel` branch) with that patch applied
  (`docker/robot_localization_955.patch`) instead of installing the apt
  package.
- An analysis node compares that estimate against Gazebo's noise-free
  ground-truth pose and reports mean/RMSE/max 2D position error, saving a
  CSV + plot to `results/`.
- The whole run is also captured to a rosbag (`results/bag_<timestamp>/`)
  covering the estimate, ground truth, and raw sensor topics, so it can be
  replayed or re-plotted later independent of the live CSV.

RTK is modeled as a noise profile, not literal differential correction:
Gazebo has no carrier-phase RTK model, so the rover GNSS simply uses
RTK-fixed-level noise (~1-2cm) while the base station uses standalone-GPS
noise (~1.5-3m) for reference/comparison.

## Run it

```bash
xhost +local:docker   # allow the container to open windows on your X display
docker compose up --build
```

This opens the Gazebo GUI showing the car driving a random smooth path past
the orange base station mast. Once it has covered `TRAJECTORY_DISTANCE_M`
metres (default 1300m; `RUN_DURATION_S` is just a safety cap in case
something stalls the car short of that), the analysis node writes
`results/run_<timestamp>.csv`, `..._summary.txt` and `..._plot.png`, the
rosbag at `results/bag_<timestamp>/` is finalized, and the container exits.

## Trying different sensor grades

Edit `.env` (see `config/noise_profiles.yaml` for reference numbers) and
rerun:

```bash
docker compose up --build
```

No rebuild of the ROS/Gazebo image is required for noise changes alone —
the SDF sensor definitions are templated with `envsubst` from `.env` at
container start (`docker/entrypoint.sh`). `--build` is only needed if you
change code/launch files; for pure `.env` edits `docker compose up` is
enough.

For batch runs (e.g. sweeping several noise profiles overnight) or
environments without an X11 display, set `HEADLESS=1` in `.env` to run
Gazebo server-only, no GUI window.

## Changing the route

Edit `TRAJECTORY_DISTANCE_M` in `.env` to drive a longer or shorter path
(this also resizes the ground plane to fit it, via `docker/entrypoint.sh`).
Every run drives a different random path unless you pin `TRAJECTORY_SEED` to
a fixed integer.

## Plotting a run from its rosbag

Each run writes `results/bag_<timestamp>/` alongside the CSV/plot the
analysis node produces live. To re-plot estimate vs. ground truth from the
bag (e.g. to eyeball a specific run again, or compare bags from different
`.env` settings) run, inside the container:

```bash
docker compose run --rm sim bash -c \
  "source /opt/ros/jazzy/setup.bash && source /workspace/ws/install/setup.bash && \
   ros2 run car_sim_analysis plot_bag --bag /workspace/results/bag_<timestamp>"
```

This writes `<timestamp>_bagplot.png` (trajectory + error-over-time, same
layout as the live plot), plus a matching CSV and summary, next to the bag
in `results/`.

## Layout

- `ws/src/car_sim_description` — world + car + base-station SDF templates
  (Gaussian noise placeholders filled in from `.env` at startup).
- `ws/src/car_sim_bringup` — launch file, `ros_gz_bridge` topic map,
  `robot_localization` EKF config.
- `ws/src/car_sim_trajectory` — publishes the randomly generated driving
  pattern.
- `ws/src/car_sim_analysis` — `accuracy_logger` (live ground-truth-vs-estimate
  error logger) and `plot_bag` (re-plots a run from its rosbag).
- `docker/robot_localization_955.patch` — sim-time startup deadlock fix,
  applied when building `robot_localization` from source (see above).
- `results/` — CSV/plot/summary output and `bag_<timestamp>/` rosbags
  (bind-mounted to the host).

## Troubleshooting

If `/imu` or `/navsat/...` topics don't show up on the ROS side, check the
actual Gazebo topic names and fix `ws/src/car_sim_bringup/config/bridge.yaml`
accordingly:

```bash
docker compose exec sim bash -c "source /opt/ros/jazzy/setup.bash && gz topic -l"
```
