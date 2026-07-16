#!/bin/bash
# Note: no `set -u` -- ROS 2's setup.bash references unset variables
# internally and isn't nounset-safe.
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /workspace/ws/install/setup.bash

GEN_DIR=/workspace/generated
mkdir -p "$GEN_DIR/models/car" "$GEN_DIR/models/base_station"

DESC_DIR=/workspace/ws/src/car_sim_description

# Workaround for gazebosim/gz-sensors#325 (still present in gz-sensors8/
# Harmonic as of this writing): the NavSat sensor applies the <horizontal>
# position noise stddev in *degrees*, not meters, despite the SDF spec
# saying meters. Vertical and velocity noise are unaffected. We keep .env
# in physically meaningful meters and convert to the degree-equivalent
# here so the rendered SDF actually gets what the operator asked for.
METERS_PER_DEG=111320
GNSS_ROVER_HORIZ_STDDEV_DEG=$(awk "BEGIN { printf \"%.10f\", ${GNSS_ROVER_HORIZ_STDDEV}/${METERS_PER_DEG} }")
GNSS_BASE_HORIZ_STDDEV_DEG=$(awk "BEGIN { printf \"%.10f\", ${GNSS_BASE_HORIZ_STDDEV}/${METERS_PER_DEG} }")
export GNSS_ROVER_HORIZ_STDDEV_DEG GNSS_BASE_HORIZ_STDDEV_DEG

# Ground plane must be big enough to contain the whole randomly-curved
# trajectory, not just its net displacement -- size it off
# TRAJECTORY_DISTANCE_M with generous slack (square, centred on the origin).
TRAJECTORY_DISTANCE_M="${TRAJECTORY_DISTANCE_M:-1300}"
GROUND_PLANE_SIZE_M=$(awk "BEGIN { printf \"%.0f\", (${TRAJECTORY_DISTANCE_M} * 1.6) + 400 }")
export GROUND_PLANE_SIZE_M

envsubst < "$DESC_DIR/worlds/car_world.sdf.template" > "$GEN_DIR/car_world.sdf"

envsubst < "$DESC_DIR/models/car/model.sdf.template" > "$GEN_DIR/models/car/model.sdf"
cp "$DESC_DIR/models/car/model.config" "$GEN_DIR/models/car/model.config"

envsubst < "$DESC_DIR/models/base_station/model.sdf.template" > "$GEN_DIR/models/base_station/model.sdf"
cp "$DESC_DIR/models/base_station/model.config" "$GEN_DIR/models/base_station/model.config"

export GZ_SIM_RESOURCE_PATH="$GEN_DIR/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export CAR_WORLD_SDF="$GEN_DIR/car_world.sdf"

exec "$@"
