#!/usr/bin/env bash
# Build the Fast DDS wakeup fix for isolated Jazzy simulation runs.
set -eo pipefail

if (( $# != 1 )); then
  printf 'Usage: bash %s NEW_OVERLAY_DIRECTORY\n' "$0" >&2
  exit 2
fi

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  printf 'ROS 2 Jazzy is required.\n' >&2
  exit 1
fi

overlay=$(realpath -m -- "$1")
if [[ -e "$overlay" ]]; then
  printf 'Overlay directory already exists: %s\n' "$overlay" >&2
  exit 1
fi

# Jazzy backport of ros2/rmw_fastrtps#930 proposed in ros2/rmw_fastrtps#972.
revision=bf6e19eabc2019d4d91c58398f6f8073f78ee461
source_dir="$overlay/src/rmw_fastrtps"
mkdir -p -- "$source_dir"
git -C "$source_dir" init --quiet
git -C "$source_dir" fetch --depth=1 https://github.com/ros2/rmw_fastrtps.git "$revision"
git -C "$source_dir" checkout --quiet --detach "$revision"

source /opt/ros/jazzy/setup.bash
cd "$overlay"
colcon build --executor sequential \
  --allow-overriding rmw_fastrtps_cpp rmw_fastrtps_shared_cpp \
  --packages-select rmw_fastrtps_cpp rmw_fastrtps_shared_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

printf '\nFor an isolated simulation, source this after the project setup:\n  source %q\n' \
  "$overlay/install/local_setup.bash"
