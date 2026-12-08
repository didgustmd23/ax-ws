#!/usr/bin/env bash
# Build a simulation-only controller_manager overlay against the installed Jazzy ABI.
set -eo pipefail

if (( $# != 1 )); then
    printf 'Usage: bash %s NEW_OVERLAY_DIRECTORY\n' "$0" >&2
    exit 2
fi

ros_prefix=/opt/ros/jazzy
package_xml="$ros_prefix/share/controller_manager/package.xml"
if [[ ! -f "$package_xml" ]]; then
    printf 'Install the Jazzy controller_manager before building this overlay.\n' >&2
    exit 1
fi
version=$(python3 -c 'import sys, xml.etree.ElementTree as ET; print(ET.parse(sys.argv[1]).findtext("version"))' "$package_xml")
if [[ "$version" != 4.48.1 ]]; then
    printf 'The simulation patch targets controller_manager 4.48.1. Installed version: %s\n' "$version" >&2
    exit 1
fi

overlay=$(realpath -m -- "$1")
if [[ -e "$overlay" ]]; then
    printf 'Overlay directory already exists: %s\n' "$overlay" >&2
    exit 1
fi

# Keep the ABI of the installed package. See ros-controls/ros2_control#3683 and #3684.
revision=b7f1a5d420443c7a079f4c81e80d5e39759acf4c
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source_dir="$overlay/src/ros2_control"
mkdir -p -- "$source_dir"
git -C "$source_dir" init --quiet
git -C "$source_dir" fetch --depth=1 https://github.com/ros-controls/ros2_control.git "$revision"
git -C "$source_dir" checkout --quiet --detach "$revision"
git -C "$source_dir" apply "$script_dir/patches/jazzy_controller_step_time.patch"

source "$ros_prefix/setup.bash"
cd "$overlay"
colcon build --merge-install --base-paths "$source_dir/controller_manager" \
    --allow-overriding controller_manager --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

printf '\nFor the four-robot Gazebo profile, set AX_SIM_CONTROL_OVERLAY to %q.\n' "$overlay"
