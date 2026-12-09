#!/usr/bin/env bash
set -euo pipefail

export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
export AX_SIM_LOW_LOAD_PROFILE=false
export AX_SIM_PHYSICS_STEP_MS=2
export AX_SIM_CLOCK_MAX_HZ=50
export AX_SIM_LIDAR_RATE_HZ=16
export AX_SIM_CAMERA_WIDTH=640
export AX_SIM_CAMERA_RATE_HZ=15
export AX_SIM_LAZY_CAMERAS=true
export AX_SIM_SERIAL_POSTUPDATES=true

if [[ "${1:-}" == "--team" ]]; then
    shift
    runner="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/run_gazebo_team_session.py"
    exec python3 "$runner" "$@"
fi

case "$#:${1:-}" in
    0:) ;;
    1:--rtf1)
        export AX_SIM_LOW_LOAD_PROFILE=standby
        export AX_SIM_CLOCK_MAX_HZ=100
        if [[ -n "${AX_SIM_CONTROL_OVERLAY:-}" ]]; then
            setup="$AX_SIM_CONTROL_OVERLAY/install/local_setup.bash"
            if [[ ! -f "$setup" ]]; then
                printf 'Controller overlay setup does not exist: %s\n' "$setup" >&2
                exit 1
            fi
            # Generated colcon setup scripts read optional shell variables.
            set +u
            source "$setup"
            set -u
            export AX_SIM_CLOCK_MAX_HZ=50
        fi
        ;;
    *) printf 'Usage: bash %s [--rtf1 | --team [launch arguments]]\n' "$0" >&2; exit 2 ;;
esac

exec ros2 launch ax_control simulation.launch.py \
    robot_ids:=robot_1,robot_2,robot_3,robot_4 gui:=false safety:=true
