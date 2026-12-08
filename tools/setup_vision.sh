#!/usr/bin/env bash
# C1 전용 CPU 또는 CUDA 환경.
set -eo pipefail
case "${1:-cpu}" in
  cpu) environment=.venv-vision; wheel_channel=cpu ;;
  cuda) environment=.venv-vision-cuda; wheel_channel=cu124 ;;
  *) printf 'Usage: bash %s [cpu|cuda]\n' "$0" >&2; exit 2 ;;
esac
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if ! python3 -c 'import ensurepip' >/dev/null 2>&1; then
  sudo apt-get install -y python3-venv
fi
python3 -m venv --system-site-packages "$environment"
"$environment/bin/python" -m pip install 'torch==2.5.1' 'torchvision==0.20.1' --index-url "https://download.pytorch.org/whl/$wheel_channel"
"$environment/bin/python" -m pip install 'numpy==1.26.4' 'opencv-python==4.11.0.86' 'ultralytics==8.4.202'
printf '\nReady: source /opt/ros/jazzy/setup.bash && source %s/bin/activate\n' "$environment"
