#!/usr/bin/env bash
# VISIBLE CARLA on your desktop (DISPLAY :1) — for exploring / driving around.
# Same Blackwell fixes (NVIDIA ICD + -norhithread) but renders to a real window
# so you can look around (mouse) and drive a car (see PythonAPI examples below).
# RPC on host ports 2000-2002. Ctrl-C to stop.
# Requires: docker build -t carla-mrm:0.9.16 carla/
set -euo pipefail

xhost +local:root >/dev/null 2>&1 || true   # allow the container to use your X display

docker --context default run --rm -it --name carla --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e VK_ICD_FILENAMES=/etc/vulkan/icd.d/nvidia_icd.json \
  -e DISPLAY="${DISPLAY:-:1}" -v /tmp/.X11-unix:/tmp/.X11-unix \
  --ipc=host --network host \
  carla-mrm:0.9.16 \
  ./CarlaUE4.sh -quality-level=Low -norhithread -ResX=1280 -ResY=720 -windowed "$@"
