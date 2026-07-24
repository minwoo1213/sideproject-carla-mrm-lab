#!/usr/bin/env bash
# Stable HEADLESS CARLA server on the RTX 5070 — no window, renders via Xvfb.
# The 3 fixes that make 0.9.16 (UE4.26) work on Blackwell:
#   VK_ICD_FILENAMES -> force the NVIDIA Vulkan ICD (else it picks software/lavapipe)
#   xvfb-run         -> real GPU render to a virtual display (avoids broken -RenderOffScreen)
#   -norhithread     -> disable the RHI render-thread (kills the SIGSEGV race)
# RPC is on host ports 2000-2002 (via --network host). Ctrl-C to stop.
# Requires the image built once:  docker build -t carla-mrm:0.9.16 carla/
set -euo pipefail

docker --context default run --rm -it --name carla --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e VK_ICD_FILENAMES=/etc/vulkan/icd.d/nvidia_icd.json \
  --ipc=host --network host \
  carla-mrm:0.9.16 \
  bash -lc "xvfb-run -a -s '-screen 0 1280x720x24' ./CarlaUE4.sh -quality-level=Low -norhithread -nosound"
# NOTE: run in the FOREGROUND (this -it form). Do NOT `docker run -d` with xvfb-run as
# the entrypoint — detached, xvfb-run becomes PID 1 and CARLA dies while Xvfb lingers
# (container shows "Up" but RPC never opens). A robust detached/service form is an M3 task.
