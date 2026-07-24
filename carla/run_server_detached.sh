#!/usr/bin/env bash
# Robust DETACHED CARLA server (background service) — for M3 pipeline / e2e.
# KEY: --init (tini as PID1) + bash-wrap, so xvfb-run is NOT PID1 (as PID1 it lets
# CARLA die while Xvfb lingers -> container "Up" but RPC never opens). Verified:
# RPC 2000 up ~4s and stays alive. Stop with:  docker --context default rm -f carla
set -euo pipefail

docker --context default rm -f carla >/dev/null 2>&1 || true
docker --context default run -d --rm --init --name carla --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e VK_ICD_FILENAMES=/etc/vulkan/icd.d/nvidia_icd.json \
  --ipc=host --network host \
  carla-mrm:0.9.16 \
  bash -lc "xvfb-run -a -s '-screen 0 1280x720x24' ./CarlaUE4.sh -quality-level=Low -norhithread -nosound"

echo "carla starting (detached); waiting for RPC on 2000..."
docker --context default exec carla bash -lc \
  'for i in $(seq 1 40); do sleep 2; (exec 3<>/dev/tcp/127.0.0.1/2000) 2>/dev/null && { echo "CARLA RPC UP (~$((i*2))s)"; exit 0; }; done; echo "RPC did not open in time"; exit 1'
