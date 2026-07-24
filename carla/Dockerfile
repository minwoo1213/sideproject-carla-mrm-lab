# CARLA 0.9.16 server image for RTX 5070 (Blackwell) headless rendering.
# Adds Xvfb (virtual display) so CARLA renders on the GPU without the broken
# -RenderOffScreen path and without opening a window on the host desktop.
# Build once:  docker build -t carla-mrm:0.9.16 carla/
FROM carlasim/carla:0.9.16
USER root
RUN apt-get update \
    && apt-get install -y --no-install-recommends xvfb \
    && rm -rf /var/lib/apt/lists/*
USER carla
