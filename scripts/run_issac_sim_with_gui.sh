#!/bin/bash
xhost +local:
podman run -it --rm -d --name isaac-sim \
    --entrypoint bash \
    --gpus all \
    --network=host \
    -e "ACCEPT_EULA=Y" \
    -e "PRIVACY_CONSENT=Y" \
    -e DISPLAY \
    -v $HOME/.Xauthority:/isaac-sim/.Xauthority \
    -v ../volumes/isaac-sim/cache/main:/isaac-sim/.cache:rw \
    -v ../volumes/isaac-sim/cache/computecache:/isaac-sim/.nv/ComputeCache:rw \
    -v ../volumes/isaac-sim/logs:/isaac-sim/.nvidia-omniverse/logs:rw \
    -v ../volumes/isaac-sim/config:/isaac-sim/.nvidia-omniverse/config:rw \
    -v ../volumes/isaac-sim/data:/isaac-sim/.local/share/ov/data:rw \
    -v ../volumes/isaac-sim/pkg:/isaac-sim/.local/share/ov/pkg:rw \
    localhost/isaacsim-4.5.0-hsun:20260531

    # nvcr.io/nvidia/isaac-sim:5.1.0
