podman run --name isaac-sim --entrypoint bash -it --gpus all -e "ACCEPT_EULA=Y" --rm --network=host \
    -e "PRIVACY_CONSENT=Y" \
    -v ../volumes/isaac-sim/cache/main:/isaac-sim/.cache:rw \
    -v ../volumes/isaac-sim/cache/computecache:/isaac-sim/.nv/ComputeCache:rw \
    -v ../volumes/isaac-sim/logs:/isaac-sim/.nvidia-omniverse/logs:rw \
    -v ../volumes/isaac-sim/config:/isaac-sim/.nvidia-omniverse/config:rw \
    -v ../volumes/isaac-sim/data:/isaac-sim/.local/share/ov/data:rw \
    -v ../volumes/isaac-sim/pkg:/isaac-sim/.local/share/ov/pkg:rw \
    -u 1234:1234 \
    nvcr.io/nvidia/isaac-sim:5.1.0
