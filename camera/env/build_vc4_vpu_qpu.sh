#!/bin/bash

# Medium-effort switch between rootful and rootless installations
DOCKER="docker"
if ! docker info >/dev/null 2>&1; then
    DOCKER="sudo docker"
fi

if [[ -z $($DOCKER image list | grep vc4-vpu-qpu) ]]; then
    # Build docker image if not done already
    $DOCKER build --load -f env/Dockerfile.vc4 -t vc4-vpu-qpu env
fi

# Run auto-build script in source folder
$DOCKER run --rm -v $PWD:/AsterTrack/camera -v $PWD/../shared:/AsterTrack/shared vc4-vpu-qpu

# Copy resulting binaries into storage for setup
mkdir -p setup/storage/TrackingCamera
cp build-vc4/qpu_blob_tiled_min.bin build-vc4/vpu_programs.bin setup/storage/TrackingCamera/