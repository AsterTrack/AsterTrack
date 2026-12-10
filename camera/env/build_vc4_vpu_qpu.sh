#!/bin/bash

DOCKER_IMAGE=vc4-vpu-qpu

# Medium-effort switch between rootful and rootless installations
DOCKER="docker"
if ! docker info >/dev/null 2>&1; then
	DOCKER="sudo docker"
fi

# Build docker image if not done already
if [ -z "$($DOCKER images -q $DOCKER_IMAGE 2> /dev/null)" ]; then
	$DOCKER build -f env/Dockerfile.vc4 -t $DOCKER_IMAGE env || exit 1
fi

# Build vc4 binaries using built toolchains
$DOCKER run --rm -v "$(pwd)":/AsterTrack/camera -v "$(pwd)"/../shared:/AsterTrack/shared -w "/AsterTrack/camera/" \
	--user "$(id -u):$(id -g)" $DOCKER_IMAGE /bin/bash -c "
	rm -rf build-vc4
	cmake -S . -B build-vc4 -DSYSTEM_COMPAT=VC4
    cmake --build build-vc4 --target TrackingCamera_programs
"

# Copy resulting binaries into storage for setup
mkdir -p setup/storage/TrackingCamera
cp build-vc4/qpu_blob_tiled_min.bin build-vc4/vpu_programs.bin setup/storage/TrackingCamera/