#!/bin/bash

SYSROOT="${2:-setup/sysroot}"
if [[ ! -d "$SYSROOT" ]]; then
    echo "Need valid sysroot path!"
    exit 1
fi
SYSROOT=$(realpath $SYSROOT)

ID=${1:-p16}
declare -A DOCKER_IMAGES=(
    [p16]='rpi-picore-16-cross'
    [p17]='rpi-picore-17-cross'
)
declare -A SYSTEM_COMPAT=(
    [p16]='6.12-piCore'
    [p17]='6.18-piCore'
)
DOCKER_IMAGE="${DOCKER_IMAGES[$ID]}"

# Medium-effort switch between rootful and rootless installations
DOCKER="docker"
if ! docker info >/dev/null 2>&1; then
    DOCKER="sudo docker"
fi

# Build docker image if not done already
if [ -z "$($DOCKER images -q $DOCKER_IMAGE 2> /dev/null)" ]; then
    $DOCKER build -f env/Dockerfile.rpi -t $DOCKER_IMAGE env || exit 1
fi

# Build program using built cross-compile toolchain
$DOCKER run --rm -v "$SYSROOT":/sysroot -v "$(pwd)":/AsterTrack/camera -v "$(pwd)"/../shared:/AsterTrack/shared -w "/AsterTrack/camera/" \
    --user "$(id -u):$(id -g)" $DOCKER_IMAGE /bin/bash -c "
    rm -rf build
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSYSTEM_COMPAT=${SYSTEM_COMPAT[$ID]} \
        -DCMAKE_TOOLCHAIN_FILE=env/toolchain_rpi.cmake -DCMAKE_VERBOSE_MAKEFILE=ON \
        -DSYSROOT_PATH=/sysroot -DTOOLCHAIN_PATH=/opt/cross-toolchain \
        -DUSE_LIBBACKTRACE=ON
    cmake --build build --target TrackingCamera_binaries -j$(nproc --ignore=2)
"

# Copy resulting binaries into storage for setup
mkdir -p setup/storage/TrackingCamera
cp build/TrackingCamera_* build/tag.bin setup/storage/TrackingCamera/
