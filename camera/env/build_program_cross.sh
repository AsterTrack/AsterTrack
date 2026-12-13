#!/bin/bash

SYSROOT=$1
if [[ -z "$SYSROOT" ]]; then
    if [[ ! -d "setup/sysroot" ]]; then
        echo "Need valid sysroot path!"
        exit 1
    fi
    SYSROOT="setup/sysroot"
fi
SYSROOT=$(realpath $SYSROOT)

DOCKER_IMAGE=rpi-picore-16-cross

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
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_TOOLCHAIN_FILE=env/toolchain_rpi.cmake -DCMAKE_VERBOSE_MAKEFILE=ON \
        -DSYSROOT_PATH=/sysroot -DTOOLCHAIN_PATH=/opt/cross-toolchain \
        -DUSE_LIBBACKTRACE=ON
    cmake --build build --target TrackingCamera_binaries -j$(nproc --ignore=2)
"