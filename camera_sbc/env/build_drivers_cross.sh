#!/bin/bash

ID=${1:-p16}
declare -A DOCKER_IMAGES=(
    [p16]='rpi-picore-16-cross'
    [p17]='rpi-picore-17-cross'
)
declare -A KERNEL_TARGETS=(
    [p16]='6.12.25-piCore 6.12.25-piCore-v7'
    [p17]='6.18.37-piCore 6.18.37-piCore-v7'
)
DOCKER_IMAGE="${DOCKER_IMAGES[$ID]}"

echo "Compiling for targets '${DOCKER_IMAGES[$ID]}' using docker '$DOCKER_IMAGE'"

# Medium-effort switch between rootful and rootless installations
DOCKER="docker"
if ! docker info >/dev/null 2>&1; then
    DOCKER="sudo docker"
fi

# Build docker image if not done already
if [ -z "$($DOCKER images -q $DOCKER_IMAGE 2> /dev/null)" ]; then
    $DOCKER build -f env/Dockerfile.$ID -t $DOCKER_IMAGE env || exit 1
fi

# Build kernel drivers using built cross-compile toolchain
$DOCKER run --rm -v "$(pwd)":/AsterTrack/camera_sbc -w "/AsterTrack/camera_sbc/" \
    --user "$(id -u):$(id -g)" $DOCKER_IMAGE /bin/bash -c "
    ./env/drivers_auto_build_cross.sh "${KERNEL_TARGETS[$ID]}"
"