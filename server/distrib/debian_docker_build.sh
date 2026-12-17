#!/bin/bash

PROJ_DIR="$(realpath $(dirname "$0")/../..)"
if [[ ! -d "$PROJ_DIR/.git" ]]; then
    echo "Can't find main git directory at '$PROJ_DIR/.git'!"
    exit 1
fi

ROOT_DIR=$1
if [[ -z $ROOT_DIR ]]; then
	ROOT_DIR=debian-docker
fi

BUILD_TYPE=$2
if [[ -z ${BUILD_TYPE} ]]; then
	BUILD_TYPE=Release
fi

BUILD_CONFIG=$3
if [[ -z ${BUILD_CONFIG} ]]; then
	BUILD_CONFIG=Clang_LibC_Static
fi

DOCKER_IMAGE=astertrack-debian-12-llvm-build-env

# Medium-effort switch between rootful and rootless installations
DOCKER="docker"
if ! docker info >/dev/null 2>&1; then
    DOCKER="sudo docker"
fi

if [ -z "$($DOCKER images -q $DOCKER_IMAGE 2> /dev/null)" ]; then
    $DOCKER build -f $PROJ_DIR/server/distrib/Dockerfile -t $DOCKER_IMAGE . || exit 1
fi

if [ -z "$($DOCKER images -q $DOCKER_IMAGE 2> /dev/null)" ]; then
    exit 1
fi

# Update source code without disturbing existing build files
test -d "$ROOT_DIR/AsterTrack/.git" && rm -rf "$ROOT_DIR/AsterTrack/.git"
mkdir -p "$ROOT_DIR/AsterTrack"
cp -r "$PROJ_DIR/.git" "$ROOT_DIR/AsterTrack/"
pushd "$ROOT_DIR/AsterTrack/"
git restore .
git clean -f
rm -rf server/build
git submodule update --init --recursive
git submodule foreach git reset --hard
popd

# Run build in docker container
$DOCKER run --rm -v "$(pwd)/$ROOT_DIR/AsterTrack":/AsterTrack -w "/AsterTrack/server/" \
    -u $(id -u ${USER}):$(id -g ${USER}) $DOCKER_IMAGE /bin/bash -c "
set -e
cmake -S . -B build -DBUILD_CONFIG=${BUILD_CONFIG} -DCMAKE_BUILD_TYPE=${BUILD_TYPE}
cmake --build build -j $(nproc --ignore=2)
cmake --install build --prefix install
"

BUILD_DIR=$PROJ_DIR/server/build
TARGET_DIR=$BUILD_DIR/DOCKER_${BUILD_CONFIG}_${BUILD_TYPE}/
mkdir -p $TARGET_DIR
cp -r $ROOT_DIR/AsterTrack/server/install $TARGET_DIR/
cp $ROOT_DIR/AsterTrack/server/build/astertrack-* $TARGET_DIR/

rm $BUILD_DIR/astertrack*
ln -sr $TARGET_DIR/astertrack* $BUILD_DIR/

rm -r $PROJ_DIR/server/distrib/package
mkdir -p $PROJ_DIR/server/distrib/package
cp -r $ROOT_DIR/AsterTrack/server/install/* $PROJ_DIR/server/distrib/package/

rm -r $ROOT_DIR/AsterTrack/server/build
rm -r $ROOT_DIR/AsterTrack/server/install