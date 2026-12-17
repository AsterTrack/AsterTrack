#!/bin/ash

# Need to use absolute paths and cd, scripts run in busybox without pushd/popd

BASE=$(realpath $(dirname "$0"))
PROJ="$BASE/.."
SCRIPTS="$PROJ/setup/scripts"
KDIR="$PROJ/setup/kernel"

export ARCH=arm
export CROSS_COMPILE=/opt/cross-toolchain/bin/arm-linux-gnueabihf-

IFS=' '
for kernel in $1; do
    KWD="$KDIR/$kernel"
    mkdir -p "$KWD"

    echo "Compiling drivers for kernel '$kernel'!"
    export PREFIX=$kernel

    if [[ ! -f $KWD/source/complete_unpack ]]; then
        cd $KWD
        "$SCRIPTS/kernel_fetch_sources.sh" || { cd "$PrevWD"; exit 1; }
    fi

    if [[ ! -f $KWD/source/System.map ]]; then
        cd $KWD
        "$SCRIPTS/kernel_modules_prepare.sh" || { cd "$PrevWD"; exit 1; }
    fi

    cd $KWD
    "$SCRIPTS/drivers_build_modules.sh" "$PROJ/drivers" "$PROJ/setup/storage/drivers" || { cd "$PrevWD"; exit 1; }
done