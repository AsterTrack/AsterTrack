#!/bin/ash

if [[ -z "$PREFIX" ]]; then
    PREFIX=$(uname -r)
fi
if [[ "$PREFIX" != *-piCore-* ]]; then
    echo "Not a piCore system: '$PREFIX'"
    exit 1
fi
if [[ "$PREFIX" == 6.12* ]]; then
    REPO_URL="http://www.tinycorelinux.net/16.x/armhf"
elif [[ "$PREFIX" == 6.18* ]]; then
    REPO_URL="http://www.tinycorelinux.net/17.x/armhf"
else
    echo "Unsupported piCore version: '$PREFIX'"
    exit 1
fi
KERNEL="${PREFIX%%-*}"
CONFIG=config-${PREFIX}

echo "Downloading kernel source and config..."
if [[ ! -f "rpi-linux-${KERNEL}.tar.xz" ]]; then
    wget -q "$REPO_URL/release/src/kernel/rpi-linux-${KERNEL}.tar.xz" || { echo "rpi-linux headers failed to download!"; exit 1; }
fi
if [[ ! -f "${PREFIX}_System.map.xz" ]]; then
    wget -q "$REPO_URL/release/src/kernel/${PREFIX}_System.map.xz" || { echo "_.config failed to download: $REPO_URL/release/src/kernel/${PREFIX}_System.map.xz"; exit 1; }
fi
if [[ ! -f "${PREFIX}_Module.symvers.xz" ]]; then
    wget -q "$REPO_URL/release/src/kernel/${PREFIX}_Module.symvers.xz" || { echo "_System.map failed to download!"; exit 1; }
fi
if [[ ! -f "${PREFIX}_.config.xz" ]]; then
    wget -q "$REPO_URL/release/src/kernel/${PREFIX}_.config.xz" || { echo "_Module.symvers failed to download!"; exit 1; }
fi

sync

rm -rf source ${CONFIG}

echo "Decompressing and unpacking kernel source..."
mkdir -p source
tar -xf "rpi-linux-${KERNEL}.tar.xz" -C source || { echo "rpi-linux headers failed to unpack!"; exit 1; }

echo "Unpacking config..."
mkdir -p ${CONFIG}
unxz -k "${PREFIX}_.config.xz" || { echo "_.config failed to unpack!"; exit 1; }
mv "${PREFIX}_.config" "${CONFIG}/.config"
unxz -k "${PREFIX}_System.map.xz" || { echo "_System.map failed to unpack!"; exit 1; }
mv "${PREFIX}_System.map" "${CONFIG}/System.map"
unxz -k "${PREFIX}_Module.symvers.xz" || { echo "_Module.symvers failed to unpack!"; exit 1; }
mv "${PREFIX}_Module.symvers" "${CONFIG}/Module.symvers"

sync

echo "Finished fetching kernel sources!"
touch source/complete_unpack

sync
