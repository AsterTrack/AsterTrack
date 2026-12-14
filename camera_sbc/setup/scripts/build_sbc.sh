#!/bin/sh

if [[ "$EUID" == 0 ]]; then
	echo "Don't run as root, will mess up build folder!"
	exit 1
fi

MODE=$1
TGT=sbc
if [[ -z "$MODE" ]]; then
	MODE=Release
elif [[ "$MODE" != "Release" ]]; then
	MODE=Debug
	TGT=camera_sbc_$(uname -m)
fi

tce-load -li $(cat /mnt/mmcblk0p2/tce/oncompile.lst) >/dev/null

cd /home/tc

if [[ ! -d camera_sbc ]]; then
	mkdir camera_sbc
fi

SYSTEM_COMPAT="Unknown"
if [[ "$(uname -r)" == 6.12*piCore* ]]; then
	SYSTEM_COMPAT="6.12-piCore" # aka piCore 16
elif [[ "$(uname -r)" == 6.18*piCore* ]]; then
	SYSTEM_COMPAT="6.18-piCore" # aka piCore 17
fi

echo "Building $TGT!"
mkdir -p sources/camera_sbc/build/$MODE
cd sources/camera_sbc/build/$MODE
cmake -DCMAKE_BUILD_TYPE=$MODE -DSYSTEM_COMPAT=$SYSTEM_COMPAT -DCMAKE_VERBOSE_MAKEFILE:BOOL=ON ../..
make $TGT -j 2
# Can't use more cores as main.cpp already uses more than 300MB of RAM
# Together with the base usage, it already completely bogs down the system and requires swap to work
sudo chmod a+rwx camera_sbc_* tag.bin ../../../../camera_sbc 
cp camera_sbc_* tag.bin ../../../../camera_sbc

cd ../../../..

sudo filetool.sh -b