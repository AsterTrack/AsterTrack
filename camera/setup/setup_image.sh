#!/bin/bash

MODE=$1
IMAGE_FILE=$2
REPO_UPDATE=$3
TRCAM_PATH=${4%/}

if [[ $MODE = "h"* ]]; then
	echo "Usage: sudo setup_image.sh [MODE] [IMAGE_FILE] [REPO_UPDATE] [SOURCE_PATH]
	MODE: [compile|dev-single|dev|wifi|minimal] - default: minimal
	IMAGE_FILE: Output image path - default: image_MODE.img
	REPO_UPDATE: 'skip_updates' to use cached packages - default: update
	SOURCE_PATH: Repository folder to look for camera source code - default: ../.. (git project structure)"
	exit 0
fi

if [[ "$EUID" != 0 ]]; then
    echo "Need sudo to execute!"
    exit 1
fi

RUNTIME_DEP="libv4l2.tcz libjpeg-turbo.tcz libgpiod.tcz gcc_libs.tcz" # gcc_libs.tcz for libatomic
COMPILE_DEP="libjpeg-turbo-dev.tcz libgpiod-dev.tcz cmake.tcz compiletc.tcz bc.tcz"
WIRELESS_DEP="firmware-brcmwifi.tcz firmware-rpi-wifi.tcz wifi.tcz openssh.tcz ntp.tcz"
ZEROCONF_DEP="dbus.tcz avahi.tcz nss-mdns.tcz" # so that hostname is announced, else have to use IP
DEV_DEP="bash.tcz gdb.tcz nano.tcz i2c-tools.tcz gpiod.tcz mpfr.tcz"
# bash only for VS Code remote development
# mpfr is dependency of gdb but not specified, typically loaded with gcc but may not happen if SSH connecte without compilation 
TEST_DEP="v4l2-utils.tcz libv4l2-dev.tcz" # WARNING: Adds 250MB
# ntp for accurate time, super annoying when cmake rebuilds everything because of different file times

if [[ $MODE = "compile" ]]; then
# Dev image for headless (re-)compilation, will force a one-time-build by not writing prebuilt binaries
	FORCE_BUILD=True
	AUTOCONNECT_WIFI=True
	ENABLE_LOGGING=True
	STARTUP_PKG="$RUNTIME_DEP"
	COMPILE_PKG="$COMPILE_DEP"
	SESSION_PKG="$DEV_DEP"
	DEFAULT_IMAGE_FILE="image_compile.img"
	TOTAL_IMAGE_SIZE=300M	# Size needed for dev dependencies
elif [[ $MODE = "dev-single" || $MODE = "dev_single" ]]; then
# Dev image that auto-connects to wifi, intended for one main dev camera
	AUTOCONNECT_WIFI=True
	ENABLE_LOGGING=True
	STARTUP_PKG="$RUNTIME_DEP $WIRELESS_DEP $ZEROCONF_DEP"
	COMPILE_PKG="$COMPILE_DEP"
	SESSION_PKG="$DEV_DEP"
	DEFAULT_IMAGE_FILE="image_dev_single.img"
	TOTAL_IMAGE_SIZE=300M	# Size needed for dev dependencies
elif [[ $MODE = "dev" ]]; then
# Dev image that can be used as a normal camera, but allows compilation and dev work via SSH when desired, and logs to SD card for later analysis
	ENABLE_LOGGING=True
	STARTUP_PKG="$RUNTIME_DEP $WIRELESS_DEP"
	COMPILE_PKG="$COMPILE_DEP"
	SESSION_PKG="$DEV_DEP"
	DEFAULT_IMAGE_FILE="image_dev.img"
	TOTAL_IMAGE_SIZE=300M	# Size needed for dev dependencies
elif [[ $MODE = "wifi" ]]; then
# Normal camera image that has wifi and SSH support enabled when setup via host software - e.g. to read logs, for a future server, etc.
	STARTUP_PKG="$RUNTIME_DEP $WIRELESS_DEP"
	COMPILE_PKG=""
	SESSION_PKG=""
	DEFAULT_IMAGE_FILE="image_wifi.img"
	TOTAL_IMAGE_SIZE=150M
elif [[ $MODE = "" || $MODE = "minimal" || $MODE = "normal" ]]; then
# Normal camera image, as small and quick as can be, no wifi support
	PRUNE_STARTUP=True
	STARTUP_PKG="$RUNTIME_DEP"
	COMPILE_PKG=""
	SESSION_PKG=""
	DEFAULT_IMAGE_FILE="image_minimal.img"
	TOTAL_IMAGE_SIZE=130M
else
	echo "Unknown mode $MODE!"
	exit 1
fi

if [[ -z "$IMAGE_FILE" ]]; then
	IMAGE_FILE=$DEFAULT_IMAGE_FILE
fi

# Setup additional configurations (paths / URLs)
source config.txt

# Source shared package installation logic
source "source/package_repo.sh"

# Create new image file
DD_SZ=$(echo $TOTAL_IMAGE_SIZE | sed -n "s/\([0-9]*\)\([GMB]\)/bs=1\2 count=\1/p")
dd if=/dev/zero of=$IMAGE_FILE $DD_SZ status=none

# Map image as loop device
DEVICE_PATH=$(losetup --show -f $IMAGE_FILE)

# Make sure it is unmounted at the end
trap "losetup -d $DEVICE_PATH && echo 'Unmapping loop device!'" SIGINT EXIT
# NOTE: Trap signals overwrite each other, and can't easily be chained.
# So as soon as setup_device.sh traps SIGINT (for user interrupts) and RETURN (for aborts) it replaces this one for SIGINT
# To ensure this is still called exit is called explicitly at the end here
# And all traps in setup_device.sh also call exit after they finished cleaning up, ensuring this one also gets called

if source source/setup_device.sh; then
	exit 0 # All good
fi

echo "Something went wrong, but traps didn't trigger exit! This should never happen!"
exit 1
