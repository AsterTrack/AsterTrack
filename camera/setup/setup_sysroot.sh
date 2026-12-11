#!/bin/bash

SYSROOT=$1
REPO_UPDATE=$2

if [[ $MODE = "h"* ]]; then
	echo "Usage: sudo setup_image.sh [SYSROOT] [REPO_UPDATE]
	SYSROOT: Output sysroot path - default: sysroot
	REPO_UPDATE: 'skip_updates' to use cached packages - default: update"
	exit 0
fi

if [[ "$EUID" != 0 ]]; then
    echo "Need sudo to execute!"
    exit 1
fi

if [[ -z "$SYSROOT" ]]; then
    echo "Need valid sysroot path!"
    exit 1
fi

SYSROOT_PKGS="libjpeg-turbo-dev.tcz libgpiod-dev.tcz"

# Setup additional configurations (paths / URLs)
source config.txt

# Source shared package installation logic
source "source/package_repo.sh"

# Create sysroot directory
rm -rf "$SYSROOT"
mkdir -p "$SYSROOT"

# Prepare temporary package directory
PKG_PATH="/tmp/sysroot-tce-packages"
rm -rf "$PKG_PATH"
mkdir -p "$PKG_PATH"

echo "Downloading and installing packages into '$PKG_PATH'..."
mkdir -p $DOWNLOAD_PATH
pushd $DOWNLOAD_PATH > /dev/null

# Update package list of repository
if [[ "$REPO_UPDATE" == "skip_updates" && ! -f "repo.txt" ]]; then
	echo "Repository missing, forcing online update!"
	REPO_UPDATE=forced_update
fi
if [[ "$REPO_UPDATE" != "skip_updates" ]]; then
	wget -q $REPO_URL"/tcz/" -O "repo.txt"
fi

# Override with a single ARCH, will conflict otherwise
ARCHS=("") # blank is v6 for Pi Zero 1, v7 for Pi Zero 2

# Appended to by install_package
INSTALLED=

install_dependencies "$SYSROOT_PKGS"

popd > /dev/null

echo "Extracting packages into sysroot at $SYSROOT..."

# Extract all downloaded packages into the sysroot
for pkg in $INSTALLED; do
	unsquashfs -q -f -d "$SYSROOT" "$PKG_PATH/$pkg"
done

# Cleanup temporary package directory
rm -rf "$PKG_PATH"

exit 0
