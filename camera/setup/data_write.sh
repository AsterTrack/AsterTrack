#!/bin/bash

# Include that handles verifying parameters, loading config.txt, mounting & undmounting
source source/mount_data.sh

echo "Writing data file to TCE partition..."

# Make sure it's usable on the device and SSH keys have required levels of safety
sudo chown -R root $DATA_PATH
sudo chmod -R 777 $DATA_PATH

CWD=$(pwd)
pushd $DATA_PATH > /dev/null # because tar is a terribly inconsistent command
tar -czpf $CWD/$STORAGE_PATH/camera_sbc.tgz --numeric-owner *
popd > /dev/null

# Make sure it's again readable by user, but also that SSH keys are protected
sudo chown -R $(id -u) $DATA_PATH
sudo chmod -R 775 $DATA_PATH

# Change permissions of package data (camera_sbc.tgz)
chown $(id -u) $STORAGE_PATH/camera_sbc.tgz
chmod 775 $STORAGE_PATH/camera_sbc.tgz

# Write packed data to device
cp $STORAGE_PATH/camera_sbc.tgz $TCE_PATH/mydata.tgz
