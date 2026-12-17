#!/bin/ash

tce-load -li $(cat /mnt/mmcblk0p2/tce/oncompile.lst) >/dev/null

# Required only if drivers are fetched from HTTPS source
# Kernel source is fetched from piCore through HTTP...
#sudo /usr/sbin/update-ca-certificates

KWD=/mnt/mmcblk0p4/kernel
sudo mkdir -p $KWD
sudo chown -R ${USER} $KWD

PREFIX=$(uname -r)

if [[ ! -f $KWD/source/complete_unpack ]]; then
    cd $KWD
    /home/tc/kernel_fetch_sources.sh || { cd /home/tc; exit 1; }
fi

if [[ ! -f $KWD/source/System.map ]]; then
    cd $KWD
    /home/tc/kernel_modules_prepare.sh || { cd /home/tc; exit 1; }
fi

cd $KWD
/home/tc/drivers_build_modules.sh "/home/tc/sources/camera_sbc/drivers" "/home/tc/drivers"

cd /home/tc
