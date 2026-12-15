#!/bin/sh

CONFIG=/mnt/mmcblk0p4/config
if [[ ! -d $CONFIG ]]; then
    # Copy default config (or migrate)
    sudo cp -r /mnt/mmcblk0p2/config $CONFIG
    if [[ -d /mnt/mmcblk0p2/ssh_keys ]]; then
        # Migrate existing keys from old location
        sudo mv /mnt/mmcblk0p2/ssh_keys $CONFIG/
    fi
fi

# Copy camera_mcu firmwwares into RAM so TCE partition can be unmounted
if [[ -f /mnt/mmcblk0p2/tce/TrackingCameraMCU.bin ]]; then
    # Move from legacy path into new path
    mv /mnt/mmcblk0p2/tce/TrackingCameraMCU.bin /mnt/mmcblk0p2/tce/camera_mcu.bin
    sync
fi
if [[ -f /mnt/mmcblk0p2/tce/camera_mcu.bin ]]; then
    cp /mnt/mmcblk0p2/tce/camera_mcu.bin /tmp/
fi
#cp -r /mnt/mmcblk0p2/tce/camera_mcu /tmp/ # Unused currently