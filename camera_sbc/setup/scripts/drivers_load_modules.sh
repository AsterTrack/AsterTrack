#!/bin/ash

PREFIX=$(uname -r)
DRIVER_SRC="/home/tc/drivers/${PREFIX}"
DRIVER_TGT="/lib/modules/${PREFIX}/kernel/drivers/media/i2c"
CUSTOM_DRIVERS="ov9282.ko"
LOAD_DRIVERS="ov9282.ko"

for DRIVER in $CUSTOM_DRIVERS; do

	if [[ ! -f "$DRIVER_SRC/$DRIVER" ]]; then
		echo "Driver $DRIVER has not been built!"
		continue
	fi

	# Move drivers into appropriate directory
	sudo mkdir -p $DRIVER_TGT
	sudo cp "$DRIVER_SRC/$DRIVER" $DRIVER_TGT

done

echo "Registering drivers..."

# Update modules.dep to replace/add drivers
sudo depmod ${PREFIX}

echo "Loading drivers..."

for DRIVER in $LOAD_DRIVERS; do
	sudo modprobe $DRIVER
done
