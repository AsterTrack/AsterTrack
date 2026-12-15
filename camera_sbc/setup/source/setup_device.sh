trap "exit 1" SIGINT RETURN

if [[ -z "$DEVICE_PATH" || -z "$MOUNT_DATA" ]]; then
	echo "Do not call this script directly, variables and parameters are missing!"
	return 1
fi

if [[ "$EUID" != 0 ]]; then
	echo "Need sudo to execute!"
	return 1
fi

PARTITION_BOOT=$DEVICE_PATH"p1"
PARTITION_DATA=$DEVICE_PATH"p2"

WARNING=0
fatal() { echo "$@" >&2 & return 1; }

# Make sure all partitions are unmounted
# With a loop device (from setup_image) this is given
umount -q -f $DEVICE_PATH
if [[ -b $PARTITION_BOOT ]]; then
	umount -q -f $PARTITION_BOOT
fi
if [[ -b $PARTITION_DATA ]]; then
	umount -q -f $PARTITION_DATA
fi

# Ensure required folders exist
mkdir -p $DOWNLOAD_PATH

IMAGE_PATH="$DOWNLOAD_PATH/$IMAGE_NAME"
if [[ ! -f "$IMAGE_PATH" ]]; then
	echo "Downloading OS image..."
	wget -N -q -P $DOWNLOAD_PATH --show-progress "$REPO_URL/$CHANNEL/RPi/$IMAGE_NAME" ||
		fatal "Failed to download piCore image $REPO_URL/$CHANNEL/RPi/$IMAGE_NAME!"
	[[ -f "$IMAGE_PATH" ]] ||
		fatal "Failed to download piCore image $REPO_URL/$CHANNEL/RPi/$IMAGE_NAME!"
fi

echo "Writing OS image..."

# Write default piCore image
zcat $IMAGE_PATH | dd bs=4M of=$DEVICE_PATH status=none ||
	fatal "Failed to write to $DEVICE_PATH!"
# Make sure kernel knows about the partitions to we can address them with p subscript
sudo partprobe $DEVICE_PATH ||
	fatal "Failed to probe partitions of $DEVICE_PATH!"

echo "Preparing OS..."

# Make sure mounting points are clear
if [[ -d $MOUNT_DATA ]]; then
	umount -q -f $MOUNT_DATA
	rmdir $MOUNT_DATA
fi
[[ ! -d $MOUNT_DATA ]] || fatal "Data mounting path '$MOUNT_DATA' is not empty!"
mkdir $MOUNT_DATA
if [[ -d $MOUNT_BOOT ]]; then
	umount -q -f $MOUNT_BOOT
	rmdir $MOUNT_BOOT
fi
[[ ! -d $MOUNT_BOOT ]] || fatal "Boot mounting path '$MOUNT_BOOT' is not empty!"
mkdir $MOUNT_BOOT

# Prune startup partition if desired (remove RPi-4 support)
#if [[ $PRUNE_STARTUP = "True" ]]; then
	#mount $PARTITION_BOOT $MOUNT_BOOT

	#ls $MOUNT_BOOT

	#resize2fs $PARTITION_BOOT # > /dev/null 2>&1
#fi

#echo "Partitions: $(parted --align opt --script $DEVICE_PATH print)"
#ls $PARTITION_BOOT

#echo "Testing resize:"
#parted --align opt --script $DEVICE_PATH resizepart 2 $TOTAL_IMAGE_SIZE
#ls $PARTITION_BOOT

#echo "Partitions: $(parted --align opt --script $DEVICE_PATH print)"
#return 0

# Need to resize the data partition to hold packages and data
parted --align opt --script $DEVICE_PATH resizepart 2 $TOTAL_IMAGE_SIZE ||
	fatal "Failed to resize TCE partition on $DEVICE_PATH!"

# Fix filesystem to fit partition size
resize2fs -f $PARTITION_DATA > /dev/null 2>&1 || # if not f, it will ask to run e2fsck, which will create lost+found folder. Skip.
	fatal "Failed to resize filesystem for TCE partition on $DEVICE_PATH!"

# Mount data partition
mount $PARTITION_DATA $MOUNT_DATA ||
	fatal "Failed mounting data partition $PARTITION_DATA at $MOUNT_DATA!"
trap "umount -q -f $MOUNT_DATA & echo 'Unmounting TCE partition...' & exit 1" SIGINT RETURN
# NOTE on trap usage: DON'T overwrite EXIT, always make sure exit is called at the end, always keep chaining onto last trap

# Mount boot partition
mount $PARTITION_BOOT $MOUNT_BOOT ||
	fatal "Failed mounting boot partition $PARTITION_BOOT at $MOUNT_BOOT!"
trap "umount -q -f $MOUNT_BOOT & umount -q -f $MOUNT_DATA & echo 'Unmounting TCE and Boot partition...' & exit 1" SIGINT RETURN

# Extract default mydata (user files) here to edit
if [[ -f $TCE_PATH/mydata.tgz ]]; then
	rm -rf "$DATA_PATH"
	mkdir -p $DATA_PATH
	tar --numeric-owner -xzpf $TCE_PATH/mydata.tgz -C $DATA_PATH
	chown -R $(id -u) $DATA_PATH
	chmod -R 775 $DATA_PATH
	chmod -R 600 $DATA_PATH/usr/local/etc/ssh
else
	WARNING=1
	echo "WARNING: No mydata.tgz in the TCE partition! Need template in $DATA_PATH folder!"
	[[ -d $DATA_PATH ]] || fatal "No template folder $DATA_PATH found!"
fi

echo "Configuring OS..."

mkdir -p $STORAGE_PATH

# Disable unnecessary config.txt lines
sed -i "s|dtparam=audio=on$|#dtparam=audio=on|" "$MOUNT_BOOT/config.txt"

#arm_freq=600
#arm_freq_min=200
#arm_freq_max=800
#over_voltage=-8
#over_voltage_min=-8
#gpu_freq=200
echo "
[ALL]
# Without any core_freq modifications, it seemed stable... until it wasn't
# Without any overclocks it is stable though so far
# Narrowed it down to core and/or sdram
# core_freq=500 seems to cause the kernel panic
# sdram_freq definitely also causes instability, perhaps the ext4 shutdown request?
arm_freq=1000
arm_freq_min=800
arm_freq_max=1000
# Sets all unused GPU parts to 250MHz
gpu_freq_min=250
gpu_freq=250
# V3d is default 250-300MHz
v3d_freq_min=300
v3d_freq=400
#v3d_freq=350
#v3d_freq=300
# Core is default 400MHz
core_freq_min=400
core_freq=400
#core_freq=400
# SDRam default is 400-450MHz
#sdram_freq_min=450
#sdram_freq=500
#sdram_freq=450
#over_voltage=0
#over_voltage_min=-4

# Increase GPU memory (32 is fine)
gpu_mem=$GPU_MEM_SIZE
#gpu_mem=368
#cma_lwm=16
#cma_hwm=32
#cma_offline_start=16

# Enable access to camera I2C10, used to communicate with the camera from userspace
dtparam=i2c_vc=on
# Alternatively switch bt to mini-uart and fix VC frequency to 300Mhz, but bt will be slow
dtoverlay=disable-bt
# Init PL011 reference clock for 8MBaud
# Source is 500Mhz, with integer divider
# PL011 has fractional divider with 1/64 steps ontop of that
# For 8MBaud, we need a UART Clock of 128Mhz since it uses 16x sampling
# Only way: 500Mhz / 2 for 250Mhz, 250Mhz / (1 + 61/64) = 128Mhz
# Or with 0.4% error: / 3 / (1 + 19/64) for 128.51Mhz
init_uart_clock=250000000
# Setup I2C1 for communicating with the STM32 bootloader
dtparam=i2c_arm=on,i2c_arm_baudrate=400000

# Load device tree overlay for OV9281 (but default driver is suppressed - we still need this overlay for our own driver)
dtoverlay=ov9281,media-controller=0
#dtoverlay=ov9281,media-controller=0,clk-continuous
# Tried setting clk-continuous so default OV9282 driver uses continuous clocks
# This allows setting HBLANK down to to 176 instead of 250 (HTS to 728 instead of 765 for 1280 width)
# While this worked, it also resulted in no frames sent by camera
# With prior OV9281 driver in piCore 14, HBLANK of 176 was normal, and allowed for exposures beyond 270us (which now result in framedrops)
# So instead, we patch and recompile the new OV9282 driver to always use continuous MIPI clocks, and it works great
" >> $MOUNT_BOOT/config.txt ||
	fatal "Failed to configure config.txt!"

# Copy backup to package path
cp $MOUNT_BOOT/config.txt $STORAGE_PATH/config.txt

# Prevent default ov9282 driver from loading automatically, we'll load the driver during boot
sed -i -e 1's/$/ blacklist=ov9282 &/' $MOUNT_BOOT/cmdline.txt ||
	( WARNING=1 & echo "WARNING: Failed to edit cmdline.txt to blacklist the ov9282 driver!" )

# Copy startup scripts
cp $STARTUP_PATH/* "$DATA_PATH/opt/"

# Copy scripts for program interaction and building
cp $SCRIPTS_PATH/* "$BUILD_PATH/"

# Auto-load packages only used in ssh sessions
echo "" >> "$HOME_PATH/.ashrc" &&
echo "sudo mount /mnt/mmcblk0p2 >/dev/null 2&>/dev/null" >> "$HOME_PATH/.ashrc" &&
echo "tce-load -li \$(cat /mnt/mmcblk0p2/tce/onsession.lst) >/dev/null" >> "$HOME_PATH/.ashrc" ||
	fatal "Failed to write to .ashrc to autoload packages!"


echo "Copying program and sources..."

if [[ -d "$STORAGE_PATH/drivers" ]]; then
	# Copy any prebuilt camera drivers
	cp -r $STORAGE_PATH/drivers $BUILD_PATH/
elif [[ $AUTOCONNECT_WIFI != "True" ]]; then
	WARNING=1
	echo "WARNING: No camera drivers available, to build them on-device the camera needs internet to download the sources!"
	echo "Alternatively, download them manually and put them in the storage partition (which gets created on first boot)"
	echo "Read kernel driver build scripts for more info."
	return 1
fi

if [[ $FORCE_BUILD != "True" ]]; then
	# Copy existing camera firmware if it exists
	if [[ -d "$STORAGE_PATH/camera_sbc" ]]; then
		cp -r $STORAGE_PATH/camera_sbc $BUILD_PATH/
	else
		WARNING=1
		echo "WARNING: No camera_sbc binaries available - will have to be built on-device!"
		echo "Make sure to use an image that has all the dependencies to compile them!" 
	fi
fi

# Download sources if not provided
if [[ ! -d "$TRCAM_PATH" ]]; then
	TRCAM_PATH=../..
fi

# Copy sources
mkdir -p $BUILD_PATH/sources/camera_sbc &&
cp -r $TRCAM_PATH/camera_sbc/{source,dependencies,qpu_programs,vpu_programs,drivers,licenses} $BUILD_PATH/sources/camera_sbc &&
cp $TRCAM_PATH/camera_sbc/{LICENSE,README.md,CMakeLists.txt} $BUILD_PATH/sources/camera_sbc &&
cp -r $TRCAM_PATH/shared $BUILD_PATH/sources/ ||
	( WARNING=1 & echo "WARNING: Failed to copy sources!" )

# Download and copy vc4asm sources
if [[ ! -d "$DOWNLOAD_PATH/vc4asm" ]]; then
	echo "Downloading vc4asm..."
	wget -q --show-progress $VC4ASM_URL -O "$DOWNLOAD_PATH/vc4asm.zip"
	if [[ ! -f "$DOWNLOAD_PATH/vc4asm.zip" ]]; then
		echo "Failed to download vc4asm sources!"
		return 1
	fi
	if [[ -d "$DOWNLOAD_PATH/vc4asm" ]]; then
		rm -r "$DOWNLOAD_PATH/vc4asm"
	fi
	unzip -q "$DOWNLOAD_PATH/vc4asm.zip" -d "$DOWNLOAD_PATH/vc4asm"
	rm "$DOWNLOAD_PATH/vc4asm.zip"
	subdir=$(ls "$DOWNLOAD_PATH/vc4asm")
	mv $DOWNLOAD_PATH/vc4asm/$subdir/* "$DOWNLOAD_PATH/vc4asm"
	mv $DOWNLOAD_PATH/vc4asm/$subdir/.* "$DOWNLOAD_PATH/vc4asm" > /dev/null 2>&1 # Hidden files, but includes ignore . and ..
	rmdir "$DOWNLOAD_PATH/vc4asm/$subdir"
fi

# Copy vc4asm sources
cp -r "$DOWNLOAD_PATH/vc4asm" $BUILD_PATH/sources


# Save data to device

echo "Packing data..."

chown -R root $DATA_PATH
chmod -R 777 $DATA_PATH

CWD=$(pwd)
pushd $DATA_PATH > /dev/null # because tar is a terribly inconsistent command
tar -czpf $CWD/$STORAGE_PATH/camera_sbc.tgz --numeric-owner *
popd > /dev/null

# Tag package if binaries were already built
if [[ -f "$STORAGE_PATH/camera_sbc/tag.bin" ]]; then
	cat $STORAGE_PATH/camera_sbc/tag.bin >> $STORAGE_PATH/camera_sbc.tgz
fi

chown -R $(id -u) $DATA_PATH
chmod -R 775 $DATA_PATH

# Change permissions of package data (camera_sbc.tgz and config.txt)
chown $(id -u) $STORAGE_PATH/camera_sbc.tgz $STORAGE_PATH/config.txt
chmod 775 $STORAGE_PATH/camera_sbc.tgz $STORAGE_PATH/config.txt

# Write packed data to device
cp $STORAGE_PATH/camera_sbc.tgz $TCE_PATH/mydata.tgz

# Copy specific camera_mcu build if it exists
if [[ -f "$STORAGE_PATH/camera_mcu.bin" ]]; then
	cp $STORAGE_PATH/camera_mcu.bin $TCE_PATH/
fi
# Copy all camera_mcu builds if they exist
if [[ -d "$STORAGE_PATH/camera_mcu" ]]; then
	cp -r $STORAGE_PATH/camera_mcu $TCE_PATH/
fi

# Configure behaviour of image
mkdir -p $MOUNT_DATA/config/

if [[ $AUTOCONNECT_WIFI = "True" ]]; then
	if [[ -f $STORAGE_PATH/wpa_supplicant.conf ]]; then
		echo "Setting up wifi credentials to enable autoconnect..."
		cp $STORAGE_PATH/wpa_supplicant.conf $MOUNT_DATA/config/
		touch $MOUNT_DATA/config/wireless_autoconnect
		touch $MOUNT_DATA/config/enable_ssh
	else
		WARNING=1
		echo "WARNING: Cannot setup wifi autoconnect, missing wifi credentials!"
		echo "Requires '$STORAGE_PATH/wpa_supplicant.conf', created via e.g. wpa_passphrase"
	fi
fi

if [[ $ENABLE_LOGGING = "True" ]]; then
	touch $MOUNT_DATA/config/log
fi


echo "Installing dependencies to '$PKG_PATH'..."

# All packages are loaded manually, so we're using non-standard .lst files
echo $pkg > $TCE_PATH/onboot.lst
for pkg in $STARTUP_PKG; do
	echo $pkg >> $TCE_PATH/onstartup.lst
done
for pkg in $COMPILE_PKG; do
	echo $pkg >> $TCE_PATH/oncompile.lst
done
for pkg in $SESSION_PKG; do
	echo $pkg >> $TCE_PATH/onsession.lst
done

pushd $DOWNLOAD_PATH > /dev/null

# Update package list of repository
if [[ "$REPO_UPDATE" == "skip_updates" && ! -f "repo.txt" ]]; then
	WARNING=1
	echo "WARNING: Repository missing, forcing online update!"
	REPO_UPDATE=forced_update
fi
if [[ "$REPO_UPDATE" != "skip_updates" ]]; then
	wget -q $REPO_URL"/tcz/" -O "repo.txt"
fi

# Remove all preinstalled packages - they might be out of date
# Significant because openssh, openssl, and worse, ca-certificates are preinstalled
# So without deleting them, they'll be out of date - a potential security issue
rm $PKG_PATH/*

# Copy auto-loaded dependencies in RAM to ensure TCE partition can be unmounted
# Any other dependencies are both too large AND might need free RAM to compile, so mount them normally
# Requires fully-qualified name of all packages and their dependencies in copy2fs.lst, so need to use existing tooling
touch $TCE_PATH/copy2fs.lst

if [[ $RAM_ONLY == "True" ]]; then
	touch $TCE_PATH/copy2fs.flg
fi

# Appended to by install_package
INSTALLED=

install_dependencies "$STARTUP_PKG"

# Startup extensions and their dependencies in copy2fs.lst to copy to RAM
# But currently that is not actually used, since bootup doesn't respect it
# So we're loading them manually in bootsync.sh with copy-mode forced
for pkg in $INSTALLED; do
	echo "$pkg" >> $TCE_PATH/copy2fs.lst
done

install_dependencies "$COMPILE_PKG"

install_dependencies "$SESSION_PKG"

popd > /dev/null

for pkgname in $OVERLAY_PACKAGES; do
	echo "Installing overlay package $pkgname into $PKG_PATH!"
	cp "$pkgname" $PKG_PATH/
	echo $pkgname >> $TCE_PATH/onstartup.lst
done

echo "Setup and configured piCore!"

# Manually unmount (last trap set)
umount -q -f $MOUNT_BOOT & umount -q -f $MOUNT_DATA & echo 'Unmounting TCE and Boot partition...'
# Clear last trap after successfull unmount
trap "" SIGINT RETURN

# Return to main script
[[ $WARNING == 0 ]] || echo "A WARNING was emitted! Please read output carefully."
return 0