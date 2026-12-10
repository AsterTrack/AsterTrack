#!/bin/bash

ARCHIVE="${1:-CameraUpdate.zip}"
ARCHIVE=$(realpath $ARCHIVE)

rm $ARCHIVE 2>/dev/null

pushd storage
zip $ARCHIVE TrackingCameraMCU_*.bin mydata.tgz
popd

./gen_update_tag.sh storage/tag.bin

cat storage/tag.bin >> $ARCHIVE
