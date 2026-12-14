#!/bin/bash

# Clear update archive
archive=$1
if [[ -z "$archive" ]]; then
    archive=CameraUpdate.zip
fi
archive=$(realpath $archive)

rm $archive 2>/dev/null

pushd storage
zip $archive TrackingCameraMCU_*.bin mydata.tgz
popd

./gen_update_tag.sh storage/tag.bin

cat storage/tag.bin >> $archive
