#!/bin/bash

ARCHIVE="${1:-astertrack_camera_update.zip}"
ARCHIVE=$(realpath $ARCHIVE)

rm $ARCHIVE 2>/dev/null

pushd storage
zip $ARCHIVE camera_mcu camera_sbc.tgz
popd

./gen_update_tag.sh storage/tag.bin

cat storage/tag.bin >> $ARCHIVE
