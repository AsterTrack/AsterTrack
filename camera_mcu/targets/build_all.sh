#!/usr/bin/env bash

BOARDS="REV_0.3 REV_0.4 REV_1.0 REV_1.1 REV_1.2"
DEVICE="STM32G030"
# TODO: Map Board to its correct Device. For now, all Boards use the same Device

rm -r binaries
mkdir -p binaries
for BOARD in $BOARDS; do
	source/version.sh $BOARD
	make REV=$BOARD DEVICE=$DEVICE -j $(nproc)
    cp build/$BOARD/TrackingCameraMCU_$BOARD.bin binaries
done