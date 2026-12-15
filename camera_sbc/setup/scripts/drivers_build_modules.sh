#!/bin/ash

SOURCES=$1
if [[ -z "$SOURCES" || ! -d "$SOURCES" ]]; then
    echo "Pass source folder to drivers_build_modules!"
    exit 1
fi

BINARY=$2
if [[ -z "$BINARY" ]]; then
    echo "Pass binary folder to drivers_build_modules!"
    exit 1
fi

if [[ -z "$PREFIX" ]]; then
    PREFIX=$(uname -r)
fi

echo "Preparing to build kernel drivers..."

mkdir -p module
cd module

# Copy all sources (may include headers)
cp -r $SOURCES/* .

# Select drivers to build
printf "obj-m := " > Makefile
IFS=' '
for driver in ov9282; do
    printf "$driver.o " >> Makefile
done

echo "Building kernel drivers..."

# Build driver modules
make -C ../source M=$PWD clean || { cd ..;  exit 1; }
make -C ../source M=$PWD modules -j 2 || { cd ..;  exit 1; }

# Copy them to output
DRV_TGT=$BINARY/${PREFIX}
mkdir -p "$DRV_TGT"
for driver in $drivers; do
    cp "$driver.ko" "$DRV_TGT"
done

sync

echo "Finished building kernel drivers!"

cd ..
