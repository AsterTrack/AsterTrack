#!/bin/ash

if [[ ! -d "source" ]]; then
    echo "No kernel sources found!"
    exit 1
fi

cd source

echo "Preparing for kernel modules building..."

if [[ -z "$PREFIX" ]]; then
    PREFIX=$(uname -r)
fi
CONFIG=config-${PREFIX}

make clean
make KCONFIG_ALLCONFIG=../${CONFIG}/.config alldefconfig -j 4 || { cd ..;  exit 1; }
make prepare -j 4 || { cd ..;  exit 1; }
make modules_prepare -j 4 || { cd ..;  exit 1; }

cp -f ../${CONFIG}/System.map .
cp -f ../${CONFIG}/Module.symvers .

sync

echo "Finished preparing for kernel modules!"

cd ..
