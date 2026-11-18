#!/usr/bin/env bash

# Make sure source directory is valid
SRC_PATH=source
if [[ ! -d "$SRC_PATH" ]]; then
	echo "$SRC_PATH does not exist!"
	exit 1
fi

# Create temporary directories
mkdir -p linux

echo -----------------------------------------
echo Installing Eigen
echo -----------------------------------------

# Building Eigen is truly laughable, but ceres needs the Eigen3Config.cmake for cmake to accept eigen as a valid existence...
pushd linux
cmake ../$SRC_PATH -DCMAKE_INSTALL_PREFIX=../linux \
	-DEIGEN_BUILD_CMAKE_PACKAGE=ON \
	-DEIGEN_BUILD_BLAS=OFF -DEIGEN_BUILD_LAPACK=OFF \
    -DEIGEN_BUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF -DEIGEN_BUILD_DEMOS=OFF
make install
popd

echo -----------------------------------------
echo Install completed
echo -----------------------------------------

# Copy resulting files to project directory
if [[ "${PWD:(-30)}" != "/dependencies/buildfiles/Eigen" ]]; then
	echo "Not in dependencies/buildfiles/Eigen subfolder, can't automatically install files into project folder!"
	exit 2
fi

echo "Installing dependency files..."

rm -rf ../../include/Eigen
rm -rf ../../include/unsupported
mkdir -p ../../include/unsupported
cp -r linux/include/eigen3/Eigen ../../include
cp -r linux/include/eigen3/unsupported/Eigen ../../include/unsupported

echo "Now you can call clean.sh if everything succeeded."
exit 0