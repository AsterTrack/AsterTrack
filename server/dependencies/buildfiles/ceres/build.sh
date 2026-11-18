#!/usr/bin/env bash

# Make sure source directory is valid
SRC_PATH=source
if [[ ! -d "$SRC_PATH" ]]; then
	echo "$SRC_PATH does not exist!"
	exit 1
fi

STDLIB=$1

build_with_stl () {
	STL=$1
	COMPILER=$2
	C_FLAGS=$3
	L_FLAGS=$4

	# Create temporary directories
	rm -r linux/$STL/install
	mkdir -p linux/$STL/install
	mkdir -p linux/$STL/build

	echo -----------------------------------------
	echo Building ceres for $STL
	echo -----------------------------------------

	pushd linux/$STL/build
	cmake ../../../$SRC_PATH \
		-DCMAKE_BUILD_TYPE=Release \
		-DCMAKE_INSTALL_PREFIX=../install \
		-DCMAKE_CXX_COMPILER="$COMPILER" \
		-DCMAKE_CXX_FLAGS="$C_FLAGS -std=c++17 -DEIGEN_MPL2_ONLY \
			-DEIGEN_NO_AUTOMATIC_RESIZING -DEIGEN_INITIALIZE_MATRICES_BY_NAN \
			-DEIGEN_MALLOC_ALREADY_ALIGNED=0 -DEIGEN_MAX_ALIGN_BYTES=32" \
		-DCMAKE_EXE_LINKER_FLAGS="$L_FLAGS" \
		-DEigen3_ROOT=../../../../Eigen/linux \
		-DBUILD_BENCHMARKS=OFF -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF \
		-DWITH_CUDA=OFF -DWITH_CUDSS=OFF -DWITH_LAPACK=OFF -DWITH_SUITESPARSE=OFF
	make -j4 ceres
	make install
	popd

	echo -----------------------------------------
	echo Build for $STL completed
	echo -----------------------------------------

	# Ensure both use the same name, not differenciated later
	if [[ -f linux/$STL/install/lib/libceres-debug.a ]]; then
		cp linux/$STL/install/lib/libceres-debug.a linux/$STL/install/lib/libceres.a
	fi

	# Try to verify output
	if [[ ! -f "linux/$STL/install/lib/libceres.a" ]]; then
		echo "Build failed - linux/$STL/install/lib/libceres.a does not exist!"
		exit 3
	fi

	( # Consolidate all the libabsl (abseil-cpp) libraries into one static library
		echo "CREATE linux/$STL/install/lib/libabsl.a"
		for lib in linux/$STL/install/lib/libabsl_*.a; do
			echo "ADDLIB $lib"
		done
		echo "SAVE"
		echo "END"
	) | ar -M
}

if [[ $STDLIB == "libcpp" ]]; then
	build_with_stl "libcpp" "clang++" "-stdlib=libc++" "-lc++ -lc++abi"
elif [[ $STDLIB == "libstdcpp" ]]; then
	build_with_stl "libstdcpp" "clang++" "" "-lstdc++"
else
	build_with_stl "libcpp" "clang++" "-stdlib=libc++" "-lc++ -lc++abi"
	build_with_stl "libstdcpp" "clang++" "" "-lstdc++"
fi

# Copy resulting files to project directory
if [[ "${PWD:(-30)}" != "/dependencies/buildfiles/ceres" ]]; then
	echo "Not in dependencies/buildfiles/ceres subfolder, can't automatically install files into project folder!"
	exit 4
fi

echo "Installing dependency files..."

rm -r ../../include/ceres
rm -r ../../include/absl
mkdir -p ../../include

install_with_stl () {
	STL=$1
	rm -r ../../lib/linux/$STL
	mkdir -p ../../lib/linux/$STL
	cp linux/$STL/install/lib/libceres.a ../../lib/linux/$STL
	cp linux/$STL/install/lib/libabsl.a ../../lib/linux/$STL
}
if [[ $STDLIB == "libcpp" ]]; then
	install_with_stl "libcpp"
elif [[ $STDLIB == "libstdcpp" ]]; then
	install_with_stl "libstdcpp"
else
	install_with_stl "libcpp"
	install_with_stl "libstdcpp"
	STDLIB="libcpp"
fi
cp -r linux/$STDLIB/install/include/ceres ../../include/
cp -r linux/$STDLIB/install/include/absl ../../include/

echo "Now you can call clean.sh if everything succeeded."