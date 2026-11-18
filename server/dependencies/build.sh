#!/usr/bin/env bash

# Select release or debug mode
MODE="$(echo $1 | tr '[:upper:]' '[:lower:]')"
STDLIB=
if [[ $MODE == "sanitize-thread" ]]; then
	echo "Make sure to clean dependency build files before switching between sanitized and non-sanitized builds!"
	export CFLAGS="$CFLAGS -fsanitize=thread"
	export CXXFLAGS="$CXXFLAGS -fsanitize=thread"
elif [[ $MODE == "sanitize-address" ]]; then
	echo "Make sure to clean dependency build files before switching between sanitized and non-sanitized builds!"
	export CFLAGS="$CFLAGS-fsanitize=address"
	export CXXFLAGS="$CXXFLAGS -fsanitize=address"
elif [[ $MODE == "docker-release" ]]; then
	STDLIB=libcpp
fi

set -e

DEPENDENCIES="Eigen glfw libusb vrpn ceres"
for DEP in $DEPENDENCIES; do
	pushd buildfiles/$DEP > /dev/null
	echo "====================================================================="
	echo "Downloading, building and installing $DEP..."
	./fetch.sh
	if [[ -f "build.sh" ]]; then
		./build.sh $STDLIB
	fi
	popd > /dev/null
done

if [[ $MODE == "sanitize-thread" ]]; then
	echo "Make sure to clean dependency build files before switching between sanitized and non-sanitized builds!"
elif [[ $MODE == "sanitize-address" ]]; then
	echo "Make sure to clean dependency build files before switching between sanitized and non-sanitized builds!"
fi