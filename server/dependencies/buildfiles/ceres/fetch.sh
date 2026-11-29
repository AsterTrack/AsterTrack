#!/usr/bin/env bash

# Ceres latest master (since 2.2.0 is very old and doesn't work with our Eigen version)
FETCH_URL=https://github.com/ceres-solver/ceres-solver.git
FETCH_COMMIT=d7ccdac35651fa38cdd6980b13fa877a460d7f0d
FETCH_VERSION=d7ccdac
FETCH_NAME=ceres

if [[ -f "source/srcversion" ]]; then
	if [[ $(cat source/srcversion) != $FETCH_VERSION ]]; then
		rm "source/srcversion"
	fi
fi

if [[ ! -f "source/srcversion" ]]; then

	if [[ -d "source" ]]; then
		rm -r source
	fi

	echo Cloning $FETCH_NAME $FETCH_VERSION repository
	git clone --branch=master --recurse-submodules $FETCH_URL source
	if [[ $? -ne 0 ]]; then
		echo Failed to download source!
		rm -r source
		exit 1
	fi
	pushd source
	git checkout $FETCH_COMMIT
	if [[ $? -ne 0 ]]; then
		echo Failed to checkout commit $FETCH_COMMIT!
		rm -r source
		exit 1
	fi
	popd

	# Don't want the repo, just the tree with submodules
	rm -r source/.git

	echo $FETCH_VERSION > source/srcversion
	echo Done downloading $FETCH_NAME $FETCH_VERSION!
fi