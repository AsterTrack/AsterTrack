#!/usr/bin/env bash

MODE="$(echo $1 | tr '[:upper:]' '[:lower:]')"
if [[ $MODE == build ]]; then
	echo Cleaning linux installs
	rm -r linux
else
	echo Cleaning all installs and sources
	rm -r win
	rm -r linux
	rm -r source
fi