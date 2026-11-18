@echo off & SETLOCAL ENABLEEXTENSIONS ENABLEDELAYEDEXPANSION

:: Ceres latest master (since 2.2.0 is very old and doesn't work with our Eigen version)
set FETCH_URL=https://github.com/ceres-solver/ceres-solver.git
set FETCH_COMMIT=d21667536250ac4099da776ff2d06b3562f4519a
set FETCH_VERSION=d216675
set FETCH_NAME=ceres

if exist "source\srcversion" (
	set /p SRC_VERSION=<"source\srcversion"
	if not "!SRC_VERSION!"=="%FETCH_VERSION%" (
		del "source\srcversion"
	)
)

if not exist "source\srcversion" (

	if exist "source" rd /s /q "source"

	echo Cloning %FETCH_NAME% %FETCH_VERSION% repository
	git clone --branch=master --recurse-submodules %FETCH_URL% source
	if not exist "source" (
		echo Failed to download source!
		exit /B
	)
	pushd source
	git checkout %FETCH_COMMIT%
	popd

	# Don't want the repo, just the tree with submodules
	rd /s /q "source/.git"

	(echo %FETCH_VERSION%) > source/srcversion
	echo Done downloading %FETCH_NAME% %FETCH_VERSION%!
)