@echo off & SETLOCAL ENABLEEXTENSIONS ENABLEDELAYEDEXPANSION

:: Make sure we have the environment variables necessary to build
if NOT "%VSCMD_ARG_TGT_ARCH%" == "x64" (
	echo Please use the x64 Native Tools Command Prompt for vcvars64 environment!
	exit /B
)

:: Make sure source directory is valid
set SRC_PATH=source
if not exist "%SRC_PATH%" (
	echo %SRC_PATH% does not exist!
	exit /B
)

:: Select release or debug mode
set MODE=%1
if "%MODE%"=="" (
	set MODE=release
) else (
	if NOT "%MODE%"=="release" (
		if NOT "%MODE%" == "debug" (
			echo Invalid mode %MODE%, expecting 'release' or 'debug'
			exit /B
		)
	)
)

if not exist win\%MODE% md win\%MODE%

echo -----------------------------------------
echo Building ceres
echo -----------------------------------------

if "%MODE%"=="debug" (
	set CRT=MultiThreadedDebug
) else (
	set CRT=MultiThreaded
)

pushd win\%MODE%
cmake ..\..\%SRC_PATH% -G "NMake Makefiles" ^
	-DCMAKE_MSVC_RUNTIME_LIBRARY=%CRT% -DABSL_MSVC_STATIC_RUNTIME=ON ^
	-DCMAKE_BUILD_TYPE=%MODE% ^
	-DCMAKE_INSTALL_PREFIX=../install ^
	-DCMAKE_CXX_FLAGS="-std=c++17 -DEIGEN_MPL2_ONLY -DEIGEN_NO_AUTOMATIC_RESIZING -DEIGEN_INITIALIZE_MATRICES_BY_NAN -DEIGEN_MALLOC_ALREADY_ALIGNED=0" ^
	-DEigen3_ROOT=../../../../Eigen/win ^
	-DBUILD_BENCHMARKS=OFF -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF ^
	-DWITH_CUDA=OFF -DWITH_CUDSS=OFF -DWITH_LAPACK=OFF -DWITH_SUITESPARSE=OFF
:: -DCMAKE_VERBOSE_MAKEFILE=ON
nmake ceres
nmake install
popd

echo -----------------------------------------
echo Build completed
echo -----------------------------------------

:: Ensure both use the same name, not differenciated later
if exist win\%MODE%\lib\ceres-debug.lib (
	copy win\%MODE%\lib\ceres-debug.lib win\%MODE%\lib\ceres.lib
)

:: Try to verify output
if not exist win\%MODE%\lib\ceres.lib (
	echo Build failed - win\%MODE%\lib\ceres.lib does not exist!
	exit /B
)

LIB.EXE /OUT:win\%MODE%\lib\absl.lib /NOLOGO /IGNORE:4006 win\%MODE%\lib\absl_*.lib

:: Copy resulting files to project directory
if "%CD:~-30%" neq "\dependencies\buildfiles\ceres" (
	echo Not in dependencies\buildfiles\ceres subfolder, can't automatically install files into project folder!
	exit /B
)

echo Installing dependency files...
if not exist ..\..\include md ..\..\include
robocopy win\install\include ..\..\include /E /NFL /NDL /NJH /NJS
if not exist ..\..\lib\win md ..\..\lib\win
if not exist ..\..\lib\win\%MODE% md ..\..\lib\win\%MODE%
copy win\%MODE%\lib\ceres.lib ..\..\lib\win\%MODE%
copy win\%MODE%\lib\absl.lib ..\..\lib\win\%MODE%

echo Now you can call clean.bat if everything succeeded.