@echo off & SETLOCAL ENABLEEXTENSIONS ENABLEDELAYEDEXPANSION

:: Make sure source directory is valid
set SRC_PATH=source
if not exist "%SRC_PATH%" (
	echo %SRC_PATH% does not exist!
	exit /B
)

if not exist win md win

echo -----------------------------------------
echo Installing Eigen
echo -----------------------------------------

:: Building Eigen is truly laughable, but ceres needs the Eigen3Config.cmake for cmake to accept eigen as a valid existence...
pushd win
cmake ../%SRC_PATH% -DCMAKE_INSTALL_PREFIX=../win -G "NMake Makefiles" ^
	-DEIGEN_BUILD_CMAKE_PACKAGE=ON ^
	-DEIGEN_BUILD_BLAS=OFF -DEIGEN_BUILD_LAPACK=OFF ^
    -DEIGEN_BUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF -DEIGEN_BUILD_DEMOS=OFF
:: -DCMAKE_VERBOSE_MAKEFILE=ON
nmake install
popd

echo -----------------------------------------
echo Install completed
echo -----------------------------------------

:: Copy resulting files to project directory
if "%CD:~-30%" neq "\dependencies\buildfiles\Eigen" (
	echo Not in dependencies\buildfiles\Eigen subfolder, can't automatically install files into project folder!
	exit /B
)

echo Installing dependency files...
if not exist ..\..\include\Eigen md ..\..\include\Eigen
robocopy win\include\eigen3\Eigen ..\..\include\Eigen\ /E /NFL /NDL /NJH /NJS /MIR
if not exist ..\..\include\unsupported\Eigen md ..\..\include\unsupported\Eigen
robocopy win\include\eigen3\unsupported\Eigen ..\..\include\unsupported\Eigen\ /E /NFL /NDL /NJH /NJS /MIR
