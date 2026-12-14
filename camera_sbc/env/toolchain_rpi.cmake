# Else we can't include the checks below, as try_compile will not have them defined
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES SYSROOT_PATH TOOLCHAIN_PATH)

if(NOT DEFINED SYSROOT_PATH)
	message(FATAL_ERROR "Set SYSROOT_PATH variable!")
endif()
if(NOT DEFINED TOOLCHAIN_PATH)
	message(FATAL_ERROR "Set TOOLCHAIN_PATH variable!")
endif()

message(STATUS "Using SYSROOT_PATH ${SYSROOT_PATH}!")
message(STATUS "Using TOOLCHAIN_PATH ${TOOLCHAIN_PATH}!")

# Setup crosscompilation for sysroot
set(CMAKE_CROSSCOMPILING TRUE)
set(CMAKE_SYSROOT "${SYSROOT_PATH}")

# Define name of the target system
set(CMAKE_SYSTEM_NAME "Linux")
set(CMAKE_SYSTEM_PROCESSOR arm)

# Define the compiler
set(TOOLCHAIN_HOST "arm-linux-gnueabihf")
set(CMAKE_C_COMPILER "${TOOLCHAIN_HOST}-gcc")
set(CMAKE_CXX_COMPILER "${TOOLCHAIN_HOST}-g++")

# Could add flags here
set(CMAKE_C_FLAGS_INIT "")
set(CMAKE_CXX_FLAGS_INIT "")

# Search for programs in the host directories
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
# Search libraries and headers in the sysroot
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
