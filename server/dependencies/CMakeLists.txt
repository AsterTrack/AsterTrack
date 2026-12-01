cmake_minimum_required(VERSION 3.21)

# Will not work in docker build without superuser privileges
set(CMAKE_EXPORT_NO_PACKAGE_REGISTRY ON)
set(CMAKE_EXPORT_PACKAGE_REGISTRY OFF)

# ========================================
# Eigen (header-only)
# ========================================
set(EIGEN_BUILD_CMAKE_PACKAGE ON CACHE BOOL "" FORCE)
set(EIGEN_BUILD_BLAS OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_LAPACK OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_DEMOS OFF CACHE BOOL "" FORCE)
add_subdirectory(
	"${CMAKE_CURRENT_SOURCE_DIR}/eigen"
	"${CMAKE_CURRENT_BINARY_DIR}/eigen"
	EXCLUDE_FROM_ALL
)

# ========================================
# GLFW (static library)
# ========================================
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
add_subdirectory(
	"${CMAKE_CURRENT_SOURCE_DIR}/glfw"
	"${CMAKE_CURRENT_BINARY_DIR}/glfw"
	EXCLUDE_FROM_ALL
)

# ========================================
# VRPN (static libraries: quat, vrpn)
# ========================================
set(VRPN_INSTALL ON CACHE BOOL "" FORCE)
set(VRPN_USE_STD_CHRONO ON CACHE BOOL "" FORCE)
set(VRPN_BUILD_SERVER_LIBRARY OFF CACHE BOOL "" FORCE)
set(VRPN_BUILD_CLIENT_LIBRARY ON CACHE BOOL "" FORCE)
add_subdirectory(
	"${CMAKE_CURRENT_SOURCE_DIR}/vrpn"
	"${CMAKE_CURRENT_BINARY_DIR}/vrpn"
	EXCLUDE_FROM_ALL
)

# Expose VRPN include paths to dependent targets
target_include_directories(vrpn INTERFACE
	"${CMAKE_CURRENT_SOURCE_DIR}/vrpn"
	"${CMAKE_CURRENT_BINARY_DIR}"
)
target_include_directories(quat INTERFACE
	"${CMAKE_CURRENT_SOURCE_DIR}/vrpn/quat")


# ========================================
# Ceres (static library + abseil-cpp)
# ========================================

# Lower minimum to actually intended, not arbitrary Ubuntu 24.04 baseline
# Needs to compile on Debian 12
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/ceres/CMakeLists.txt" CERES_CMAKE)
string(FIND "${CERES_CMAKE}" "cmake_minimum_required(VERSION 3.28...4.4)" faultyVersion)
string(FIND "${CERES_CMAKE}" "cmake_minimum_required(VERSION 3.24...4.4)" correctVersion)
if(${faultyVersion} EQUAL -1 AND ${correctVersion} EQUAL -1)
    message(FATAL_ERROR "Patch for ceres faulty minimum cmake version needs an update!")
endif()
string(REPLACE
    "cmake_minimum_required(VERSION 3.28...4.4)"
    "cmake_minimum_required(VERSION 3.24...4.4)"
    CERES_CMAKE "${CERES_CMAKE}"
)
file(WRITE "${CMAKE_CURRENT_SOURCE_DIR}/ceres/CMakeLists.txt" "${CERES_CMAKE}")

# Replace non-standard MSVC runtime set
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/ceres/third_party/abseil-cpp/CMakeLists.txt" ABSEIL_CMAKE)
string(REPLACE
    "set(CMAKE_MSVC_RUNTIME_LIBRARY \"MultiThreaded$<$<CONFIG:Debug>:Debug>\")"
    "#Nope" ABSEIL_CMAKE "${ABSEIL_CMAKE}")
string(REPLACE
    "set(CMAKE_MSVC_RUNTIME_LIBRARY \"MultiThreaded$<$<CONFIG:Debug>:Debug>DLL\")"
    "#Nope" ABSEIL_CMAKE "${ABSEIL_CMAKE}")
string(FIND "${ABSEIL_CMAKE}" "set(CMAKE_MSVC_RUNTIME_LIBRARY" runtimeOverride)
if(NOT ${runtimeOverride} EQUAL -1)
    message(FATAL_ERROR "Patch for abseil non-standard MSVC runtime override failed to apply, may need an update!")
endif()
file(WRITE "${CMAKE_CURRENT_SOURCE_DIR}/ceres/third_party/abseil-cpp/CMakeLists.txt" "${ABSEIL_CMAKE}")

# Disable, as they take long to compile and we don't currently use schur anyway
set(WITH_SCHUR_SPECIALIZATIONS OFF CACHE BOOL "" FORCE)

# Explicitly specify as CMake Package Registry is disabled
set(Eigen3_DIR "${CMAKE_CURRENT_BINARY_DIR}/eigen")

add_subdirectory(
	"${CMAKE_CURRENT_SOURCE_DIR}/ceres"
	"${CMAKE_CURRENT_BINARY_DIR}/ceres"
	EXCLUDE_FROM_ALL
)

# ========================================
# libusb (static library)
# ========================================

# libusb doesn't ship a CMakeLists.txt, so copy in our own
configure_file(
	"${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.libusb.txt"
	"${CMAKE_CURRENT_SOURCE_DIR}/libusb/CMakeLists.txt"
	COPYONLY
)
add_subdirectory(
	"${CMAKE_CURRENT_SOURCE_DIR}/libusb"
	"${CMAKE_CURRENT_BINARY_DIR}/libusb"
	EXCLUDE_FROM_ALL
)
