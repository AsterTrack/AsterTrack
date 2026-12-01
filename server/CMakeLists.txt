cmake_minimum_required(VERSION 3.21)

# ========================================
# Toolchain Validation & Defaults
# ========================================

if(WIN32)

	set(VALID_CONFIGS "MSVC")
	set(VALID_TYPES "Release"
		"Debug_Fast" "Debug" "Verify")

	set(BUILD_CONFIG "MSVC" CACHE STRING "Build configuration (compiler/toolchain)" FORCE)

else()
	set(VALID_CONFIGS "Clang_LibC" "Clang_LibC_Static" "Clang_StdCpp" "GCC")
	set(VALID_TYPES "Release" "Release_Native"
		"Debug_Fast" "Debug" "Verify_Fast"
		"Verify_Extensive_Fast" "Verify_Extensive_Debug"
		"Sanitize_Thread" "Sanitize_Memory")

	set(BUILD_CONFIG "Clang_LibC" CACHE STRING "Build configuration (compiler/toolchain)")
endif()

list(FIND VALID_CONFIGS "${BUILD_CONFIG}" index)
if(index EQUAL -1)
	message(FATAL_ERROR "BUILD_CONFIG '${BUILD_CONFIG}' is invalid:\n  ${VALID_CONFIGS}")
endif()

set(CMAKE_CONFIGURATION_TYPES ${VALID_TYPES} CACHE STRING "" FORCE)

if(NOT GENERATOR_IS_MULTI_CONFIG AND NOT DEFINED CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE "Debug_Fast" CACHE STRING "" FORCE)
endif()


# ========================================
# Toolchain Configuration (Compiler + STL)
# ========================================

if(BUILD_CONFIG STREQUAL "Clang_LibC")
	# clang compiler
	set(STDLIB			"libcpp")
	set(STDLIB_FLAGS	"-stdlib=libc++ -fopenmp=libomp -Wno-gcc-compat")
	set(LSTD_FLAGS		"-fuse-ld=lld -lc++ -lc++abi -fopenmp=libomp --rtlib=platform --unwindlib=platform")
	set(LTO				"-flto=thin")
	set(CMAKE_C_COMPILER	"clang"		CACHE STRING "")
	set(CMAKE_CXX_COMPILER	"clang++"	CACHE STRING "")

elseif(BUILD_CONFIG STREQUAL "Clang_LibC_Static")
	# clang libraries (libc++ + libomp)
	set(STDLIB			"libcpp")
	set(STDLIB_FLAGS	"-stdlib=libc++ -fopenmp=libomp -Wno-gcc-compat")
	set(LSTD_FLAGS		"-fuse-ld=lld -Wl,-Bstatic -lc++ -lc++abi -Wl,-Bdynamic -static-libgcc -static-libstdc++ -fopenmp=libomp -static-openmp --rtlib=compiler-rt --unwindlib=libunwind")
	set(LTO				"-flto=thin")
	set(CMAKE_C_COMPILER	"clang"		CACHE STRING "")
	set(CMAKE_CXX_COMPILER	"clang++"	CACHE STRING "")

elseif(BUILD_CONFIG STREQUAL "Clang_StdCpp")
	# gnu library (libstdc++) but using clangs libomp (libgomp config stopped working)
	set(STDLIB			"libstdcpp")
	set(STDLIB_FLAGS	"-stdlib=libstdc++ -fopenmp=libomp -Wno-gcc-compat")
	set(LSTD_FLAGS		"-fuse-ld=lld -lstdc++ -fopenmp=libomp --rtlib=libgcc --unwindlib=libgcc -latomic")
	set(LTO				"-flto=thin")
	set(CMAKE_C_COMPILER	"clang"		CACHE STRING "")
	set(CMAKE_CXX_COMPILER	"clang++"	CACHE STRING "")

elseif(BUILD_CONFIG STREQUAL "GCC")
	# gnu libraries (libstdc++ + libgomp)
	set(STDLIB			"libstdcpp")
	set(STDLIB_FLAGS	"-fopenmp -Wno-virtual-move-assign -Wno-var-tracking-assignments")
	set(LSTD_FLAGS		"-fopenmp -latomic")
	set(LTO				"-flto=auto")
	# GCC >= 14 needs -lstdc++exp
	if(CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 14.0)
		set(LSTD_FLAGS "${LSTD_FLAGS} -lstdc++exp")
	else()
		set(LSTD_FLAGS "${LSTD_FLAGS} -lstdc++")
	endif()
	set(CMAKE_C_COMPILER	"gcc"		CACHE STRING "")
	set(CMAKE_CXX_COMPILER	"g++"		CACHE STRING "")

elseif(BUILD_CONFIG STREQUAL "MSVC")
	set(LSTD_FLAGS "-DEBUG") # Always generate .pdb with debug info

else()
	message(FATAL_ERROR "BUILD_CONFIG '${BUILD_CONFIG}' is invalid:\n  ${VALID_CONFIGS}")
endif()

if(CMAKE_BUILD_TYPE STREQUAL "Release" OR CMAKE_BUILD_TYPE STREQUAL "Release_Native")
	set(STDLIB_FLAGS "${STDLIB_FLAGS} ${LTO}")
	set(LSTD_FLAGS "${LSTD_FLAGS} ${LTO}")
endif()

# Prevent CMake from messing with flags and remove from cache
foreach(type C CXX EXE_LINKER SHARED_LINKER MODULE_LINKER)
	foreach(mode FLAGS FLAGS_RELEASE FLAGS_DEBUG)
		unset(CMAKE_${type}_${mode}_INIT CACHE)
		set(CMAKE_${type}_${mode}_INIT "")
	endforeach()
endforeach()
set(CMAKE_C_FLAGS_INIT				"")
set(CMAKE_CXX_FLAGS_INIT			${STDLIB_FLAGS})
set(CMAKE_EXE_LINKER_FLAGS_INIT		${LSTD_FLAGS})
set(CMAKE_SHARED_LINKER_FLAGS_INIT	${LSTD_FLAGS})
set(CMAKE_MODULE_LINKER_FLAGS_INIT	${LSTD_FLAGS})

project(AsterTrack)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set_property(CACHE BUILD_CONFIG PROPERTY STRINGS ${VALID_CONFIGS})

set(WORKING_BUILD_DIR "" CACHE STRING "Create symlinks to binaries, debug files and compile_commands.json in this working directory.")


# ========================================
# Project Sources
# ========================================

set(SERVER
	app.cpp config.cpp version.cpp
	server/server.cpp server/server_device.cpp server/server_sideline.cpp
	sideline/simulation.cpp sideline/recording.cpp
	comm/usb.cpp comm/protocol_packet.cpp comm/streaming.cpp
	comm/wireless_server.cpp
	device/tracking_controller.cpp device/tracking_camera.cpp device/wireless_cameras.cpp
	device/parsing.cpp device/camera_firmware.cpp device/controller_firmware.cpp
	io/integrations.cpp io/vmc.cpp io/vrpn.cpp io/vrpn_imu.cpp io/c3d.cpp io/fasttrack.cpp
	imu/trackerAsterTrack.cpp imu/trackerSlimeVR.cpp imu/remoteIMU.cpp
	pipeline/pipeline.cpp pipeline/pipeline_tracking.cpp
	pipeline/pipeline_calibration_point.cpp pipeline/pipeline_calibration_target.cpp
	calib/obs_data.cpp calib/optimisation.cpp
	calib_point/calibration_room.cpp calib_point/reconstruction.cpp
	calib_point/reconstruction_tools.cpp calib_point/reconstruction_recovery.cpp calib_point/reconstruction_stratification.cpp
	calib_target/reconstruction.cpp calib_target/aquisition.cpp calib_target/assembly.cpp
	point/sequence_data.cpp point/sequences2D.cpp point/triangulation.cpp
	target/target.cpp target/detection2D.cpp target/detection3D.cpp target/tracking2D.cpp
	tracking/cluster.cpp tracking/tracking.cpp tracking/inertial.cpp tracking/virtual.cpp
	util/impl.cpp
)

set(SERVER_SHARED
	blob/report.cpp
	util/timesync.cpp
	util/image.cpp
	hash/crc32.cpp
	hash/sha256.cpp
	comm/serial.cpp
	comm/protocol_stream.cpp
)

set(SERVER_DEP
	recursive_shared_mutex/recursive_shared_mutex.cpp
	poselib/p3p_ding.cpp dbscan/dbscan.cpp
	oscpack/OscTypes.cpp oscpack/OscOutboundPacketStream.cpp
	oscpack/OscReceivedElements.cpp oscpack/OscPrintReceivedElements.cpp
	ezc3d/src/ezc3d.cpp ezc3d/src/Header.cpp ezc3d/src/Data.cpp ezc3d/src/DataStartInfo.cpp
	ezc3d/src/Frame.cpp ezc3d/src/Group.cpp ezc3d/src/Parameter.cpp ezc3d/src/Parameters.cpp
	ezc3d/src/Point.cpp ezc3d/src/Points.cpp ezc3d/src/PointsInfo.cpp
	ezc3d/src/Analogs.cpp ezc3d/src/AnalogsInfo.cpp ezc3d/src/AnalogsSubframe.cpp ezc3d/src/Channel.cpp
	ezc3d/src/Rotation.cpp ezc3d/src/Rotations.cpp ezc3d/src/RotationsInfo.cpp ezc3d/src/RotationsSubframe.cpp
	ezc3d/src/math/Matrix.cpp ezc3d/src/math/Vector3d.cpp ezc3d/src/math/Vector6d.cpp
	ezc3d/src/math/Matrix33.cpp ezc3d/src/math/Matrix44.cpp ezc3d/src/math/Matrix66.cpp
	miniz/miniz.c
)

set(INTERFACE
	ui/ui.cpp ui/menu.cpp
	ui/pipeline.cpp ui/control.cpp
	ui/pipeline_calibration_point.cpp ui/pipeline_calibration_target.cpp
	ui/insights.cpp ui/logging.cpp
	ui/devices.cpp ui/wireless.cpp ui/cameraSettings.cpp
	ui/parameters/sequence2D.cpp ui/parameters/calibration_point.cpp
	ui/parameters/calibration_target.cpp
	ui/parameters/tracking.cpp ui/parameters/pipeline.cpp ui/parameters/simulation.cpp
	ui/trackers.cpp ui/integrations.cpp
	ui/tools/lens_selection.cpp ui/tools/testing.cpp ui/tools/production.cpp
	ui/cameraPanels.cpp ui/cameraView.cpp ui/view3D.cpp ui/visSettings.cpp
	ui/system/state.cpp ui/system/visGeneral.cpp ui/system/visTarget.cpp ui/system/visInteract.cpp
	ui/gl/visualisation.cpp ui/gl/sharedGL.cpp
	ui/gl/mesh.cpp ui/gl/shader.cpp
	ui/imgui/imgui_custom.cpp ui/imgui/imgui_onDemand.cpp
	ui/util/nfd.cpp
	emulation/detection.cpp emulation/integration.cpp
)

set(INTERFACE_SHARED
	blob/blob.cpp
)

set(INTERFACE_DEP
	imgui/imgui.cpp imgui/imgui_draw.cpp
	imgui/imgui_widgets.cpp imgui/imgui_tables.cpp
	imgui/backends/imgui_impl_glfw.cpp imgui/backends/imgui_impl_opengl3.cpp
	imgui/misc/cpp/imgui_stdlib.cpp
	imgui/imgui_demo.cpp
	imguizmo/ImSequencer.cpp
	implot/implot.cpp implot/implot_items.cpp implot/implot_demo.cpp
	GL/glew.c
	stb/stb_image.c
)

# Server sources
set(SOURCES_SERVER "")
foreach(it ${SERVER})
	list(APPEND SOURCES_SERVER "${PROJECT_SOURCE_DIR}/source/${it}")
endforeach()
foreach(it ${SERVER_SHARED})
	list(APPEND SOURCES_SERVER "${PROJECT_SOURCE_DIR}/../shared/${it}")
endforeach()
foreach(it ${SERVER_DEP})
	list(APPEND SOURCES_SERVER "${PROJECT_SOURCE_DIR}/dependencies/sources/${it}")
endforeach()

# Interface sources
set(SOURCES_INTERFACE "")
foreach(it ${INTERFACE})
	list(APPEND SOURCES_INTERFACE "${PROJECT_SOURCE_DIR}/source/${it}")
endforeach()
foreach(it ${INTERFACE_SHARED})
	list(APPEND SOURCES_INTERFACE "${PROJECT_SOURCE_DIR}/../shared/${it}")
endforeach()
foreach(it ${INTERFACE_DEP})
	list(APPEND SOURCES_INTERFACE "${PROJECT_SOURCE_DIR}/dependencies/sources/${it}")
endforeach()


# ========================================
# Project Configuration
# ========================================

set(COMMON_DEFINES
	GLEW_STATIC
	EIGEN_MPL2_ONLY
	EIGEN_NO_AUTOMATIC_RESIZING
	EIGEN_INITIALIZE_MATRICES_BY_NAN
	BLOB_EMULATION
)

set(COMMON_INCLUDES
	"${PROJECT_SOURCE_DIR}/source"
	"${PROJECT_SOURCE_DIR}/../shared"
	"${PROJECT_SOURCE_DIR}/dependencies/sources")

add_custom_target(
	recompile_info
	COMMAND ${CMAKE_COMMAND} -E touch "${PROJECT_SOURCE_DIR}/source/version.cpp"
)

if(MSVC)

	# ===========================================================================
	# Windows (MSVC)
	# ===========================================================================

	# Select CRT explicitly
	set(USE_REL_CRT "$<CONFIG:Release,ASan>")
	set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<NOT:${USE_REL_CRT}>:Debug>")
	set(SUPPRESS_REL_CRT "-NODEFAULTLIB:libcmt.lib") # Required for prebuilt libturbojpeg binary

	set(CMAKE_C_FLAGS_RELEASE "-Zi -O2 -DNDEBUG")
	set(CMAKE_CXX_FLAGS_RELEASE "-Zi -O2 -DNDEBUG -DEIGEN_NO_DEBUG -DPERF=3")
	set(CMAKE_EXE_LINKER_FLAGS_RELEASE "-OPT:REF,ICF")
	set(CMAKE_SHARED_LINKER_FLAGS_RELEASE "-OPT:REF,ICF")

	set(CMAKE_C_FLAGS_DEBUG_FAST "-Zi -O2")
	set(CMAKE_CXX_FLAGS_DEBUG_FAST "-Zi -O2 -DPERF=2 -DLOG_MAX_LEVEL_DEFAULT=LTrace")
	set(CMAKE_EXE_LINKER_FLAGS_DEBUG_FAST "${SUPPRESS_REL_CRT}")
	set(CMAKE_SHARED_LINKER_FLAGS_DEBUG_FAST "${SUPPRESS_REL_CRT}")

	set(CMAKE_C_FLAGS_DEBUG "-Zi -Od")
	set(CMAKE_CXX_FLAGS_DEBUG "-Zi -Od -DPERF=1 -DLOG_MAX_LEVEL_DEFAULT=LTrace")
	set(CMAKE_EXE_LINKER_FLAGS_DEBUG "${SUPPRESS_REL_CRT}")
	set(CMAKE_SHARED_LINKER_FLAGS_DEBUG "${SUPPRESS_REL_CRT}")

	set(CMAKE_C_FLAGS_VERIFY "-Zi -RTCsu")
	set(CMAKE_CXX_FLAGS_VERIFY "-Zi -RTCsu -DPERF=1 -DLOG_MAX_LEVEL_DEFAULT=LTrace")
	set(CMAKE_EXE_LINKER_FLAGS_VERIFY "${SUPPRESS_REL_CRT}")
	set(CMAKE_SHARED_LINKER_FLAGS_VERIFY "${SUPPRESS_REL_CRT}")

	# Does not work, perhaps because of OpenMP. Disabled (not in VALID_TYPES)
	set(CMAKE_C_FLAGS_ASAN "-Zi -O2 -fsanitize=address")
	set(CMAKE_CXX_FLAGS_ASAN "-Zi -O2 -fsanitize=address -DPERF=2 -DLOG_MAX_LEVEL_DEFAULT=LTrace")
	set(CMAKE_EXE_LINKER_FLAGS_ASAN "")
	set(CMAKE_SHARED_LINKER_FLAGS_ASAN "")

	add_subdirectory(dependencies)

	find_package(libjpeg-turbo CONFIG REQUIRED HINTS "C:/libjpeg-turbo64")

	add_executable(astertrack WIN32 ${SOURCES_SERVER} ${SOURCES_INTERFACE})
	target_sources(astertrack PRIVATE
		"${PROJECT_SOURCE_DIR}/dependencies/sources/nativefiledialog-extended/nfd_win.cpp"
		"${PROJECT_SOURCE_DIR}/dependencies/sources/hidapi/windows/hid.c"
		"${PROJECT_SOURCE_DIR}/resources/astertrack.rc"
		"${PROJECT_SOURCE_DIR}/resources/astertrack.manifest")
	target_include_directories(astertrack PRIVATE ${COMMON_INCLUDES}
		"${PROJECT_SOURCE_DIR}/dependencies/sources/imgui")
	target_compile_definitions(astertrack PRIVATE ${COMMON_DEFINES}
		INTERFACE_LINKED
		_CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES _ENABLE_EXTENDED_ALIGNED_STORAGE)
	target_compile_options(astertrack PRIVATE
		-nologo -bigobj -EHsc -W1 -utf-8
		-wd4348 -wd4068
	)
	target_link_options(astertrack PUBLIC -subsystem:windows
		-ENTRY:mainCRTStartup) # re-route GUI entry point to main
	target_link_libraries(astertrack
		Eigen3::Eigen
		Ceres::ceres
		glfw
		vrpn quat
		libusb
		libjpeg-turbo::turbojpeg-static
		opengl32 gdi32 shell32 advapi32 ole32)

	set_property(TARGET astertrack PROPERTY CXX_STANDARD 20)
	set_property(TARGET astertrack PROPERTY CXX_EXTENSIONS OFF)

	add_dependencies(astertrack recompile_info)

	install(TARGETS astertrack DESTINATION .)

else()

	# ===========================================================================
	# Linux (GCC, Clang)
	# ===========================================================================

	if(STDLIB STREQUAL "libcpp")
		set(STDLIB_HARDENING_1 "-D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_FAST")
		set(STDLIB_HARDENING_2 "-D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE")
		set(STDLIB_HARDENING_3 "-D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG")
		set(STDLIB_DEBUGGING "-DLIBCXX_ENABLE_ASSERTIONS=ON" "-D_LIBCPP_ENABLE_THREAD_SAFETY_ANNOTATIONS")
	elseif(STDLIB STREQUAL "libstdcpp")
		set(STDLIB_DEBUGGING "-D_GLIBCXX_DEBUG $<$<CXX_COMPILER_ID:GNU>:-D_GLIBCXX_DEBUG_BACKTRACE>")
	endif()

	set(DISTRIB "-march=x86-64-v3")
	set(NATIVE "-march=native -mtune=native")
	set(SHARED "-g -fno-omit-frame-pointer")

	set(CMAKE_C_FLAGS_RELEASE "${SHARED} ${LTO} ${DISTRIB} -O3 -DNDEBUG")
	set(CMAKE_CXX_FLAGS_RELEASE "${SHARED} ${LTO} ${DISTRIB} -O3 -DNDEBUG -DEIGEN_NO_DEBUG -DPERF=3")
	set(CMAKE_EXE_LINKER_FLAGS_RELEASE "${LTO}")
	set(CMAKE_SHARED_LINKER_FLAGS_RELEASE "${LTO}")
	add_compile_options("$<$<CONFIG:Release>:${STDLIB_HARDENING_1}>")

	set(CMAKE_C_FLAGS_RELEASE_NATIVE "${SHARED} ${LTO} ${NATIVE} -O3 -DNDEBUG")
	set(CMAKE_CXX_FLAGS_RELEASE_NATIVE "${SHARED} ${LTO} ${NATIVE} -O3 -DNDEBUG -DEIGEN_NO_DEBUG PERF=3")
	set(CMAKE_EXE_LINKER_FLAGS_RELEASE_NATIVE "${LTO}")
	set(CMAKE_SHARED_LINKER_FLAGS_RELEASE_NATIVE "${LTO}")
	add_compile_options("$<$<CONFIG:Release_Native>:${STDLIB_HARDENING_1}>")

	set(CMAKE_C_FLAGS_DEBUG_FAST "${SHARED} ${NATIVE} -Og")
	set(CMAKE_CXX_FLAGS_DEBUG_FAST "${SHARED} ${NATIVE} -Og -DPERF=2 -DLOG_MAX_LEVEL_DEFAULT=LTrace")
	set(CMAKE_EXE_LINKER_FLAGS_DEBUG_FAST "")
	set(CMAKE_SHARED_LINKER_FLAGS_DEBUG_FAST "")
	add_compile_options("$<$<CONFIG:Debug_Fast>:${STDLIB_HARDENING_1}>")

	set(CMAKE_C_FLAGS_DEBUG "${SHARED} ${NATIVE} -O0")
	set(CMAKE_CXX_FLAGS_DEBUG "${SHARED} ${NATIVE} -O0 -DPERF=1 -DLOG_MAX_LEVEL_DEFAULT=LTrace")
	set(CMAKE_EXE_LINKER_FLAGS_DEBUG "")
	set(CMAKE_SHARED_LINKER_FLAGS_DEBUG "")
	add_compile_options("$<$<CONFIG:Debug>:${STDLIB_HARDENING_1}>")

	set(SAN_FAST "-fsanitize=address")
	set(CMAKE_C_FLAGS_VERIFY_FAST "${SHARED} ${NATIVE} -O3 ${SAN_FAST}")
	set(CMAKE_CXX_FLAGS_VERIFY_FAST "${SHARED} ${NATIVE} -O3 -DPERF=2 -DLOG_MAX_LEVEL_DEFAULT=LTrace ${SAN_FAST}")
	set(CMAKE_EXE_LINKER_FLAGS_VERIFY_FAST "${SAN_FAST}")
	set(CMAKE_SHARED_LINKER_FLAGS_VERIFY_FAST "${SAN_FAST}")
	add_compile_options("$<$<CONFIG:Verify_Fast>:${STDLIB_HARDENING_2};${STDLIB_DEBUGGING}>")

	set(SAN_EXT "-fsanitize=address -fsanitize=undefined -fno-sanitize=alignment")
	set(CMAKE_C_FLAGS_VERIFY_EXTENSIVE_FAST "${SHARED} ${NATIVE} -O3 ${SAN_EXT}")
	set(CMAKE_CXX_FLAGS_VERIFY_EXTENSIVE_FAST "${SHARED} ${NATIVE} -O3 -DPERF=1 -DLOG_MAX_LEVEL_DEFAULT=LTrace ${SAN_EXT}")
	set(CMAKE_EXE_LINKER_FLAGS_VERIFY_EXTENSIVE_FAST "${SAN_EXT}")
	set(CMAKE_SHARED_LINKER_FLAGS_VERIFY_EXTENSIVE_FAST "${SAN_EXT}")
	add_compile_options("$<$<CONFIG:Verify_Extensive_Fast>:${STDLIB_HARDENING_3};${STDLIB_DEBUGGING}>")

	set(CMAKE_C_FLAGS_VERIFY_EXTENSIVE_DEBUG "${SHARED} ${NATIVE} -O0 ${SAN_EXT}")
	set(CMAKE_CXX_FLAGS_VERIFY_EXTENSIVE_DEBUG "${SHARED} ${NATIVE} -O0 -DPERF=0 -DLOG_MAX_LEVEL_DEFAULT=LTrace ${SAN_EXT}")
	set(CMAKE_EXE_LINKER_FLAGS_VERIFY_EXTENSIVE_DEBUG "${SAN_EXT}")
	set(CMAKE_SHARED_LINKER_FLAGS_VERIFY_EXTENSIVE_DEBUG "${SAN_EXT}")
	add_compile_options("$<$<CONFIG:Verify_Extensive_Debug>:${STDLIB_HARDENING_3};${STDLIB_DEBUGGING}>")

	set(SAN_T "-fsanitize=thread")
	set(CMAKE_C_FLAGS_SANITIZE_THREAD "${SHARED} ${NATIVE} -O3 -DNDEBUG ${SAN_T}")
	set(CMAKE_CXX_FLAGS_SANITIZE_THREAD "${SHARED} ${NATIVE} -O3 -DNDEBUG -DEIGEN_NO_DEBUG -DPERF=1 ${SAN_T}")
	set(CMAKE_EXE_LINKER_FLAGS_SANITIZE_THREAD "${SAN_T}")
	set(CMAKE_SHARED_LINKER_FLAGS_SANITIZE_THREAD "${SAN_T}")
	add_compile_options("$<$<CONFIG:Sanitize_Thread>:${STDLIB_HARDENING_2}>")

	set(SAN_M "-fsanitize=memory")
	set(CMAKE_C_FLAGS_SANITIZE_MEMORY "${SHARED} ${NATIVE} -O1 -DNDEBUG ${SAN_M} -fno-optimize-sibling-calls")
	set(CMAKE_CXX_FLAGS_SANITIZE_MEMORY "${SHARED} ${NATIVE} -O1 -DNDEBUG -DEIGEN_NO_DEBUG -DPERF=1 ${SAN_M} -fno-optimize-sibling-calls")
	set(CMAKE_EXE_LINKER_FLAGS_SANITIZE_MEMORY "${SAN_M}")
	set(CMAKE_SHARED_LINKER_FLAGS_SANITIZE_MEMORY "${SAN_M}")
	add_compile_options("$<$<CONFIG:Sanitize_Memory>:${STDLIB_HARDENING_2}>")

	add_subdirectory(dependencies)

	find_package(PkgConfig REQUIRED)
	pkg_check_modules(DBUS REQUIRED dbus-1)

	set(SERVER_LIBS
		Eigen3::Eigen
		Ceres::ceres
		vrpn quat
		libusb
		turbojpeg
		udev m)

	set(INTERFACE_LIBS
		Eigen3::Eigen
		glfw
		vrpn quat
		${DBUS_LINK_LIBRARIES} GL)

	set(SHARED_OPTIONS
		-ffunction-sections -fpic -mshstk
		-ffp-contract=fast -fno-math-errno -fno-signed-zeros -fno-trapping-math
		$<$<COMPILE_LANGUAGE:CXX>:-Wno-deprecated-enum-enum-conversion -Wno-unknown-attributes>)

	add_executable(astertrack-server ${SOURCES_SERVER})
	set_target_properties(astertrack-server PROPERTIES BUILD_RPATH "$ORIGIN")
	set_target_properties(astertrack-server PROPERTIES INSTALL_RPATH "$ORIGIN")
	target_compile_definitions(astertrack-server PRIVATE ${COMMON_DEFINES})
	target_compile_options(astertrack-server PRIVATE ${SHARED_OPTIONS})
	target_link_libraries(astertrack-server PRIVATE ${SERVER_LIBS})
	target_sources(astertrack-server PRIVATE "${PROJECT_SOURCE_DIR}/dependencies/sources/hidapi/linux/hid.c")
	target_include_directories(astertrack-server PRIVATE ${COMMON_INCLUDES})

	add_library(astertrack-interface MODULE ${SOURCES_INTERFACE})
	set_target_properties(astertrack-interface PROPERTIES PREFIX "") # no libastertrack-interface
	target_compile_definitions(astertrack-interface PRIVATE ${COMMON_DEFINES})
	target_compile_options(astertrack-interface PRIVATE ${SHARED_OPTIONS})
	target_link_libraries(astertrack-interface PRIVATE ${INTERFACE_LIBS})
	target_sources(astertrack-interface PRIVATE "${PROJECT_SOURCE_DIR}/dependencies/sources/nativefiledialog-extended/nfd_portal.cpp")
	target_include_directories(astertrack-interface PRIVATE ${COMMON_INCLUDES}
		"${PROJECT_SOURCE_DIR}/dependencies/sources/imgui"
		${DBUS_INCLUDE_DIRS}
	)

	set_property(TARGET astertrack-server PROPERTY CXX_STANDARD 20)
	set_property(TARGET astertrack-server PROPERTY CXX_EXTENSIONS OFF)
	set_property(TARGET astertrack-interface PROPERTY CXX_STANDARD 20)
	set_property(TARGET astertrack-interface PROPERTY CXX_EXTENSIONS OFF)

	target_link_options(astertrack-server PRIVATE $<$<CONFIG:Release,Release_Native>:-Wl$<COMMA>--gc-sections>)
	target_link_options(astertrack-interface PRIVATE $<$<CONFIG:Release,Release_Native>:-Wl$<COMMA>--gc-sections>)

	add_dependencies(astertrack-server recompile_info)

	# Generate symbols servers should export (instead of all) from symbols interface actually uses
	set(SYMBOL_REGEX ${PROJECT_SOURCE_DIR}/distrib/exclude-library-symbols.regex)
	set(INTERFACE_LIB "${CMAKE_CURRENT_BINARY_DIR}/astertrack-interface.so")
	set(INTERFACE_USED "${CMAKE_CURRENT_BINARY_DIR}/interface_used_symbols.txt")
	set(SERVER_EXPORT "${CMAKE_CURRENT_BINARY_DIR}/server_exported_symbols.list")
	add_custom_command(
		OUTPUT "${SERVER_EXPORT}" "${INTERFACE_USED}"
		COMMAND nm -D --undefined-only --format=posix '${INTERFACE_LIB}' | awk '{print $$1}' | sort -u | grep -Ev -f '${SYMBOL_REGEX}' > ${INTERFACE_USED}
		COMMAND echo '{' > ${SERVER_EXPORT}
		COMMAND sed 's/$$/\;/' '${INTERFACE_USED}' >> ${SERVER_EXPORT}
		COMMAND echo '}\;' >> ${SERVER_EXPORT}
		DEPENDS astertrack-interface
	)

	# Only enable this step for Release where LTO can make use of it
	# In Debug, allow a newly build interface to link to new symbols 
	set(EXPLICIT "$<CONFIG:Release,Release_Native>")
	add_custom_target(server_exported_symbols DEPENDS "$<${EXPLICIT}:${SERVER_EXPORT}>")
	add_dependencies(astertrack-server server_exported_symbols)
	target_link_options(astertrack-server PRIVATE $<${EXPLICIT}:-Wl$<COMMA>--export-dynamic-symbol-list=${SERVER_EXPORT}>$<$<NOT:${EXPLICIT}>:-rdynamic>)

	# Post-build: strip and separate debug symbols
	add_custom_command(TARGET astertrack-interface POST_BUILD
		COMMAND objcopy --only-keep-debug $<TARGET_FILE:astertrack-interface> $<TARGET_FILE_DIR:astertrack-interface>/$<TARGET_FILE_NAME:astertrack-interface>.debug
		COMMAND strip -S $<TARGET_FILE:astertrack-interface>
		COMMAND objcopy --add-gnu-debuglink=$<TARGET_FILE_DIR:astertrack-interface>/$<TARGET_FILE_NAME:astertrack-interface>.debug $<TARGET_FILE:astertrack-interface>
	)

	# Post-build: strip and separate debug symbols
	add_custom_command(TARGET astertrack-server POST_BUILD
		COMMAND objcopy --only-keep-debug $<TARGET_FILE:astertrack-server> $<TARGET_FILE_DIR:astertrack-server>/$<TARGET_FILE_NAME:astertrack-server>.debug
		COMMAND strip -S $<TARGET_FILE:astertrack-server>
		COMMAND objcopy --add-gnu-debuglink=$<TARGET_FILE_DIR:astertrack-server>/$<TARGET_FILE_NAME:astertrack-server>.debug $<TARGET_FILE:astertrack-server>
	)

	install(TARGETS astertrack-server DESTINATION .)
	install(TARGETS astertrack-interface DESTINATION .)

endif()

if(DEFINED WORKING_BUILD_DIR AND WORKING_BUILD_DIR)

	if(IS_ABSOLUTE "${WORKING_BUILD_DIR}")
		set(TGT_DIR "${WORKING_BUILD_DIR}")
	else()
		set(TGT_DIR "${PROJECT_SOURCE_DIR}/${WORKING_BUILD_DIR}")
	endif()
	file(MAKE_DIRECTORY "${TGT_DIR}")

	if(MSVC)
		add_custom_command(TARGET astertrack POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E create_hardlink $<TARGET_FILE_DIR:astertrack>/astertrack.exe ${TGT_DIR}/astertrack.exe
			COMMAND ${CMAKE_COMMAND} -E create_hardlink $<TARGET_FILE_DIR:astertrack>/astertrack.pdb ${TGT_DIR}/astertrack.pdb
		)
	else()
		add_custom_command(TARGET astertrack-server POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E create_symlink ${CMAKE_CURRENT_BINARY_DIR}/astertrack-server ${TGT_DIR}/astertrack-server
			COMMAND ${CMAKE_COMMAND} -E create_symlink ${CMAKE_CURRENT_BINARY_DIR}/astertrack-server.debug ${TGT_DIR}/astertrack-server.debug
		)
		add_custom_command(TARGET astertrack-interface POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E create_symlink ${CMAKE_CURRENT_BINARY_DIR}/astertrack-interface.so ${TGT_DIR}/astertrack-interface.so
			COMMAND ${CMAKE_COMMAND} -E create_symlink ${CMAKE_CURRENT_BINARY_DIR}/astertrack-interface.so.debug ${TGT_DIR}/astertrack-interface.so.debug
		)
	endif()

	# compile_commands are created on initial configure, but also symlink it when switching build types
	if(NOT ${CMAKE_CURRENT_BINARY_DIR} STREQUAL ${TGT_DIR})
		file(CREATE_LINK ${CMAKE_CURRENT_BINARY_DIR}/compile_commands.json ${TGT_DIR}/compile_commands.json SYMBOLIC)
		add_custom_target(copy_compile_commands ALL
			COMMAND ${CMAKE_COMMAND} -E create_symlink ${CMAKE_CURRENT_BINARY_DIR}/compile_commands.json ${TGT_DIR}/compile_commands.json
		)
	endif()

endif()

install(FILES ${PROJECT_SOURCE_DIR}/README.md DESTINATION .)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/licenses DESTINATION .)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/resources/icons DESTINATION resources)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/resources/fonts DESTINATION resources)
install(FILES ${PROJECT_SOURCE_DIR}/resources/astertrack_icon_release.png DESTINATION resources RENAME astertrack_icon.png)
install(FILES ${PROJECT_SOURCE_DIR}/resources/astertrack_icon_release.svg DESTINATION resources RENAME astertrack_icon.svg)
install(FILES ${PROJECT_SOURCE_DIR}/config/lens_presets_builtin.json DESTINATION config)
install(FILES ${PROJECT_SOURCE_DIR}/config/general_config.json DESTINATION config)
install(FILES ${PROJECT_SOURCE_DIR}/config/camera_simulated.json DESTINATION config)
install(FILES ${PROJECT_SOURCE_DIR}/config/Target_Ring.obj DESTINATION config)
install(FILES ${PROJECT_SOURCE_DIR}/config/Target_Sparse.obj DESTINATION config)
install(DIRECTORY DESTINATION store/trackers)

if(WIN32)
	# Windows desktop integration
else()
	install(FILES ${PROJECT_SOURCE_DIR}/distrib/astertrack.desktop DESTINATION .)
	install(FILES ${PROJECT_SOURCE_DIR}/distrib/40-astertrack.rules DESTINATION .)
	install(PROGRAMS ${PROJECT_SOURCE_DIR}/distrib/install.sh DESTINATION .)
endif()