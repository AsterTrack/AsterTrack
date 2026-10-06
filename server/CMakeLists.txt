cmake_minimum_required(VERSION 3.15)
project(AsterTrack)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Assure either debug or release is set
if (NOT CMAKE_BUILD_TYPE)
	message(Defaulting to Release build...)
	set(CMAKE_BUILD_TYPE Release)
else()
	string(TOLOWER "${CMAKE_BUILD_TYPE}" buildType)
	if(buildType STREQUAL release)
		set(CMAKE_BUILD_TYPE Release)
	else()
		set(CMAKE_BUILD_TYPE Debug)
	endif()
endif()

# Accumulate sources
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
	miniz/miniz.c
	oscpack/OscTypes.cpp oscpack/OscOutboundPacketStream.cpp
	oscpack/OscReceivedElements.cpp oscpack/OscPrintReceivedElements.cpp
	ezc3d/src/ezc3d.cpp ezc3d/src/Header.cpp ezc3d/src/Data.cpp ezc3d/src/DataStartInfo.cpp
	ezc3d/src/Frame.cpp ezc3d/src/Group.cpp ezc3d/src/Parameter.cpp ezc3d/src/Parameters.cpp
	ezc3d/src/Point.cpp ezc3d/src/Points.cpp ezc3d/src/PointsInfo.cpp
	ezc3d/src/Analogs.cpp ezc3d/src/AnalogsInfo.cpp ezc3d/src/AnalogsSubframe.cpp ezc3d/src/Channel.cpp
	ezc3d/src/Rotation.cpp ezc3d/src/Rotations.cpp ezc3d/src/RotationsInfo.cpp ezc3d/src/RotationsSubframe.cpp
	ezc3d/src/math/Matrix.cpp ezc3d/src/math/Vector3d.cpp ezc3d/src/math/Vector6d.cpp
	ezc3d/src/math/Matrix33.cpp ezc3d/src/math/Matrix44.cpp ezc3d/src/math/Matrix66.cpp
)
set(INTERFACE
	ui/ui.cpp ui/menu.cpp
	ui/pipeline.cpp ui/control.cpp
	ui/pipeline_calibration_point.cpp ui/pipeline_calibration_target.cpp
	ui/insights.cpp ui/logging.cpp
	ui/devices.cpp ui/wireless.cpp ui/cameraSettings.cpp
	ui/parameters/sequence2D.cpp ui/parameters/calibration_point.cpp ui/parameters/calibration_target.cpp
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

set(SOURCES_FILES "")
foreach(it ${SERVER})
	list(APPEND SOURCES_FILES "${PROJECT_SOURCE_DIR}/source/${it}")
endforeach()
foreach(it ${SERVER_SHARED})
	list(APPEND SOURCES_FILES "${PROJECT_SOURCE_DIR}/../shared/${it}")
endforeach()
foreach(it ${SERVER_DEP})
	list(APPEND SOURCES_FILES "${PROJECT_SOURCE_DIR}/dependencies/sources/${it}")
endforeach()
foreach(it ${INTERFACE})
	list(APPEND SOURCES_FILES "${PROJECT_SOURCE_DIR}/source/${it}")
endforeach()
foreach(it ${INTERFACE_SHARED})
	list(APPEND SOURCES_FILES "${PROJECT_SOURCE_DIR}/../shared/${it}")
endforeach()
foreach(it ${INTERFACE_DEP})
	list(APPEND SOURCES_FILES "${PROJECT_SOURCE_DIR}/dependencies/sources/${it}")
endforeach()

# Register application (with GUI entry point on windows)
add_executable(astertrack WIN32 ${SOURCES_FILES})

# Add include directories
target_include_directories(astertrack PUBLIC "${PROJECT_SOURCE_DIR}/source")
target_include_directories(astertrack PUBLIC "${PROJECT_SOURCE_DIR}/../shared")
target_include_directories(astertrack PRIVATE "${PROJECT_SOURCE_DIR}/dependencies/include")
target_include_directories(astertrack PRIVATE "${PROJECT_SOURCE_DIR}/dependencies/sources")
target_include_directories(astertrack PRIVATE "${PROJECT_SOURCE_DIR}/dependencies/sources/imgui")

# Specify language features used
target_compile_features(astertrack PRIVATE cxx_generalized_initializers cxx_static_assert cxx_std_23)

# Specify definitions
target_compile_definitions(astertrack PUBLIC GLEW_STATIC
	EIGEN_MPL2_ONLY EIGEN_NO_AUTOMATIC_RESIZING EIGEN_INITIALIZE_MATRICES_BY_NAN BLOB_EMULATION)
target_compile_definitions(astertrack PUBLIC $<$<CONFIG:Debug>:_DEBUG -DLOG_MAX_LEVEL_DEFAULT=LTrace>)
target_compile_definitions(astertrack PUBLIC $<$<CONFIG:Release>:NDEBUG EIGEN_NO_DEBUG>)

# Disable linking of default system libraries, do it explicitly later
set(CMAKE_C_STANDARD_LIBRARIES_INIT "")
set(CMAKE_CXX_STANDARD_LIBRARIES_INIT "")
set(CMAKE_CXX_STANDARD_LIBRARIES "")

if(MSVC)
	set(PLT_LIB_DIR "${PROJECT_SOURCE_DIR}/dependencies/lib/win")

	# Platform-specific compilation units
	target_sources(astertrack PRIVATE ${PROJECT_SOURCE_DIR}/dependencies/sources/nativefiledialog-extended/nfd_win.cpp)
	target_sources(astertrack PRIVATE ${PROJECT_SOURCE_DIR}/dependencies/sources/hidapi/windows/hid.c )

	# MSVC-specific compiler setup
	target_compile_definitions(astertrack PUBLIC _CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES _ENABLE_EXTENDED_ALIGNED_STORAGE INTERFACE_LINKED)
	target_compile_options(astertrack PUBLIC -nologo -bigobj -EHsc -W1 -utf-8)
	target_link_options(astertrack PUBLIC -subsystem:windows -ENTRY:mainCRTStartup) # re-route GUI entry point to main
#	target_compile_options(astertrack PUBLIC "-Wall -wd4477")
	target_compile_options(astertrack PUBLIC "-wd4348")
	target_compile_options(astertrack PUBLIC "-wd4068")

	# Configuration-specific setup
	# Gave up on windows dual Release/Debug builds, support for that is lackluster in CMake at best
	if(CMAKE_BUILD_TYPE STREQUAL Debug)
		set(LIB_DIR ${PLT_LIB_DIR}/debug)
		# Address Sanitizer just crashes outright (even with dependencies built using it)
		# Some of the harsh restrictions could not be met, like no OpenMP, and perhaps some others I missed
		#set(SAN -Od -fsanitize=address)
		set(SAN -RTCsu)
		#set(SAN -O2)
		target_compile_options(astertrack PUBLIC -Z7 -Zi ${SAN})
		set_target_properties(astertrack PROPERTIES MSVC_RUNTIME_LIBRARY MultiThreadedDebug)
	else()
		set(LIB_DIR ${PLT_LIB_DIR}/release)
		target_compile_options(astertrack PUBLIC -O2)
		set_target_properties(astertrack PROPERTIES MSVC_RUNTIME_LIBRARY MultiThreaded)
	endif()

	# Find local libraries
	file(GLOB LIB_LUSB ${LIB_DIR}/libusb/libusb*.lib)
	file(GLOB LIB_VRPN ${LIB_DIR}/vrpn/*.lib)
	file(GLOB LIB_GLFW ${LIB_DIR}/glfw3.lib)
	file(GLOB LIB_CERES ${LIB_DIR}/ceres.lib)
	file(GLOB LIB_ABSL ${LIB_DIR}/absl.lib)
	if(LIB_LUSB STREQUAL "" OR LIB_VRPN STREQUAL "" OR LIB_GLFW STREQUAL "" OR LIB_CERES STREQUAL "" OR LIB_ABSL STREQUAL "")
		message(STATUS "LIB_DIR: '${LIB_DIR}'")
		message(STATUS "LIB_LUSB: '${LIB_LUSB}'")
		message(STATUS "LIB_VRPN: '${LIB_VRPN}'")
		message(STATUS "LIB_GLFW: '${LIB_GLFW}'")
		message(STATUS "LIB_CERES: '${LIB_CERES}'")
		message(STATUS "LIB_ABSL: '${LIB_ABSL}'")
		message(FATAL_ERROR "Failed to find libraries! You may have to build the dependencies for the specific mode (release/debug)")
	endif()
	find_library(LIB_TJPEG NAMES turbojpeg-static PATHS ${PLT_LIB_DIR} "C:/libjpeg-turbo64/lib") # Built with -MT by default
	target_include_directories(astertrack PRIVATE "C:/libjpeg-turbo64/include")

	# Force CRT library to be statically linked (allows static linking with prebuilt turbojpeg which as been built with -MT instead of -MD)
	set_property(TARGET astertrack APPEND_STRING PROPERTY LINK_FLAGS " -NODEFAULTLIB:msvcrt -NODEFAULTLIB:msvcrtd -NODEFAULTLIB:msvcprt -NODEFAULTLIB:msvcprtd")
	set_property(TARGET astertrack APPEND_STRING PROPERTY LINK_FLAGS " -NODEFAULTLIB:ucrt -NODEFAULTLIB:ucrtd")
	set_property(TARGET astertrack APPEND_STRING PROPERTY LINK_FLAGS " -NODEFAULTLIB:cmt")

	# Link libraries
	target_link_libraries(astertrack ${LIB_VRPN} ${LIB_TJPEG} ${LIB_GLFW} ${LIB_CERES} ${LIB_ABSL} ${LIB_LUSB})
	target_link_libraries(astertrack opengl32 gdi32 shell32 advapi32 ole32)

	# Add windows-specific resource file
	target_sources(astertrack PRIVATE "${PROJECT_SOURCE_DIR}/resources/astertrack.rc")
	target_sources(astertrack PRIVATE "${PROJECT_SOURCE_DIR}/resources/astertrack.manifest")

	# Prevent MSVC from putting it in /Debug or /Release subdirectories
	set_target_properties(astertrack PROPERTIES RUNTIME_OUTPUT_DIRECTORY_DEBUG ${CMAKE_CURRENT_BINARY_DIR})
	set_target_properties(astertrack PROPERTIES RUNTIME_OUTPUT_DIRECTORY_RELEASE ${CMAKE_CURRENT_BINARY_DIR})

	# Copy dlls post-build
	add_custom_command(TARGET astertrack POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different
		"${LIB_DIR}/libusb/libusb-1.0.dll" $<TARGET_FILE_DIR:astertrack>)

else()
	set(LIB_DIR "${PROJECT_SOURCE_DIR}/dependencies/lib/linux")

	# Platform-specific compilation units
	target_sources(astertrack PRIVATE ${PROJECT_SOURCE_DIR}/dependencies/sources/nativefiledialog-extended/nfd_portal.cpp)
	target_sources(astertrack PRIVATE ${PROJECT_SOURCE_DIR}/dependencies/sources/hidapi/linux/hid.c )

	# gcc-specific compiler setup for Debug and Release
	target_compile_definitions(astertrack PUBLIC GLEW_EGL _FILE_OFFSET_BITS=64)
	target_compile_options(astertrack PUBLIC "-msse4")
	target_compile_options(astertrack PUBLIC "$<$<CONFIG:Debug>:-g>")
	target_compile_options(astertrack PUBLIC "$<$<CONFIG:Release>:-O3>")
	target_compile_options(astertrack PUBLIC "-Wall")

	# Link specific libraries
	target_link_libraries(astertrack ${LIB_DIR}/libusb/libusb-1.0.so)
	target_link_libraries(astertrack ${LIB_DIR}/vrpn/libvrpn.a)
	target_link_libraries(astertrack ${LIB_DIR}/vrpn/libquat.a)
	target_link_libraries(astertrack ${LIB_DIR}/libglfw3.a)

	set_target_properties(astertrack PROPERTIES LINK_OPTIONS "-Wl,-gc-sections;-Wl,-rpath='$ORIGIN'")
	set_target_properties(astertrack PROPERTIES LINK_OPTIONS_DEBUG "")
	set_target_properties(astertrack PROPERTIES LINK_OPTIONS_RELEASE "")

	# Link system libraries
	target_link_libraries(astertrack "-lrt -lGL -lturbojpeg -lgomp")

	if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "Clang")
	else() # GCC
	endif()

endif()

# Force rebuild of version which includes a build indentifiercma
add_custom_target(
	recompile_info
	COMMAND ${CMAKE_COMMAND} -E touch "${CMAKE_CURRENT_SOURCE_DIR}/source/version.cpp"
)
add_dependencies(astertrack recompile_info)