# To be used with GNU Make

# Base architecture to target
# v2 has better compatibility with older processors
# v3 is much better for linear algebra heavy applications such as ours
# But it will not run on very old processors or very low end Intel Core processors
# v4 is even better but too recent so we're compiling sensitive functions for x86-64-v4 with multi-target
march = -march=x86-64-v3

ldconfig = ldconfig -p
idbus = $(shell pkg-config --cflags dbus-1)

# Set compiler and options used
ifeq ($(BUILD_CONFIG), clang-libc-static)
# clang compiler
CXX = clang++ -MMD -MP
CC = clang
LD = clang++
# clang libraries (libc++ + libomp), linked statically
cstd = -stdlib=libc++ -fopenmp=libomp -Wno-gcc-compat
lstd = -fuse-ld=lld -Wl,-Bstatic -lc++ -lc++abi -Wl,-Bdynamic -static-libgcc -static-libstdc++ -fopenmp=libomp -static-openmp --rtlib=compiler-rt --unwindlib=libunwind -Wl,-rpath='$$ORIGIN'
lto = -flto=thin
STDLIB = libcpp
else ifeq ($(BUILD_CONFIG), clang-libc)
# clang compiler
CXX = clang++ -MMD -MP
CC = clang
LD = clang++
# clang libraries (libc++ + libomp)
cstd = -stdlib=libc++ -fopenmp=libomp -Wno-gcc-compat
lstd = -fuse-ld=lld -lc++ -lc++abi -fopenmp=libomp --rtlib=platform --unwindlib=platform -Wl,-rpath='$$ORIGIN'
# --rtlib=compiler-rt/platform --unwindlib=libunwind/platform # May want to leave this up to the system clang configuration
lto = -flto=thin
STDLIB = libcpp
else ifeq ($(BUILD_CONFIG), clang-std)
# clang compiler
CXX = clang++ -MMD -MP
CC = clang
LD = clang++
# gnu library (libstdc++) but using clangs libomp (libgomp config stopped working)
cstd = -stdlib=libstdc++ -fopenmp=libomp -Wno-gcc-compat
lstd = -fuse-ld=lld -lstdc++ -fopenmp=libomp --rtlib=libgcc --unwindlib=libgcc -latomic -Wl,-rpath='$$ORIGIN'
lto = -flto=thin
STDLIB = libstdcpp
else ifeq ($(BUILD_CONFIG), gcc)
# gcc compiler
CXX = g++ -MMD -MP
CC = gcc
LD = g++
# gnu libraries (libstdc++ + libgomp)
cstd = -fopenmp -Wno-virtual-move-assign -Wno-var-tracking-assignments
lstd = -fopenmp -latomic -Wl,-rpath='$$ORIGIN'
lto = -flto=auto
ifeq "$(shell expr `gcc -dumpversion | cut -f1 -d.` \>= 14)" "1"
	lstd += -lstdc++exp
else
	lstd += -lstdc++
endif
STDLIB = libstdcpp
else
	$(error BUILD_CONFIG was not specified!)
endif


# Set mode-specific options
DO_LTO_EXPLICIT_SYMBOLS = 0
ifeq ($(BUILD_TYPE), release)
# Very fast, but slow to iterate on, used for final deployment
# lto makes it faster to compile from scratch, but slower to iterate, as linking will do all optimisations
cmode = -O3 -g -DNDEBUG -DEIGEN_NO_DEBUG $(lto) -DPERF=3
ifeq ($(STDLIB), libcpp)
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_FAST
endif
lmode = $(lto) # too large: -Wl,--thinlto-cache-dir=build/.cache/thinlto
mode = release
DO_LTO_EXPLICIT_SYMBOLS = 1

else ifeq ($(BUILD_TYPE), release-native)
# Very fast, but slow to iterate on, only used to check for any modern optimisation we missed to take advantage of
# lto makes it faster to compile from scratch, but slower to iterate, as linking will do all optimisations
# Much slower to compile than non-native
cmode = -O3 -g -DNDEBUG -DEIGEN_NO_DEBUG $(lto) -DPERF=3
ifeq ($(STDLIB), libcpp)
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_FAST
endif
lmode = $(lto) # too large: -Wl,--thinlto-cache-dir=build/.cache/thinlto
march = -march=native -mtune=native
mode = release-native
DO_LTO_EXPLICIT_SYMBOLS = 1

else ifeq ($(BUILD_TYPE), sanitize-thread)
# Super slow (?), can verify no data races exist
cmode = -O3 -g -DNDEBUG -DEIGEN_NO_DEBUG -fno-omit-frame-pointer -fsanitize=thread -DPERF=1
ifeq ($(STDLIB), libcpp)
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE
endif
lmode = -fsanitize=thread
mode = sanitize-thread

else ifeq ($(BUILD_TYPE), sanitize-memory)
# Super slow (?), can verify no memory is used uninitialised
cmode = -O1 -g -DNDEBUG -DEIGEN_NO_DEBUG -fno-omit-frame-pointer -fsanitize=memory -DPERF=1
ifeq ($(STDLIB), libcpp)
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE
endif
lmode = -fsanitize=memory
mode = sanitize-memory

else ifeq ($(BUILD_TYPE), verify-fast)
# Rather fast, can verify memory is handled correctly, useful for testing code while not sacrificing much performance
cmode = -O3 -g -fno-omit-frame-pointer -fsanitize=address -DLOG_MAX_LEVEL_DEFAULT=LTrace -DPERF=2
ifeq ($(STDLIB), libcpp)
	cmode += -DLIBCXX_ENABLE_ASSERTIONS=ON -D_LIBCPP_ENABLE_THREAD_SAFETY_ANNOTATIONS
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE
else # gccs libstdc++ - may technically already break ABI, but doesn't matter for this project
	cmode += -D_GLIBCXX_DEBUG
endif
lmode = -fsanitize=address
mode = verify-fast

else ifeq ($(BUILD_TYPE), debug-fast)
# Pretty fast, without any sanitization to not break container inspection, for step-through debug
cmode = -Og -g -fno-omit-frame-pointer -DLOG_MAX_LEVEL_DEFAULT=LTrace -DPERF=2
ifeq ($(STDLIB), libcpp)
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE
endif
lmode =
mode = debug-fast

else ifeq ($(BUILD_TYPE), debug)
# Slow, without any sanitization to not break container inspection, for step-through debug
cmode = -O0 -g -fno-omit-frame-pointer -DLOG_MAX_LEVEL_DEFAULT=LTrace -DPERF=1
ifeq ($(STDLIB), libcpp)
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE
endif
lmode =
mode = debug

else ifeq ($(BUILD_TYPE), verify-extensive-fast)
# Slow, verify as much as possible, but still try to be useably fast
# Advanced debug mode of the standard library, may break ABI so might need libraries to be built with it, too (for clang at least)
cmode = -O3 -g -fno-omit-frame-pointer -fsanitize=address -fsanitize=undefined -fno-sanitize=alignment -DLOG_MAX_LEVEL_DEFAULT=LTrace -DPERF=1
lmode = -fsanitize=address -fsanitize=undefined -fno-sanitize=alignment
ifeq ($(STDLIB), libcpp)
# requires all libraries to be built with it to work and forces BlockedQueue to be less performant (atomics need to be non-trivially-copyable like on windows)
	cmode += -DLIBCXX_ENABLE_ASSERTIONS=ON -D_LIBCPP_ENABLE_THREAD_SAFETY_ANNOTATIONS
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG
else # gccs libstdc++ - may technically already break ABI, but doesn't matter for this project
	cmode += -D_GLIBCXX_DEBUG
	ifeq '' '$(findstring clang,$(CC))' # not clang
		cmode += -D_GLIBCXX_DEBUG_BACKTRACE
	endif

endif
mode = verify-extensive-fast

else ifeq ($(BUILD_TYPE), verify-extensive-debug)
# Super slow (?), for debug with extensive verification
# Though step-through debug is hampered by verification breaking container inspection
# Advanced debug mode of the standard library, may break ABI so might need libraries to be built with it, too (for libcpp at least)
cmode = -O0 -g -fno-omit-frame-pointer -fsanitize=address -fsanitize=undefined -fno-sanitize=alignment -DLOG_MAX_LEVEL_DEFAULT=LTrace -DPERF=0
lmode = -fsanitize=address -fsanitize=undefined -fno-sanitize=alignment
ifeq ($(STDLIB), libcpp) # requires all libraries to be built with it to work
	cmode += -DLIBCXX_ENABLE_ASSERTIONS=ON -D_LIBCPP_ENABLE_THREAD_SAFETY_ANNOTATIONS
	cmode += -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG
else # gccs libstdc++ - may technically already break ABI, but doesn't matter for this project
	cmode += -D_GLIBCXX_DEBUG
	ifeq '' '$(findstring clang,$(CC))' # not clang
		cmode += -D_GLIBCXX_DEBUG_BACKTRACE
	endif
endif
mode = verify-extensive-debug

else
	$(error BUILD_TYPE was not specified!)
endif


# Setup compiler environment
src = source
sh = ../shared
dep = dependencies/sources
b = build
o = $(b)/$(BUILD_CONFIG)-$(mode)
cflags = -Idependencies/include -Idependencies/sources \
	$(cmode) $(march) -ffunction-sections -fpic -mshstk $(idbus) \
	-ffp-contract=fast -fno-math-errno -fno-signed-zeros -fno-trapping-math \
	-DGLEW_STATIC
cxxflags = $(cflags) $(cstd) -I$(src) -I$(sh) -I$(dep)/imgui \
	-Wno-deprecated-enum-enum-conversion -Wno-unknown-attributes \
	-DEIGEN_MPL2_ONLY -DEIGEN_NO_AUTOMATIC_RESIZING -DEIGEN_INITIALIZE_MATRICES_BY_NAN \
	-DEIGEN_MALLOC_ALREADY_ALIGNED=0 -DEIGEN_MAX_ALIGN_BYTES=32 \
	-DBLOB_EMULATION \
	-std=c++20
lflags = $(lstd) $(lmode) $(march)


# Define all source files to be compiled
SERVER_CPP = \
	app.cpp config.cpp version.cpp \
	server/server.cpp server/server_device.cpp server/server_sideline.cpp \
	sideline/simulation.cpp sideline/recording.cpp \
	comm/usb.cpp comm/protocol_packet.cpp comm/streaming.cpp \
	comm/wireless_server.cpp \
	device/tracking_controller.cpp device/tracking_camera.cpp device/wireless_cameras.cpp \
	device/parsing.cpp device/camera_firmware.cpp device/controller_firmware.cpp \
	io/integrations.cpp io/vmc.cpp io/vrpn.cpp io/vrpn_imu.cpp io/c3d.cpp io/fasttrack.cpp \
	imu/trackerAsterTrack.cpp imu/trackerSlimeVR.cpp imu/remoteIMU.cpp \
	pipeline/pipeline.cpp pipeline/pipeline_tracking.cpp \
	pipeline/pipeline_calibration_point.cpp pipeline/pipeline_calibration_target.cpp \
	calib/obs_data.cpp calib/optimisation.cpp \
	calib_point/calibration_room.cpp calib_point/reconstruction.cpp \
	calib_point/reconstruction_tools.cpp calib_point/reconstruction_recovery.cpp calib_point/reconstruction_stratification.cpp \
	calib_target/reconstruction.cpp calib_target/aquisition.cpp calib_target/assembly.cpp \
	point/sequence_data.cpp point/sequences2D.cpp point/triangulation.cpp \
	target/target.cpp target/detection2D.cpp target/detection3D.cpp target/tracking2D.cpp \
	tracking/cluster.cpp tracking/tracking.cpp tracking/inertial.cpp tracking/virtual.cpp \
	util/impl.cpp

SERVER_SHARED_CPP = \
	blob/report.cpp \
	util/timesync.cpp \
	util/image.cpp \
	hash/crc32.cpp \
	hash/sha256.cpp \
	comm/serial.cpp \
	comm/protocol_stream.cpp
SERVER_SHARED_C =

SERVER_DEP_CPP = \
	recursive_shared_mutex/recursive_shared_mutex.cpp \
	poselib/p3p_ding.cpp dbscan/dbscan.cpp \
	oscpack/OscTypes.cpp oscpack/OscOutboundPacketStream.cpp \
	oscpack/OscReceivedElements.cpp oscpack/OscPrintReceivedElements.cpp \
	ezc3d/src/ezc3d.cpp ezc3d/src/Header.cpp ezc3d/src/Data.cpp ezc3d/src/DataStartInfo.cpp \
	ezc3d/src/Frame.cpp ezc3d/src/Group.cpp ezc3d/src/Parameter.cpp ezc3d/src/Parameters.cpp \
	ezc3d/src/Point.cpp ezc3d/src/Points.cpp ezc3d/src/PointsInfo.cpp \
	ezc3d/src/Analogs.cpp ezc3d/src/AnalogsInfo.cpp ezc3d/src/AnalogsSubframe.cpp ezc3d/src/Channel.cpp \
	ezc3d/src/Rotation.cpp ezc3d/src/Rotations.cpp ezc3d/src/RotationsInfo.cpp ezc3d/src/RotationsSubframe.cpp \
	ezc3d/src/math/Matrix.cpp ezc3d/src/math/Vector3d.cpp ezc3d/src/math/Vector6d.cpp \
	ezc3d/src/math/Matrix33.cpp ezc3d/src/math/Matrix44.cpp ezc3d/src/math/Matrix66.cpp

SERVER_DEP_C = hidapi/linux/hid.c miniz/miniz.c


INTERFACE_CPP = \
	ui/ui.cpp ui/menu.cpp \
	ui/pipeline.cpp ui/control.cpp \
	ui/pipeline_calibration_point.cpp ui/pipeline_calibration_target.cpp \
	ui/insights.cpp ui/logging.cpp \
	ui/devices.cpp ui/wireless.cpp ui/cameraSettings.cpp \
	ui/parameters/sequence2D.cpp ui/parameters/calibration_point.cpp ui/parameters/calibration_target.cpp \
	ui/parameters/tracking.cpp ui/parameters/pipeline.cpp ui/parameters/simulation.cpp \
	ui/trackers.cpp ui/integrations.cpp \
	ui/tools/lens_selection.cpp ui/tools/testing.cpp ui/tools/production.cpp \
	ui/cameraPanels.cpp ui/cameraView.cpp ui/view3D.cpp ui/visSettings.cpp \
	ui/system/state.cpp ui/system/visGeneral.cpp ui/system/visTarget.cpp ui/system/visInteract.cpp \
	ui/gl/visualisation.cpp ui/gl/sharedGL.cpp \
	ui/gl/mesh.cpp ui/gl/shader.cpp \
	ui/imgui/imgui_custom.cpp ui/imgui/imgui_onDemand.cpp \
	ui/util/nfd.cpp \
	emulation/detection.cpp emulation/integration.cpp

INTERFACE_SHARED_CPP = blob/blob.cpp
INTERFACE_SHARED_C =

INTERFACE_DEP_CPP = \
	imgui/imgui.cpp imgui/imgui_draw.cpp \
	imgui/imgui_widgets.cpp imgui/imgui_tables.cpp \
	imgui/backends/imgui_impl_glfw.cpp imgui/backends/imgui_impl_opengl3.cpp \
	imgui/misc/cpp/imgui_stdlib.cpp \
	imgui/imgui_demo.cpp \
	imguizmo/ImSequencer.cpp \
	implot/implot.cpp implot/implot_items.cpp implot/implot_demo.cpp \
	nativefiledialog-extended/nfd_portal.cpp

INTERFACE_DEP_C = GL/glew.c stb/stb_image.c

OBJECTS_SERVER = $(addprefix $(o)/,$(SERVER_CPP:.cpp=.obj)) \
				$(addprefix $(o)/shared/,$(SERVER_SHARED_CPP:.cpp=.obj)) \
				$(addprefix $(o)/shared/,$(SERVER_SHARED_C:.c=.obj)) \
				$(addprefix $(o)/dependencies/,$(SERVER_DEP_CPP:.cpp=.obj)) \
				$(addprefix $(o)/dependencies/,$(SERVER_DEP_C:.c=.obj))
OBJECTS_INTERFACE = $(addprefix $(o)/,$(INTERFACE_CPP:.cpp=.obj)) \
					$(addprefix $(o)/shared/,$(INTERFACE_SHARED_CPP:.cpp=.obj)) \
					$(addprefix $(o)/shared/,$(INTERFACE_SHARED_C:.c=.obj)) \
					$(addprefix $(o)/dependencies/,$(INTERFACE_DEP_CPP:.cpp=.obj)) \
					$(addprefix $(o)/dependencies/,$(INTERFACE_DEP_C:.c=.obj))
SOURCES_SERVER = $(addprefix $(src)/,$(SERVER_CPP)) $(addprefix $(dep)/,$(SERVER_DEP_CPP)) $(addprefix $(dep)/,$(SERVER_DEP_C))
SOURCES_INTERFACE = $(addprefix $(src)/,$(INTERFACE_CPP)) $(addprefix $(dep)/,$(INTERFACE_DEP_CPP)) $(addprefix $(dep)/,$(INTERFACE_DEP_C))

# Find libraries
libdir = dependencies/lib/linux
usblib = $(libdir)/libusb/libusb-1.0.so.0
vrpnlibs = $(libdir)/vrpn/libvrpn.a $(libdir)/vrpn/libquat.a
glfwlib = $(libdir)/libglfw3.a
cereslib = $(libdir)/$(STDLIB)/libceres.a $(libdir)/$(STDLIB)/libabsl.a
trackerlibs = -ludev
ifneq '' '$(findstring static,$(BUILD_CONFIG))'
	imagelibs = -Wl,-Bstatic -lturbojpeg -Wl,-Bdynamic 
else
	imagelibs = -lturbojpeg
endif
server_libs = $(usblib) $(vrpnlibs) $(trackerlibs) $(imagelibs) $(cereslib) -lGL -lm
interface_libs = $(glfwlib) -ldbus-1

# Run prechecks before starting compilation
checkLibs := $(shell $(ldconfig) | grep libturbojpeg > /dev/null 2>&1; echo $$?)
ifneq ($(checkLibs),0)
  $(error Turbojpeg library not found, make sure to install it systemwide)
endif
checkLibs := $(shell test -d "dependencies/include/Eigen"; echo $$?)
ifneq ($(checkLibs),0)
  $(error Eigen include files are missing, make sure to build dependencies)
endif
checkLibs := $(shell test -d "dependencies/include/GLFW"; echo $$?)
ifneq ($(checkLibs),0)
  $(error GLFW include files are missing, make sure to build dependencies)
endif
checkLibs := $(shell test -d "dependencies/include/libusb"; echo $$?)
ifneq ($(checkLibs),0)
  $(error libusb include files are missing, make sure to build dependencies)
endif
checkLibs := $(shell test -d "dependencies/include/vrpn"; echo $$?)
ifneq ($(checkLibs),0)
  $(error vrpn include files are missing, make sure to build dependencies)
endif
checkLibs := $(shell test -d "dependencies/include/absl"; echo $$?)
ifneq ($(checkLibs),0)
  $(error absl include files are missing, make sure to build dependencies)
endif
checkLibs := $(shell test -d "dependencies/include/ceres"; echo $$?)
ifneq ($(checkLibs),0)
  $(error ceres include files are missing, make sure to build dependencies)
endif
checkLibs := $(shell test -f "$(glfwlib)"; echo $$?)
ifneq ($(checkLibs),0)
  $(error GLFW library is missing ($(glfwlib)), make sure to build dependencies)
endif
checkLibs := $(shell test -f "$(usblib)"; echo $$?)
ifneq ($(checkLibs),0)
  $(error libusb library is missing ($(usblib)), make sure to build dependencies)
endif
checkLibs := $(shell test -d "$(libdir)/vrpn"; echo $$?)
ifneq ($(checkLibs),0)
  $(error vrpn library is missing ($(libdir)/vrpn), make sure to build dependencies)
endif
checkLibs := $(shell test -f "$(libdir)/libcpp/libabsl.a"; echo $$?)
ifneq ($(checkLibs),0)
  $(error absl library is missing ($(libdir)/libcpp/libabsl.a), make sure to build dependencies)
endif
checkLibs := $(shell test -f "$(libdir)/libcpp/libceres.a"; echo $$?)
ifneq ($(checkLibs),0)
  $(error ceres library is missing ($(libdir)/libcpp/libceres.a), make sure to build dependencies)
endif

# Force rebuild of version which includes a build indentifier
$(shell touch source/version.cpp >/dev/null)

ifeq ($(DO_LTO_EXPLICIT_SYMBOLS),1)
	LINK_OPTS = -Wl,--export-dynamic-symbol-list=$(o)/server_exported_symbols.list
else
	LINK_OPTS = -rdynamic
endif

# -----------------------------
# Commands above, Targets below
# -----------------------------

all: $(o)/astertrack-interface.so $(o)/astertrack-server copybinaries

.PHONY: copybinaries
copybinaries: $(o)/astertrack-interface.so $(o)/astertrack-server
	@cp -u $(usblib) "$(b)/"
	@-rm -f $(b)/astertrack*
	@ln -sr $(o)/astertrack* $(b)/

# Can just export all symbols in server to dynamic list for interface, with rdynamic
# Or can check exactly which symbols are needed by interface, and only export those
# Latter is mainly interesting so LTO can do much better work, so will only be used then 
.PHONY: updated_exported_symbols
ifeq ($(DO_LTO_EXPLICIT_SYMBOLS),1)
updated_exported_symbols: $(o)/astertrack-interface.so
	@nm -D --undefined-only --format=posix $(o)/astertrack-interface.so | awk '{print $$1}' | sort -u | \
		grep -Ev -f distrib/exclude-library-symbols.regex > $(o)/interface_used_symbols.txt
	@echo '{' > $(o)/server_exported_symbols.list
	@sed 's/$$/;/' $(o)/interface_used_symbols.txt >> $(o)/server_exported_symbols.list
	@echo '};' >> $(o)/server_exported_symbols.list
else
updated_exported_symbols:
endif

# May prefix this before each target to measure compile times
# time --format="%E | $@"

# Generic compile targets
$(o)/%.obj: $(src)/%.cpp
	$(CXX) $(cxxflags) -c $< -o $@
$(o)/shared/%.obj: $(sh)/%.cpp
	$(CXX) $(cxxflags) -c $< -o $@
$(o)/shared/%.obj: $(sh)/%.c
	$(CC) $(cflags) -c $< -o $@
$(o)/dependencies/%.obj: $(dep)/%.cpp
	$(CXX) $(cxxflags) -c $< -o $@
$(o)/dependencies/%.obj: $(dep)/%.c
	$(CC) $(cflags) -c $< -o $@

# Tempoarary Debug Mode files
#$(o)/target/tracking2D.obj: $(src)/target/tracking2D.cpp
#	$(CC) -O0 $(cxxflags) -O0 -c $< -o $@

# Include header dependencies as generated by -MMD -MP
-include $(OBJECTS_SERVER:.obj=.d)
-include $(OBJECTS_INTERFACE:.obj=.d)
$(shell mkdir -p $(dir $(OBJECTS_SERVER)) >/dev/null)
$(shell mkdir -p $(dir $(OBJECTS_INTERFACE)) >/dev/null)

# AsterTrack Static (currently unused)
# Combined server and interface just to have compile-time validation of interface
OBJECTS_STATIC = $(subst $(o)/app.obj,$(o)/app-static.obj,$(OBJECTS_SERVER)) $(OBJECTS_INTERFACE)
$(o)/app-static.obj: $(src)/app.cpp
	$(CXX) $(cxxflags) -DINTERFACE_LINKED -c $< -o $@
$(o)/astertrack-static: $(OBJECTS_STATIC)
	$(LD) -o $@ $(OBJECTS_STATIC) $(server_libs) $(interface_libs) $(lflags)
	objcopy --only-keep-debug $@ $@.debug
	strip -S $@
	objcopy --add-gnu-debuglink=$@.debug $@

# AsterTrack Server
# Main binary, may load astertrack-interface.so
$(o)/astertrack-server: $(OBJECTS_SERVER) updated_exported_symbols
	$(LD) $(LINK_OPTS) -o $@ $(OBJECTS_SERVER) $(server_libs) $(lflags)
	objcopy --only-keep-debug $@ $@.debug
	strip -S $@
	objcopy --add-gnu-debuglink=$@.debug $@

# AsterTrack Interface
# UI loaded as a shared library, mostly opaque to server, but heavily interacts with server itself
$(o)/astertrack-interface.so: $(OBJECTS_INTERFACE)
	$(LD) -shared -o $@ $(OBJECTS_INTERFACE) $(interface_libs) $(lflags)
	objcopy --only-keep-debug $@ $@.debug
	strip -S $@
	objcopy --add-gnu-debuglink=$@.debug $@

# Always force re-link at least, since different modes share the same target
.PHONY: .FORCE
.FORCE:
