FROM debian:bookworm AS build

# Install LLVM build dependencies
RUN apt-get update -y
RUN apt-get install -y gcc g++ ninja-build git cmake python3 python3-yaml binutils-dev

# Create all folders and switch to non-root user
RUN mkdir -p /llvm-project && chown 1000 /llvm-project
RUN mkdir -p /opt/toolchain && chown 1000 /opt/toolchain
RUN mkdir -p /tmp && chmod a=rwx,o+t /tmp
USER 1000:1000

# Fetch LLVM source
RUN git clone --depth 1 --branch llvmorg-22.1.8 https://github.com/llvm/llvm-project.git
WORKDIR /llvm-project

# Configure for all required + a few extra like clangd, but only for x86
RUN cmake -S llvm -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
	-DCMAKE_INSTALL_PREFIX=/opt/toolchain \
	-DCLANG_CONFIG_FILE_USER_DIR=/opt/toolchain/config \
	-DLLVM_ENABLE_PROJECTS='clang;lld;clang-tools-extra' \
	-DLLVM_ENABLE_RUNTIMES='libunwind;libcxxabi;libcxx;compiler-rt;openmp' \
	-DLLVM_TARGETS_TO_BUILD='X86' \
	\
	-DLLVM_BUILD_LLVM_DYLIB=OFF \
	-DLLVM_LINK_LLVM_DYLIB=OFF \
	\
	-DCOMPILER_RT_BUILD_BUILTINS=ON \
	-DCOMPILER_RT_BUILD_SANITIZERS=OFF \
	-DCOMPILER_RT_USE_LLVM_UNWINDER=ON \
	\
	-DLIBCXX_ENABLE_SHARED=OFF \
	-DLIBCXX_ENABLE_STATIC=ON \
	-DLIBCXX_ENABLE_STATIC_ABI_LIBRARY=ON \
	-DLIBCXX_STATICALLY_LINK_ABI_IN_STATIC_LIBRARY=ON \
	-DLIBCXX_USE_COMPILER_RT=ON \
	\
	-DLIBCXXABI_ENABLE_SHARED=OFF \
	-DLIBCXXABI_ENABLE_STATIC=ON \
	-DLIBCXXABI_USE_COMPILER_RT=ON \
	-DLIBCXXABI_USE_LLVM_UNWINDER=ON \
	-DLIBCXXABI_STATICALLY_LINK_UNWINDER_IN_STATIC_LIBRARY=ON \
	\
	-DCLANG_DEFAULT_RTLIB=compiler-rt \
	-DCLANG_DEFAULT_UNWINDLIB=libunwind \
	-DCLANG_DEFAULT_CXX_STDLIB=libc++ \
	\
	-DLIBUNWIND_ENABLE_SHARED=OFF \
	-DLIBUNWIND_ENABLE_STATIC=ON \
	\
	-DLIBOMP_ENABLE_SHARED=OFF \
	-DLIBOMP_LDFLAGS='-Wl,--no-as-needed' # Patch, see below

# libclang_rt.builtins.a contains divxc3, which depends on libm
# clang appends that after OpenMPs -lm, while --as-needed is active.
# causing ld to discard libm before libclang_rt.builtins.a is considered
# See also:
# https://github.com/llvm/llvm-project/issues/43749
# https://github.com/llvm/llvm-project/issues/29026
# https://reviews.llvm.org/D49514

# Libc is not used (we use glibc), and it won't compile on Debian 12 or lower anyway
# Its tests are referencing chrono but are missing the include to /llvm-project/libcxx/include

# We rely on the default parameters of the custom LLVM build
#  to ensure libc++ / compiler-rt / libunwind are statically linked
# Specifying them via e.g. environment variables doesn't work well,
#  namely libusbs libtool strips out --rtlib=compiler-rt

# Compile and install
RUN ninja -C build
RUN ninja -C build install

# Fix missing omp.h (at least inaccessible to some tooling)
RUN cp /opt/toolchain/lib/clang/22/include/omp.h /opt/toolchain/include/c++/v1/

# Create fresh image to copy LLVM toolchain to
FROM debian:bookworm AS distrib
COPY --from=build /opt/toolchain /opt/toolchain

# Install AsterTrack Server build dependencies
RUN apt-get update -y
RUN apt-get install -y make cmake autoconf automake libtool unzip wget git
RUN apt-get install -y libgl1-mesa-dev libglu1-mesa-dev libglew-dev libwayland-dev libxkbcommon-dev libxcursor-dev libxrandr-dev libxinerama-dev libxi-dev libudev-dev libdbus-1-dev libturbojpeg0-dev

# Make toolchain available
ENV PATH=/opt/toolchain/bin:$PATH
ENV CC=/opt/toolchain/bin/clang
ENV CXX=/opt/toolchain/bin/clang++
