#!/bin/bash
export TC_DIR="/home/shiroyura/Kernel_Buld/toolchain/neutron-clang-06092026"
export PATH="${TC_DIR}/bin:${PATH}"

export ARCH=arm64
export CLANG_TRIPLE=aarch64-linux-gnu-
export CROSS_COMPILE=aarch64-linux-gnu-

rm -rf out
make mrproper

export OPT_FLAGS="-O2 -mcpu=cortex-a53+crypto+crc -fno-semantic-interposition -pipe"

export KCFLAGS="${OPT_FLAGS}"
export KCPPFLAGS="${OPT_FLAGS}"

JOBS=$(nproc)
mkdir -p "$(pwd)/out"

export MAKE_FLAGS="ARCH=${ARCH} \
                   LLVM=1 \
                   LLVM_IAS=1 \
                   CLANG_TRIPLE=${CLANG_TRIPLE} \
                   CROSS_COMPILE=${CROSS_COMPILE} \
                   HOSTCFLAGS=-DOPENSSL_ENGINE_STUBS"

echo "[+] Generating A125F_defconfig..."
make -C "$(pwd)" O="$(pwd)/out" A125F_defconfig ${MAKE_FLAGS}

echo "[+] Starting build process with ${JOBS} CPU threads..."
make -C "$(pwd)" O="$(pwd)/out" -j"${JOBS}" ${MAKE_FLAGS}
