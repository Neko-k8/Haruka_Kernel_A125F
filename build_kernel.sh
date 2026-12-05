#!/bin/bash
export TC_DIR="/home/shiroyura/Kernel_Buld/toolchain/neutron-clang-06092026"
export PATH="${TC_DIR}/bin:${PATH}"

export ARCH=arm64
export CLANG_TRIPLE=aarch64-linux-gnu-
export CROSS_COMPILE=aarch64-linux-gnu-

rm -rf out
make mrproper

export OPT_FLAGS="-march=armv8-a+crypto+crc -mtune=cortex-a53 -fno-semantic-interposition -falign-functions=64 -pipe"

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

# Clean old LTO configs
sed -i '/CONFIG_LTO/d' out/.config
sed -i '/CONFIG_THINLTO/d' out/.config

case $1 in
lto)
    echo "[+] Enabling FULL CLANG LTO..."
    echo "# CONFIG_LTO_NONE is not set" >> out/.config
    echo "# CONFIG_THINLTO is not set" >> out/.config
    echo "# CONFIG_LTO_GCC is not set" >> out/.config
    echo "CONFIG_LTO_CLANG=y" >> out/.config
    ;;
nolto)
    echo "[+] Disabling LTO (NON-LTO)..."
    echo "# CONFIG_LTO_CLANG is not set" >> out/.config
    echo "# CONFIG_THINLTO is not set" >> out/.config
    echo "# CONFIG_LTO_GCC is not set" >> out/.config
    echo "CONFIG_LTO_NONE=y" >> out/.config
    ;;
*)
    echo "[+] Enabling THIN CLANG LTO..."
    echo "# CONFIG_LTO_NONE is not set" >> out/.config
    echo "# CONFIG_LTO_GCC is not set" >> out/.config
    echo "CONFIG_THINLTO=y" >> out/.config
    echo "CONFIG_LTO_CLANG=y" >> out/.config
    ;;
esac

make -C "$(pwd)" O="$(pwd)/out" oldconfig ${MAKE_FLAGS}

echo "[+] Starting build process with ${JOBS} CPU threads..."
make -C "$(pwd)" O="$(pwd)/out" -j"${JOBS}" ${MAKE_FLAGS} 2>&1 | tee compile-a125f.log

