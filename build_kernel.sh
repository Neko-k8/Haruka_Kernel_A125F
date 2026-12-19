#!/bin/bash
set -o pipefail
export TC_DIR="/run/media/shiroyura/Shiroyura/Kernel_Buld/toolchain/neutron-clang-06092026"
export PATH="${TC_DIR}/bin:${PATH}"

export ARCH=arm64
export CLANG_TRIPLE=aarch64-linux-gnu-
export CROSS_COMPILE=aarch64-linux-gnu-

rm -rf out
make mrproper

export OPT_FLAGS="-march=armv8-a+crypto+crc -mtune=cortex-a53 -fno-semantic-interposition -pipe"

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
build_status=${PIPESTATUS[0]}
if [ "${build_status}" -ne 0 ]; then
    echo "[!] Build failed with status ${build_status}"
    exit "${build_status}"
fi

AIK_DIR="${AIK_DIR:-$(dirname "$(pwd)")/AIK-Linux}"
AIK_KERNEL="${AIK_DIR}/split_img/image-new.img-kernel"
AIK_DTB="${AIK_DIR}/split_img/image-new.img-dtb"
if [ -f "${AIK_KERNEL}" ] && [ -f "${AIK_DTB}" ]; then
    cp -f out/arch/arm64/boot/Image.gz "${AIK_KERNEL}"
    cp -f out/arch/arm64/boot/mt6765-dtb.img "${AIK_DTB}"
    echo "[+] Synced Image.gz and mt6765-dtb.img to ${AIK_DIR}/split_img"
else
    echo "[i] AIK split_img not found at ${AIK_DIR}; artifacts are in out/arch/arm64/boot/"
fi
echo "[+] Done: out/arch/arm64/boot/Image-dtb.gz"
echo "[+]       out/arch/arm64/boot/mt6765-dtb.img (A12 image-new.img-dtb)"
echo "[+]       out/arch/arm64/boot/Image.gz-dtb (optional: Image.gz + DTB)"

