# Haruka Kernel — Samsung Galaxy A125F

Haruka Kernel is a custom Linux kernel for the Samsung Galaxy A12 (SM-A125F),
based on the MediaTek MT6765 platform with eMMC storage. It targets Android 12
while preserving A125F board and vendor behavior and selectively backporting
newer kernel functionality from Linux 5.15+.

- **Base kernel:** Linux 4.19.325-cip137
- **Kernel release:** `4.19.325-cip137-st21+Shigure-V1.8+`
- **Active branch:** `4.19.325-mod`
- **Architecture:** arm64 (MT6765)
- **Defconfig:** `arch/arm64/configs/A125F_defconfig`

## Highlights

### Filesystems and block layer

- EROFS updated with v5.15 support: chunk-based uncompressed files, full
  decompressed length lookup for compressed extents, managed-page cleanup,
  16-byte volume names, and symlink/dirent validation fixes.
- v5.15 block, SCSI, device-mapper, and MMC queue/block glue backported for the
  A125F eMMC storage path. UFS remains disabled.
- Samsung Generic I/O scheduler (SSG) kept as the default scheduler, with
  cgroup support and block-cgroup I/O priority.
- EXT4, F2FS, and EROFS enabled; ZRAM and ZRAM writeback available.

### Memory management

- Maple Tree VMA storage, VMA iterators, and `mmap_lock` tracepoints.
- Multi-Gen LRU (MGLRU) aging/reclaim enabled by default, including per-memcg
  lruvec hooks and a minimal shadow swap cache adapted to the 4.19 page model.
- Per-VMA read locking for page faults with `mmap_lock` fallback.
- Const `vm_flags` with `vm_flags_*` accessor helpers across active drivers.
- Anonymous VMA names via `prctl()` and `/proc/<pid>/{maps,smaps}`.
- Updated userfaultfd support and VMA walk conversions across active paths.
- A125F-specific features preserved: page boost, inline process reclaim,
  `PAGE_STEAL` in-place migration, and speculative page fault handling.

### Networking and performance

- BBRv3 TCP congestion control backported, with BBR as the default congestion
  control and `fq`/`fq_codel` queueing disciplines available.
- MT6765 deep-idle/suspend path optimizations.
- Perfmgr tuning for UI responsiveness, touch boost, GPU boost, and relaxed
  thermal/EAS margins.
- Wi-Fi Gen4m VHT/2.4 GHz capability and association/connect fixes.

### Root and security frameworks

- KernelSU integration with SUSFS 2.4.0 inline hooks, including path, mount,
  kstat, uname, cmdline/bootconfig spoofing, open redirect, and map hiding.
- NoMount VFS framework 2.4.0.
- SELinux enabled by default.

## Current status

- EROFS backport complete.
- v5.15 block/SCSI/DM/MMC backport complete.
- Stage 3 MM backport (Maple Tree, MGLRU, per-VMA locking) builds cleanly with
  the A125F defconfig; runtime/boot validation on hardware is still pending.
- Stage 4 (RCU/locking/timekeeping/signal backports) has not been started.
- Some non-active configuration paths are left untouched; the current A125F
  configuration builds without warnings or unresolved symbols.

## Building

The repository includes `build_kernel.sh`, which generates
`A125F_defconfig`, builds with the configured Neutron Clang toolchain, uses
in-tree `AIK-Linux` to repack an Android 12 boot image, and writes the final
image to `out/image-new.img`.

Requirements:

- Linux build host with GNU make and the required host packages
- Neutron Clang toolchain compatible with `LLVM=1` and `LLVM_IAS=1`
- A populated `AIK-Linux` tree with the original boot-image metadata, kernel,
  dtb, and ramdisk (`AIK-Linux/split_img/image-new.img-*`)

Edit `TC_DIR` in `build_kernel.sh` to point to your toolchain, then run:

```sh
./build_kernel.sh         # ThinLTO (default)
./build_kernel.sh lto     # Full LTO
./build_kernel.sh nolto   # No LTO
```

The script removes `out/` and runs `make mrproper` before building. Main
outputs:

- `out/image-new.img` — repacked boot image
- `out/arch/arm64/boot/Image.gz`
- `out/arch/arm64/boot/mt6765-dtb.img`

The build uses `-march=armv8-a+crypto+crc`, `-mtune=cortex-a53`,
`-fno-semantic-interposition`, and `-pipe` as configured in
`build_kernel.sh`.

## Repository layout

- `arch/arm64/` — A125F/MT6765 arm64 support and defconfig
- `mm/`, `include/linux/` — memory-management and kernel headers
- `fs/`, `block/` — filesystem and block-layer backports
- `KernelSU/` — KernelSU/SUSFS subtree
- `NoMount/` — NoMount VFS framework subtree
- `AIK-Linux/` — Android boot-image unpack/repack tooling
- `build_kernel.sh` — build and boot-image packaging entry point

## Credits

- **Maintainer:** Shiroyura (`Neko-k8`) and Haruka Kernel contributors
- **AI-assisted development:** DeepSeek V4.1 Flash (OpenCode) — backport
  adaptation, cleanup, build validation, and documentation
- Linux kernel, stable/CIP maintainers, and upstream MM, EROFS, block, and
  networking authors
- KernelSU, SUSFS, NoMount, AIK-Linux, and the MediaTek vendor kernel community

This project is licensed under GPL-2.0. See `COPYING`.
