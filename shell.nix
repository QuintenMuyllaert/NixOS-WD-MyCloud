{ pkgs ? import <nixpkgs> {
    config = {
      permittedInsecurePackages = [
        "openssl-1.1.1w"
      ];
    };
  }
}:

let
  crossPkgs = pkgs.pkgsCross.aarch64-multiplatform;
  crossPrefix = crossPkgs.stdenv.cc.targetPrefix;
in
pkgs.mkShell {
  name = "kernel-cross-compile-env";

  packages = (with pkgs; [
    gcc
    gnumake
    binutils
    flex
    bison
    bc
    elfutils
    gawk

    openssl
    openssl.dev

    ncurses
    ncurses.dev

    kmod
    perl
    python3
    rsync
    pkg-config
    which
    file
    zlib
    zlib.dev    
    git
    diffutils
    patch
    findutils

    rocmPackages.llvm.llvm
    rocmPackages.llvm.lld
    libguestfs
    openssl
    openssl.dev
    trace-cmd
    python3
    jsonnet
    libelf
    bison
    bindfs
    mkosi-full
    proot
    linuxKernel.packages.linux_5_15.systemtap
    flex
    byacc
    bc
  ]) ++ [
    crossPkgs.stdenv.cc
    crossPkgs.binutils
  ];

  shellHook = ''
    export LC_ALL=C
    export ARCH=arm64
    export CROSS_COMPILE=${crossPrefix}

    # Runtime libs for host-built helper binaries executed during the build
    export LD_LIBRARY_PATH="${pkgs.openssl.out}/lib"

    # Keep host tools native (x86_64). This prevents kconfig/syncconfig
    # helpers from being built for aarch64 and then executed via qemu.
    export HOSTCC="${pkgs.stdenv.cc}/bin/cc"
    export HOSTCXX="${pkgs.stdenv.cc}/bin/c++"
    export HOSTLD="${pkgs.binutils}/bin/ld"
    export AWK=${pkgs.gawk}/bin/awk
    echo "=== Kernel cross-build env ==="
    echo "ARCH=$ARCH"
    echo "CROSS_COMPILE=$CROSS_COMPILE"
    echo "HOSTCC=$HOSTCC"
    echo "AWK=$AWK"
    if command -v "${crossPrefix}gcc" >/dev/null 2>&1; then
      echo "Cross GCC: $(${crossPrefix}gcc --version | head -1)"
    else
      echo "WARNING: ${crossPrefix}gcc not found in PATH"
    fi
    echo 'Use: make ARCH=arm64 CROSS_COMPILE=aarch64-unknown-linux-gnu- -j"$(nproc)" Image to compile'
    echo 'Use: make -j"$(nproc)" M=drivers/net/ethernet/realtek modules to compile the r8196soc ethernet driver kernel module'
  '';
}
