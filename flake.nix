{
  description = "Kernel development environment with cross-compilation support";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
#    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, ... }:
  let
    mkPkgs = system: import nixpkgs {
      inherit system;
      config = {
        permittedInsecurePackages = [
          "openssl-1.1.1w"
        ];
      };
    };
  in {
    devShells.x86_64-linux.default = import ./shell.nix { pkgs = mkPkgs "x86_64-linux"; };
    devShells.aarch64-linux.default = import ./shell.nix { pkgs = mkPkgs "aarch64-linux"; };
    shellHook = ''
      Use: make ARCH=arm64 CROSS_COMPILE=aarch64-unknown-linux-gnu- -j"$(nproc)" Image to build the kernel.
      Use: make -j"$(nproc)" M=drivers/net/ethernet/realtek modules' to build the r8169soc kernel module
    '';
  };
}
