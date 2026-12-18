{
  description = "hdzrx: HDZero video receiver for Linux on an RTL8812BU USB adapter (Rust)";

  inputs = {
    # The nixpkgs fpvDROID's shell.nix pins (NixOS 25.11.20260408)
    nixpkgs.url = "github:NixOS/nixpkgs/b5d476ea3060e8e5a804609137458c695a90fc0e";
    # The adapter as an SDR: wifi-sdr's receive core (kepyur-base branch, at fpvDROID's pin) and the devourer
    # driver it builds on (wifi-sdr's pin). Both are patched below with fpvDROID's patches (patches/).
    wifi-sdr = {
      url = "github:gilankpam/wifi-sdr/6b70d2275b29afbd179b0bceaecba2c1c16db2b4";
      flake = false;
    };
    devourer = {
      url = "github:snokvist/devourer/80f0284f5916e0945c3d0e4dbea77c25d699ab0f";
      flake = false;
    };
    # fpvDROID itself, for the C++ reference tools (hdz_replay, kp_replay, kp_gen) the Rust decoders are checked against
    fpvdroid = {
      url = "github:Auburn/fpvDROID/ed3cde4f9d1195d3a4328e04124bd9a61e510dc2";
      flake = false;
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      wifi-sdr,
      devourer,
      fpvdroid,
    }:
    let
      lib = nixpkgs.lib;
      systems = [
        "x86_64-linux"
        "aarch64-linux"
      ];
      forAll = f: lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});

      # The libraries winit and softbuffer open at run time (dlopen), for the window
      windowLibs =
        pkgs: with pkgs; [
          wayland
          libxkbcommon
          xorg.libX11
          xorg.libXcursor
          xorg.libXi
          xorg.libXrandr
        ];

      build =
        pkgs:
        let
          wifiSdrSrc = pkgs.applyPatches {
            name = "wifi-sdr-patched";
            src = wifi-sdr;
            patches = [ ./patches/wifi-sdr-0001-playrx-stream.patch ];
          };
          devourerSrc = pkgs.applyPatches {
            name = "devourer-patched";
            src = devourer;
            patches = [ ./patches/devourer-0001-playrx-usb.patch ];
          };
          wsdr = pkgs.callPackage ./nix/wsdr.nix { inherit wifiSdrSrc devourerSrc; };
        in
        {
          inherit wifiSdrSrc devourerSrc wsdr;
          hdzrx = pkgs.callPackage ./nix/hdzrx.nix {
            inherit wsdr;
            windowLibs = windowLibs pkgs;
          };
          reference = pkgs.callPackage ./nix/reference.nix { src = fpvdroid; };
        };
    in
    {
      packages = forAll (
        pkgs:
        let
          b = build pkgs;
        in
        {
          inherit (b)
            wsdr
            hdzrx
            reference
            wifiSdrSrc
            devourerSrc
            ;
          default = b.hdzrx;
        }
      );

      devShells = forAll (
        pkgs:
        let
          hdzrx = self.packages.${pkgs.stdenv.hostPlatform.system}.hdzrx;
        in
        {
          default = pkgs.mkShell {
            # the package's inputs: pkg-config, wsdr and the libusb it propagates, cargo, rustc
            inputsFrom = [ hdzrx ];
            packages = with pkgs; [
              cargo
              rustc
              clippy
              rustfmt
              rust-analyzer
            ];
            inherit (hdzrx) WSDR_PREFIX;
            RUST_SRC_PATH = "${pkgs.rustPlatform.rustLibSrc}";
            LD_LIBRARY_PATH = lib.makeLibraryPath (windowLibs pkgs);
          };
        }
      );

      checks = forAll (pkgs: {
        inherit (self.packages.${pkgs.stdenv.hostPlatform.system}) hdzrx wsdr;
      });

      formatter = forAll (pkgs: pkgs.nixfmt-rfc-style);

      # NixOS: the udev rule (user access to the adapters) and the rtw88 driver kept off them
      nixosModules.default = import ./nix/module.nix self;
    };
}
