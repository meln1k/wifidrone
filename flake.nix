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
  };

  outputs = { self, nixpkgs, wifi-sdr, devourer }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" ];
      forAll = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
    in
    {
      packages = forAll (pkgs: {
        default = pkgs.hello; # replaced by the hdzrx package
      });

      devShells = forAll (pkgs: {
        default = pkgs.mkShell {
          packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt pkgs.rust-analyzer ];
        };
      });
    };
}
