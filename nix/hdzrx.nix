{
  lib,
  rustPlatform,
  pkg-config,
  makeWrapper,
  libusb1,
  wsdr,
  windowLibs,
}:
let
  root = ../.;
in
rustPlatform.buildRustPackage {
  pname = "hdzrx";
  version = (lib.importTOML ../Cargo.toml).workspace.package.version;

  # Only what cargo reads: editing the flake or nix/ does not rebuild the Rust code
  src = lib.fileset.toSource {
    inherit root;
    fileset = lib.fileset.unions [
      ../Cargo.toml
      ../Cargo.lock
      ../crates
      ../udev
      ../assets
    ];
  };
  cargoLock.lockFile = ../Cargo.lock;

  nativeBuildInputs = [
    pkg-config
    makeWrapper
  ];
  buildInputs = [ libusb1 ];
  WSDR_PREFIX = "${wsdr}";

  # The tests of the whole workspace (the decoder's, the bindings' bank unpacking, the app's) run in checkPhase
  cargoTestFlags = [ "--workspace" ];

  postInstall = ''
    install -Dm644 udev/70-hdzrx.rules $out/lib/udev/rules.d/70-hdzrx.rules
  '';
  # winit and softbuffer open the window system's libraries at run time
  postFixup = ''
    wrapProgram $out/bin/hdzrx --prefix LD_LIBRARY_PATH : ${lib.makeLibraryPath windowLibs}
  '';

  meta = {
    description = "HDZero video receiver for Linux with an RTL8812BU USB adapter";
    license = lib.licenses.gpl2Only;
    platforms = lib.platforms.linux;
    mainProgram = "hdzrx";
  };
}
