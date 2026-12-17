# fpvDROID's C++ reference tools for checking the Rust decoder against: hdz_replay (kepyur's HDZero decoder over
# a recording) and kp_gen (the synthetic transmitter). Neither needs the radio, so fpvDROID's CMake is configured
# with FPVDROID_RADIO=OFF: no wifi-sdr, devourer or libusb (its submodules are not in the source at all).
{
  lib,
  stdenv,
  cmake,
  ninja,
  src,
}:
stdenv.mkDerivation {
  pname = "fpvdroid-reference";
  version = "0-unstable";
  inherit src;
  sourceRoot = "source/native";

  nativeBuildInputs = [
    cmake
    ninja
  ];
  cmakeFlags = [ "-DFPVDROID_RADIO=OFF" ];

  ninjaFlags = [
    "hdz_replay"
    "kp_gen"
  ];
  installPhase = ''
    runHook preInstall
    install -Dm755 -t $out/bin hdz_replay kp_gen
    runHook postInstall
  '';

  meta = {
    description = "fpvDROID's hdz_replay and kp_gen, the C++ oracle for hdzrx's decoder";
    homepage = "https://github.com/Auburn/fpvDROID";
    license = lib.licenses.gpl2Only;
    platforms = lib.platforms.linux;
  };
}
