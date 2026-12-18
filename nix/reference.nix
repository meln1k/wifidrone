# fpvDROID's C++ reference tools for checking the Rust decoders against: hdz_replay (kepyur's HDZero decoder over
# a recording), kp_replay (the analog decoder over one) and kp_gen (the synthetic transmitter). None needs the
# radio, so fpvDROID's CMake is configured with FPVDROID_RADIO=OFF: no wifi-sdr, devourer or libusb (its submodules
# are not in the source at all).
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
  # The analog decoder without -ffast-math, so that its frames are the Rust port's to the byte (crates/analog). The
  # HDZero decoder keeps it: its port matches on clean signals, where fast-math's last bits do not reach a pixel.
  postPatch = ''
    substituteInPlace CMakeLists.txt --replace-fail \
      "target_compile_options(fpvdroid_dsp PRIVATE -O3 -ffast-math" \
      "target_compile_options(fpvdroid_dsp PRIVATE -O3 -ffp-contract=off"
  '';

  ninjaFlags = [
    "hdz_replay"
    "kp_replay"
    "kp_gen"
  ];
  installPhase = ''
    runHook preInstall
    install -Dm755 -t $out/bin hdz_replay kp_replay kp_gen
    runHook postInstall
  '';

  meta = {
    description = "fpvDROID's hdz_replay, kp_replay and kp_gen, the C++ oracle for hdzrx's decoders";
    homepage = "https://github.com/Auburn/fpvDROID";
    license = lib.licenses.gpl2Only;
    platforms = lib.platforms.linux;
  };
}
