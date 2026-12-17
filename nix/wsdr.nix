# wifi-sdr's receive core (wsdrcore) and devourer, static, with the headers and a pkg-config file (wsdr.pc) for
# crates/wsdr's C++ shim. Only the 8822B / 8822C / 8822E dies (wifi-sdr's CMakeLists forces that).
{
  lib,
  stdenv,
  cmake,
  ninja,
  pkg-config,
  xxd,
  pkgsCross,
  libusb1,
  wifiSdrSrc,
  devourerSrc,
}:
let
  # Only as / ld / objcopy on freestanding MIPS16e2 code: the unwrapped binutils. The wrapped one pulls in a cross
  # GCC and glibc for mipsel that the binary cache does not have (fpvDROID's shell.nix).
  mips = pkgsCross.mipsel-linux-gnu.buildPackages.binutils-unwrapped;
  tool = name: "${mips}/bin/${mips.targetPrefix}${name}";
  pcPath = "PKG_CONFIG_PATH_${lib.replaceStrings [ "-" ] [ "_" ] stdenv.hostPlatform.config}";
in
stdenv.mkDerivation {
  pname = "wsdr";
  version = "0-unstable";
  src = ./wsdr;

  nativeBuildInputs = [
    cmake
    ninja
    pkg-config
    xxd
  ];
  buildInputs = [ libusb1 ];
  propagatedBuildInputs = [ libusb1 ]; # wsdr.pc: Requires.private libusb-1.0

  cmakeFlags = [
    "-DWIFI_SDR_DIR=${wifiSdrSrc}"
    "-DDEVOURER_DIR=${devourerSrc}"
    "-DMIPS_AS=${tool "as"}"
    "-DMIPS_LD=${tool "ld"}"
    "-DMIPS_OBJCOPY=${tool "objcopy"}"
  ];

  doInstallCheck = true;
  installCheckPhase = ''
    runHook preInstallCheck
    test -f $out/lib/libwsdrcore.a -a -f $out/lib/libdevourer.a
    test -f $out/include/wsdr/fw/stream8822b.h -a -f $out/include/wsdr/fw/stream8822c.h
    # the headers are complete and the flags right: a translation unit with receiver.h and usbmode.h compiles
    printf '#include "receiver.h"\n#include "usbmode.h"\n#include "stream88xx.h"\n#include "stream_cu.h"\nint main() { return wsdr::Receiver::rate_of(1) == 40e6 ? 0 : 1; }\n' > t.cpp
    # (nixpkgs' pkg-config wrapper searches PKG_CONFIG_PATH_<host triple>, not PKG_CONFIG_PATH)
    addToSearchPath ${pcPath} $out/lib/pkgconfig
    $CXX t.cpp -o t $(pkg-config --cflags --libs --static wsdr)
    ./t
    runHook postInstallCheck
  '';

  meta = {
    description = "wifi-sdr receive core (RTL8812BU / 8812CU as an SDR) and devourer, static libraries";
    homepage = "https://github.com/gilankpam/wifi-sdr";
    license = lib.licenses.gpl2Only;
    platforms = lib.platforms.linux;
  };
}
