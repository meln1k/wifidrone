# NixOS: hdzrx installed, its udev rule (the logged-in user may open the adapters), and the rtw88 driver kept off
# the 8812BU.  imports = [ hdzrx.nixosModules.default ]; programs.hdzrx.enable = true;
self:
{
  config,
  lib,
  pkgs,
  ...
}:
let
  cfg = config.programs.hdzrx;
in
{
  options.programs.hdzrx = {
    enable = lib.mkEnableOption "hdzrx, the HDZero receiver for an RTL8812BU adapter";
    package = lib.mkOption {
      type = lib.types.package;
      default = self.packages.${pkgs.stdenv.hostPlatform.system}.hdzrx;
      defaultText = lib.literalExpression "hdzrx.packages.\${system}.hdzrx";
    };
    blacklistRtw88 = lib.mkOption {
      type = lib.types.bool;
      default = true;
      description = ''
        Keep the in-kernel rtw88_8822bu driver from claiming the adapter (it also takes every other RTL8822BU
        Wi-Fi card on this machine out of use).
      '';
    };
  };

  config = lib.mkIf cfg.enable {
    environment.systemPackages = [ cfg.package ];
    services.udev.packages = [ cfg.package ];
    boot.blacklistedKernelModules = lib.mkIf cfg.blacklistRtw88 [ "rtw88_8822bu" ];
  };
}
