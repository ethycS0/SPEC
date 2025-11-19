{
  description = "SPEC LINK: Serial Protocol Encoding for Communication Session Tool";

  inputs = {
    mirrexagon.url = "github:mirrexagon/nixpkgs-esp-dev";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    mirrexagon.inputs.nixpkgs.follows = "nixpkgs";
  };

  outputs =
    {
      self,
      nixpkgs,
      mirrexagon,
      flake-utils,
    }:
    flake-utils.lib.eachDefaultSystem (
      system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        upstreamShell = mirrexagon.devShells.${system}."esp-idf-full";
      in
      {
        devShells.default = pkgs.mkShell {
          inputsFrom = [ upstreamShell ];
          buildInputs = with pkgs; [
            screen

            binutils
            gcc
            clang-tools
            libgcc
            glibc_multi
            cmake
            python3
            python313Packages.protobuf
          ];

          # shellHook = ''
          #   if command -v zsh &> /dev/null; then
          #     exec zsh
          #   fi
          # '';
        };
      }
    );
}
