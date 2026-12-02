{
  description = "kopt: KiCad 10 PCB autorouter and board-check toolkit";

  # Pinned to the revision whose kicad-small 10.0.8 and python 3.14 closures are in the binary cache.
  inputs.nixpkgs.url = "github:NixOS/nixpkgs/f4a03c008967841f2a0b3cb7c436fc6fc31671f6";

  outputs = { self, nixpkgs }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" ];
      forAll = f: nixpkgs.lib.genAttrs systems (s: f nixpkgs.legacyPackages.${s});
      mk = pkgs:
        let
          kicad = pkgs.kicad-small;
          py = pkgs.python3;
          sp = py.sitePackages;
          # board env: pcbnew (from kicad's own base output, same python), geometry, numba
          boardPy = py.withPackages (ps: with ps; [ wxpython numpy shapely scipy numba pillow pytest fastapi uvicorn httpx ]);
          # solver env: ortools only (ortools + pcbnew in one process segfaults)
          solverPy = py.withPackages (ps: with ps; [ ortools numpy pytest ]);
          src = self;
          env = ''
            export KOPT_HOME=''${KOPT_HOME:-${src}}
            export PYTHONPATH="$KOPT_HOME:${kicad.base}/${sp}''${PYTHONPATH:+:$PYTHONPATH}"
            export KOPT_SOLVER_PY="''${KOPT_SOLVER_PY:-${solverPy}/bin/python3}"
            export KOPT_BOARD_PY="''${KOPT_BOARD_PY:-${boardPy}/bin/python3}"
            export KOPT_KICAD_CLI="''${KOPT_KICAD_CLI:-${kicad}/bin/kicad-cli}"
            export KICAD10_FOOTPRINT_DIR="''${KICAD10_FOOTPRINT_DIR:-${kicad.libraries.footprints}/share/kicad/footprints}"
          '';
          # the legacy Python CLI (python -m kopt.cli), deprecated: the Rust `kopt` replaces it
          kopt = pkgs.writeShellScriptBin "kopt-py" ''
            ${env}
            exec ${boardPy}/bin/python3 -m kopt.cli "$@"
          '';
          koptSolve = pkgs.writeShellScriptBin "kopt-solve" ''
            ${env}
            export PYTHONPATH="$KOPT_HOME"
            exec ${solverPy}/bin/python3 -m kopt.solver_worker "$@"
          '';
          # Rust: the `kopt` CLI (+ the `kopt-rs` legacy binary name, one release). The source is rust/ plus the
          # Python modules the embedded pcbnew helper wraps (kopt/*.py, include_str!'d by rust/src/kicad/helper.rs).
          lib = pkgs.lib;
          rsSrc = lib.cleanSourceWith {
            src = ./.;
            filter = path: type:
              let r = lib.removePrefix (toString ./. + "/") (toString path); in
              r == "rust" || r == "kopt" || r == "tests" || r == "tests/golden"
              || (lib.hasPrefix "rust/" r && !(lib.hasPrefix "rust/target" r))
              || (lib.hasPrefix "kopt/" r && lib.hasSuffix ".py" r)
              || (lib.hasPrefix "tests/golden/" r && lib.hasSuffix ".toml" r);
          };
          mkRs = { pname, features ? [ ], extra ? { } }: pkgs.rustPlatform.buildRustPackage ({
            inherit pname;
            version = "0.2.0";
            src = rsSrc;
            cargoRoot = "rust";
            buildAndTestSubdir = "rust";
            cargoLock.lockFile = ./rust/Cargo.lock;
            buildFeatures = features;
            doCheck = true;
            meta = { description = "kopt: KiCad PCB autorouter"; license = lib.licenses.mit; mainProgram = "kopt"; };
          } // extra);
          koptRs = mkRs { pname = "kopt"; };
          # the same with the router zoo's research variants registered (battle harness)
          koptRsResearch = mkRs { pname = "kopt-research"; features = [ "zoo-research" ]; };
          # with the Z3-based research routers (smt implies zoo-research; needs libz3)
          koptSmt = mkRs {
            pname = "kopt-smt";
            features = [ "smt" ];
            extra = { nativeBuildInputs = [ pkgs.pkg-config ]; buildInputs = [ pkgs.z3 ]; };
          };
          # `nix run .#zoo-battle -- --corpus DIR ...`: the internal benchmark (docs/benchmark.md) on the research build
          zooBattle = pkgs.writeShellScriptBin "zoo-battle" ''
            exec ${koptRsResearch}/bin/kopt zoo battle "$@"
          '';
          # repo-level checks without KiCad: the grep gates and the plugin's pure-Python tests
          pyTests = pkgs.runCommand "kopt-pytests" { nativeBuildInputs = [ (py.withPackages (ps: [ ps.pytest ])) ]; } ''
            cp -r ${self} src && chmod -R u+w src && cd src
            python3 -m pytest -q -p no:cacheprovider tests/test_grep_gate.py tests/test_cli_deprecation.py plugins/kicad/tests
            touch $out
          '';
        in { inherit kopt koptSolve koptRs koptRsResearch koptSmt zooBattle pyTests boardPy solverPy kicad env; };
    in {
      # `kopt` (Rust) provides bin/kopt and bin/kopt-rs (legacy name); `kopt-rs` is the same package
      packages = forAll (pkgs: let m = mk pkgs; in {
        default = m.koptRs;
        kopt = m.koptRs;
        kopt-smt = m.koptSmt;
        kopt-rs = m.koptRs;
        kopt-rs-research = m.koptRsResearch;
        zoo-battle = m.zooBattle;
        kopt-py = m.kopt;
        kopt-solve = m.koptSolve;
      });
      # `nix flake check`: the Rust build with its tests (doCheck) and the KiCad-free Python tests
      checks = forAll (pkgs: let m = mk pkgs; in { kopt = m.koptRs; pytests = m.pyTests; });
      apps = forAll (pkgs: let m = mk pkgs; in {
        default = { type = "app"; program = "${m.koptRs}/bin/kopt"; };
        kopt = { type = "app"; program = "${m.koptRs}/bin/kopt"; };
        kopt-py = { type = "app"; program = "${m.kopt}/bin/kopt-py"; };
        kopt-solve = { type = "app"; program = "${m.koptSolve}/bin/kopt-solve"; };
        kopt-rs = { type = "app"; program = "${m.koptRs}/bin/kopt-rs"; };
        zoo-battle = { type = "app"; program = "${m.zooBattle}/bin/zoo-battle"; };
      });
      devShells = forAll (pkgs: let m = mk pkgs; in {
        # board env (default): pcbnew + shapely + numba; solver env reachable via $KOPT_SOLVER_PY
        default = pkgs.mkShell {
          packages = [ m.boardPy m.kicad pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ];
          shellHook = ''
            export KOPT_HOME=$PWD
            ${m.env}
          '';
        };
        # Rust engine with the Z3 zoo algorithms: nix develop .#smt -c cargo build --release --features smt
        smt = pkgs.mkShell {
          packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt pkgs.pkg-config pkgs.z3 ];
        };
        solver = pkgs.mkShell {
          packages = [ m.solverPy ];
          shellHook = ''
            export KOPT_HOME=$PWD
            export PYTHONPATH=$PWD
          '';
        };
      });
    };
}
