{
  description = "flight: PX4 SITL / Gazebo / QGroundControl flight-control sim with runtime-swappable Rust stand-ins";

  # nixos-26.05 and rust-overlay, as in ~/src/middleware/flake.nix.
  #
  # What nix provides here: the Rust toolchain, the flightsim binary,
  # QGroundControl (nixpkgs `qgroundcontrol`, binary `QGroundControl`), a
  # docker client, and real Gazebo Harmonic (`gz`) via nix-ros-overlay --
  # see `devShells.default`, which exports the GZ_* variables
  # crates/flight-launch expects.
  #
  # What it does NOT provide: a PX4 package. PX4's SITL build wants a
  # writable source tree and generates code at build time, so it stays a
  # checkout; `devShells.px4` is the toolchain that builds it (`make
  # px4_sitl`, with the gz prefixes on CMAKE_PREFIX_PATH so gz_bridge and
  # the gz_plugins are built). The alternative is the container
  # (docker/px4-gz.Dockerfile, `nix run .#build-px4-image`).
  # crates/flight-launch picks native if FLIGHT_PX4_DIR is set, else the
  # image.
  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-26.05";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
    # The workspace depends on `middleware = { path = "../../middleware" }`
    # (a `middleware` checkout next to the repo holding this directory, e.g. ~/src/middleware beside ~/src/motionControl/flight). A flake build cannot reach
    # outside its own source, so middleware is an input and the build
    # assembles a tree where ../../middleware resolves (see `src` below).
    #
    # Pinned to the middleware commit this was built and tested against
    # (ac0b741, on its `updates-channel` branch), so the build works on any
    # machine. To build against a local checkout, including uncommitted
    # edits once they are committed:
    #   nix build .#flightsim --override-input middleware git+file:///path/to/middleware?ref=HEAD
    middleware = {
      url = "github:jvishnefske/middleware/ac0b741017a4c875798f67cf0c533e6c713e62b2";
      flake = false;
    };
    # Gazebo Harmonic. nixpkgs has no gz-sim/gz-tools at all (only pieces
    # of the old Ignition stack), so ROS Jazzy's `*-vendor` packages from
    # nix-ros-overlay are the route: they build the real gz 8 (Harmonic)
    # libraries and the `gz` CLI. Following this flake's nixpkgs both
    # evaluates and builds (checked), so the overlay does not drag in a
    # second nixpkgs tree with its own glibc and Qt.
    nix-ros-overlay = {
      url = "github:lopsided98/nix-ros-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs = { self, nixpkgs, rust-overlay, middleware, nix-ros-overlay }:
    let
      system = "x86_64-linux";
      pkgs = import nixpkgs {
        inherit system;
        overlays = [ rust-overlay.overlays.default ];
      };
      inherit (pkgs) lib;

      # --- Gazebo Harmonic (gz 8) from ROS Jazzy's vendor packages -------
      #
      # A second `pkgs` with only the ROS overlay, so nix-ros-overlay's
      # python/boost/etc. pins cannot perturb the Rust side.
      #
      # On-disk layout, verified on the realised store paths: each
      # `*-vendor` package installs the upstream gz tree straight into its
      # own prefix -- $out/lib, $out/lib/cmake, $out/lib/pkgconfig,
      # $out/libexec, $out/share/gz -- and uses $out/opt/<pkg>_vendor only
      # for the python bindings, so the search paths below are plain
      # $out/<subdir>. `gz` itself is $out/bin/gz of gz-tools-vendor (the
      # only package with a bin/; it is a binary wrapper that adds Qt paths
      # and XDG_DATA_DIRS and sets no GZ_* variable, so we must).
      rosPkgs = import nixpkgs {
        inherit system;
        overlays = [ nix-ros-overlay.overlays.default ];
      };
      jazzy = rosPkgs.rosPackages.jazzy;

      # gz-sim-vendor propagates the rest, but they are spelled out so the
      # exported paths are a plain function of this list and do not depend
      # on setup-hook ordering inside mkShell. All of them matter:
      # `gz sim` needs sim8.yaml (gz-sim-vendor) and `gz service`/`gz topic`
      # -- which crates/flight-launch's GzCli uses for scene/info, create,
      # set_pose, remove -- need transport13.yaml (gz-transport-vendor).
      gzPackages = with jazzy; [
        gz-sim-vendor
        gz-tools-vendor
        gz-gui-vendor
        gz-transport-vendor
        gz-msgs-vendor
        gz-sensors-vendor
        gz-rendering-vendor
        gz-physics-vendor
        gz-plugin-vendor
        gz-common-vendor
        gz-math-vendor
        gz-utils-vendor
        gz-cmake-vendor
        gz-fuel-tools-vendor
        gz-dartsim-vendor
        gz-ogre-next-vendor
        sdformat-vendor
      ];
      gzSearchPath = sub: lib.makeSearchPathOutput "out" sub gzPackages;

      # `gz` (gz-tools) finds its subcommands by reading <dir>/*.yaml for
      # every dir on GZ_CONFIG_PATH.
      gzConfigPath = gzSearchPath "share/gz";
      # gz-sim 8's own system plugins (Physics, Sensors, UserCommands, ...):
      # 285 .so files, all in the one prefix.
      gzSimPluginPath = "${jazzy.gz-sim-vendor}/lib/gz-sim-8/plugins";
      # gz-sim 8's bundled worlds (127 .sdf) and media. A PX4 checkout's
      # models/worlds are prepended on top of this by
      # flight_launch::env::gz_env, which keeps what it inherits.
      gzSimResourcePath = lib.concatStringsSep ":" [
        "${jazzy.gz-sim-vendor}/share/gz/gz-sim8/worlds"
        "${jazzy.gz-sim-vendor}/share/gz/gz-sim8/media"
      ];
      # For PX4's gz_bridge / gz_plugins: find_package(gz-sim8),
      # gz-transport13, gz-msgs10, sdformat14, ... each live in their own
      # vendor prefix, so every prefix has to be visible.
      gzCmakePrefixPath = lib.concatStringsSep ":" (map (p: "${lib.getOutput "out" p}") gzPackages);
      gzPkgConfigPath = gzSearchPath "lib/pkgconfig";

      # PX4 v1.18.0's gz_plugins set includes optical_flow, whose
      # CMakeLists.txt does an unconditional `find_package(OpenCV
      # REQUIRED)`, so without this `make px4_sitl` dies at configure time
      # with "Could not find a package configuration file provided by
      # OpenCV". nixpkgs 26.05 has opencv 4.13.0 in a single `out` output,
      # with the config at <prefix>/lib/cmake/opencv4/OpenCVConfig.cmake
      # and <prefix>/lib/pkgconfig/opencv4.pc, so the prefix is just the
      # store path -- find_package(OpenCV) matches the `opencv4` directory
      # because cmake's config search globs <prefix>/lib/cmake/<name>*
      # case-insensitively.
      #
      # `opencv`, `opencv4` and `opencv4WithoutCuda` are all the same
      # derivation in this nixpkgs (cudaSupport is already false), so there
      # is no smaller variant to choose; 18.9 MiB from cache.nixos.org.
      opencv = pkgs.opencv4;

      # gz-transport's default discovery is multicast, which does not reach
      # a second process on this host: without GZ_IP, `gz sim -s` comes up
      # fine but every `gz service`/`gz topic` call times out. Same value
      # flight_launch::env::GZ_IP sets on both sides, and the one PX4's own
      # `make px4_sitl gz_x500` uses.
      gzIp = "127.0.0.1";

      # gz-transport-vendor's helper binaries
      # (libexec/gz/transport13/gz-transport-{service,topic}, which `gz
      # service` and `gz topic` exec) are built with an RPATH that omits
      # their own package's $out/lib, so they die with
      #   libgz-transport13.so.13: cannot open shared object file
      # and `gz` then reports a bogus "Version mismatch ... version is []".
      # That breaks everything crates/flight-launch's GzCli does:
      # scene/info, create, set_pose, remove, set_spherical_coordinates.
      #
      # Fixing it properly means overriding gz-transport-vendor, which
      # rebuilds the whole gz stack on top of it, so instead `gz` is
      # wrapped with LD_LIBRARY_PATH over the vendor lib dirs (they hold
      # gz libraries only -- no Qt, nothing that could shadow
      # QGroundControl's) and with the GZ_* variables, so it also works
      # when invoked from outside this shell.
      gzCli = pkgs.runCommand "gz-cli-${jazzy.gz-tools-vendor.version}"
        {
          nativeBuildInputs = [ pkgs.makeWrapper ];
          meta.mainProgram = "gz";
        } ''
        mkdir -p $out/bin
        makeWrapper ${jazzy.gz-tools-vendor}/bin/gz $out/bin/gz \
          --prefix LD_LIBRARY_PATH : ${lib.makeLibraryPath gzPackages} \
          --set-default GZ_IP ${gzIp} \
          --suffix GZ_CONFIG_PATH : ${lib.escapeShellArg gzConfigPath} \
          --suffix GZ_SIM_RESOURCE_PATH : ${lib.escapeShellArg gzSimResourcePath} \
          --suffix GZ_SIM_SYSTEM_PLUGIN_PATH : ${lib.escapeShellArg gzSimPluginPath}
      '';

      toolchain = pkgs.rust-bin.stable.latest.default.override {
        extensions = [ "rust-src" "rust-analyzer" "clippy" "rustfmt" ];
      };
      rustPlatform = pkgs.makeRustPlatform { cargo = toolchain; rustc = toolchain; };

      # The cargo workspace only: no target/, nix files, docker context or
      # justfile, so editing those rebuilds nothing.
      flightSrc = lib.fileset.toSource {
        root = ./.;
        fileset = lib.fileset.difference ./. (lib.fileset.unions [
          (lib.fileset.maybeMissing ./target)
          (lib.fileset.maybeMissing ./docker)
          (lib.fileset.maybeMissing ./justfile)
          ./flake.nix
          (lib.fileset.maybeMissing ./flake.lock)
        ]);
      };

      # <src>/katas/flight and <src>/middleware, so the workspace's
      # `path = "../../middleware"` resolves exactly as in ~/src.
      src = pkgs.runCommand "flight-src" { } ''
        mkdir -p $out/katas
        cp -r ${flightSrc} $out/katas/flight
        cp -r ${middleware} $out/middleware
        chmod -R u+w $out
      '';

      version = (lib.importTOML ./Cargo.toml).workspace.package.version;

      # crates/flightsim (binary `flightsim`) is added later; until then
      # this evaluates but does not build.
      flightsim = rustPlatform.buildRustPackage {
        pname = "flightsim";
        inherit version src;
        sourceRoot = "flight-src/katas/flight";
        cargoLock.lockFile = ./Cargo.lock;
        cargoBuildFlags = [ "-p" "flightsim" "--bin" "flightsim" ];
        # mavlink's build script shells out to git (no-op on the crates.io tarball).
        nativeBuildInputs = [ pkgs.pkg-config pkgs.git pkgs.makeWrapper ];
        # The tests want UDP ports and, for the ignored ones, PX4.
        doCheck = false;
        # `nix run` gets a working Real ground station and Real physics:
        # QGroundControl, xvfb-run for headless runs, and `gz`
        # (flight-launch picks all three up from PATH).
        postInstall = ''
          wrapProgram $out/bin/flightsim \
            --suffix PATH : ${lib.makeBinPath [ pkgs.qgroundcontrol pkgs.xvfb-run gzCli ]}
        '';
        meta = {
          description = "Flight-control sim: PX4/Gazebo/QGC or their Rust stand-ins, switched from a web menu";
          mainProgram = "flightsim";
          license = with lib.licenses; [ mit asl20 ];
        };
      };

      px4Image = "flight-px4-gz:latest";

      # Uses the host's docker (the daemon must match it anyway). The build
      # context is the docker/ directory copied to the store.
      buildPx4Image = pkgs.writeShellApplication {
        name = "build-px4-image";
        text = ''
          if ! command -v docker >/dev/null; then
            echo "build-px4-image: docker not found on PATH" >&2
            exit 1
          fi
          image="''${FLIGHT_PX4_IMAGE:-${px4Image}}"
          echo "building $image from docker/px4-gz.Dockerfile (PX4 + Gazebo Harmonic; takes a while)" >&2
          exec docker build \
            -f ${./docker}/px4-gz.Dockerfile \
            -t "$image" \
            "$@" \
            ${./docker}
        '';
      };

      qgc = pkgs.qgroundcontrol;

      # --- PX4-Autopilot v1.18.0 build dependencies ----------------------
      pp = pkgs.python3Packages;

      # PX4's Tools/setup/requirements.txt pins `empy>=3.3,<4`; nixpkgs
      # 26.05 ships empy 4.2, whose template syntax PX4's .em files do not
      # use (the build dies generating uORB headers). 3.3.4 is a plain
      # setuptools package, so a straight buildPythonPackage is enough.
      empy334 = pp.buildPythonPackage rec {
        pname = "empy";
        version = "3.3.4";
        format = "setuptools";
        src = pkgs.fetchPypi {
          inherit pname version;
          hash = "sha256-c6xJeFtgFHnfTqGKfHm8EwSop8NMArlHLPEgauiPAbM=";
        };
        doCheck = false;
      };

      # Not in nixpkgs, and genuinely required: without it the uORB topic
      # header generation step fails with "Failed to import genmsg". The
      # PyPI sdist is named with an underscore while the distribution is
      # hyphenated, hence the differing pname in fetchPypi.
      pyrosGenmsg = pp.buildPythonPackage rec {
        pname = "pyros-genmsg";
        version = "0.5.8";
        format = "setuptools";
        src = pkgs.fetchPypi {
          pname = "pyros_genmsg";
          inherit version;
          hash = "sha256-PBywfZxA+eYIcph+7Jg6rFvbWSDqd5gDA/scRsMI9Hg=";
        };
        doCheck = false;
      };

      # Note the absence of `future`: PX4 lists it, but nixpkgs' future
      # 1.0.0 is marked unsupported for python 3.13 and breaks evaluation,
      # and px4_sitl does not need it. `pyulog` is likewise missing from
      # nixpkgs and only used for log analysis, so it is left out too.
      px4Python = pkgs.python3.withPackages (p: [
        empy334
        pyrosGenmsg
        p.argcomplete
        p.cerberus
        p.coverage
        p.jinja2
        p.jsonschema
        p.kconfiglib
        p.lark
        p.lxml
        p.matplotlib
        p.numpy
        p.nunavut
        p.packaging
        p.pandas
        p.pkgconfig
        p.psutil
        p.pycryptodome
        p.pygments
        p.pymavlink
        p.pynacl
        p.pyserial
        p.pyyaml
        p.requests
        p.setuptools
        p.six
        p.sympy
        p.toml
        p.wheel
      ]);
    in
    {
      packages.${system} = {
        inherit flightsim;
        default = flightsim;
        build-px4-image = buildPx4Image;
        inherit qgc;
        # Gazebo Harmonic's `gz` CLI, ready to run (`nix run .#gz -- sim ...`).
        gz = gzCli;
      };

      apps.${system} = {
        default = { type = "app"; program = lib.getExe flightsim; meta.description = "Run flightsim"; };
        build-px4-image = {
          type = "app";
          program = lib.getExe buildPx4Image;
          meta.description = "docker build flight-px4-gz:latest (PX4 SITL + Gazebo Harmonic)";
        };
        qgc = { type = "app"; program = lib.getExe qgc; meta.description = "QGroundControl from nixpkgs"; };
        gz = { type = "app"; program = lib.getExe gzCli; meta.description = "Gazebo Harmonic gz CLI (ROS Jazzy vendor build)"; };
      };

      devShells.${system} = {
        default = pkgs.mkShell {
          packages = [
            toolchain
            pkgs.pkg-config
            pkgs.qgroundcontrol
            pkgs.xvfb-run
            pkgs.docker-client
            pkgs.just
            # gzCli first, so its wrapped `gz` shadows gz-tools-vendor's.
          ] ++ [ gzCli ] ++ gzPackages;
          # flight-launch finds QGroundControl on PATH; FLIGHT_QGC overrides.
          FLIGHT_PX4_IMAGE = px4Image;
          # flight_launch::Factory::available greys out the Physics/Real
          # backend unless `gz` is on PATH (which_in "gz"), and GazeboSim
          # refuses to start for the same reason. gz-tools' `gz` dispatches
          # subcommands from GZ_CONFIG_PATH, and
          # flight_launch::env::gz_env prepends the PX4 checkout's
          # models/worlds/plugins to GZ_SIM_RESOURCE_PATH and
          # GZ_SIM_SYSTEM_PLUGIN_PATH, keeping whatever it inherits -- so
          # these three are exactly what it needs from us.
          GZ_IP = gzIp;
          GZ_CONFIG_PATH = gzConfigPath;
          GZ_SIM_RESOURCE_PATH = gzSimResourcePath;
          GZ_SIM_SYSTEM_PLUGIN_PATH = gzSimPluginPath;
          shellHook = ''
            echo "flight dev shell: cargo, clippy, rustfmt, rust-analyzer, just, QGroundControl, docker client, gz (Gazebo Harmonic)"
            if [ -z "''${FLIGHT_PX4_DIR:-}" ]; then
              echo "  PX4: container $FLIGHT_PX4_IMAGE (build: just px4-image),"
              echo "  or build a checkout in \`nix develop .#px4\` and export FLIGHT_PX4_DIR=<it>"
            else
              echo "  PX4: native $FLIGHT_PX4_DIR"
            fi
          '';
        };

        # Builds PX4-Autopilot v1.18.0 SITL natively:
        #   nix develop .#px4
        #   cd <PX4-Autopilot>  &&  make px4_sitl
        # The gz prefixes are on CMAKE_PREFIX_PATH because PX4's
        # src/modules/simulation/gz_bridge/CMakeLists.txt silently skips
        # itself (and the gz_plugins) when find_package(gz-sim8) fails,
        # which leaves every gz_* airframe failing at runtime with
        # "gz_bridge failed". OpenCV is here for the optical_flow gz plugin,
        # which find_package(OpenCV REQUIRED)s unconditionally.
        px4 = pkgs.mkShell {
          packages = [
            pkgs.cmake
            pkgs.ninja
            pkgs.gcc
            pkgs.gnumake
            pkgs.git
            pkgs.gnused
            pkgs.pkg-config
            px4Python
            opencv
            # gzCli first, so its wrapped `gz` shadows gz-tools-vendor's.
          ] ++ [ gzCli ] ++ gzPackages;
          # cmake's and pkg-config's own setup hooks already add every
          # build input here, but PX4 re-exports and filters the
          # environment in places, so set them explicitly as well.
          CMAKE_PREFIX_PATH = "${gzCmakePrefixPath}:${opencv}";
          PKG_CONFIG_PATH = "${gzPkgConfigPath}:${opencv}/lib/pkgconfig";
          GZ_IP = gzIp;
          GZ_CONFIG_PATH = gzConfigPath;
          GZ_SIM_RESOURCE_PATH = gzSimResourcePath;
          GZ_SIM_SYSTEM_PLUGIN_PATH = gzSimPluginPath;
          shellHook = ''
            echo "flight px4 shell: cmake $(cmake --version | head -n1 | cut -d' ' -f3), ninja, gcc, python3 with PX4's build requirements (empy ${empy334.version})"
            echo "  build:  cd <PX4-Autopilot v1.18.0> && make px4_sitl"
            echo "  gz 8 prefixes and OpenCV ${opencv.version} are on CMAKE_PREFIX_PATH, so gz_bridge and all gz_plugins build"
          '';
        };
      };

      formatter.${system} = pkgs.nixpkgs-fmt;
    };
}
