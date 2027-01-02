# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What this is

Regard3D — an open-source, cross-platform **structure-from-motion** GUI application (wxWidgets desktop app).
It takes a set of photographs and produces a 3D model, driving [OpenMVG](https://github.com/openMVG/openMVG)
for the SfM part and a set of bundled command-line executables (R3DMVS, MVE, SMVS, PoissonRecon) for
densification and surface reconstruction. Homepage: <http://www.regard3d.org>.

License: MIT (`src/licenses/Copyright.txt`). Author: Roman Hiestand.

## Repository vs. workspace

This git repo (`Regard3D_git/`) contains **only the Regard3D sources**. It lives inside a larger,
non-versioned build workspace:

```
C:\Projects\Regard3D\
├── Regard3D_git\            <-- this repo
│   ├── src\                 <-- everything; CMake root is src/, not the repo root
│   └── README.md, version.txt
├── openMVG\                 reference checkout of OpenMVG (at tag v2.0; v2.1 fetched).
│                           NOT what gets linked (see "OpenMVG" below). Useful for
│                           diffing API changes between releases.
├── openmvg_build\           stale out-of-tree OpenMVG build (pre-vcpkg)
├── eigen-3.4.0\             stale Eigen source + local install (pre-vcpkg)
├── install\                 stale local install prefix for hand-built deps
├── build_2026\              *** the current build tree *** (vcpkg manifest mode, VS 2026)
├── build_2022\              superseded build tree (vcpkg classic mode, VS 2019) — fallback
├── build-scripts\           legacy per-library MSVC build scripts (pre-vcpkg)
└── *.bat                    configure/build helper scripts
```

Dependencies today come from **vcpkg** at `C:\Projects\vcpkg\vcpkg` (triplet `x64-windows`),
except OpenMVG (see below).
The `build-scripts/` folder is the *older* way of producing dependencies by hand and is largely
historical — treat its `libs_versions.bat` as stale (it still lists Boost 1.62, OpenCV 3.1, Eigen 3.2).

## Building (Windows, current setup)

Dependencies are declared in **`src/vcpkg.json`** (vcpkg *manifest* mode) and pinned by its
`builtin-baseline` to vcpkg release **2026.07.29** (`9e593bb1`). `src/vcpkg-configuration.json`
adds `src/vcpkg-overlay-ports/` — see that directory's README before touching it.

### OpenMVG — not from vcpkg

OpenMVG comes from the fork at <https://github.com/rhiestan/openMVG> (branch `openmvg-fast`),
built and installed separately, and is found through
`-DOpenMVG_DIR=<install prefix>/lib/openMVG/cmake`. On the development machine that is
`D:\Projects\OpenMVG_fast\install` (a clang build of `D:\Projects\OpenMVG_fast\openMVG`, the
same full installation the fork's CI packages), set by `build_regard3d_clang.bat`.

- The fork bundles its own Eigen (3.4), Ceres and FLANN. `src/CMakeLists.txt` detects that
  (`OpenMVG::openMVG_ceres` exists → `R3D_OPENMVG_BUNDLED_DEPS`) and then compiles Regard3D
  against those copies instead of looking for Eigen, Ceres, SuiteSparse, FLANN and glog — two
  Eigens in one binary corrupt every Eigen object passed between them.
- Its include directories are put *before* the vcpkg include directory, so stale OpenMVG headers
  in a vcpkg prefix cannot shadow the fork's.
- The fork is built with clang but **without LTO**, so its libraries are ordinary COFF objects
  that MSVC can link as well. (An earlier local install used ThinLTO, i.e. LLVM bitcode, which
  only clang could link.)
- OpenMP: the fork uses LLVM's runtime (`libomp.dll`, shipped in its `lib/` and `bin/`), and so
  does Regard3D, so there is one runtime for both. With clang that is automatic. With MSVC,
  `src/CMakeLists.txt` compiles Regard3D with `-openmp:llvm` (same runtime interface), excludes
  the Microsoft copy that option asks for (`/NODEFAULTLIB:libomp.lib` / `libompd.lib`), links the
  fork's `libomp.lib` and copies its `libomp.dll` next to the executable. MSVC's own `-openmp`
  (`vcomp`) must not be used: the fork's `OpenMVGConfig.cmake` defines `OpenMP::OpenMP_CXX` as
  `libomp.lib` only, which also requires finding OpenMVG before OpenMP (done). Only
  `opencv_core4.dll` (`opencv4[openmp]`) still uses `vcomp`, in its own module.
- The same fork build provides the `openMVG_main_*` executables in `external_tools\openmvg\`.

Configure from the workspace root:

```bat
create_VStudio_regard3d_2026.bat
```

which does, in effect:

```bat
%R3D_CMAKE% -Wno-dev -S Regard3D_git/src -B build_2026 ^
      -G "Visual Studio 18 2026" -A x64 ^
      -DCMAKE_CONFIGURATION_TYPES=Release;RelWithDebInfo;Debug ^
      -DCMAKE_TOOLCHAIN_FILE=%VCPKG_PATH%\scripts\buildsystems\vcpkg.cmake ^
      -DVCPKG_TARGET_TRIPLET=x64-windows ^
      -DVCPKG_INSTALL_OPTIONS=--clean-after-build
```

Then build `build_2026\Regard3D.sln` (or `<cmake4> --build build_2026 --config Debug`).
Debug and Release both build clean.

The first configure builds ~184 packages into `build_2026/vcpkg_installed` and takes hours.
It does **not** touch the old classic `C:\Projects\vcpkg\vcpkg\installed` tree, which
`build_2022/` still uses — that remains as a fallback.

### The toolset must match vcpkg — this is the sharp edge

vcpkg builds ports with **the newest Visual Studio it finds**, which here is **VS 2026**
(toolset `v145`, MSVC 14.51). The project must use the same toolset. Building the project with
VS 2022 (MSVC 14.44) against those libraries fails at link with unresolved MSVC STL symbols:

```
openMVG_sfm.lib(sfm_report.cpp.obj) : error LNK2019: unresolved external symbol __std_min_element_d_
```

Those `__std_{min,max}_element_*` vectorized helpers exist in the 14.51 STL but not in 14.44 —
i.e. the headers that compiled the libraries are newer than the import lib linking them.

Consequences to know about:
- The `Visual Studio 18 2026` generator requires **CMake 4.x**. The system CMake (3.31.8) only
  knows up to VS 2022, so the build script uses the CMake that **vcpkg downloaded** for its own
  port builds (`$VCPKG/downloads/tools/cmake-4.4.0-windows/...`). That is a vcpkg-managed tool and
  could be cleaned up; installing a standalone CMake 4.x and pointing `R3D_CMAKE` at it is more
  robust. The script fails with an explanatory message if it is missing.
- CMake 4 removed compatibility with `cmake_minimum_required` below 3.5, so all eight vendored
  `src/thirdparty/*/CMakeLists.txt` were bumped from `2.6`/`2.8` to `3.10`.
- If you ever want the project back on VS 2022, pin vcpkg too — a custom triplet setting
  `VCPKG_PLATFORM_TOOLSET v143` and `VCPKG_VISUAL_STUDIO_PATH`. That changes every package's ABI
  hash and rebuilds all 184 from scratch.

Notes / gotchas:
- **The CMake source dir is `src/`, not the repo root.** `vcpkg.json` lives there for that reason.
- Updating dependencies is now a one-line `builtin-baseline` bump — plus re-checking whether the
  overlay ports are still needed.
- The superseded `create_VStudio_regard3d_vcpkg.bat` / `build_2022/` used vcpkg **classic** mode and
  the VS **2019** generator (despite the 2022 name), against a Dec-2022 vcpkg checkout.
- `build_2026/vcpkg_installed` lives *inside* the build tree, so never `rm -rf build_2026` to force
  a reconfigure — that throws away hours of dependency builds. Delete only `CMakeCache.txt` and
  `CMakeFiles/`.
- Some deps are still located by hand-rolled `Find*.cmake` in `src/cmake/`
  (`FindFLANN`, `FindTBB`, `FindVLFEAT`, `FindBLAS`, `FindLAPACK`).
  Where vcpkg ships a proper config package, prefer `find_package(<x> CONFIG REQUIRED)` and drop
  the local module — done for AssImp (and SuiteSparse and glog, which are now only looked
  for when OpenMVG uses an external Ceres).
- `FindVLFEAT.cmake` looks for a library named `vlfeat`/`libvlfeat`, but vcpkg installs `vl.lib`,
  so `VLFEAT_FOUND` is always false. It doesn't matter today because `Regard3DFeatures.cpp` also
  has an unconditional `#undef R3D_HAVE_VLFEAT`, but fix both together if VLFeat is ever wanted.
- OpenMVG's non-installed dependency headers are pulled in with an acknowledged hack:
  `INCLUDE_DIRECTORIES("${wxWidgets_ROOT_DIR}/include/openMVG_dependencies")` — i.e. it abuses the
  wxWidgets root as a stand-in for the vcpkg prefix. Worth cleaning up.

### Current dependency versions (vcpkg x64-windows)

| Library | Version | Notes |
|---|---|---|
| OpenMVG | 2.1 (fork) | **not vcpkg** — see "OpenMVG" above; `OpenMVG::openMVG_*` imported targets |
| OpenCV | 4.12.0 (`opencv4`) | core, flann, imgproc, features2d, calib3d, highgui, imgcodecs, videoio, ml |
| wxWidgets | 3.3.1 | net, gl, aui, adv, core, base |
| Boost | 1.91.0 | serialization, thread, filesystem, chrono, locale, date_time, timer, system, plus header-only **accumulators** and **geometry** |
| Eigen, Ceres, FLANN | bundled with OpenMVG | vcpkg's Eigen 5 still comes in through `opencv4[eigen]`; Regard3D does not use it |
| OpenSceneGraph | 3.6.5 | 3D viewport |
| AssImp | 6.0.4 | model import/export; `find_package(assimp CONFIG)` |
| VLFeat | 2020-07-10 | present but **not actually enabled** — see the note below |
| NLopt | not installed | optional; only if `NLOPT_ROOT_DIR` is set (`R3D_HAVE_NLOPT`) |
| TBB | not installed | optional; `R3D_USE_TBB` / `R3D_USE_TBB_THREADING`, both off by default |

Boost is declared as the modular `boost-*` ports. Note the CMakeLists
`FIND_PACKAGE(Boost ... COMPONENTS ...)` list covers only *linked* Boost libraries — it does not
mention header-only Boost that the sources `#include`. When adding a Boost dependency, check the
actual includes:

```sh
grep -rhoE '#include [<"]boost/[a-zA-Z0-9_/.]+' --include=*.cpp --include=*.h src --exclude-dir=thirdparty
```

Vendored third-party sources live in `src/thirdparty/`: `akaze`, `fast-akaze`, `liop`, `tinyply`,
`sqlite`, `cpuid`, header-only `efanna`, `mrpt`, `hnswlib`, plus a handful of OpenMVG
headers that upstream does not install (`src/thirdparty/openMVG/**`, e.g. `InterfaceMVS.h`,
`SfMPlyHelper.hpp`, `document.h`).

### Compile-time configuration

`src/config.h.in` → generated `config.h` carries the feature flags: `R3D_WIN32/MACOSX/LINUX`,
`R3D_HAVE_OPENMP`, `R3D_HAVE_VLFEAT`, `R3D_HAVE_NLOPT`, `R3D_HAVE_TBB`, `R3D_USE_TBB_THREADING`,
`R3D_HAVE_OPENMVG_VERSION` / `OPENMVG_VERSION`. Every translation unit includes
`src/CommonIncludes.h` first, which pulls in `config.h`, the wxWidgets prologue, and undefines
X11/Windows macro landmines (`Status`, `True`, `False`, `Success`, `ERROR`).

Version numbers live in `src/version.h` and are parsed back out of it by `src/CMakeLists.txt`
(`REGARD3D_VERSION_MAJOR/MINOR/BUILD`, `REGARD3D_COPYRIGHT_YEAR`). Keep the one-macro-per-line
format intact or the CMake regex breaks. User-facing changelog: `README.md` and `version.txt`.

## CI and packages (GitHub Actions)

`.github/workflows/build.yml` builds and packages Regard3D: a Windows job (`windows-2025`), a
Linux job (`ubuntu-22.04`, AppImage) and a macOS job (`macos-15`, arm64, ad hoc signed `.app` in
a `.dmg`; no Developer ID, not notarized).
A `v*` tag also creates a **draft** release with the packages.

- **Nothing but Regard3D is built.** OpenMVG (the full installation `find_package(OpenMVG)`
  uses, plus its `openMVG_main_*` programs) and the external tools come from the GitHub releases
  of `rhiestan/{openMVG,mve,smvs,PoissonRecon,mvs-texturing,Regard3D_MVS}`, pinned by
  the `*_TAG` variables at the top of the workflow (`.github/ci/download-deps.sh`). An empty tag
  skips a tool. The Regard3D_MVS assets are named without the tag's `v` (`r3dmvs-0.1.0-…`) and
  have `r3dmvs` at the top level; `download-deps.sh` moves it into `bin/` like the others'.
  r3dmvs is self-contained (static C runtime, no OpenMP; only glibc on Linux) and needs
  OpenMVG v0.1.3 or later (`openMVG2Colmap -f`). OpenMVS and COLMAP are not packaged, nor is
  CMVS/PMVS (outdated, and it uses a patented algorithm): do not add it back.
- Windows build = `build_regard3d_clang.bat`: LLVM `LLVM_VERSION` (the same as the OpenMVG fork's
  CI), GNU-style clang + ThinLTO + lld, vcpkg `x64-windows` at the `builtin-baseline` of
  `src/vcpkg.json`, installed in a separate step with a files binary cache in `actions/cache`
  (key includes the MSVC version, which is part of every package's ABI hash, and ends in the
  run ID: entries cannot be overwritten, so each run that builds a package saves a new one and
  the restore keys pick the newest). `VCPKG_FORCE_DOWNLOADED_BINARIES=1` makes vcpkg use the
  CMake etc. its baseline pins instead of the runner's, which change with the runner image
  (CMake 4.5 broke boost-locale 1.91). Same in the Linux job.
- `.github/ci/stage-windows.sh` lays out the installation: `Regard3D.exe`, DLLs,
  `osgPlugins-*` (plus the DLLs the plugins import, e.g. `gif.dll`, which applocal misses),
  `libomp.dll`, `sensor_database.csv` (`src/res/`) and `DejaVuSans.ttf` (downloaded) **next to the
  executable** — that is where `CameraDBLookup` and `R3DFontHandler` look when the registry
  values are not set — and the tool directories `openmvg/ poisson/ mve/ r3dmvs/` (smvs and
  texrecon go into `mve/`), plus `licenses/`.
- Each package is its own artifact, uploaded unzipped (`upload-artifact@v7`, `archive: false`):
  `<name>-setup.exe` and the portable `<name>.zip`.
- `.github/ci/check-windows-deps.sh` fails the job if any packaged program imports a DLL that
  is neither packaged, nor Windows, nor the MSVC runtime.
- `src/install/Regard3D.nsi` packs the stage directory (`-DSTAGE_DIR`), runs `vc_redist.x64.exe`
  and removes the tool directories of an earlier installation first. Its uninstaller deletes the
  list of installed files that `package-windows.sh` generates (`-DUNINSTALL_LIST`), never the
  installation directory as a whole. The portable zip gets the MSVC runtime DLLs instead.
- **Linux** runs on `ubuntu-22.04`, the oldest hosted runner, on purpose: the AppImage needs at
  least its glibc (2.35), as do the OpenMVG and tool releases, which are built on it too.
  clang from the LLVM `LLVM_VERSION` release tarball (ThinLTO, lld, `-static-libstdc++`), vcpkg
  `x64-linux` (static, ports built with the runner's GCC; the GCC version is in the cache key).
  GTK 3 and cairo are the **system's**: the overlay ports `gtk3`/`cairo` install nothing (see
  `src/vcpkg-overlay-ports/README.md`), and the AppImage uses the host's GTK. `opencv4[openmp]`
  is Windows-only in `src/vcpkg.json`, as on Linux it would bring GCC's libgomp next to clang's
  libomp. OpenSceneGraph is static there, so `src/CMakeLists.txt` links the plugins
  `Regard3DApp.cpp` registers with `USE_OSGPLUGIN` (vcpkg's `unofficial::osg::osgdb_*` targets).
  OpenMVG's bundled static libjpeg 9/libpng/libtiff/zlib would collide with vcpkg's static
  copies (OpenMVG's image code ended up calling libjpeg-turbo and crashed), so
  `.github/ci/prefix-openmvg-image-libs.sh` renames their symbols to `omvg_*` before configure.
  Regard3D sets no `LD_LIBRARY_PATH` for the tools on Linux/macOS: it would override their
  RUNPATH and hand one tool another's `libomp.so.5`.
- `.github/ci/stage-linux.sh` lays out the AppDir: `usr/bin/Regard3D` (RUNPATH `$ORIGIN/../lib`,
  libomp in `usr/lib/`), the tool directories next to it in `usr/bin/` (RUNPATH `$ORIGIN`, each
  with the libraries its programs need, e.g. libomp, libgomp, libatomic), and `sensor_database.csv`
  plus `DejaVuSans.ttf` in `usr/share/Regard3D/`, which is `wxStandardPaths::GetResourcesDir()`
  there. `.github/ci/linux-libs.sh` lists what may come from the host (glibc, libstdc++, X11,
  Wayland, OpenGL, GTK 3 and its stack); everything else is bundled.
  `.github/ci/check-linux-deps.sh` fails the job if anything is neither, if anything needs a
  glibc newer than 2.35, or if Regard3D loads two OpenMP runtimes. `package-linux.sh` builds the
  AppImage with appimagetool (static runtime: no libfuse2 needed on the host).
- **macOS** runs on `macos-15` (arm64 only), with **AppleClang** like the OpenMVG fork's macOS
  build (Xcode `XCODE_VERSION` if the image has it; its build number is in the cache key) and
  `MACOSX_DEPLOYMENT_TARGET` 15.0, which the OpenMVG and tool releases need anyway. vcpkg
  `arm64-osx` is static, so the OSG plugins are linked as on Linux (vcpkg's osg pulls in
  openimageio on macOS). OpenMP: AppleClang has no runtime; OpenMVGConfig.cmake finds the
  `libomp.dylib` and `omp.h` in the OpenMVG package, and Regard3D loads it as
  `@rpath/libomp.dylib` from `Contents/Frameworks`. The LLVM tarball is downloaded only for
  `llvm-nm`/`llvm-objcopy`/`llvm-ranlib`: `prefix-openmvg-image-libs.sh` is needed here too
  (static libraries on both sides). `.github/ci/stage-macos.sh` lays out the bundle: the tools
  in `Contents/MacOS/<tool>/` next to the executable (each tool release ships the
  `libomp.dylib` its programs load from `@executable_path`), `sensor_database.csv` and
  `DejaVuSans.ttf` in `Contents/Resources/` (`GetResourcesDir()`), licenses there too; then it
  signs every Mach-O file ad hoc and the bundle last. `check-macos-deps.sh` fails the job on a
  library that is neither the system's nor in the bundle, an absolute rpath, non-arm64 code, a
  `minos` above the deployment target, or an invalid signature. `package-macos.sh` makes the
  disk image (`hdiutil`, with an Applications link). `smoke-test-macos.sh` then starts the app and
  fails the job if it ends within 30 s; output, screenshot and crash report are in the
  `smoke-test-macos-arm64` artifact. The vendored hnswlib compiles its SSE/AVX
  distance functions only on x86 (`HNSWLIB_X86_SIMD` in `hnswlib.h`), scalar ones elsewhere.
- There is a single `smvsrecon`: the smvs fork picks its SSE4/AVX2 code at run time (Highway),
  so the old `smvsrecon_SSE41` build is no longer looked for. `texrecon` comes from the
  mvs-texturing release (assets named `texrecon-<tag>-<platform>`).

## Architecture

### Project model — `src/R3DProject.{h,cpp}`

A singleton (`R3DProject::getInstance()`) holding a strict five-level tree that mirrors the
reconstruction pipeline; each level is a nested `std::vector` on its parent:

```
PictureSet  →  ComputeMatches  →  Triangulation  →  Densification  →  Surface
```

Every node derives from `R3DProject::Object` (`id_`, `parentId_`, `runningId_`, `name_`) and carries
its own parameters, an `R3DObjectState` (`OSInvalid` / `OSRunning` / `OSFailed` / `OSFinished`) and
result strings. `id_` is unique project-wide; `runningId_` is unique among siblings and is what names
the on-disk directories. The wxTreeCtrl in the main window maps to these nodes through
`R3DProject::R3DTreeItem` (type + id).

Persistence is **Boost.Serialization XML** (`serialize()` per class). Changing a member means bumping
that class's serialization version and handling the old one — project files in the wild must keep
loading.

`R3DProjectPaths` is the bundle of absolute/relative paths passed to all worker code; obtain it via
`getProjectPathsCM/Tri/Dns/Srf()`. Anything needing a filename should take `R3DProjectPaths` rather
than recompute paths.

### GUI

- `src/Regard3DMainFrameBase.{h,cpp}` is **generated by wxFormBuilder** from
  `src/res/Regard3dMainFrameBase.fbp`. Do not hand-edit it — edit the `.fbp` and regenerate.
- `src/Regard3DMainFrame.{h,cpp}` derives from it and holds all the real logic and event handlers.
- Per-step dialogs are in `src/gui/` (`Regard3DComputeMatchesDialog`, `Regard3DTriangulationDialog`,
  `Regard3DDensificationDialog`, `Regard3DSurfaceDialog`, `Regard3DPictureSetDialog`, …).
- The 3D viewport is OpenSceneGraph embedded in a `wxGLCanvas`: `src/gl/` (`OSGGLCanvas`,
  `GraphicsWindowWX`, `SharedGLContext`) plus `Regard3DModelViewHelper` for scene assembly and
  `R3DModelOperations` for mesh/point-cloud manipulation. OSG renders in its own thread, except on
  macOS (`SingleThreaded`): `wxGLContext::SetCurrent` calls main-thread-only AppKit methods there.
  Sizes and mouse positions go to OSG in physical pixels (`ToPhys`).
- Settings live in `src/utils/Regard3DSettings` (wxConfig-backed).

### Work execution — two mechanisms

**Both are permanent, and both are maintained.** The external tools are the default path, but the
in-process one is deliberately kept so that new libraries — nearest-neighbour matchers above all —
can be tried out inside Regard3D. See *Direction of travel* below.

1. **In-process `wxThread`s** (`src/threads/`) for anything using OpenMVG as a library:
   `R3DFeaturesThread` (keypoints/descriptors), `R3DComputeMatchesThread`, `R3DTriangulationThread`,
   `R3DSmallTasksThread` (exports, model loading, colorization), plus `ImageInfoThread` and
   `PreviewGeneratorThread` for the UI.
2. **External processes** via `wxProcess` for the bundled executables:
   `R3DComputeMatchesProcess`, `R3DTriangulationProcess`, `R3DDensificationProcess` and
   `R3DSurfaceGenProcess`. Each builds an ordered `wxArrayString cmds_`
   and runs them one at a time, advancing in `OnTerminate()` — a small command-queue state machine.
   Executables are discovered at startup by `src/utils/R3DExternalPrograms.cpp`, which expects
   `poisson/`, `mve/`, `openmvg/` (and optionally `cmpmvs/`) subdirectories next to the
   Regard3D executable (overridable in Properties): `PoissonRecon`,
   `SurfaceTrimmer`, `makescene`, `dmrecon`, `scene2pset`, `fssrecon`, `meshclean`, `texrecon`,
   `smvsrecon`, and the OpenMVG tools listed below.
   Optional, offered only when present: `pmvs/` (`pmvs2`, `cmvs`, `genOption`), `openmvs/` (OpenMVS), `colmap_cuda/` / `colmap_nocuda/`
   and `r3dmvs/`.

**R3DMVS** (`r3dmvs/r3dmvs.exe`) is Regard3D's own MVS densifier, run as an external program
(densification type `DTR3DMVS`). The dialog offers Quality (`--preset`), Outlier filter
(Standard = r3dmvs's defaults, which already remove unconfirmed depths and halos / Strong =
`--weak-segment 0.001` / Strongest = also `--min-sources 2`; R3DMVS decisions D51/D52, needs
R3DMVS f89e44c or later), Floating noise filter (Off / Moderate = `--independent-texture 8` /
Strong = `--independent-support`; R3DMVS decision D58, needs R3DMVS d5c5019 / v0.1.1 or
later; separate from the outlier levels because it trades completeness on plain surfaces, not
density), Surface normal filter (Off / Moderate = `--normal-agreement 30` / Strict =
`--normal-agreement 15`; needs R3DMVS v0.1.3 or later; smoother surfaces, does not remove
floating noise) and Point density (Full / Reduced = `--voxel-factor 2`), stored in `r3dmvsPreset_`,
`r3dmvsOutlierFilter_`, `r3dmvsFloatingNoise_` (Densification version 7),
`r3dmvsNormalAgreement_` (version 8) and
`r3dmvsPointDensity_`. Pass every r3dmvs option at
most once: CLI11 rejects repeated single-value options. It reads only COLMAP sparse models
(R3DMVS decision D57): an OpenMVG triangulation is first exported with
`openMVG_main_openMVG2Colmap -f bin` into the densification's `colmap_sparse/` (needs an
openMVG2Colmap with `-f`, OpenMVG fork `c7a57491` or later, which also writes correct track
indices, so `fixColmapPoints3DFile` is not needed there); a COLMAP-native triangulation's own
`<model>/0` is used directly. `--image-dir` is the picture set's image directory, which the
image names in both are relative to. Its
`--progress` lines on stdout drive the progress bar (`R3DDensificationProcess::
handleR3DMVSOutputLine`). Abort sends Ctrl+Break (`R3DExternalPrograms::requestGracefulStop`;
the tool is started with `wxEXEC_MAKE_GROUP_LEADER`), so r3dmvs removes its partial output
itself; it is killed only if it is still running 10 s later. Its depth-map cache
(`r3dmvs_work/`) is deleted after every run. For PoissonRecon and FSSR, the surface step first
rewrites the cloud with `r3dmvs export --for poisson|fssr`; PoissonRecon then gets `--confidence`.

Which of the two runs a step is stored per project node in `computeEngine_` (0 = built-in,
1 = OpenMVG executables) and chosen in the step's dialog. Both ends have to keep working: a change
to one is only half the job.

Threads and processes never touch the GUI directly — they post `wxCommandEvent`s back to
`Regard3DMainFrame` (`sendComputeMatchesFinishedEvent()`, `sendTriangulationFinishedEvent()`,
`sendUpdateProgressBarEvent()`, …), handled in the `OnXxxFinished()` methods.

### SfM specifics

- `src/Regard3DFeatures.cpp` — keypoint detection and description. Detectors: AKAZE, Fast-AKAZE,
  DOG (VLFeat), MSER, ORB, BRISK, GFTT, HARRIS, SimpleBlob, TBMR. Descriptors include LIOP
  (VLFeat-derived, in `src/thirdparty/liop`). `getKpSizeFactor()` holds the per-detector scaling.
- `src/R3DComputeMatches.cpp` — the pipeline's heavyweight (~2700 lines). Putative matching plus
  geometric filtering (F / E / H). Backends behind the "Matching algorithm" choice:
  `0 FLANN`, `4 Brute Force`, `5 MRPT`, `6–8 HNSW`. Implementations are in
  `src/utils/matcher_{hnsw,mrpt,efanna}.h`. The numbers are stored in project files, so a retired
  backend leaves its numbers behind rather than renumbering the rest — `1–3` were KGraph and are
  now unused; `Regard3DComputeMatchesDialog` maps between them and the position in the choice
  control. Adding a matcher means a new number at the end, never a reordering.
- `src/utils/OpenMVGHelper.cpp` — the largest single file; SfM data I/O, SVG match visualisation,
  export to PMVS/CMVS, MVE, NVM (VisualSFM), MeshLab, and track colorization.
- `src/utils/OpenMVGExportToMVS.cpp` — export to the OpenMVS `.mvs` scene format.
- `src/utils/CameraDBLookup` + `UserCameraDB` — sensor-width database (`sensor_database.csv`) and a
  user-editable SQLite override, used to derive focal length from EXIF (`src/utils/ExifParser`).

## Conventions

- C++ with a wxWidgets flavour: `wxString` in GUI/path code, `std::string` at OpenMVG boundaries.
- Member variables carry a **trailing underscore** (`pMainFrame_`, `matchingAlgorithm_`);
  pointer members are conventionally prefixed `p`.
- Tabs for indentation in Regard3D-authored files; OpenMVG-derived files (parts of
  `R3DComputeMatches.cpp`, `OpenMVGExportToMVS.cpp`) keep upstream's 2-space style — match the
  surrounding block.
- Old-style uppercase CMake commands (`FIND_PACKAGE`, `SET`, `IF/ENDIF(cond)`) dominate
  `src/CMakeLists.txt`; newer additions use lowercase. Match the local style.
- Every source file starts with the MIT copyright header — copy it into new files.
- Branching: `master` is the release branch, `develop` is where work lands and is merged into
  `master` at release time.

## Direction of travel — OpenMVG command-line tools alongside the library

**This is the guiding intent for current work.** Feature detection, matching and triangulation can
be run by the **OpenMVG command-line executables** as well as by the linked library, and the
executables are the default: tracking a set of executables across OpenMVG releases is far less work
than tracking its C++ API.

**The in-process path is not being retired.** It is what makes it possible to try a new library
inside Regard3D — a nearest-neighbour matcher, a detector, a descriptor — and compare it against the
others on the same pictures. That is worth keeping even though the executables carry the everyday
work. So new external steps are added *next to* the in-process one, following the pattern of
`R3DComputeMatchesProcess` / `R3DTriangulationProcess`: build an ordered command list, run it
through `wxProcess`, advance in `OnTerminate()`.

The relevant OpenMVG 2.1 tools (built with the OpenMVG fork; Regard3D finds them once they are
copied into `external_tools\openmvg\`):

| Step | Executable |
|---|---|
| Image listing / SfM_Data init | `openMVG_main_SfMInit_ImageListing` |
| Features | `openMVG_main_ComputeFeatures`, `openMVG_main_ComputeFeatures_OpenCV` |
| Pair generation | `openMVG_main_PairGenerator` |
| Putative matching | `openMVG_main_ComputeMatches` |
| Geometric filtering (F/E/H) | `openMVG_main_GeometricFilter` |
| Triangulation / SfM | `openMVG_main_SfM` (incremental, incrementalv2, global) |
| Colorization | `openMVG_main_ComputeSfM_DataColor` |
| Exports | `openMVG_main_openMVG2PMVS`, `…2MVE2`, `…2openMVS`, `…2MESHLAB`, `…2NVM`, … |

`../openmvg_bla.txt` in the workspace root holds captured `--help` output for
`ComputeFeatures`, `ComputeFeatures_OpenCV`, `ComputeMatches` and `SfM` — the initial scoping notes
for this migration.

Consequences worth knowing before "fixing" anything that looks broken:

- **The console output window works for both paths, through the C++ streams.**
  `Regard3DConsoleOutputFrame` swaps the stream buffer of `std::cout`/`std::cerr`
  (`USE_STREAMBUF_CAPTURE`), which catches OpenMVG 2.x's `OPENMVG_LOG_*` from the linked library as
  well as the redirected output of the executables. minilog is gone and every `MLOG <<` is still
  commented out; nothing depends on it any more.
- Reconstruction quality/parameter surface will change: the CLI exposes OpenMVG's own describers
  (SIFT, SIFT_ANATOMY, AKAZE_FLOAT, AKAZE_MLDB, plus AKAZE_OPENCV/SIFT_OPENCV) and its own
  nearest-neighbour methods, not Regard3D's custom detector/descriptor combinations
  (Fast-AKAZE, LIOP, TBMR, …) or its custom matchers (MRPT, HNSW, EFANNA). The two sets stay
  different on purpose — and remember GUI indices are persisted in project files.
- The vendored `src/thirdparty/{akaze,fast-akaze,liop,efanna,mrpt,hnswlib}` and the matcher headers
  in `src/utils/matcher_*.h` serve the in-process path, which stays — they are the library testbed,
  not leftovers. Retire one only when it is genuinely dead, the way `kgraph` was.
- OpenMVG's binary/text intermediate files (`sfm_data.json/bin`, `matches.putative.*`,
  `matches.f/e/h.*`) become the interface between steps, so `R3DProjectPaths` filenames must line up
  with what the tools expect on the command line.

## Current state

Work happens on `develop`. The toolchain move and the first external steps are **committed**; a
Debug build of `build_2026` links and produces `build_2026\Debug\Regard3D.exe`.

| Commit | What it brought |
|---|---|
| `0750f57` | vcpkg + OpenMVG 2.1 + wxWidgets 3.3.1 under VS 2026; minilog and kgraph dropped |
| `1a6640b` | console output window works again, by capturing the C++ streams |
| `8e09349` | features and matching through the OpenMVG executables |
| `1dfcd12` | triangulation through `openMVG_main_SfM` |
| `f243985` | external tools registered and discoverable; Abort button kills the running one |

`R3DExternalPrograms` looks for six executables in the `openmvg/` directory: `ComputeFeatures`,
`ComputeFeatures_OpenCV`, `PairGenerator`, `ComputeMatches`, `GeometricFilter` and `SfM`. The
`_OpenCV` one needs an OpenMVG built with OpenCV (the fork's build has `OpenMVG_USE_OPENCV=OFF`), so the describers that need it
(`AKAZE_OPENCV`, `SIFT_OPENCV`) are unusable unless it is built by hand; the compute matches dialog
checks for it and says so.

Left over from the OpenMVG 1.4 → 2.1 move:

- `C_Progress_display` (`third_party/progress/progress.hpp`) was replaced upstream by
  `openMVG::system::LoggerProgress` (`openMVG/system/loggerprogress.hpp`). Converted in
  `OpenMVGHelper.cpp`, still commented out in `OpenMVGExportToMVS.cpp`.
- `OpenMVGHelper::exportMatches` — the per-pair match SVGs — has its whole body inside `#if 0`,
  and still calls `C_Progress_display`. Both callers in `R3DComputeMatches.cpp` therefore do
  nothing. Enabling it means converting that progress bar too.
- **AssImp** switched from the versioned `assimp-4.0` module path to `find_package(assimp CONFIG)`
  and the `assimp::assimp` imported target.
- Assorted MSVC warning fixes (float literal suffixes, explicit casts) plus an `#undef isnan` after
  the VLFeat headers in `Regard3DFeatures.cpp`.

Not yet available through the executables, so still library-only: track colorization
(`openMVG_main_ComputeSfM_DataColor`) and every export (`openMVG_main_openMVG2PMVS`, `…2MVE2`,
`…2openMVS`, `…2MESHLAB`, `…2NVM`).

## Things to watch

- Changing anything serialized in `R3DProject` breaks existing project files unless versioned.
- GUI enum indices (matching algorithm, camera model, densification/surface type) are persisted as
  integers — reordering a `wxChoice` silently changes the meaning of old projects.
- macOS/Linux code paths still exist throughout `CMakeLists.txt` and `R3DExternalPrograms.cpp` but
  are untested in the current vcpkg setup; don't delete them casually, but don't assume they work.
