#!/usr/bin/env bash
# Lays out the application bundle in $STAGE_DIR (stage/Regard3D.app):
#   Contents/MacOS/Regard3D          Regard3D (rpath @executable_path/../Frameworks)
#   Contents/MacOS/{openmvg,poisson,mve,r3dmvs}/
#                                    the external tools, where R3DExternalPrograms
#                                    looks (next to the executable), each with
#                                    the libomp.dylib its programs load from
#                                    their own directory
#   Contents/Frameworks/libomp.dylib OpenMVG's OpenMP runtime, which Regard3D
#                                    loads as @rpath/libomp.dylib
#   Contents/Resources/              the icon, sensor_database.csv and
#                                    DejaVuSans.ttf: wxStandardPaths'
#                                    resources directory, where CameraDBLookup
#                                    and R3DFontHandler look
#   Contents/Resources/licenses/     Regard3D's, the tools', the vcpkg packages'
# and signs everything ad hoc: arm64 code must be signed to run at all, and
# the bundle's signature seals all of it. There is no Developer ID signature
# and no notarization, see README.md for how to open the app.
set -euo pipefail

: "${DEPS_DIR:?}" "${VCPKG_INSTALLED:?}" "${VCPKG_TRIPLET:?}"
app="$PWD/stage/Regard3D.app"
rm -rf "$PWD/stage"
mkdir -p "$PWD/stage"
cp -R build/Regard3D.app "$app"
contents="$app/Contents"
exe="$contents/MacOS/Regard3D"
tools="$DEPS_DIR/tools"
mkdir -p "$contents/Frameworks" "$contents/Resources"

is_macho() { file -b "$1" | grep -q '^Mach-O'; }
rpaths() { otool -l "$1" | awk '/cmd LC_RPATH/ {getline; getline; print $2}'; }

# Regard3D: no symbols, and only the bundle's rpath, not the absolute ones
# CMake adds for the build tree
strip "$exe"
for rp in $(rpaths "$exe"); do
	if [[ "$rp" != @* ]]; then
		install_name_tool -delete_rpath "$rp" "$exe"
	fi
done
if ! rpaths "$exe" | grep -qx '@executable_path/../Frameworks'; then
	install_name_tool -add_rpath '@executable_path/../Frameworks' "$exe"
fi
if otool -L "$exe" | grep -q '@rpath/libomp.dylib'; then
	cp -L "$DEPS_DIR/openmvg/lib/libomp.dylib" "$contents/Frameworks/"
	chmod 755 "$contents/Frameworks/libomp.dylib"
fi

cp src/res/sensor_database.csv "$contents/Resources/"
cp "$DEPS_DIR/dejavu/ttf/DejaVuSans.ttf" "$contents/Resources/"

# The tools, with the libomp.dylib each release ships next to its programs
ext="$contents/MacOS"
mkdir -p "$ext/openmvg" "$ext/poisson" "$ext/mve"
cp -a "$DEPS_DIR"/openmvg/bin/. "$ext/openmvg/"
# OpenMVG's programs look for libomp.dylib in ../lib (since v0.1.4, before
# they did not use OpenMP on macOS): put it next to them instead
cp -L "$DEPS_DIR/openmvg/lib/libomp.dylib" "$ext/openmvg/"
chmod 755 "$ext/openmvg/libomp.dylib"
for f in "$ext"/openmvg/*; do
	if is_macho "$f" && rpaths "$f" | grep -qx '@loader_path/../lib'; then
		install_name_tool -rpath '@loader_path/../lib' '@loader_path' "$f"
	fi
done
# Only the two programs Regard3D runs (and the libraries shipped with
# them), the others are large examples
cp -a "$tools"/PoissonRecon/bin/{PoissonRecon,SurfaceTrimmer} "$ext/poisson/"
cp -a "$tools"/PoissonRecon/bin/*.dylib "$ext/poisson/" 2>/dev/null || true
cp -a "$tools"/mve/bin/. "$ext/mve/"
cp -a "$tools"/smvs/bin/smvsrecon "$tools"/mvs-texturing/bin/texrecon "$ext/mve/"
# smvs and texrecon load libomp.dylib from their own directory as well;
# mve's copy is the one there
for t in smvs mvs-texturing; do
	if [[ ! -e "$ext/mve/libomp.dylib" && -e "$tools/$t/bin/libomp.dylib" ]]; then
		cp -a "$tools/$t/bin/libomp.dylib" "$ext/mve/"
	fi
done
# R3DMVS: one program that needs only the system
if [[ -d "$tools/Regard3D_MVS" ]]; then
	mkdir -p "$ext/r3dmvs"
	cp -a "$tools"/Regard3D_MVS/bin/r3dmvs "$ext/r3dmvs/"
fi

# Licenses
lic="$contents/Resources/licenses"
mkdir -p "$lic/vcpkg"
cp src/licenses/Copyright.txt "$lic/Regard3D.txt"
mkdir -p "$lic/OpenMVG"
for f in LICENSE COPYRIGHT.md AUTHORS; do
	cp "$DEPS_DIR/openmvg/$f" "$lic/OpenMVG/"
done
for t in "$tools"/*/; do
	name="$(basename "$t")"
	mkdir -p "$lic/$name"
	# Everything but the programs and libraries: license files, readme,
	# license/ directory
	find "$t" -mindepth 1 -maxdepth 1 ! -name bin ! -name lib ! -name include -exec cp -r {} "$lic/$name/" \;
done
mkdir -p "$lic/DejaVu"
cp "$DEPS_DIR"/dejavu/LICENSE "$lic/DejaVu/"
for d in "$VCPKG_INSTALLED/$VCPKG_TRIPLET"/share/*/; do
	port="$(basename "$d")"
	if [[ -f "$d/copyright" ]]; then
		cp "$d/copyright" "$lic/vcpkg/$port.txt"
	fi
done

# Where the sources of the shipped programs are
{
	echo "Regard3D ${R3D_VERSION:-} includes the following programs and libraries."
	echo "Their licenses are in the directories next to this file."
	echo
	echo "OpenMVG        https://github.com/rhiestan/openMVG/releases/tag/$OPENMVG_TAG"
	echo "MVE            https://github.com/rhiestan/mve/releases/tag/$MVE_TAG"
	echo "SMVS           https://github.com/rhiestan/smvs/releases/tag/$SMVS_TAG"
	echo "PoissonRecon   https://github.com/rhiestan/PoissonRecon/releases/tag/$POISSONRECON_TAG"
	echo "MVS-Texturing  https://github.com/rhiestan/mvs-texturing/releases/tag/$MVS_TEXTURING_TAG"
	[[ -z "$R3DMVS_TAG" ]] || echo "Regard3D_MVS   https://github.com/rhiestan/Regard3D_MVS/releases/tag/$R3DMVS_TAG"
	echo "DejaVu fonts   https://dejavu-fonts.github.io/ ($DEJAVU_VERSION)"
	echo "LLVM OpenMP    https://github.com/llvm/llvm-project (libomp.dylib, from the OpenMVG and tool releases)"
	echo "Libraries built with vcpkg (https://github.com/microsoft/vcpkg): see vcpkg/"
} > "$lic/README.txt"

# Ad hoc signatures, inside out: the nested programs and libraries first,
# then the bundle, whose signature covers the main executable and seals the
# rest. strip and install_name_tool invalidated Regard3D's signature.
while IFS= read -r -d '' f; do
	if [[ "$f" != "$exe" ]] && is_macho "$f"; then
		codesign --force --sign - "$f"
	fi
done < <(find "$contents/MacOS" "$contents/Frameworks" -type f -print0)
codesign --force --sign - "$app"

echo "STAGE_DIR=$app" >> "$GITHUB_ENV"
du -sh "$app"
find "$app" -maxdepth 3 ! -path "*/licenses/*" | sort
