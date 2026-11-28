#!/usr/bin/env bash
# check-macos-deps.sh <Regard3D.app>
# Checks every program and library in the bundle:
# - it is arm64 code;
# - it runs on $MACOSX_DEPLOYMENT_TARGET (LC_BUILD_VERSION minos);
# - each library it loads is either the system's (/usr/lib, /System) or in
#   the bundle, found through @executable_path, @loader_path or one of its
#   rpaths, and it has no absolute rpath (e.g. into the build machine's
#   Homebrew or build tree);
# - Regard3D loads one OpenMP runtime at most;
# and that the bundle's ad hoc signature is valid.
set -euo pipefail

app="$1"
: "${MACOSX_DEPLOYMENT_TARGET:?}"
exe="$app/Contents/MacOS/Regard3D"
failed=0

is_macho() { file -b "$1" | grep -q '^Mach-O'; }
rpaths() { otool -l "$1" | awk '/cmd LC_RPATH/ {getline; getline; print $2}'; }
minos() { otool -l "$1" | awk '/cmd LC_BUILD_VERSION/ {b=1} b && $1 == "minos" {print $2; exit}'; }
# The libraries it loads, without its own install name (a dylib's first entry)
deps() {
	local id
	id="$(otool -D "$1" | tail -n +2)"
	otool -L "$1" | tail -n +2 | awk '{print $1}' | { grep -vxF "${id:-//}" || true; }
}
# version_gt <a> <b>: a > b
version_gt() {
	[[ "$1" != "$2" && "$(printf '%s\n%s\n' "$1" "$2" | sort -V | tail -1)" == "$1" ]]
}
fail() {
	echo "::error::$1"
	failed=1
}

n=0
while IFS= read -r -d '' f; do
	is_macho "$f" || continue
	n=$((n + 1))
	rel="${f#"$app"/}"
	dir="$(dirname "$f")"

	if ! lipo -archs "$f" | grep -qw arm64; then
		fail "$rel is not arm64 code: $(lipo -archs "$f")"
	fi
	m="$(minos "$f")"
	if [[ -n "$m" ]] && version_gt "$m" "$MACOSX_DEPLOYMENT_TARGET"; then
		fail "$rel needs macOS $m, newer than $MACOSX_DEPLOYMENT_TARGET"
	fi

	rps=()
	for rp in $(rpaths "$f"); do
		if [[ "$rp" != @* ]]; then
			fail "$rel has an absolute rpath: $rp"
			continue
		fi
		rp="${rp//@loader_path/$dir}"
		# Every program is in the directory it runs from, and the libraries
		# next to them are loaded by those programs
		rp="${rp//@executable_path/$dir}"
		rps+=("$rp")
	done

	for lib in $(deps "$f"); do
		case "$lib" in
			/usr/lib/* | /System/Library/*) continue ;;
			@executable_path/* | @loader_path/*)
				p="$dir/${lib#@*_path/}"
				[[ -e "$p" ]] || fail "$rel needs $lib, which is not in the bundle" ;;
			@rpath/*)
				found=0
				for rp in "${rps[@]}"; do
					if [[ -e "$rp/${lib#@rpath/}" ]]; then
						found=1
						break
					fi
				done
				[[ $found -eq 1 ]] || fail "$rel needs $lib, which none of its rpaths (${rps[*]:-none}) has" ;;
			*) fail "$rel needs $lib, which is neither the system's nor in the bundle" ;;
		esac
	done
done < <(find "$app/Contents" -type f -print0)

omp="$(otool -L "$exe" | awk '{print $1}' | grep -E 'lib(g|i)?omp' || true)"
if [[ "$(grep -c . <<< "$omp")" -gt 1 ]]; then
	fail "Regard3D loads more than one OpenMP runtime: $(tr '\n' ' ' <<< "$omp")"
fi

if ! codesign --verify --deep --strict --verbose=2 "$app"; then
	fail "the bundle's signature is not valid"
fi

echo "$n Mach-O files checked"
if [[ $failed -ne 0 ]]; then
	exit 1
fi
echo "All libraries are the system's or in the bundle; everything runs on macOS $MACOSX_DEPLOYMENT_TARGET"
