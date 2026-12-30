#!/usr/bin/env bash
# smoke-test-macos-tools.sh <Regard3D.dmg>
# Mounts the finished disk image and starts each external tool in it, without
# arguments: they print their usage and exit. Fails if one does not start,
# e.g. because dyld does not find a library, or if it takes libomp.dylib from
# anywhere else than its own directory.
set -euo pipefail

dmg="$1"
mnt="${RUNNER_TEMP:?}/smoke-test-dmg"
log="$RUNNER_TEMP/smoke-test-tool.txt"
mkdir -p "$mnt"
mnt="$(cd "$mnt" && pwd -P)"
hdiutil attach "$dmg" -nobrowse -readonly -mountpoint "$mnt"
trap 'hdiutil detach "$mnt" -force || true' EXIT

is_macho() { file -b "$1" | grep '^Mach-O' > /dev/null; }

failed=0
n=0
n_omp=0
for f in "$mnt"/Regard3D.app/Contents/MacOS/{openmvg,poisson,mve,r3dmvs}/*; do
	if [[ "$f" == *.dylib ]] || ! is_macho "$f"; then
		continue
	fi
	n=$((n + 1))
	rel="${f#"$mnt"/Regard3D.app/Contents/MacOS/}"

	# dyld lists the libraries it loads. Perl sets the variable itself: macOS
	# removes DYLD_* from the environment of the system's programs. Its alarm
	# ends (SIGALRM, 142) a tool that is still running after 30 seconds.
	status=0
	perl -e '$ENV{DYLD_PRINT_LIBRARIES} = 1; alarm 30; exec { $ARGV[0] } @ARGV or exit 127' \
		"$f" > "$log" 2>&1 < /dev/null || status=$?
	if [[ $status -ge 126 && $status -ne 142 ]]; then
		echo "::error::$rel does not start (exit code $status)"
		tail -n 20 "$log"
		failed=1
		continue
	fi

	if otool -L "$f" | grep 'libomp\.dylib' > /dev/null; then
		n_omp=$((n_omp + 1))
		omp="$(grep -a '^dyld.*/libomp\.dylib$' "$log" | sed 's#^[^/]*##' | sort -u || true)"
		if [[ "$omp" != "$(dirname "$f")/libomp.dylib" ]]; then
			echo "::error::$rel loads libomp.dylib from '${omp:-?}', not from its own directory"
			failed=1
		fi
	fi
done

echo "$n tools started, $n_omp of them with libomp.dylib"
if [[ $n_omp -eq 0 ]]; then
	echo "::error::No tool uses libomp.dylib"
	failed=1
fi
exit $failed
