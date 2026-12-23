#!/usr/bin/env bash
# smoke-test-macos.sh <Regard3D.app>
# Starts Regard3D and checks that it is still running after 30 seconds, i.e.
# that the main window and its OpenGL view come up. Leaves the program's
# output, a screenshot and any crash report in $RUNNER_TEMP/smoke-test.
set -euo pipefail

app="$1"
out="${RUNNER_TEMP:?}/smoke-test"
reports="$HOME/Library/Logs/DiagnosticReports"
rm -rf "$out"
mkdir -p "$out"

"$app/Contents/MacOS/Regard3D" > "$out/output.txt" 2>&1 &
pid=$!

alive=1
for _ in $(seq 30); do
	sleep 1
	if ! kill -0 "$pid" 2>/dev/null; then
		alive=0
		break
	fi
done

if [[ $alive -eq 1 ]]; then
	screencapture -x "$out/screenshot.png" || echo "No screenshot"
	kill "$pid"
	wait "$pid" 2>/dev/null || true
	cat "$out/output.txt"
	echo "Regard3D is still running after 30 seconds"
	exit 0
fi

status=0
wait "$pid" || status=$?
cat "$out/output.txt"
echo "::error::Regard3D ended by itself with exit code $status"
# macOS writes the crash report in the background
for _ in $(seq 20); do
	if compgen -G "$reports/Regard3D*.ips" > /dev/null; then
		cp "$reports"/Regard3D*.ips "$out/"
		# The crashed thread's stack and the reason
		head -c 20000 "$out"/Regard3D*.ips
		break
	fi
	sleep 1
done
exit 1
