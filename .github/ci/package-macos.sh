#!/usr/bin/env bash
# Builds dist/$PKG_NAME.dmg from the bundle in $STAGE_DIR: a compressed disk
# image with Regard3D.app and a link to /Applications to drag it onto.
set -euo pipefail

: "${STAGE_DIR:?}" "${PKG_NAME:?}" "${RUNNER_TEMP:?}"
mkdir -p dist
work="$RUNNER_TEMP/package"
rm -rf "$work"
mkdir -p "$work/Regard3D"
# ditto keeps the signatures (extended attributes) intact
ditto "$STAGE_DIR" "$work/Regard3D/Regard3D.app"
ln -s /Applications "$work/Regard3D/Applications"

dmg="dist/$PKG_NAME.dmg"
rm -f "$dmg"
# hdiutil occasionally fails on the hosted runners with "Resource busy"
for attempt in 1 2 3 4 5; do
	if hdiutil create -volname Regard3D -srcfolder "$work/Regard3D" \
		-fs HFS+ -format UDZO -imagekey zlib-level=9 -ov "$dmg"; then
		break
	fi
	if [[ $attempt -eq 5 ]]; then
		echo "::error::hdiutil create failed"
		exit 1
	fi
	echo "hdiutil create failed (attempt $attempt), retrying"
	sleep 10
done
hdiutil verify "$dmg"

ls -l dist
