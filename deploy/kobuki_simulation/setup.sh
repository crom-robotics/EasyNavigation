#!/bin/bash
# Makes this directory a workspace to deploy: src/ with the checkouts it builds.
# usage: setup.sh <CROM> <EasyNavigation> <easynav_plugins> <easynav_playgrounds>
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
abs() { (cd "${1:?}" && pwd); }
CROM=$(abs "${1:?the CROM checkout}")
NAV=$(abs "${2:?the EasyNavigation checkout (branch crom)}")
PLUGINS=$(abs "${3:?the easynav_plugins checkout (branch crom)}")
PLAYGROUNDS=$(abs "${4:?the easynav_playgrounds checkout}")
WORLDS=$PLAYGROUNDS/playground_kobuki/easynav_playground_kobuki_worlds
[ -f "$WORLDS/package.xml" ] || { echo "no easynav_playground_kobuki_worlds in $PLAYGROUNDS" >&2; exit 1; }
mkdir -p "$HERE/src"
# Links: crom deploy sends what they point to.
ln -sfn "$CROM" "$HERE/src/CROM"
ln -sfn "$NAV" "$HERE/src/EasyNavigation"
ln -sfn "$PLUGINS" "$HERE/src/easynav_plugins"
ln -sfn "$WORLDS" "$HERE/src/easynav_playground_kobuki_worlds"
cd "$HERE" && pixi lock
echo "workspace ready: crom deploy check, then ./try.sh (or crom deploy to your robot)"
