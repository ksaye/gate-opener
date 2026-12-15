#!/bin/bash
# Release the gate node firmware: build it, hand it to the bridge host (HA's "Gate Node Firmware" update
# entity then offers it: Install turns on the node's Wi-Fi over LoRa and uploads it through the node's web page), and
# optionally record it as a Gitea release node-v<N> with firmware.bin attached (set GITEA_API and GITEA_USER).
#
# Run from a checkout of gate-opener:  tools/node-release.sh "what changed"
# Bump FW_VERSION in node/src/main.cpp first. Keys stay in ~/src/gatenode/include/secrets.h (never in the repo).
set -euo pipefail
NOTES=${1:?usage: tools/node-release.sh "release notes"}
REPO=$(cd "$(dirname "$0")/.." && pwd)
B=${GATENODE_BUILD_DIR:-~/src/gatenode}
HOME_HOST=${BRIDGE_HOST:?set BRIDGE_HOST=user@host (the machine running the bridge)}
GITEA=${GITEA_API:-}   # e.g. https://git.example.com/api/v1/repos/you/gate-opener

[ -f "$B/include/secrets.h" ] || { echo "missing $B/include/secrets.h (see node/include/secrets.example.h)"; exit 1; }
rsync -a --delete --exclude include/secrets.h --exclude .pio "$REPO/node/" "$B/"
V=$(grep -oP 'FW_VERSION = \K[0-9]+' "$B/src/main.cpp")
echo "== building gate node v$V"
nice docker run --rm -u "$(id -u):$(id -g)" -e HOME=/h -e PLATFORMIO_CORE_DIR=/p -v ~/.cache/pio-docker:/h \
  -v ~/.platformio:/p -v "$B:/w" -w /w python:3.12-slim /h/.local/bin/pio run | grep -E "RAM:|Flash:|SUCCESS|FAILED|error"
BIN=$B/.pio/build/heltec_v2/firmware.bin

echo "== handing v$V to the bridge"
ssh "$HOME_HOST" "cat > /opt/gate-opener/bridge/firmware/.gate-node-v$V.bin && mv /opt/gate-opener/bridge/firmware/.gate-node-v$V.bin /opt/gate-opener/bridge/firmware/gate-node-v$V.bin" < "$BIN"
printf '%s\n' "$NOTES" | ssh "$HOME_HOST" "cat > /opt/gate-opener/bridge/firmware/gate-node-v$V.txt"

if [ -n "$GITEA" ]; then
  echo "== Gitea release node-v$V"
  PW=$(grep -oP "https://${GITEA_USER}:\K[^@]+" ~/.git-credentials)
  REL=$(python3 -c 'import json,sys; print(json.dumps({"tag_name": "node-v"+sys.argv[1], "target_commitish": "main",
    "name": "Gate node v"+sys.argv[1], "body": sys.argv[2]}))' "$V" "$NOTES" |
    curl -sf -u "$GITEA_USER:$PW" -H "Content-Type: application/json" -d @- "$GITEA/releases" | python3 -c 'import json,sys; print(json.load(sys.stdin)["id"])')
  curl -sf -u "$GITEA_USER:$PW" -F "attachment=@$BIN;filename=firmware.bin" "$GITEA/releases/$REL/assets?name=firmware.bin" >/dev/null
fi
echo "== done: v$V offered in HA (Gate Node > Firmware)"
