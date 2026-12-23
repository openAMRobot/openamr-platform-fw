#!/bin/bash
# SPDX-License-Identifier: MIT
# Installs the pinned Renode release used by the Renode checks and exports RENODE for later steps.
set -euo pipefail

RENODE_VERSION="1.17.1"
RENODE_URL="https://github.com/renode/renode/releases/download/v${RENODE_VERSION}/renode-${RENODE_VERSION}.linux-portable.tar.gz"
RENODE_SHA256="ac94177678f0ad8f76f0a95bb1b8ad666b448d9a71545b1a06c80b3a847f8d9c"
DEST="${RUNNER_TEMP:-/tmp}/renode"

mkdir -p "$DEST"
curl -fsSL --retry 3 -o "$DEST/renode.tar.gz" "$RENODE_URL"
echo "$RENODE_SHA256  $DEST/renode.tar.gz" | sha256sum -c -
tar -xzf "$DEST/renode.tar.gz" -C "$DEST" --strip-components=1
rm "$DEST/renode.tar.gz"
"$DEST/renode" --version | head -3
if [ -n "${GITHUB_ENV:-}" ]; then
  echo "RENODE=$DEST/renode" >> "$GITHUB_ENV"
fi
