#!/usr/bin/env bash
# Verify what clients can fetch before pruning older releases.
set -euo pipefail

channel=${1:?download directory}
archive=${2:?local archive}
base="https://download.bxirobotics.cn/d/ELF3/$channel"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT

# A successful SCP may target a directory that the public site does not serve.
for attempt in 1 2 3 4; do
    if curl -fsSL --connect-timeout 10 --max-time 30 -o "$tmp/checksum" "$base/$archive.sha256" &&
        cmp -s "$archive.sha256" "$tmp/checksum"; then
        break
    fi
    if (( attempt == 4 )); then
        echo "::error::Missing or stale $base/$archive.sha256. Check the SCP destination and /ELF3 mapping."
        exit 1
    fi
    sleep 15
done

curl -fsSL --connect-timeout 15 --max-time 300 --retry 2 --retry-max-time 360 \
    -o "$tmp/$archive" "$base/$archive"
# Use the locally generated checksum, never a filename from the HTTP response.
(cd "$tmp" && sha256sum -c -) < "$archive.sha256"
