#!/usr/bin/env bash
# Run on the CI runner after uploading the package and its checksum.
set -euo pipefail

channel=${1:?download directory}
prefix=${2:?artifact prefix}
extension=${3:?artifact extension}
key=$(mktemp)
trap 'rm -f -- "$key"' EXIT
printf '%s\n' "${SSH_KEY:?}" > "$key"
printf -v command 'python3 - %q %q %q %q' "${DEPLOY_PATH:?}/$channel" "$prefix" "$extension" "$channel"
ssh -T -i "$key" -o BatchMode=yes -o IdentitiesOnly=yes -o StrictHostKeyChecking=accept-new \
    -p "${SSH_PORT:-22}" -- "${SSH_USERNAME:?}@${SSH_HOST:?}" "$command" <<'PY'
import os
import re
import sys
from datetime import datetime

directory, prefix, extension, channel = sys.argv[1:]
os.chdir(directory)
version = r"v([0-9]{6})(?:-([0-9]+))?"
if channel == "Android/dev":
    version += r"(?:-dev(?:\.([0-9]+))?)?"
pattern = re.compile(re.escape(prefix) + version + re.escape(extension))

# Only complete, nonempty artifact/checksum pairs count towards the three.
files = {}
order = {}
complete_parts = set()
for entry in os.scandir("."):
    artifact = entry.name[:-7] if entry.name.endswith(".sha256") else entry.name
    match = pattern.fullmatch(artifact)
    if not match or not entry.is_file(follow_symlinks=False):
        continue
    try:
        datetime.strptime(match[1], "%y%m%d")
        size = entry.stat(follow_symlinks=False).st_size
    except (ValueError, FileNotFoundError):
        continue
    order[artifact] = tuple(int(part or 0) for part in match.groups())
    files.setdefault(artifact, []).append(entry.name)
    if size:
        complete_parts.add(entry.name)

retained = 0
for artifact in sorted(files, key=lambda name: (order[name], name), reverse=True):
    if retained < 3:
        if artifact in complete_parts and artifact + ".sha256" in complete_parts:
            retained += 1
        continue
    for name in files[artifact]:
        try:
            os.unlink(name)
            print("Removed", name)
        except FileNotFoundError:
            pass
PY
