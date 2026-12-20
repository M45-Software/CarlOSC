#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# Render the GitHub release body from the tagged checkout.
set -euo pipefail
tag=${1:?supply the release tag}
repo=${2:?supply the GitHub owner/repo}
summary="$(dirname "$0")/../docs/releases/$tag.md"
if [[ ! -s "$summary" ]]; then
    summary="docs/releases/$tag.md"
fi
printf '> [!WARNING]\n> Experimental, unsupported firmware. Use at your own risk. Incorrect readings, injury, equipment damage, lost calibration or failure to boot are possible. Isolated, current-limited, extra-low-voltage bench use only. Never use on mains or to verify absence of voltage. Disconnect all probes and leads before connecting to a computer.\n\n'
printf '[Read the warnings and hardware checks](https://github.com/%s/tree/%s#install-or-update) · [Matching source and licenses](https://github.com/%s/tree/%s)\n\n' "$repo" "$tag" "$repo" "$tag"
printf '## What changed\n\n'
if [[ -s "$summary" ]]; then
    cat "$summary"
else
    # Direct commits also need to appear when a release has no pull requests.
    range="$tag"
    if previous=$(git describe --tags --match 'v[0-9]*' --abbrev=0 "$tag^" 2>/dev/null); then
        range="$previous..$tag"
    fi
    git log --format='- %s' --reverse "$range"
fi

cat <<'INSTALL'

## Install on a ZT703S

1. Verify internal flash capacity and back up calibration and files first. Keep the filename `ZOYI-703S-FW-V143.ZTK`.
2. With the ZT703S powered off and connected by USB, hold **F1** while turning it on.
3. Use the **FLASH** drive. If you see **RAM**, stop and read the Recovery instructions. Copy only the main installer into the `firmware` folder and let the instrument restart without interrupting power.

CarlOSC copyright © 2026 Carl Frank Otto III. Original CarlOSC source is available under MPL 2.0. Third-party components retain their own licenses.
INSTALL
