#!/bin/bash
# Move the specified tag to the current HEAD

set -euo pipefail

if [[ $# -ne 1 || -z "${1:-}" ]]; then
    echo "Error: exactly one tag name is required." >&2
    echo "Usage: $0 <tag>" >&2
    exit 1
fi

tag_name="$1"

# Delete the old tag locally and remotely
git tag -d -- "$tag_name"
git push origin ":refs/tags/$tag_name"

# Create a new tag at the current HEAD
git tag -- "$tag_name"

# Push the new tag
git push origin "refs/tags/$tag_name"

echo "Tag $tag_name moved to $(git rev-parse HEAD)"
