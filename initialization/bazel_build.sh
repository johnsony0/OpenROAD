#!/usr/bin/env bash
# Build //:openroad on this machine (cepool) for the A* ISPD18 flow.
#
#   initialization/bazel_build.sh [extra bazel build args]
#
# - Bazel's output root and caches live on local disk (/tmp/jy5187_bazel):
#   on the NFS home, archive extraction and git checkouts time out.
# - sv-lang 10.0.bcr.2 comes from a local copy (see its README.recovery):
#   GitHub's regenerated tarball of slang@f04e8156 no longer matches the
#   registry hash (only .git_archival.txt differs).
# - Bazelisk fetches the Bazel version in .bazelversion.
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cache=${BAZEL_CACHE_ROOT:-/tmp/jy5187_bazel}
svlang=${SVLANG_OVERRIDE:-"$root/../bazel-overrides/sv-lang-10.0.bcr.2"}
bazelisk=${BAZELISK:-"$(command -v bazelisk || echo /home/jy5187/.local/bin/bazelisk)"}
export BAZELISK_HOME="$cache/bazelisk"
cd "$root"
exec "$bazelisk" --output_user_root="$cache" build //:openroad \
  --disk_cache="$cache/disk-cache" \
  --repository_cache="$cache/repo-cache" \
  --override_module=sv-lang="$svlang" \
  --curses=no --color=no --show_progress_rate_limit=60 \
  "$@"
