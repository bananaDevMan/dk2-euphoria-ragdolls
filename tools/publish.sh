#!/bin/bash
# Publish a single snapshot on the separate public history. Review new paths
# explicitly before including them in a release.
#   tools/publish.sh v1.4.0 --dry-run
#   tools/publish.sh v1.4.0
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
cd "$here"
ver=${1:?usage: tools/publish.sh <version, e.g. v1.4.0> [--dry-run]}
[[ $ver =~ ^v[0-9][0-9A-Za-z._-]*$ ]] || { echo "bad version '$ver'" >&2; exit 2; }
dry=${2:-}
[[ $# == 1 || ( $# == 2 && $dry == --dry-run ) ]] || { echo "expected --dry-run" >&2; exit 2; }
git diff --quiet HEAD && git diff --cached --quiet || { echo "uncommitted changes: commit first" >&2; exit 1; }
parent=$(git rev-parse --verify refs/heads/public)
if git merge-base HEAD "$parent" >/dev/null; then
    echo "public and private history overlap, refusing to publish" >&2
    exit 1
fi

files=(
    .gitignore CMakeLists.txt LICENSE README.md cmake/clang-cl-xwin.cmake
    docs/FINDINGS.md harness/harness.cpp mod/mod.xml plugin/Plugin.cpp
    ragdoll/{flinch,ragdoll,skeleton,stumble,xpbd}.{cpp,h}
    ragdoll/motion.cpp ragdoll/profile.h ragdoll/rdmath.h
    re/.gitignore re/xref.py
    tests/test_{flinch,math_skeleton,stumble,xpbd}.cpp
    tools/{install,proton-dbghelp,publish,release,symtest}.sh
)
tmp=$(mktemp -d)
trap 'rm -f "$tmp/index" "$tmp/index.lock"; rmdir "$tmp"' EXIT
export GIT_INDEX_FILE="$tmp/index"
git ls-tree -rz HEAD -- "${files[@]}" | git update-index -z --index-info
tree=$(git write-tree)
unset GIT_INDEX_FILE
diff -u <(printf '%s\n' "${files[@]}" | LC_ALL=C sort) <(git ls-tree -r --name-only "$tree" | LC_ALL=C sort)

if [ "$(git rev-parse "$parent^{tree}")" = "$tree" ]; then
    commit=$parent
else
    commit=$(git commit-tree "$tree" -p "$parent" -m "Euphoria Ragdolls $ver")
fi
echo "public commit $commit for $ver:"; git ls-tree -r --name-only "$commit" | sed 's/^/  /'
if [ "$dry" = "--dry-run" ]; then
    echo "dry run: nothing pushed, branch public not moved"; exit 0
fi
git push --atomic --no-follow-tags public "$commit:refs/heads/main" "$commit:refs/tags/$ver"
git update-ref refs/heads/public "$commit" "$parent"
echo "published $ver to $(git remote get-url public)"
