#!/bin/bash
# Package a release into releases/<version>/: the mod folder as the game loads it (mod.xml + native/<name>.dll),
# README.md, COMMIT (the source commit) and <name>-<version>.zip. Needs a clean tree; builds and dry-runs first.
#   tools/release.sh v1.0
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
ver=${1:?usage: tools/release.sh <version, e.g. v1.0>}
[[ $ver =~ ^v[0-9][0-9A-Za-z._-]*$ ]] || { echo "bad version '$ver' (e.g. v1.0)" >&2; exit 2; }
name=$(sed -n 's/^project(\([A-Za-z0-9_]*\).*/\1/p' "$here/CMakeLists.txt")
out=$here/releases/$ver
[ -e "$out" ] && { echo "$out exists: pick a new version or delete it first" >&2; exit 2; }
git -C "$here" diff --quiet HEAD -- plugin ragdoll mod CMakeLists.txt cmake README.md ||
    { echo "uncommitted source changes: commit first" >&2; exit 1; }
cmake --build "$here/build" >/dev/null
log=$(mktemp); trap 'rm -f "$log"' EXIT
"$here/tools/symtest.sh" "$here/build/$name.dll" >"$log" 2>&1 && rc=0 || rc=$?
grep -E "plugin\]|returned|missing|PROBLEM" "$log" || true
[ "$rc" -eq 0 ] && grep -q "plugin init returned 0" "$log" || { echo "dry run failed (exit $rc): no release" >&2; exit 1; }
mkdir -p "$out/$name/native"
cp -r "$here/mod/." "$out/$name/"
cp "$here/build/$name.dll" "$out/$name/native/"
cp "$here/README.md" "$out/"
git -C "$here" describe --tags --always > "$out/COMMIT" # source is clean (checked above)
(cd "$out" && bsdtar -a -cf "$name-$ver.zip" "$name" README.md)
echo "Release $ver ($(cat "$out/COMMIT")) in $out:"; (cd "$out" && find . -type f | sort)
