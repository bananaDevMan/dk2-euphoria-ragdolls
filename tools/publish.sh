#!/bin/bash
# Publish a snapshot of the current commit to the public repo: everything tracked here except the private dev files
# (CLAUDE.md, .claude/, docs/ other than docs/FINDINGS.md). Adds one commit per release on the local branch "public"
# (no history from this private repo) and pushes it with tag <version> to the remote "public".
#   tools/publish.sh v1.0.1          (one time first: git remote add public git@github.com:<user>/<public-repo>.git)
#   tools/publish.sh v1.0.1 --dry-run (build the commit, list its files, push nothing)
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
cd "$here"
ver=${1:?usage: tools/publish.sh <version, e.g. v1.0> [--dry-run]}
[[ $ver =~ ^v[0-9][0-9A-Za-z._-]*$ ]] || { echo "bad version '$ver'" >&2; exit 2; }
dry=${2:-}
git diff --quiet HEAD && git diff --cached --quiet || { echo "uncommitted changes: commit first" >&2; exit 1; }
[ -n "$dry" ] || git remote get-url public >/dev/null 2>&1 || { echo "no 'public' remote (git remote add public ...)" >&2; exit 2; }

idx=$(mktemp); trap 'rm -f "$idx"' EXIT
export GIT_INDEX_FILE=$idx
git read-tree HEAD
git rm -r -q --cached --ignore-unmatch CLAUDE.md .claude
git ls-files -z docs | { grep -zv '^docs/FINDINGS.md$' || true; } | xargs -0r git rm -q --cached
tree=$(git write-tree)
unset GIT_INDEX_FILE

parent=$(git rev-parse -q --verify refs/heads/public || true)
if [ -n "$parent" ] && [ "$(git rev-parse "$parent^{tree}")" = "$tree" ]; then
    echo "public is already at this tree ($parent)"; commit=$parent
else
    msg="Euphoria Ragdolls $ver"$'\n\n'"Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
    commit=$(git commit-tree "$tree" ${parent:+-p "$parent"} -m "$msg")
fi
echo "public commit $commit for $ver:"; git ls-tree -r --name-only "$commit" | sed 's/^/  /'
if [ "$dry" = "--dry-run" ]; then
    echo "dry run: nothing pushed, branch public not moved"; exit 0
fi
git update-ref refs/heads/public "$commit"
git push public "public:main"
git push public "$commit:refs/tags/$ver"
echo "published $ver to $(git remote get-url public)"
