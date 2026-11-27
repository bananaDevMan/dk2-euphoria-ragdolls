#!/bin/bash
# Dev install (Linux/Proton), like the template's install.ps1: dry run, then copy mod/ + the DLL into the game's
# mods_upload/<name>/ inside the Proton prefix. Mods there load without the Workshop prompt. Game must be closed.
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
name=$(sed -n 's/^project(\([A-Za-z0-9_]*\).*/\1/p' "$here/CMakeLists.txt")
[ -n "$name" ] || { echo "no project() name in CMakeLists.txt" >&2; exit 2; }
dll=${DK2_DLL:-$here/build/$name.dll}
dest=${DK2_PREFIX:-$HOME/.local/share/Steam/steamapps/compatdata/1239080/pfx}/drive_c/users/steamuser/AppData/Local/KillHouseGames/DoorKickers2/mods_upload/$name
[ -f "$dll" ] || { echo "build first: $dll missing" >&2; exit 2; }
if pgrep -f '[D]oorKickers2\.exe' >/dev/null; then echo "close Door Kickers 2 first (it locks the DLL)" >&2; exit 2; fi
[ -d "$(dirname "$dest")" ] || { echo "no mods_upload folder at $(dirname "$dest")" >&2; exit 2; }
log=$(mktemp); trap 'rm -f "$log"' EXIT
"$here/tools/symtest.sh" "$dll" >"$log" 2>&1 && rc=0 || rc=$?
grep -E "plugin\]|dry run|returned|missing|PROBLEM" "$log" || true
[ "$rc" -eq 0 ] || { echo "dry run failed (exit $rc): not installing" >&2; exit 1; }
mkdir -p "$dest/native"
cp -r "$here/mod/." "$dest/"
cp "$dll" "$dest/native/"
echo "Installed to $dest"
