#!/bin/sh
# symtest.exe under wine, with paths converted and wine/mesa noise dropped. Runs in a temp dir so symtest.log
# (game-derived, R25) never lands in the repo.
# Usage: tools/symtest.sh --find "Human_Client::*"   |   tools/symtest.sh build/dk2_euphoria.dll [args...]
# Exit code is symtest's; 2 if the setup is wrong.
here=$(cd "$(dirname "$0")/.." && pwd)
game=${DK2_GAME:-$HOME/.local/share/Steam/steamapps/common/DoorKickers2}
exe=$here/third_party/dk2ml-template/tools/symtest.exe
# Wine's builtin dbghelp can't resolve decorated names and picks wrong duplicate type layouts (LOG.md 2026-11-25).
# .wine-dev has Microsoft's dbghelp.dll + msdia140.dll (NuGet Microsoft.Debugging.Platform.DbgEng) in system32.
export WINEPREFIX=${WINEPREFIX:-$here/.wine-dev}
export WINEDLLOVERRIDES="${WINEDLLOVERRIDES:+$WINEDLLOVERRIDES;}dbghelp=n,b"
sys32=$WINEPREFIX/drive_c/windows/system32
{ [ -f "$sys32/msdia140.dll" ] && [ -f "$sys32/dbghelp.dll" ] && [ ! -L "$sys32/dbghelp.dll" ]; } || { echo "no native dbghelp in $WINEPREFIX (see README.md, Tools (Linux))" >&2; exit 2; }
[ -f "$exe" ] || { echo "missing $exe" >&2; exit 2; }
[ -d "$game" ] || { echo "missing game folder $game (set DK2_GAME)" >&2; exit 2; }
wgame=$(winepath -w "$game" 2>/dev/null) || { echo "winepath failed for $game" >&2; exit 2; }
case "$1" in
  --*|"") ;;
  *) p=$(winepath -w "$(realpath "$1")" 2>/dev/null) || { echo "winepath failed for $1" >&2; exit 2; }
     shift; set -- "$p" "$@" ;;
esac
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT INT TERM
(cd "$tmp" && WINEDEBUG=-all wine "$exe" "$wgame" "$@" >out 2>&1); rc=$?
grep -vE 'MESA|pci id for fd|dri2 screen' "$tmp/out"
exit $rc
