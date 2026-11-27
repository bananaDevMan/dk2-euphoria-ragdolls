#!/bin/bash
# Put Microsoft's dbghelp.dll + msdia140.dll into Door Kickers 2's Proton prefix, so dk2ml can resolve decorated
# names and the right type layouts (Wine's builtin can't: wrong offsets, see README.md). Needs the launch option
# WINEDLLOVERRIDES="dbghelp=n,b" %command%. Run with the game closed.
#   tools/proton-dbghelp.sh install | uninstall | status
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
sys=${DK2_PREFIX:-$HOME/.local/share/Steam/steamapps/compatdata/1239080/pfx}/drive_c/windows/system32
src=$here/.wine-dev/native
bak=$here/.wine-dev/proton-backup
[ -d "$sys" ] || { echo "no prefix system32 at $sys" >&2; exit 2; }
game_closed() { if pgrep -f '[D]oorKickers2\.exe' >/dev/null; then echo "close Door Kickers 2 first" >&2; exit 2; fi; }

case "${1:-status}" in
install)
    game_closed
    [ -f "$src/dbghelp.dll" ] && [ -f "$src/msdia140.dll" ] || { echo "missing DLLs in $src" >&2; exit 2; }
    mkdir -p "$bak"
    [ -e "$sys/dbghelp.dll" ] || [ -L "$sys/dbghelp.dll" ] || { echo "no dbghelp.dll in $sys" >&2; exit 2; }
    # dbghelp.dll is usually a symlink into the Proton install: save the link itself, never write through it
    # first install, or Proton re-linked it since: (re)save the current link
    if [ -L "$sys/dbghelp.dll" ] || { [ ! -e "$bak/dbghelp.dll" ] && [ ! -L "$bak/dbghelp.dll" ]; }; then
        rm -f "$bak/dbghelp.dll"; cp -P "$sys/dbghelp.dll" "$bak/dbghelp.dll"
    fi
    if [ -e "$sys/msdia140.dll" ] && ! cmp -s "$sys/msdia140.dll" "$src/msdia140.dll" && [ ! -e "$bak/msdia140.dll" ]; then
        cp -P "$sys/msdia140.dll" "$bak/msdia140.dll"
    fi
    rm -f "$sys/dbghelp.dll" "$sys/msdia140.dll"
    cp "$src/dbghelp.dll" "$src/msdia140.dll" "$sys/"
    ;;
uninstall)
    game_closed
    [ -e "$bak/dbghelp.dll" ] || [ -L "$bak/dbghelp.dll" ] || { echo "no backup in $bak" >&2; exit 2; }
    [ -e "$bak/dbghelp.dll" ] || echo "warning: saved link $(readlink "$bak/dbghelp.dll") no longer resolves (Proton updated?)" >&2
    rm -f "$sys/dbghelp.dll"
    cp -P "$bak/dbghelp.dll" "$sys/dbghelp.dll"
    if [ -e "$bak/msdia140.dll" ]; then rm -f "$sys/msdia140.dll"; cp -P "$bak/msdia140.dll" "$sys/msdia140.dll"
    elif cmp -s "$sys/msdia140.dll" "$src/msdia140.dll"; then rm -f "$sys/msdia140.dll"; fi
    ;;
status) ;;
*) echo "usage: $0 install|uninstall|status" >&2; exit 2 ;;
esac
ls -l "$sys/dbghelp.dll" "$sys/msdia140.dll" 2>/dev/null || true
if cmp -s "$sys/dbghelp.dll" "$src/dbghelp.dll" && [ ! -L "$sys/dbghelp.dll" ]; then echo "status: native Microsoft dbghelp installed"
else echo "status: Proton/Wine builtin dbghelp"; fi
