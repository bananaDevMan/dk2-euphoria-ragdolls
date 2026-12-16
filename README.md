# Euphoria Ragdolls for Door Kickers 2

Physics-driven, Euphoria-style deaths and hit reactions. Cosmetic and client-side only: who gets hit, who dies, AI and
gameplay are exactly the same as in the unmodded game. Only how bodies move changes.

## What it does
- **Deaths:** killed humans collapse physically instead of playing a canned clip. Critical kills have a 30% chance
  to drop limp by default. The rest crumple or buckle at the legs. The push from the shot depends on the weapon.
- **Catch the fall:** falling bodies put their arms out toward the ground.
- **Clutch the wound:** some torso and leg deaths keep a hand on the wound while they go down.
- **Flinch and stagger:** living humans jolt away from hits. Sustained fire walks them backwards a few steps. Their real
  position and aim don't change. Bullets stopped by a shield don't stagger, so the shield stays up.
- **Explosions:** blast kills are pushed away from the explosion. Frags give a short shove; rockets, suicide vests and
  breaching charges throw harder. Strength follows the game's own blast force and distance. Arms fly back and legs
  trail, each limb a little differently.
- **Stunned:** flashbangs and frags make humans stagger around dazed, shield their eyes and flail, or duck, for exactly
  as long as the game's own stun.
- **Muscle tone:** limbs keep a little tone for a few seconds after death, and shoulders stiffen near their limits
  instead of stopping dead. Dead arms drift gently towards a relaxed pose (shoulders forward, elbows bent) instead of
  resting over the head.
- **Head-shot tensing:** a few head shots stiffen the arms for 1-3 s (one out, one bent) before the body goes limp, as
  seen after head impacts.
- **Collisions:** bodies collide with walls, furniture and each other (hands included), and with dropped weapons and
  debris. Heads slide off furniture edges instead of catching. Weapon scopes, suppressors and helmet night vision
  stay attached while bodies stagger and fall.

## Requirements
- The Door Kickers 2 Modloader (dk2ml). Install it first; see its README.
- Linux / Steam Deck (Proton): dk2ml needs Microsoft's `dbghelp.dll` and `msdia140.dll` in the game's Proton prefix,
  plus the launch option `WINEDLLOVERRIDES="dbghelp=n,b" %command%`. Wine's built-in dbghelp reads the game's memory
  layout wrong. If that happens, this mod notices and switches itself off (`sanity FAILED` in `dk2ml.log`), so it never
  touches the wrong memory.

## Settings
Esc menu → Modloader settings → **Euphoria Ragdolls**. Changes apply to the next body; no restart needed.
- **On/off:** Ragdolls on death, Catch fall, Flinch on hits, Stagger on hits, Stumble when stunned.
- **Adaptive reactions** is new in v1.4 and enabled automatically on fresh installs and upgrades from v1.3.
  You can turn it off in the Modloader settings.
  When enabled, repeated hits build temporary fatigue.
  Each character has a consistent pace, strength and persistence. A tired character may stop
  after a single recovery step. A persistent one may push once more through a planted hand
  while the arms still have tension. During an upright torso collapse, a character
  can take up to two recovery steps or sink to one knee, even while holding a wound. The torso leans
  toward the supporting foot as the other leg moves. Turning in place still allows recovery.
  A walking character can attempt a step while tipping if the torso is still close to upright.
  If the hips keep dropping after the last step, the supporting knee can give way.
  Low starts skip these reactions. Characters clutching a wound can draw the matching shoulder
  inward, with a deeper bend for the thigh. When stagger is enabled, accumulated fatigue can
  shorten the time the legs and trunk hold up during a fall.
  With Catch fall enabled, a character can tuck their chin, turn a shoulder into a diagonal fall or
  brace against a wall or desk. On diagonal falls, one hand can shield the head while the other
  catches the body. A character may fold over a gripped desktop or bend at the hips and knees
  against a wall behind them. After a missed forward reach, a free hand can also reach sideways.
  A hand can slide down a wall and lets go if the surface disappears or the body
  turns too far around a planted wrist. Contact with fixed surfaces slows rapid
  spins during the first second of a fall. Moving
  objects cannot be used for support. Two falling ragdolls can transfer momentum during contact. Settled
  bodies stay still. An injured leg stays limp.
- **Max simulating ragdolls:** how many bodies move at once. Older settled bodies freeze in place.
- **Hit push:** how hard a killing bullet pushes the hit body part. 1 = realistic (scaled by the weapon).
- **Critical hit limp chance** sets the percentage of critical kills that drop limp. Set it to 100% to restore
  the original behavior. The remaining critical kills split according to the torso and leg weights. If both
  are zero, the mod uses their default ratio of 55 to 25.
- **Zone weights** set the relative chances of limp, torso and leg reactions on non-critical kills.
- **Joint realism:** keeps hips, spine and neck within human ranges. 200 = tested default.
- **Muscle tone after death, Muscle fade time, Shoulder resistance, Relaxed arm pull:** how much the limbs resist after
  death, and how strongly dead arms drift to a relaxed pose (0 = off).
- **Head-shot tensing chance, Clutch wound chance, Flinch strength, Stun duck chance.**
- **Explosion force:** how hard blasts push the bodies they kill. 1 = default, 0 = bodies just collapse.
- **Verbose log:** writes every hit and death to `dk2ml.log`. Turn it on when reporting a bug.
- **Advanced (physics):** damping, friction, rest threshold, body mass and muscle tone for each body part. The defaults
  are the tested values. These are also in `settings.ini`, section `[advanced]`, if you'd rather edit the file.

## Reporting a bug
Turn on Verbose log, reproduce the problem, then send the `dk2ml.log` from the game folder. Lines starting with
`ragdoll failed` are the interesting ones.

## Not supported
Multiplayer has not been tested and is not a goal.

## For developers
- `ragdoll/`: the game-independent physics library (XPBD solver, skeleton, death reactions, flinch, stumble), with unit
  tests in `tests/` and an offline test harness in `harness/`. Run `harness --check` for the standard scenarios,
  `RD_ADAPTIVE=1 harness --check` to repeat them with adaptive reactions, and `harness --adaptive` for the
  balance and surface contact scenarios at 30, 60 and 120 Hz. Run `harness --reactions` for knee drops,
  posture, mirrored wound guards, disappearing supports and collisions between two moving bodies.
  Run `harness --fatigue` for stagger carryover and `harness --settling` for prop contact retries,
  disappearing platforms and natural sleep. Run `harness --landing` to compare persistence,
  floor braces, head shielding and surface poses. Use `harness --handoff` to check the transition from animation
  to physics, including backward pitch, saved pose, linear momentum and turns
  beside a wall or desk.
- `plugin/Plugin.cpp`: the thin dk2ml adapter (hooks, reading and writing bones, collision queries, settings).
- `docs/FINDINGS.md`: what we verified about Door Kickers 2's internals (hook points, struct layouts, damage events,
  collision queries, physics objects). Offsets are for the build named in each section. Useful for any dk2ml mod.
- Code comments sometimes refer to internal design notes (DESIGN, LOG, RESEARCH, DK2ML) and dk2ml's rules (R1-R28)
  that are not part of this repo.

### Building
Needs CMake 3.20+, Ninja, clang and, for the DLL, clang-cl with [xwin](https://github.com/Jake-Shadle/xwin) for the
Windows SDK (the toolchain expects `xwin splat` output in `~/.xwin`; override with `-DXWIN_DIR=...`). Put the [dk2ml](https://github.com/gabrweu/doorkickers-modloader) v1.2.0 release template (the folder with
`dk2ml/dk2ml.h` and `tools/symtest.exe`) in `third_party/dk2ml-template/`.

```sh
# library, tests and harness (Linux)
cmake -S . -B build-host -G Ninja && cmake --build build-host && ctest --test-dir build-host
# the plugin DLL
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/clang-cl-xwin.cmake
cmake --build build
```
### Tools (Linux)
Also needs `wine` (with `winepath`) and, for releases, `bsdtar`.
- **Wine's built-in dbghelp reads the PDB wrong** (decorated names fail and duplicate types resolve to the wrong
  layout, so offsets are off). The tools use a dev Wine prefix at `.wine-dev/` with Microsoft's `dbghelp.dll` and
  `msdia140.dll` (NuGet package `Microsoft.Debugging.Platform.DbgEng`) in `drive_c/windows/system32/`, plus a copy of
  both in `.wine-dev/native/`. Create it with `WINEPREFIX=$PWD/.wine-dev wineboot -i`, then copy the two DLLs in.
- `tools/symtest.sh build/dk2_euphoria.dll` dry-runs the DLL against the game's PDB (must print
  `plugin init returned 0`). `tools/symtest.sh --find "Human_Client::*"` / `--type <T>` look up symbols and layouts.
- `tools/proton-dbghelp.sh install` puts the same two DLLs into the game's Proton prefix (game closed). The game
  then needs the launch option `WINEDLLOVERRIDES="dbghelp=n,b" %command%`.
- `tools/install.sh` dry-runs and copies the mod into the game's `mods_upload` folder. `tools/release.sh <version>`
  packages a release into `releases/`.
- Paths default to the standard Steam locations; set `DK2_GAME` (game folder) or `DK2_PREFIX` (Proton prefix) if
  yours differ.

## License
MIT, see [LICENSE](LICENSE). Door Kickers 2 is © KillHouse Games; this mod is unofficial and not affiliated with
KillHouse Games or NaturalMotion.
