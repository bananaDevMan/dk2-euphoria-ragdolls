# FINDINGS (Phase 2 RE recon)

Started 2026-11-25 and verified against symtest: the hook names are unique, and the offsets of sSkeleton/nodes,
nodeMatrices, matInitialGlobalInv, m_pAnimManager, m_bHiddenInFOW, m_health and m_origin match. Later sections were
added as the mod grew; each says what was VERIFIED (PDB, disassembly or in game) and what is a HYPOTHESIS.

Game build: Steam buildid 20072026 (game version 112).
- **Offsets** come from `tools/symtest.sh` using the `.wine-dev` prefix (native Microsoft dbghelp + msdia140). That's
  what the loader sees in game once the Proton prefix has the same DLLs.
- **Code evidence** comes from local disassembly of DoorKickers2.exe (kept outside the repo, R25). Code addresses
  (e.g. `@1401e8d20`) are image virtual addresses for this build (base 0x140000000).
- Dumps and disassembly are kept outside the repo (R25).

Tags: **VERIFIED** = seen in symtest output and/or disassembly. **UNVERIFIED** = inference that needs a runtime log.
Offsets are decimal bytes from the start of the object; hex is the displacement seen in code.

## 0. Name resolution (Proton)
- **Earlier runs used wrong layouts.** Runs with Wine's builtin dbghelp picked the wrong copy of duplicated types,
  e.g. `KHM::sSkeleton` came out as 16412 bytes with `nodes` at +4. **None of those numbers are used here.**
- VERIFIED: every type was re-dumped with the current script. The copies used now are 64-bit (8-byte pointers,
  24-byte `List<T>`) and match the code (§9).
- Every function proposed here has a unique plain name: `--find` shows no OVERLOAD and no FOLDED.
- Names to avoid or handle carefully:
  - `KHM::sSkeleton::GetNodeByName` is OVERLOADed. We don't need it; walk `nodes[]` and compare
    `sNodeName.m_szString` instead.
  - `Entity_Common::SetTransform` has 3 overloads. Not needed.
  - `Armor::GetTemplate` is FOLDED with 10 other functions. Not needed.

## 1. Layouts (VERIFIED, `tools/symtest.sh --type <T>`)
**Math types**
- `Vector3` is 12 bytes (x, y, z). `Vector4` is 16 bytes (x, y, z, w). `Quat` is 16 bytes: x @0, y @4, z @8, w @12.
- `Matrix3x4` is 48 bytes: `Vector4 m[3]`, i.e. 3 rows. `Matrix3` is 36 bytes: `Vector3 m[3]`.
- Matrix convention (VERIFIED, `Matrix3x4::Multiply(A, B, out)`):
  - `out[r][c] = Σk A[r][k]·B[k][c]`, and `out[r][3] += A[r][3]`.
  - So these are column-vector affine matrices: rotation in `m[r].xyz`, translation in `m[0..2].w`. Multiply computes
    A·B.

**`KHM::sSkeleton`** (16936 bytes)

| off | size | type | name |
|---|---|---|---|
| 0 | 4 | int32 | numNodes |
| 8 | 10752 | sSkeletonNode[64] | nodes |
| 10760 | 24 | List\<sSkeletonNode\> | lAttachments |
| 10784 | 3072 | Matrix3x4[64] | matInitialGlobalInv (inverse bind pose) |
| 13856 | 3072 | Matrix3x4[64] | nodeMatrices (final skinning matrices) |
| 16928 | 4 | int32 | node_propR |
| 16932 | 4 | int32 | node_BipLHand |

**`KHM::sSkeletonNode`** (168 bytes)
- matLocal @0, matGlobal @48
- sNodeName `StaticString<48>` @96 (`m_szString char[48]` @0, `m_hash u32` @48)
- iNodeId @148, iParentBoneId @152
- pParent @160. The root's parent is the global `KHM::sSkeletonNode::dummyRoot`.

**`KHM::sNodeTransform`** (40 bytes): qRot Quat @0, vTrans @16, vScale @28.

**`KHM::sRunningAnimation`** (88 bytes)
- name HashedString @0, pAnim @16, pMask @24, invertMask @32, ik @36, event @44
- clipTime @48, clipEndTime @52, clipFrameDuration @56, firstClipFrame @60, numClipFrames @64
- fWeight @68, fSpeed @72
- bLoop @76, bPaused @77, bCompleted @78, bInPlace @79, bAdditive @80, bInterpolateFrames @81

**`KHM::CAnimationManager`** (32872 bytes)
- m_skeleton sSkeleton @0
- m_skeletonBasePose sSkeletonNode[64] @16936
- m_cachedAnims @27688, m_lRunningAnimations `List<sRunningAnimation*>` @27712
- m_nodeLocalTransforms sNodeTransform[64] @27736, m_lBlendTransforms @30296
- m_blendFactor @32856, m_blendSpeed @32860, m_autoUpdateAnim bool @32864

**Containers and strings**
- `List<T>` (24 bytes): m_size (capacity) @0, m_list @8, m_elements (count) @16, m_bUserMemory @20.
- `HashedString` (16 bytes): m_pString @0, m_hash @8.
- `LinkedList<T>` (32 bytes): head @0, next @8, prev @16, owner @24.

**`sHumanState`** (164 bytes)
- moveDir @0, aimDir @12, headDir @24, moveSpeed @36, turnSpeed @40
- **health int32 @44**
- bools: sprinting @48, crouched @49, aimingDownSights @50, spotted @51, surrendered @52, arrested @53,
  controlable @54, suppressed @55, pinned @56, stunned @57, burning @58, usingBlindfire @59, justBecameVisible @60
- followTarget @64, suspiciousOf @68, suspicion @72, partiallyVisible @76, justFiredWeapon @77
- command @80, commandExtraInfo @84, currentWaypoint @96, interactionTgtId @100, mountedWeaponId @104,
  inDarkness @108
- numBuffs @112, buffs u32[4] @116
- equippedInventoryState @132, equippedItemName @136, equippedItemSlot @140, equippedItemState @144,
  equippedItemStateTimer @148, equippedItemStateDuration @152, equippedQuantity @156
- losBlockerId @160

**`sBodyAnims`** (140 bytes): primary char[64] @0, primaryDuration @64, secondary char[64] @68,
secondaryDuration @132, restartIfCompleted @136, forceBlend @137.

**`Entity_Common::Damage`** (104 bytes). It is passed by value, so a function receives a pointer to it. The last
column says whether the field is sent to the client (§3).

| off | type | name | sent to client |
|---|---|---|---|
| 0 | float | damage | yes |
| 4 | eDamageType | type | yes |
| 8 | int | ap | yes |
| 12 | bool | ignoreArmor | **no** |
| 16 | float | critChance | yes |
| 24 | Equipment_Template* | pWeapon | yes (looked up by hash) |
| 32 | Entity_Common* | pOwner | yes (looked up by entity id) |
| 40 | Vector3 | fromPos | yes |
| 52 | Vector3 | fromDir | yes (compressed unit vector) |
| 64 | Vector3 | hitPos | yes |
| 76 | float | force | yes |
| 80 | float | suppressionScale | **no** |
| 84 | int | stunTime | yes |
| 88 | int | burnTime | yes |
| 92 | float | radius | **no** |
| 96–99 | bool | flag_critHit, flag_armorHit, flag_armorBroke, flag_shieldHit | yes |

**`eDamageType`** (`--enum`): DAMAGE_BULLET, GRENADE, EXPLOSIVE, MELEE, DESTROY, DELETE, NUM_VALUES. Bind the
enumerator names, not the values (R2).

**`HumanDamageFX`** (208 bytes) holds only cosmetic asset names: particles, decal lists, damage textures, burning
textures. It has no per-hit data. `Human_Client::m_pDamageFX` @3896 points to it.

**`Entity_Common`** (240 bytes, base of both sides)
- m_id @16, m_pTemplate @32
- **m_health float @40**
- m_collisionEntityIndex @44
- **m_origin @108, m_left @120, m_up @132, m_forward @144, m_scale @156**
- m_quatRotation @160, m_flags @176
- m_min/m_max @184/196, m_minWorld/m_maxWorld @208/220

**`Entity_Client`** (464 bytes)
- link @248, m_renderObjects `List<u32>` @352
- **m_pAnimManager @376**, m_pAnimSet @384
- **m_bHiddenInFOW @400**, m_bServerUpdatedMe @401
- m_sourceOrigin @404, m_targetOrigin @416, m_sourceRotation @428, m_targetRotation @444

**`Human_Client`** (4288 bytes, base `Entity_Client`). Relevant fields:
- linkType @464
- m_isCrouched @816 (bool, 1 byte per symtest --type Human_Client), m_isSuppressed @820, m_isPinned @821, m_isBurning @822
- m_aimDirection @824, m_moveDirection @836, m_moveSpeed @860
- m_inventory `Equipment_Client[27]` @1072, m_pEquippedItem @3448
- **m_takeDamageState @3840**, m_pDamageFX @3896
- m_footPrevY float[2] @4100, m_prevAnims sBodyAnims @4108
- **m_blendOutAnim @4252**, **m_targetDeathOrientation Quat @4256**, m_ghostFadeTime @4272

**`Human_Server`** (5464 bytes, base `Entity_Server` 280). SERVER SIDE: reference only, don't hook.
m_killerLocation @728, m_killerId @736, m_stunnedUntil @768, m_pBrain @5312.

**Renderer types**
- `sRenderObject` (176 bytes): data `sRenderObjectData` @56, attachToNode @168.
- `sRenderObjectData` (96 bytes): tr Matrix3x4 @0, numBones @80, **pBones `Matrix3x4*` @88**.
- `GameRenderer`: m_renderObjectsPool @360, m_deadHumansToRender @117200.

## 2. Human_Client methods and the client death path
VERIFIED (`--find "Human_Client::*"`): all unique, with no OVERLOAD and no FOLDED.
- **Animation and damage:** AddHurtAnimation, Die, GetAnimsFromState, OnNewStateReceived, RemoveSecondaryAnimation,
  SetAnimationSetFromEquipment, SetPrimaryAnimation, TakeDamage
- **Frame update:** Update, UpdateAimDirection, UpdateBurningFX, UpdateConcealedEquipmentVisuals, UpdateCoverStatus,
  UpdateFOV, UpdateLaserLight, UpdateTecTorchFX, WasFootPlanted
- **Network:** Net_ReceiveEvent, Net_SerializeInterpolateRead, Net_SerializeStateRead, NotifyServerOfPathModification
- **Equipment:** GetEquipmentInventorySlot, GetFirearmMuzzlePoint, GetUncommitedQuantityForItem, PutEquipmentBack,
  PutEquipmentInHand, RemoveEquipmentFromInventory, SetInventory
- **Lifecycle and editor:** CreateInstance, ctor, scalar deleting destructor, Init, GetType, DoEditPropertiesUI,
  SerializeXMLRead, SerializeXMLWrite
- **Paths:** DeletePathFromIndexOnward, IsWaypointOnTopOfHuman, StartPathEdit
- **Misc:** BaseConcealment, DoWeaponFiredVFX, GetColor, PlayFootstepSounds, PlayVoicelineInternal,
  PreloadPortraitAndClassTextures, PreloadStuff, ReplaceWithTexture, ShowPartiallyVisibleHintFX
- **Globals:** `Human_Client::typeList` (LinkedList of all client humans), `s_pSelected`, `Type`, the vftable.

Signatures (VERIFIED, from publics + llvm-undname):
- `virtual void Update(int dt)`: vtable slot 8 (+0x40).
- `virtual void TakeDamage(Entity_Common::Damage)`: slot 10 (+0x50). Bind it as `void(void*, const Damage*)`.
- `private void Die()`
- `private void OnNewStateReceived(const sHumanState&)`
- `private void GetAnimsFromState(const sHumanState&, sBodyAnims&) const`
- `private sRunningAnimation* SetPrimaryAnimation(const char*, int, float, bool)`
- `private sRunningAnimation* AddHurtAnimation(const char*)`

**Death and incapacitation path (VERIFIED from disassembly)**
1. **Die is triggered by replicated health.** `Net_SerializeStateRead` is the only caller of `Die`.
   It calls `Die` when health changed, the new value is <= 0, and the old value was > 0 or was -10000.
   - -10000.0f (0xc61c4000) means **incapacitated** (downed but alive). Any other value <= 0 means dead.
   - A downed human who then dies goes through `Die` a second time.
2. **The death animation is random.** The same path calls `OnNewStateReceived` → `GetAnimsFromState` →
   `SetPrimaryAnimation`.
   - If health == -10000, both slots get "incapacitated_fall".
   - If health <= 0, one of 12 entries from the static table `pszDieAnimNames` is picked uniformly at random
     (die_f/f2/f3, die_b.., die_l.., die_r..). The hit direction plays no part.
3. **`Die()` is client-side cleanup.** It calls:
   - `SetEntityShapesFilterFlags` (the body's filter in the client collision world),
   - `GameRenderer::RemoveRenderFXForOwner` and `SoundManager::StopAllSoundsForOwner`,
   - the FOV and suspicion area update, then drops the inventory.
   - It then gets the death clip's bounding box with `GetFinalFrameLocalAABB` and tries rotations with
     `CollisionWorld::OverlapAnyHit` (box, `COL_MOVEMENT_BLOCK`) until the corpse doesn't clip a wall. The result goes
     into `m_targetDeathOrientation`.
4. **Every frame while `m_health <= 0`, `Human_Client::Update` takes a dead branch:**
   - if m_blendOutAnim is set, call `BlendOut`;
   - call `UpdateAnimation(dt)`;
   - while the clip plays: Nlerp the entity rotation toward m_targetDeathOrientation and call `SetTransform`;
   - once the clip is complete:
     - incapacitated: play "incapacitated_idle";
     - dead: push the body onto `m_deadHumansToRender` (for outlines), set `m_lRunningAnimations.m_elements = 0` and
       `m_blendFactor = 0`. The pose freezes.
   - then call `Entity_Client::Update`.
5. `Human_Server::Die` is server-side. Don't touch it.

## 3. Client hit event
**Call chain (VERIFIED):** `Human_Client::Net_ReceiveEvent` → `Entity_Client::Net_ReceiveEvent` →
`Damage::Net_SerializeStateRead` → virtual `[vtbl+0x50]` = `Human_Client::TakeDamage` (call site).

- **Fields sent:** see the table in §1. Everything is sent except ignoreArmor, suppressionScale and radius.
  - pWeapon is resolved by hash through `g_pObjectLibrary`.
  - pOwner is resolved by entity id in the client's own entity pool.
- **Body part:** there is no such field. Work it out from hitPos against our bones in world space. How precise hitPos
  is after `GameCommon::ReadCompressedMapCoords` is UNVERIFIED.
- **Caliber:** there is no such field. Proxies are damage, ap, force and pWeapon.
  - If pWeapon is an `EqpFirearm_Template` (680 bytes): `szCaliberInfo char*` @264 is a display string, and
    `pProjectileParams` @408.
  - If it's an `EqpAmmo_Template`: `physicsImpactForce` @272, `damageType` @280.
  - Which of the two pWeapon points to is UNVERIFIED. Log `Equipment_Template::type` @32 and `name` @40.
- **Armor:** `Armor::TakeDamage(...)` is SERVER-SIDE; its only caller is `Human_Server::TakeDamage`. The client only
  sees the outcome through flag_armorHit, flag_armorBroke and flag_shieldHit.
- **What `Human_Client::TakeDamage` itself does:**
  - writes a log line and plays VOX voicelines;
  - spawns blood using `RaycastClosestHit`, with flags `COL_SOLID|COL_VISION_BLOCK` and ignoreEntity set to its own
    id;
  - if `m_takeDamageState == 0`, computes the hit direction (atan2 of fromDir against m_forward in the XZ plane),
    stores 1..4 and calls `AddHurtAnimation` with "hurt_forward", "hurt_left", "hurt_right" or "hurt_back". The
    return value is ignored (the call is followed by a jmp).
- **Event order** between the killing hit's TakeDamage and the state update that triggers Die is UNVERIFIED. Keep the
  last hit per human for about 300 ms.

## 4. Where to override bones, and how to map a Human_Client to its skeleton
**Per-entity update order (VERIFIED)**
- `Entity_Client::Update` does this unless the entity is hidden in fog of war (outside the editor):
  1. if m_autoUpdateAnim is set, call `UpdateAnimation(dt)`;
  2. call `UpdateTransforms(-1)`;
  3. call `UpdateRenderData()`.
- `UpdateTransforms(int node)` with node == -1:
  1. for every node: matGlobal = parent.matGlobal · matLocal;
  2. `UpdateIK()`;
  3. for every node: nodeMatrices[i] = matGlobal[i] · matInitialGlobalInv[i];
  4. for every lAttachments entry: matGlobal = parent.matGlobal · matLocal.
- `UpdateRenderData`:
  - builds the entity world matrix `tr`: columns left·s, up·s, forward·s; translation = origin.
  - **Skinned meshes** (attachToNode < 0): stores the pointer `data.pBones = &nodeMatrices[0]`, read later at draw
    time by `sInstancedData::Upload`.
  - **Rigid attachments** (attachToNode >= 0): copies `data.tr = tr · nodes[n].matGlobal` right away.

**Override point:** the post-callback of `KHM::CAnimationManager::UpdateTransforms`, filtered on arg1 == -1 and
`this` == the tracked human's anim manager.
- Write `matGlobal[i] = inv(tr) · W_i · S(s)`, where W_i is the rigid ragdoll bone frame in world space and s is
  m_scale (see DESIGN §2).
- Write `nodeMatrices[i] = matGlobal[i] · matInitialGlobalInv[i]`.
- Redo the lAttachments step.
- `Human_Client::UpdateAimDirection` also calls `UpdateTransforms(node->iNodeId)`, but it runs **before**
  `Entity_Client::Update`, so it doesn't overwrite our pose.
- Doors and props go through `UpdateTransforms` too, so filter on `this` (R6).

**Mapping (VERIFIED)**
- Human to skeleton: `*(CAnimationManager**)(h + 376)`. `m_skeleton` is at offset 0 of the anim manager.
- Skeleton back to human: in a pre-callback on `Human_Client::Update`, store `this` as the "current human"; clear it in
  the post-callback.
- All humans: walk `Human_Client::typeList` (`owner` @24).

**Bone names (VERIFIED, from `strings` on data/models/humans/*.khm)**
- They are 3ds Max Biped names: Bip001, Bip001 Pelvis, Spine, Spine1, Neck, Head, HeadNub.
- Per side (L/R): Clavicle, UpperArm, Forearm, Hand, Finger0–2 (with their 1 and Nub children), Thigh, Calf, Foot,
  Toe0, Toe0Nub.
- Props: Prop_L, Prop_R, prop_back_rifle, prop_back_rpg, prop_front_rifle, prop_sidearm.
- There are at most 64 nodes. Find bones by name, not by index.

## 5. Stopping canned death and hurt animations
- **Death:** let the clip play and overwrite its output every frame. The game clears the running animation itself when
  the clip completes. Using the live inverse entity transform cancels out the corpse rotation from Die and the Nlerp.
  The mechanics are VERIFIED; how it looks is UNVERIFIED.
- **Hurt:** a pre-callback on `AddHurtAnimation` that returns `DK2ML_SKIP_ORIGINAL` with rax = 0. The only caller
  ignores the result.
- **Not recommended:** editing GetAnimsFromState output or SetPrimaryAnimation, because they feed m_prevAnims and the
  blend state.

## 6. Collision and PhysX
**API (VERIFIED, all unique names, all const)**
- `bool RaycastClosestHit(const sRaycastParams&, sRaycastResult&)`
- `int RaycastMultipleHitsBounded(const sRaycastParams&, sRaycastResult*, unsigned)`
- `bool SweepClosestHit(const sSweepParams&, sSweepResult&)`, `SweepMultipleHitsBounded`, `SweepEntity`
- `bool OverlapAnyHit(const sOverlapParams&)`, `int OverlapMultipleHitsBounded(...)`
- `RaycastEntity`
- Helper: `sSweepParams Human_GetCapsuleSweepParams(const Vector2&, const Vector2&, float, float)`.

**Parameter and result layouts**
- `sRaycastParams` (56 bytes): origin @0, unitDir @12, distance @24, flags @28, ignoreEntity @32,
  pFilterCallback @40, pFilterUserData @48.
- `sRaycastResult` (48 bytes): distance @0, pEntity @8, position @16, normal @28, bBlocking @40,
  hadInitialOverlap @41.
- `sSweepParams` (120 bytes): geometry @0, position @24, rotation Matrix3 @36, unitDir @72, distance @84, flags @88,
  reportInitialOverlap @92, ignoreEntity/entityTarget @96, callback @104, userdata @112.
- `sSweepResult` (48 bytes): distance @0, pEntity @8, position @16, normal @28, hadInitialOverlap @40.
- `sOverlapParams` (96 bytes): geometry @0, position @24, rotation @36, flags @72, ignoreEntity @76, callback @80,
  userdata @88.
- `sGeometry` (24 bytes): type @0, union @8. Sphere = {radius}; capsule = {radius, halfHeight}.
- `sGeometry::eType`: NONE, BOX, SPHERE, CAPSULE, MESH, PLANE.

**Flags**
- `eCollisionFlags`: COL_WORLD, COL_SOLID, COL_MOVEMENT_BLOCK, COL_VISION_BLOCK, COL_COVER, …
- `eColFilterResponse`: SKIP / TOUCH / BLOCK.

**Which world to query**
- Use `GameCommon::m_pCollisionWorld` @16 on `*g_pGameClient` (GameClient derives from GameCommon at +0).
- VERIFIED: `Common_Frame` sets g_pGameCommon to the server, runs the server frame, then sets it to the client and runs
  the client frame. Don't rely on g_pGameCommon from the FRAME event.
- Never query the server's world.
- Thread: main thread, inside `Common_Frame`.
- Whether the client world contains static walls is UNVERIFIED but likely: the game raycasts it for blood decals and
  corpse placement. Log one ray at runtime to confirm.

**PhysX (VERIFIED)**
- Globals: `g_pPhysics` (resolves even though it is a file-static), `g_pFoundation`, `g_pCooking`, `g_pPVD`.
- `CollisionWorld` holds `m_pWorldImpl` @0. In that impl: pPxDispatcher @0, **pPxScene @8**, pPxMaterial @16,
  entityPool @48, **bPhysicsEnabled @320064**.
- The GameServer constructor sets bPhysicsEnabled = 1; the GameClient constructor sets it to 0. `CreateEntity` only
  creates PxRigidDynamic when it is set.
- The only real simulation is server-side: `GameServer::Update` calls simulate (vtbl +0x188) and fetchResults
  (+0x1b0), then `GetActiveEntities`.
- The client scene is query-only. Its only simulate call is in the debug function
  `GameRenderer::RenderCollisionGeometry`.
- **Decision: don't use PhysX.** Go with custom XPBD plus queries against the client collision world.

## 7. Per-frame hook candidates (all main thread)
| Function | Frequency | Notes |
|---|---|---|
| Human_Client::Update(int) | once per client human | Call chain: GameClient::UpdateEntitites ← UpdateGame ← GameClient::Update ← Common_Frame |
| KHM::CAnimationManager::UpdateTransforms(int) | per visible animated entity, plus partial calls | Bone write. Filter on arg1 == -1 and `this` |
| Human_Client::TakeDamage | per hit | read-only |
| Human_Client::Die | once per death or downing | read-only. Start the ragdoll here |
| Human_Client::AddHurtAnimation | per hit | optional skip |
| FRAME event | once per frame | ImGui UI |
| GameRenderer::RenderCharactersSkeleton | debug | game's own skeleton view, for comparison |

Network-related (FLAG): Net_SerializeStateRead, Net_ReceiveEvent and Damage::Net_SerializeStateRead read incoming
network data. They don't need hooking: TakeDamage and Die see the same data later in the chain.

## 8. Units, axes, dt
**Up axis is +Y; the ground is the XZ plane (VERIFIED).** Evidence:
- `Human_GetCapsuleSweepParams` builds the position as (v.x, height, v.y) and rotates the capsule by -π/2.
- `WasFootPlanted` compares the toe's matGlobal.m[1].w against 0.03.
- `TakeDamage` takes atan2 over forward.x and forward.z.
- The field is named `m_footPrevY`.

**Entity frame:** columns are left (X), up (Y) and forward (Z), times m_scale. VERIFIED.

**Units are metres.** High-confidence inference, UNVERIFIED at runtime. Evidence: the 0.03 toe-height threshold, the
corpse overlap box's 0.3 half-extent, and the field `m_walkedDistanceM`. Confirm by logging pelvis height (expect
about 0.9–1.0).

**dt is an int in milliseconds of game time.** `UpdateGame` computes it as the interpolated m_gameTime minus
m_prevGameTime (@1077872). It is 0 while paused, scales with game speed, and varies frame to frame.
- `GameClient::m_clientTimeDt` (@1075148) is real time.
- Animation clip timing is also in milliseconds (`sAnimation::frameDurationMs`).

## 9. Cross-checks: symtest offset vs. displacement in code
All VERIFIED:

| Field | Offset (dec = hex) |
|---|---|
| m_health | 40 = 0x28 |
| m_pAnimManager | 376 = 0x178 |
| m_bHiddenInFOW | 400 = 0x190 |
| m_autoUpdateAnim | 32864 = 0x8060 |
| m_lRunningAnimations.m_elements | 27728 = 0x6c50 |
| m_blendFactor | 32856 = 0x8058 |
| nodeMatrices | 13856 = 0x3620 |
| matInitialGlobalInv | 10784 = 0x2a20 |
| lAttachments.m_list | 0x2a10 |
| lAttachments.m_elements | 0x2a18 |
| node stride | 168 = 0xa8 |
| pParent | 0xa0 |
| iNodeId | 0x94 |
| m_takeDamageState | 0xf00 |
| m_blendOutAnim | 0x109c |
| m_targetDeathOrientation | 0x10a0 |
| sRenderObject stride | 0xb0 |
| attachToNode | 0xa8 |
| pBones | 0x90 |
| numBones | 0x88 |
| m_deadHumansToRender | 0x1c9d0 |
| bPhysicsEnabled | 0x4e240 |

## 10. Risks
- **Build-specific.** Everything above is for buildid 20072026. Resolve names at runtime and fail safe if any is
  missing.
- **Hot callback.** UpdateTransforms runs for every animated entity, so the callback must be a single pointer compare
  when the entity isn't ours.
- **Bodies may pop out (UNVERIFIED).** Culling, outlines or the dead-body list may use the entity's bounds or origin, so
  a body could pop out if the ragdoll drifts far. Keep the pelvis near the origin.
- **Fog of war.** Bodies in fog get no animation or render update. Pause the ragdoll instead of letting it jump when
  revealed.
- **dt.** Game-time dt can be 0 or very large after a hitch. Clamp it and use fixed substeps.
- **Magic value.** -10000 is a hard-coded value seen in the code. Treat health <= 0 and != -10000 as dead.
- **Proton prefix.** The Proton prefix must have native dbghelp; with Wine's builtin, every layout is wrong. Add init
  sanity checks that use invariants rather than literal offsets (R2); see DESIGN §7. Refuse to run if any fails.

## 11. M1 bindings (re-analyst, 2026-11-25, build 20072026; all unique, none FOLDED)
- **Selected trooper:** `Global<const void*>{"Human_Client::s_pSelected"}`, a static `const Human_Client*`. VERIFIED.
  - It is the local player's selected trooper, written by GameInput::ChangeSelection (and inlined copies).
  - It is null if the human isn't controllable by the local player, and cleared by the Human_Client destructor.
  - Skip it if null or if health <= 0.
- **All humans:** `Human_Client::typeList` (`LinkedList<Human_Client>`, 32 B: head @0, next @8, prev @16, owner @24).
  - The link inside each human is `Human_Client::linkType` @464.
  - Iterate with `for (n = L->next; n && n != L->head; n = n->next) h = n->owner;` (the game's own loop).
  - It includes enemies, civilians and the dead.
- **Primary animation:** `CAnimationManager::m_lRunningAnimations` is `List<KHM::sRunningAnimation *>` (note the
  space before `*`).
  - `m_list[0]` is the primary (SetPrimaryAnimation replaces or inserts index 0).
  - `name.m_pString` is a NUL-terminated copy, or NULL. Check `m_elements >= 1` and non-null.
- **Weapon:** `Equipment_Template::type` int32 @32 (`EquipmentType::eType`: FIREARM … AMMO …) and
  `Equipment_Template::name` HashedString @40 (read `.m_pString`).
- **Raycast:** `Fn<bool(const void* cw, const sRaycastParams*, sRaycastResult*)>{"CollisionWorld::RaycastClosestHit"}`.
  - cw = `*(void**)(gc + GameCommon::m_pCollisionWorld)`.
  - Types are qualified `CollisionWorld::sRaycastParams` (56 B) and `CollisionWorld::sRaycastResult` (48 B).
  - Flags: `eCollisionFlags` COL_SOLID, COL_MOVEMENT_BLOCK.
  - **ignoreEntity = `Entity_Common::m_collisionEntityIndex` (@44), not m_id; `0xffffffff` = no ignore.** Zero the
    params and result before calling.
- **Game clock:** `GameCommon::m_gameTime` int32 ms @8 on `*g_pGameClient`. Written before UpdateEntitites, frozen
  while paused.
- **dummyRoot:** global `KHM::sSkeletonNode::dummyRoot` resolves.
- **State:** `GameClient::eCGameState::CGAMESTATE_RUNNING` (scoped name).
- **Sanity sizes:** `KHM::sSkeletonNode` 168, `Matrix3x4` 48, `List<KHM::sSkeletonNode>` 24; N = 64 by all three
  formulas.
- **Bone names** are exact and case-sensitive ("Bip001 L UpperArm", "Bip001 R Forearm", "Bip001 Pelvis", "Prop_R").
  Each appears once in all 22 humans/*.khm.
- **Menu guard:** `api->IsGameMenuOpen()` wraps `GameGUI::IsAnyMenuOpened`. Which menus it covers is UNVERIFIED.
- **Muzzle and laser read the skeleton, but only client VFX/GUI/laser render use them.** GetFirearmMuzzlePoint
  follows Prop_R → "muzzle"; its callers are tracer/sound VFX, UpdateLaserLight, the GUI button position and the path
  render. No server code uses it, and Human_Server has no CAnimationManager. So bone writes can't move where shots
  come from. VERIFIED.
  - Residual HYPOTHESIS: UpdateLaserLight calls SetTransform on the client-only laser Light_Client.
- **ImGui keyboard flag (optional binding, R28 pattern):** global `GImGui` resolves; `ImGuiContext::IO` (ImGuiIO) @8;
  `ImGuiIO::WantCaptureKeyboard` bool @201. VERIFIED with symtest, 2026-11-25.

## 12. Runtime facts from the M1 in-game test (2026-11-25, dk2ml.log, 1 mission + restart, 11 hits, 8 deaths)
- **Units are metres; up is +Y; the floor is at y = 0 in that map.** VERIFIED: standing pelvis height 0.87 m (idle_low
  stance), and the floor ray down from the pelvis hits at exactly the pelvis height (floorY = 0.000).
- **A human's entity origin is at floor level (origin.y = floor).** VERIFIED 2026-11-28 (game v113): 66 deaths on flat
  floors, originY 0.000 = the pelvis ray's floor hit on every one. Used as the ragdoll floor (LOG "floating at bed").
- **The game turns a corpse entity in the 1-2 frames after Die** (toward its death facing; Die itself doesn't).
  VERIFIED 2026-11-28: 107 deaths, yaw unchanged by Die, then 22-225° by the ragdoll start; bones relative to the
  entity unchanged within ±7° (LOG "snap at death").
- **The client collision world contains walls.** VERIFIED: forward rays from corpses hit at 0.5–2.6 m (6 of 8);
  2 missed (open space).
- **Die: m_health already holds the new value, and the death clip is already set.** VERIFIED: hp = -28.0 or 0.0, and
  anim = rifle_character_die_*, pistol_character_die_r1, unarmed_die_l1.
- **Hit vs Die order varies (VERIFIED).**
  - Wounded first: TakeDamage, then Die 118–306 ms later (the killing hit's TakeDamage comes before its Die, with
    hp -28 at the hit).
  - One-shot kills (hp 0.0 at the hit): Die is logged with no hit on record and the same game time as the hit. So the
    damage event arrives AFTER Die in the same frame.
  - Design consequence: keep hits for ≥ 1000 ms (not 300), and let a hit that arrives just after Die still apply to
    the new ragdoll.
- **hitPos and fromPos are at a fixed height of 1.469 m for every bullet (VERIFIED, 11/11).** Hits are resolved in
  the 2D plane.
  - Vertical hit location (head vs torso vs legs) **is not available** from hitPos. The nearest bone is always an arm,
    hand or prop at about 1.47 m.
  - The horizontal hit side (front/back/left/right, from fromDir vs facing) is available.
  - `flag_critHit` = 1 on every killing hit (dmg 100) and 0 on the 28.8-damage wounds. What crit means (headshot or
    vital zone?) is UNVERIFIED.
  - Update 2026-11-26 (46 deaths, mixed weapons): crit = 1 on the 100-damage one-shot kills (36), and 0 on kills by an
    accumulated 33-damage wound (6). So it is NOT on every kill. Its meaning is still UNVERIFIED; crit → limp is a user
    decision (DESIGN fix D).
- **pWeapon points to the firearm template** (wtype 0, name e.g. "CAG_416D10_SMR_Sup"), not an ammo template.
  VERIFIED.
- **Bullet hits: force = 1.000, ap = 50** for this weapon, on all hits. force looks like a per-weapon constant, not
  momentum.
- **`Damage.force` is a per-weapon constant.** VERIFIED from in-game dk2ml.log (current Steam build, logs of
  2026-11-26). Every hit with a given weapon has the same force: FOG_HK416_Sup 1.0 (132 hits), BV_Glock_19 2.0 (50),
  BV_Benelli 3.0 (42, every buckshot pellet, up to 5 pellet hits per blast on one target, each its own Damage event),
  SniperRifle 5.0, riom AK/RPK/M70 6.0. Grenades and flashbangs vary (they are excluded from the death push).
  Whether it equals the ammo's `physicsImpactForce` stays UNVERIFIED (the code doesn't need it).
- **No Die burst at mission load.** The early deaths (1.1–2.2 s) each had a matching hit at the same game time.
  VERIFIED for this map. The game clock starts at 0 when the mission unpauses.
- Not seen yet: incapacitated (-10000), explosive/grenade damage, armor/shield flags.
- **The game's default UI already uses F9** (a menu opens on each press). The arms-out test still worked.
- Skeleton: 54–55 nodes per human, Biped names as listed in §4, plus prop_front_rifle etc.

## M3b gate: bone matrix readers (re-analyst, 2026-11-26, build 20072026)
Method: `llvm-objdump -d` of .text cached in `re/text.asm`; public function symbols in `re/funcs.txt`; call graph and
pattern scan via `python3 re/xref.py callers|callees|grep|dis <regex>` (re/ is git-ignored except the script).
Readers found by: callers of `sSkeleton::GetNodeByName`/`GetChildNode`/`FindChildByNameInList_Recursive`, every function
touching `lAttachments` (0x2a10/0x2a18) or `nodeMatrices` (0x3620), `imul ...,0xa8` / `add ...,0xa8` node-stride
code, and every client function loading `m_pAnimManager` (+0x178).

**Structural (VERIFIED)**
- `KHM::CAnimationManager::CAnimationManager` has one caller, `Entity_Client::InitAnimationData`, which stores it at
  `Entity_Client::m_pAnimManager` @376. `Entity_Server` (base `Entity_Common`) has no anim/skeleton member
  (`symtest --type Entity_Server|Entity_Common`). Server entities have no skeleton at all.
- No `*_Server`, `AI::*`, `Brain*` or `GameServer` function calls any `Human_Client::`/`Entity_Client::` function
  (`xref.py callers '(Human_Client|Entity_Client)::'`). All 20 functions touching 0x2a10/0x2a18/0x3620 are KHM,
  Entity_Client, Human_Client, MountedWeapon_Client or GameRenderer.
- Hit detection, physics and AI run on the server world (§6); the client collision world is query-only.

**Readers (all client side)**
| Reader | Reads | Feeds | Tag |
|---|---|---|---|
| `Entity_Client::UpdateRenderData` | nodes[n].matGlobal (rigid attach), &nodeMatrices (skinning) | rendering | VERIFIED |
| `GameRenderer::RenderDeadHumanOutlines`, `RenderCharactersSkeleton` | matGlobal / attachments | rendering (dead list; debug view) | VERIFIED |
| `CAnimationManager::UpdateIK` (inside UpdateTransforms, before our post hook) | matGlobal | the pose itself | VERIFIED |
| `Human_Client::GetFirearmMuzzlePoint` (GetChildNode, node+0x30, Multiply) | muzzle attachment matGlobal | callers: `OnFirearmShotEvent` (particles, tracers, `PlayFirearmSound`), `UpdateLaserLight`, `GameRenderer::RenderDrawPaths`, `GameGUI::UpdateStopSuppressionButtons` (screen position of a UI button) | VERIFIED |
| `OnFirearmShotEvent` (from `Human_Client/SniperPosition_Client::Net_ReceiveEvent`) | muzzle point | VFX/sound only; it is the client receiving a shot the server already resolved | VERIFIED |
| `Human_Client::DoWeaponFiredVFX` | GetNodeByName + matGlobal | muzzle flash light, particles | VERIFIED |
| `Human_Client::UpdateLaserLight` | muzzle point | `CollisionWorld::RaycastClosestHit` on the client world (read-only query) to place the laser Light_Client/RenderObject2D | VERIFIED |
| `Human_Client::UpdateTecTorchFX`, `UpdateBurningFX` | attachment / node matGlobal | client light, particles, `SoundManager::UpdateSoundVolumePosition` | VERIFIED |
| `Human_Client::WasFootPlanted` | toe attachment matGlobal.m[1].w (+0x4c) | gate for `PlayFootstepSounds` (sound at origin, `IsPointUnderRoof`; no AI/net callee) | VERIFIED |
| `Human_Client::UpdateAimDirection` | calls `UpdateTransforms(iNodeId)` then helper @0x1400b1720 rotates that node's matGlobal and rebuilds matLocal from inv(parent.matGlobal) | aim pose only (writes skeleton only) | VERIFIED |
| `Human_Client::PutEquipmentInHand/PutEquipmentBack` | reparent attachment: attach.matGlobal = parent.matGlobal·matLocal | render attachment (recomputed next UpdateTransforms) | VERIFIED |
| `Human_Client::OnNewStateReceived`, `SetInventory`, `Entity_Client::GetSkeletonNodeIdForRenderObject`, `AddAttachmentToSkeleton` | node ids / names only, no matrices | render object binding | VERIFIED |
| `KHM::CAnimationManager::GetFinalFrameLocalAABB` (only caller `Human_Client::Die`) | skeleton during death | corpse orientation vs client world (cosmetic, §2) | VERIFIED caller; matrix source not traced |
| `MountedWeapon_Client::Init` | its own skeleton | init only, not humans | VERIFIED |

**Cosmetic side effects of a FLINCH write (HYPOTHESIS)**
- UpdateAimDirection runs before Entity_Client::Update and reads last frame's parent matGlobal (ours), so aim nodes'
  matLocal may be built against the flinch pose for one frame. Cosmetic. **Superseded: wrong, see 'M3b: pose rebuild and aim node'.**
- Muzzle flash/tracer/laser/torch/footstep positions follow the flinched bones during the 150-400 ms window.
- Not covered: functions absent from publics (file-static) are attributed to the preceding symbol; virtual calls are
  not in the call graph. The structural facts above (no skeleton on server entities, no server→client calls) bound this.

**Verdict: SAFE (rendering only).** Every matGlobal/nodeMatrices reader is client-side VFX, sound, UI or rendering;
server gameplay, AI, hit detection and network writes have no access to the skeleton.

## Raycast hits on humans (A2b) (re-analyst, 2026-11-26, build 20072026)
Static analysis of `re/text.asm` via `re/xref.py dis|callers`, `tools/symtest.sh --type/--enum`, `re/types.txt`
(`llvm-pdbutil dump --types`), entity XML under `data/entities/`. Addresses are image VAs (base 0x140000000).

**Collision record and filter data (VERIFIED)**
- `CollisionWorld::CreateEntity` @1401e7e20 fills a 32-byte pool record (impl+0x30 + idx*32):
  +0 `Entity_Common*` owner, +8 PxActor*, +0x10 collision flags, +0x14 float.
- Helper @1401e76c0 (no symbol) walks `actor->getShapes` (vtbl+0xb8) and calls `setQueryFilterData` (vtbl+0xb0) with
  {word0 = flags, 0, 0, 0}. Every flag change (Die, UpdateFlags, ignoreEntity) goes through it.
- `RaycastClosestHit` @1401e8db0: query filterData word0 = `params.flags`, words1-3 = 0; query flags 3
  (STATIC|DYNAMIC), 7 (+PREFILTER) when `pFilterCallback` != null. `ignoreEntity`: sets that record's shapes to
  word0 = 0 for the query, then restores record+0x10. So a shape is hit only if `shape.word0 & params.flags` != 0
  (PhysX default rule; the ignoreEntity trick depends on it).

**Human flags (VERIFIED)**
- `Entity_Template::Entity_Template` @1401ec825: `physicalParams.collisionFlags` (template +0x94) = 3
  (COL_WORLD|COL_SOLID). `sPhysicalParams::SerializeRead` only flips bits named in XML. Every human entity in
  `data/entities/humans_*.xml`, `melee_enemy.xml` has `<PhysicalParams health="100"/>` only, so living humans = 3.
- `Entity_Common::UpdateFlags` @1401f6330 returns early when `m_pTemplate->GetType() == Human_Template::Type`
  (`cmp rax,[0x141355eb0]` = `?Type@Human_Template@@2PEBVEntityType@@EB`), so nothing else edits human flags.
- `Human_Client::Die` @1400b92bb-1400b932f: if `m_health` == -10000 (`__real@c61c4000`, incapacitated) record flags = 1
  (COL_WORLD), else 0. `Human_Server::Die` @14029c0ec sets 0 on the server. **Corpses match no query flags at all.**
- Humans are in the world: `Human_Client::Init` -> `Entity_Client::Init` -> `UpdateCollisionData` (same path as the
  server). Shapes come from the model's collision shapes (`GetCollisions` @1401f60c0). Evidence they exist:
  `Human_Server::DoCollisions` sweeps with flags 1 and dispatches hits whose `GetType()` == `Human_Server::Type`
  (@140298d6a) to `OnHumanCollision`. Client-side shape existence is by the same code path (HYPOTHESIS-strength
  only for the shape geometry itself; a runtime log of hit `pEntity` would settle it).
- Client transforms follow: `Entity_Client::Update` calls `UpdateCollisionEntityTransform` (callers list).

**Doors/props**: default flags 3 too. Doors in `various.xml` add only blocksVision -> 3|8 (no MOVEMENT_BLOCK).
Props: 1022 `blocksMovement="true"`, 1550 `solid="false"` in XML. A door therefore looks like a human by flags.

**sRaycastResult::pEntity @8 (VERIFIED)**: type `Entity_Common*` (symtest). Set from `*(PxActor::userData)` =
record+0 owner (@1401e8f4d-1401e8f67). Null on a miss (@1401e8fa2). Never null on a hit (the code derefs userData
unconditionally); level walls and floors are entities too (Wall_Client/Floor_Client), so null does NOT mean static.
Kind: `pEntity->m_pTemplate` (@32) `->GetType()` (vtbl[0]) vs `Human_Template::Type`; or `pEntity` vtbl[1] vs
`Human_Client::Type` (pattern at @140298d17).

**Filter callback (VERIFIED)**: field type 0x1CC8C -> LF_PROCEDURE 0x1CC86, args 0x1CC83:
`eColFilterResponse (__cdecl*)(const Entity_Common* entity, unsigned shapeFlags, void* pFilterUserData)`.
`BlockingFilterCallback::preFilter` @1401e8d20 passes `*(actor->userData)`, the shape's query word0, and the user data.
Maps SKIP(0)->eNONE, TOUCH(1)->eTOUCH, else eBLOCK. It runs only for shapes that already pass the flag test.

**Corpse movement after Die**: dead branch of `Human_Client::Update` calls `SetTransform(&m_origin, nlerp quat)`
(@1400b0b7f-1400b0b9e): origin unchanged, rotation only while the clip plays. Corpse flags are 0 on both worlds, so
server `DoCollisions`/`PushObjectAroundWhileMoving` sweeps can't hit it (VERIFIED for flags; a net state update moving
a corpse is UNVERIFIED but there is no source for one).

## M3b: hit recovery time (re-analyst, 2026-11-26, build 20072026)
Evidence: `re/xref.py dis` of `Human_Server::TakeDamage` (@14029af00..), `Human_Server::CmdStun` (@1402a85d0),
`Human_Client::Update` (@1400b0fd8-1400b10a3), `Human_Client::AddHurtAnimation` (@1400b72e0); fieldlists in
re/types.txt (Human_Server list with m_stunnedUntil @768 = the one matching this build's code; sRunningAnimation
0x15A22); data files read-only.

**Gameplay flinch (SERVER-SIDE, VERIFIED)**
- Params in `data/gameplay_settings/human_params.xml`: `flinchDamageThreshold="18.0"`, `flinchChancePerDmgPoint="1.0"`,
  `flinchStunDurationMsec="100"`. Looked up by FNV-1a name hash in a global param list (global @0x140ff2548, list
  +0x198, count +0x1a0, entry stride 0x38, hash +0x30, float +0x34); missing param = 0. String refs only in
  `Human_Server::TakeDamage` (@14029bc10 / @14029bcee).
- Hits within 300 ms (0x12c) sum into `m_lastDamageInstanceAmount` @744 (`m_lastDamageInstanceTime` @740).
  If sum >= threshold: chance = clamp((sum - specs.flinchResistance) * chancePerDmgPoint * 0.01, 0, 1)
  (`m_specs` @5192 + 40 = 0x1470; 0.01 at 0x140752e5c), bernoulli roll. On success `Damage.stunTime =
  max(stunTime, 100)`, sum reset to 0.
- Then `if (stunTime) CmdStun(stunTime)`. `CmdStun(t)`: t <= 150 ms (0x96) -> `InterruptQueuedCommands` + cancel
  reload of the equipped firearm, **no timer**. t > 150 -> `m_stunnedUntil` @768 = max(old, now + t) and queue a
  status effect (a real stun: flashbang/melee/knockback via `CmdKnockback`).
- So a bullet flinch has no recovery window: it's an instant interrupt (+100 ms nominal). Aim/accuracy penalty after
  hits comes from suppression instead (human_params: suppressionHitMe=8, suppressedThresholdStart=20/Stop=10,
  pinned 50/35, suppressedAccuracyPercent=-100, suppressedAimTimePercent=100, suppressedMovePercent=-25), decayed by
  suppressionRecovery (per-equipment/doctrine). Exact decay rate not traced (UNVERIFIED).

**Replication (VERIFIED)**
- The damage event (`Net_AddUnreliableEvent(.., 0xf)` + `Damage::Net_SerializeStateWrite`, @14029b7e2/@14029b7ed)
  is written **before** the flinch roll (@14029bbf7). The client's `Damage.stunTime` @84 therefore carries only the
  weapon/projectile stun, never the flinch's 100. The client cannot tell whether the flinch rolled.
- `Human_Server::Net_SerializeStateWrite` sends 1 bit `m_stunnedUntil != -1` -> `sHumanState.stunned` @57 (seen via
  `OnNewStateReceived(const sHumanState&)`). `Human_Client` keeps no stun field (only m_isSuppressed @820,
  m_isPinned @821). The bit-to-sHumanState mapping is by field order (HYPOTHESIS, not traced on the read side).

**Client hurt clip (purely visual, VERIFIED)**
- `m_takeDamageState` @3840 (enum DMG_NONE 0, FRONT 1, LEFT 2, RIGHT 3, BACK 4). Set in `Human_Client::TakeDamage`
  only when it is DMG_NONE. Reset to DMG_NONE in `Human_Client::Update` once no additive running animation is still
  !bCompleted (completed additive anims are removed from the list there). So the reset happens at clip end, not on a
  timer.
- `AddHurtAnimation` returns the `KHM::sRunningAnimation*`: fWeight @68 = 0.3, clipTime @48 = random start frame
  (Rand bounded by numClipFrames-1) * clipFrameDuration @56. Clips: `data/animations/animations_*.xml`, e.g.
  `rifle_character_hurt_forward` additive="true" speed="2.0", file khm/rifle/hurt_front_aim.khm (not loose on disk,
  frame count unknown). Duration ~ (clipEndTime @52 - clipTime @48) / fSpeed @72: read it at runtime from the
  return value (post-hook) (time units UNVERIFIED). No link to any server timer.

## M3b: pose rebuild and aim node (re-analyst, 2026-11-26, build 20072026)
Static analysis of `re/text.asm` via `re/xref.py dis|callers|grep`; strings read from DoorKickers2.exe .rdata.
CAnimationManager offsets as in §1 (nodes @8 stride 0xa8, m_skeletonBasePose @0x4228, m_nodeLocalTransforms @0x6c58,
m_lBlendTransforms @0x7658, m_blendFactor @0x8058, m_autoUpdateAnim @0x8060).

**Living-human order per Human_Client::Update (VERIFIED, @0x1400b0fb3..0x1400b10af)**
1. `BlendOut` if this+0x109c (@0x1400b0fb3), then `UpdateAnimation(dt)` (@0x1400b0fc2).
2. `UpdateAimDirection` (@0x1400b0fd3), only if global [0x1407e5ee0] == 0 (same global gates Entity_Client::Update's
   FOW logic; HYPOTHESIS: editor flag).
3. `Entity_Client::Update` (@0x1400b10af) -> `UpdateTransforms(-1)` (@0x1400a7ac4) -> our post hook.
- Steps 1-2 are skipped together when m_bHiddenInFOW(0x190) && !m_bServerUpdatedMe(0x191) (@0x1400b0f7c..0x1400b0f8a).
- Entity_Client::Update calls UpdateAnimation only if m_autoUpdateAnim (@0x1400a7aa8); Human_Client::Init clears it
  (@0x1400afba0), so humans animate only in step 1. Dead path (health <= 0, branch @0x1400b0995) is separate and
  jumps to the end (@0x1400b0bb6): one Entity_Client::Update per Human_Client::Update either way.

**UpdateAnimation rewrites every node's matLocal (VERIFIED, 0x14021cb40)**
- Per running clip: sample into a stack buffer; nodes past the clip's returned count are filled from
  m_skeletonBasePose[i].matLocal (@0x14021cc7c..0x14021cca8). The buffer is memmoved (first clip, unmasked,
  @0x14021d0a0), slerped by weight, masked-copied or added (additive) into m_nodeLocalTransforms.
- Optional blend-out lerp toward m_lBlendTransforms (@0x14021d730..0x14021d862).
- Final loop over all numNodes (@0x14021d873..0x14021d978): nodes[i].matLocal = GetAsMatrix(qRot) * scale, translation
  = vTrans. Unconditional for every node.
- Masked clips leave unmasked entries of m_nodeLocalTransforms at their previous value, but that array is only ever fed
  by clips, base pose and m_lBlendTransforms (BlendOut memmoves nodeLocal -> blend, @0x14021efd0). No path reads
  matGlobal back into it.

**UpdateTransforms (VERIFIED, 0x14021d9a0)** never writes matLocal.
- arg -1: matGlobal = parent.matGlobal · matLocal for all numNodes, then UpdateIK, nodeMatrices, lAttachments.
- arg n >= 0 (@0x14021da8c): walk pParent up to `dummyRoot` (0x1407cbda0), then recompute matGlobal root -> n along
  that chain only.
- Direct callers: only Entity_Client::Update (arg -1) and UpdateAimDirection (twice, arg iNodeId). No other reference
  to 0x14021d9a0 in .text (`xref.py grep 0x14021d9a0`), so no function-pointer use. GetFinalFrameLocalAABB does not call it.

**UpdateAimDirection (VERIFIED, 0x1400b1900)**
- Runs only when this+0x368 == 0x2a (@0x1400b1910). HYPOTHESIS: an aim/stance state enum.
- Node 1 "Bip001 Spine1" (string @0x14072ac30), aim direction from this+0x90 or this+0x3e8.
- Node 2 "Bip001 Head" (string @0x14072ac40), direction from this+0x338.
- Lookup: FNV-1a hash of the literal, compared with sNodeName.m_hash (node+0x90), searched in lAttachments first,
  then nodes[]; iNodeId read from node+0x94.
- For each node: `UpdateTransforms(iNodeId)` rebuilds the root -> node chain from this frame's fresh matLocal (so
  parent.matGlobal is fresh, not our flinched value). Helper 0x1400b1720 then rotates node.matGlobal (@0x1400b188e) and
  sets matLocal = Inverse(parent.matGlobal) · matGlobal (@0x1400b18a9..0x1400b18c3).
- The aim matLocal lasts only until the next UpdateAnimation final loop overwrites it.

**Consequences for FLINCH (VERIFIED by the above)**
- Writing only matGlobal/nodeMatrices/attachments in the UpdateTransforms(-1) post hook cannot compound: next frame
  every matLocal comes from the clip data, and every matGlobal is recomputed before it is read (aim chain first, then
  all nodes).
- The §4 HYPOTHESIS "aim matLocal built against the flinch pose for one frame" is wrong: the aim helper's parent
  matGlobal is recomputed by its own partial UpdateTransforms. The aim node does not cancel the previous frame's flinch.
- Our flinch is applied on top of this frame's aim pose (Spine1/Head already aimed).
- UNVERIFIED: how many Human_Client::Update calls run per rendered frame (tick vs frame).
- Risks: an inlined copy of UpdateTransforms or a virtual caller would not show in xref; node names are string literals
  (stable per build, but re-check offsets 0x368/0x90/0x3e8/0x338 on new builds).

## Flashbang stun on the client (re-analyst, 2026-11-26, build 20072026)
Evidence: `re/xref.py dis|callers|callees` on the functions named below. Type layouts come from re/types.txt field lists.
Strings were read from DoorKickers2.exe .rdata (section 2 VA 0x1406bd000 + the public's offset). Data is from
`data/equipment/various.xml` (read-only).

**Server path (SERVER-SIDE, VERIFIED)**
- `Projectile_Server::Detonate` -> `ProjectileDetonationHit(const ProjectileParams&, const Equipment_Template*, owner,
  target, const Vector3& origin)` @0x1402bc330. This is the only caller. It picks the first `ProjectileParams::sEffectRange`
  (array @+0x148, stride 0x38, count @+0x228) whose `radiusMeters` > the horizontal (x,z) distance from origin to target.
  Stun: if `stun.chancePercent` (@+0x14c) rolls, then `Damage.stunTime = outer + (inner - outer) * (1 - t)`, where
  t = max(0, d - prevRadius) / (radius - prevRadius) (@0x1402bca4a..0x1402bca95). The function then calls the virtual
  `TakeDamage` (+0x50) on the target if stun, damage or fire was applied (@0x1402bcbca). Friendly fire and LOS raycast
  gates apply first.
- Damage built there: `fromPos` @40 = blast origin (the 5th arg), `fromDir` @52 = normalized(target - origin),
  `pWeapon` @24 = grenade Equipment_Template, `type` @4 and `damage` @0 come only from the band's DamageEffect.
  Without one they stay 0, i.e. **DAMAGE_BULLET (0) with damage 0**.
- Flashbang data ("Flashbang Single" / "Flashbang" / "Flashbang Kit", bodyTemplate FlashbangGrenade, friendlyFire=false).
  Band 0-2 m: stun 3500/3500 plus DamageEffect damage=1, damageType=1 (DAMAGE_GRENADE). Band 2-3.5 m: stun 3500->1750
  with no DamageEffect (so type 0, damage 0). Frag grenades also carry StunEffect 1500/800, so stunTime alone does not
  identify a flashbang.
- `Human_Server::TakeDamage`: a living human has no early exit before the damage event (@0x14029b7e2), so the event is
  always sent. Then `CmdStun(stunTime)` (@0x14029bd8a): if t > 150, `m_stunnedUntil` @768 = max(old, now + t) and
  `CmdQueueStatusEffects` queues a high-priority **HUMAN_CMD_STATUS_EFFECT (39)** (@0x1402a8818).
  `ProcessCmdStatusEffects` @0x1402a8850 only checks the timers (m_stunnedUntil @768, m_burningUntil @772) and toggles
  flag bits at +0x1fc. It never moves the human.
- Knockback is different. `CmdKnockback` (callers: ProcessCmdMeleeAttack, Door_Server::KnockbackHumans_Normal,
  DamageArea_Server::Update) calls CmdStun and then queues **HUMAN_CMD_KNOCKED_BACK (40)** (@0x1402a8c67).
  `ProcessCmdKnockback` calls `Entity_Common::SetTransform`, so it **does** move the human.

**What the client gets (VERIFIED)**
- Damage event: `Damage::Net_SerializeStateRead` fills type @4, pWeapon @24 (Equipment_Template resolved by name),
  fromPos @40 and stunTime @84 (2-bit size prefix, then 8/16/32 bits, so the full ms value arrives).
  `Human_Client::TakeDamage` runs for every stunned target. For a living human with `stunTime > 0` (@0x1400b8216) it
  spawns RenderFX "ANIM_FX_HUMAN_STUNNED" with m_ownerId @40 = entity id, **m_totalLifetime @44 = stunTime**,
  m_lifetime @48 = 0 and m_bLockToOwner @55 = 1. Dead humans skip this (health <= 0 check @0x1400b7f2b). So the client
  **knows the duration** at onset from Damage.stunTime @84. Inner band: damage 1, type GRENADE, so the hurt path runs too.
  Outer band: damage 0, type BULLET.
- State: `Human_Client::Net_SerializeStateRead` @0x1400b2710 reads the stunned bit into local sHumanState+0x39 (@57)
  (`sete [rsp+0x69]` @0x1400b29b8, state at rsp+0x30). This closes the earlier HYPOTHESIS. The state is passed to
  OnNewStateReceived -> GetAnimsFromState. **No Human_Client member stores `stunned`** (no member of type sHumanState,
  and OnNewStateReceived never reads +0x39). Persistent: `m_currentCommand` @872 = state.command @80
  (@0x1400b317c). It stays 39 while the status effect runs, so on/off edges come from command 39 or the per-update
  stunned bit.

**Animation (VERIFIED)**
- `GetAnimsFromState` @0x1400ad5e0 switches on state.command (jump table @0x1400ae7bc). In case 39 (@0x1400ae063):
  pinned @56 -> "pinned"; else stunned @57 -> primary = secondary = "stunned", or "stunned_crouched" if crouched @49,
  durations 0 (looping state anim). If neither, it falls through to the normal locomotion anims. Case 40 plays
  "knocked_back" with duration = human_params `meleeKnockbackTimeMsec`. Arrested (controlable @54 == 0) -> "arrested_idle".
- Position: during a flashbang stun the server never moves the human (ProcessCmdStatusEffects has no transform calls),
  so the client position stays put. HYPOTHESIS: no other system moves a stunned human. Knockback does move the human.

**Telling them apart (client)**
- No "blinded"/"flashed" flag exists. The blind strings (`idle_blind`, `fire_blind`, `chanceToBlindFire`) are
  blindfire. To recognise a flashbang: `Damage.stunTime > 150` and `pWeapon` is a flashbang template (HYPOTHESIS: compare
  the template name/hash; field not traced), or `type` in {GRENADE, BULLET with damage 0} plus `fromPos` far from the
  human. Melee or door knockback shows command 40 first (HYPOTHESIS for melee: Damage.type = DAMAGE_MELEE (3)).
- Risks: offsets are per build. `TakeDamage` is virtual (slot +0x50). Status effect 39 also covers burning
  (m_burningUntil), so check the stunned bit too, not only the command.

## Per-weapon bullet strength for the death push (re-analyst, 2026-11-26, build 20072026)

Evidence source: `re/types.txt` (`llvm-pdbutil dump --types`), `re/text.asm`, `re/funcs.txt`, and the game's own
`data/equipment/*.xml` (read only). `pretty -class-definitions` does not work here (no DIA), so offsets come from the
LF_FIELDLIST records. The PDB holds two layouts per class. The x64 ones are used here (EqpFirearm_Template 680,
EqpAmmo_Template 352, Equipment_Template 264, Firearm 104 bytes). The smaller ones (436/236/152/80, with 4-byte pointer
steps) are a 32-bit copy. Do not use them.

- **`ProjectileParams` (sizeof 632, field list 0x21752) is for launched projectiles** (grenades, 40mm, HEAT), not
  bullets. VERIFIED layout. The physical fields are `physicsDetonationForce float @564`, `mass float @604`,
  `velocity float[2] @608`, `acceleration float @616` and `shrapnelMin/Max int @592/@596`. Projectile firearms in the
  XML have a `<Projectile>` child. HYPOTHESIS: `EqpFirearm_Template::pProjectileParams @408` is null on plain bullet guns,
  so do not use it for bullets.
- **There is no ammo pointer in `EqpFirearm_Template`.** VERIFIED: the fields from @264 up are caliber/operation strings,
  ai ranges, pProjectileParams @408, attack-type lists @416..@488, bulletTraceEffect @512, flares @528,
  lightTemplate @552 and sounds @568. None of them holds mass, velocity, momentum or force. The weapon's own `numPellets`
  (XML attribute, 1 for most guns, 8/9/15 for shotguns) is NOT a plain field of the template. Where it is stored is
  untraced.
- **`EqpAmmo_Template` (field list 0x192FD). VERIFIED layout.**
  - Floats: `rps @264`, `audibleSoundRadius @268`, `physicsImpactForce @272`, `suppressionScale @276`, `accuracyMult @284`,
    `accuracyAdd @288`.
  - `damageType @280`, `numPellets int @292` (an optional override of the weapon's count), bools `silenced @296` and
    `overpenetration @297`.
  - `damage`, `critical` and `ap` are `EqpAmmo_Template::Range` @300/@316/@332, with damage interpolated over distance.
  - The XML header comment says `physicsImpactForce` is "required, only affect hit objects". Values in
    `firearm_ammo.xml` run from 1.0 to 12.0 (mostly 2.0 and 4.0), so this is the only real per-round "push" number.
- **Firearm → ammo link (VERIFIED, from code):**
  - `EquipmentHelpers::GetDefaultAmmoForFirearm(HashedString const&)` @0x14020aad0 calls
    `ObjectLibrary::GetEquipmentBindings(name)` @0x1402472b0, which returns a `List<unsigned>` (count at +0x10, data at
    +0x8).
  - It then calls `ObjectLibrary::GetEquipment_NoError(hash)` @0x14023d3f0 on each entry and returns the first one with
    `Equipment_Template::type @32 == AMMO (13)`.
  - If none matches it calls `Log::WriteAndShowErrorDialog` and returns a static default ammo. That is a modal dialog,
    so do NOT call this helper from the mod.
  - Both ObjectLibrary lookups are leaf functions with no dialog. The name argument is `Equipment_Template::name`
    (HashedString, 16 bytes) at @40.
  - The bindings are the XML `<Bind eqp="..."><to name="9x18FMJ_..."/>` lists.
- **The ammo actually loaded:** `Firearm::m_ammo` (`const EqpAmmo_Template*`) @88 in the 104-byte runtime `Firearm`
  (`Firearm::Firearm` calls GetDefaultAmmoForFirearm). Player troopers can pick a non-default ammo
  (`m_ammoSelection @69`). The path from `Damage.pOwner` to the shooter's Firearm instance is untraced (HYPOTHESIS, and
  it may only exist server-side for remote shooters).
- **`szCaliberInfo char* @264`** is read from the XML attribute `caliberInfoText` and holds a localisation key such as
  `"@firearm_caliber_9x19_name"` (binary strings: `caliberInfoText`, `#caliber`). VERIFIED from the XML. It is display
  text, set on most firearms, but it is a key and not a number. It is usable only as a caliber bucket through a mod-side
  table, and it can be null or missing on modded guns.
- **Is `Damage.force` equal to `physicsImpactForce`?** UNVERIFIED. It was 1.000 on the CAG 416 (not in the vanilla XML,
  so its ammo could not be checked).

**Superseded (DESIGN M5, user decision 2026-11-26):** the mod uses `Damage.force` directly; don't build this lookup.
**Recommendation:** read `physicsImpactForce` from the weapon's default ammo. The path is
`pWeapon(+40 name) → g_pObjectLibrary->GetEquipmentBindings → GetEquipment_NoError → first type==13 → +272`. Cache it
per pWeapon hash, and fall back to 1.0 when any step returns null.
- In-game log per kill: `pWeapon->name`, `Damage.force`, the ammo name (`+40`) and `physicsImpactForce` (`+272`),
  `numPellets` (`+292`), `pProjectileParams != null`. Cover at least a rifle, a pistol, a shotgun and an enemy AK.
- If `Damage.force == physicsImpactForce` across weapons, use `Damage.force` and drop the lookup.
- Risks: these are ObjectLibrary member functions (non-virtual, called through their addresses or symbols, build
  specific). The default ammo can differ from a trooper's chosen ammo. Shotgun pellets may arrive as separate Damage
  events (UNVERIFIED), which would multiply the push.

## Moving physics objects vs. ragdolls (re-analyst, 2026-11-26, build 20072026)
Scope: props shoved by explosions/humans, debris (broken pieces), dropped weapons/magazines. Goal: one-way, read-only
pushes onto our ragdolls. Evidence: `re/xref.py` (callers/callees/dis on the local disassembly), `tools/symtest.sh
--type <T>` (layouts cached as `re/layout_{Entity_Client,Entity_Common,Entity_Template,GameClient}.txt`), enums from
`re/types.txt`.

**1. What they are on the client**
- VERIFIED: no prop/debris/weapon-specific client class exists. `BasicEntity_Client` (only GetType/dtor/CreateInstance,
  no Update override) and `EquipmentPickup_Client` are the generic candidates; both run the base
  `Entity_Client::Update(int)`. A physics object is marked by its template: `Entity_Template::physicalParams` @148
  (`sPhysicalParams`: collisionFlags @0, physicsEnabled bool @9, density @12) → **physicsEnabled = template+157**;
  `Entity_Template::netsync` @252.
- VERIFIED: all simulated objects are server entities. Spawned by `GameServer::CreateRuntimeEntity` then pushed with
  `PxRigidBodyExt::addForceAtPos`: `Firearm::SpawnDroppedMagazine`, `Human_Server::ProcessCmdDiscardWeapon`, debris via
  `Entity_Server::SpawnBrokenPieces` → `GameServer::AddDelayedEntitySpawn` → `UpdateDelayedEntitySpawns` (→
  CreateRuntimeEntity + vtbl+0x148 + `Entity_Common::AddForce`). Humans walking shove props:
  `Human_Server::PushObjectAroundWhileMoving` → addForceAtPos. Explosions: `DamageArea_Server::Update`,
  `ProjectileDetonationHit`, `Projectile_Server::DoBackblast`. All server-side (FLAG: server, don't touch).
- VERIFIED: `sDelayedEntitySpawn::clientSideOnly` @180 → `GameServer::CreateClientOnlyEntity` (network event, no
  velocity sent). The client has no simulation (§6), so these client-only pieces are static once spawned: not a
  pass-through source.
- HYPOTHESIS: weapons dropped by dying humans are such a server runtime entity too. `Human_Client::Die` only deletes the
  held weapon render objects (`RemoveEquipmentFromInventory` → `GameRenderer::DeleteRenderObject`). I didn't find the
  server spawn site (not a direct caller of CreateRuntimeEntity under Human_Server::Die/TakeDamage, probably reached
  through a command table or virtual call). Confirm with the diagnostic below (m_szName).
- VERIFIED, cosmetic only: `BulletShell_Client::Update` does its own ballistic arc (`Ballistics::GetInitialVelocity` in
  Init) plus `RaycastClosestHit`, client-only. Shells are too small to matter; ignore them.

**How the client gets the transform (VERIFIED, `Entity_Client::Net_SerializeInterpolateRead`, `Entity_Client::Update`)**
- Network read (FLAG, don't hook): InterpolateRead sets `m_sourceOrigin` @404 = current, `m_targetOrigin` @416
  (ReadCompressedMapCoords), `m_sourceRotation` @428, `m_targetRotation` @444 (ReadUnitQuatCompressed), and
  `m_bServerUpdatedMe` @401 = 1.
- `Entity_Client::Update` lerps origin and Nlerps the quat with alpha = min(1, (m_interpTimeCurrent − Source) /
  (Target − Source)) (GameClient @1077852/56/60), then `SetTransformRaw` → `UpdateCollisionData` → `UpdateFlags` →
  **`UpdateCollisionEntityTransform`**.
- Gate for that path: `!m_bServerUpdatedMe && !g_pEditor && template->netsync && <file-static bool> &&
  GameClient::m_state == CGAMESTATE_RUNNING(8) && (more than one active slot in GameClient::m_server ||
  m_flags & CGAMEFLAG_REPLAYING(0x80))`.
- HYPOTHESIS: in single-player live play (not a replay) that gate is false and the pose is snapped by
  `Entity_Common::Net_SerializeStateRead`, which also calls SetTransformRaw + UpdateCollisionEntityTransform (xref).
  Replays (our test path) take the interpolated path.

**2. Are client collision shapes moved? VERIFIED yes.**
`Entity_Common::UpdateCollisionEntityTransform` reads `m_collisionEntityIndex` @44 (returns if −1), builds a pose from
`m_origin` @108 and `m_left/m_up/m_forward` @120/132/144, takes `g_pGameCommon->m_pCollisionWorld` (+0x10) →
impl → entityPool[idx·32 + 8] (actor) and calls actor vtbl+0x98 (PxRigidActor::setGlobalPose, autowake=1). In the
client frame g_pGameCommon is the client (§6), so **our raycasts already hit these objects at their current pose**
(consistent with "resting furniture works"). Every SetTransform*/SetForward variant calls it (xref callers).

So the pass-through is on our side (HYPOTHESIS, strong):
- (a) Our rays follow particle motion. An obstacle moving into a still or sleeping particle crosses no ray, so it isn't
  detected.
- (b) `Ray()` in plugin/Plugin.cpp filters on COL_SOLID|COL_MOVEMENT_BLOCK (2|4). Small items (weapons, mags, debris)
  may carry other collisionFlags (e.g. only COL_WORLD=1 or COL_SCATTER=512) and get filtered out.
- Enum, VERIFIED (types.txt `eCollisionFlags`): WORLD 1, SOLID 2, MOVEMENT_BLOCK 4, VISION_BLOCK 8, COVER 16,
  SCATTER 512.

**3. Shape, transform, velocity (VERIFIED layouts)**
- World transform: `m_origin` @108, basis `m_left` @120, `m_up` @132, `m_forward` @144, `m_scale` @156,
  `m_quatRotation` @160. World AABB `m_minWorld` @208 / `m_maxWorld` @220 (cheap broadphase). `m_flags` @176.
- Shapes: `Entity_Common::GetCollisions(const sCollisionShape**, int, int*) const`. `sCollisionShape` (112 B): type @0
  {SPHERE 0, BOX 1, CAPSULE 2, CONVEX_MESH 3, MESH 4, PLANE 5}, local `Matrix transform` @4, params union @72
  (box.extents Vector3; half- vs full-extent is UNVERIFIED). Not needed if we keep raycasting the world.
- Velocity: not stored on the client. Derive it either from the network window, (m_targetOrigin − m_sourceOrigin) /
  (m_interpTimeTarget − m_interpTimeSource) (interp path only, time units UNVERIFIED, likely ms), or from our own
  frame-to-frame m_origin delta (works on both paths, but steps at snapshot rate on the snap path). Angular velocity:
  quat delta of m_quatRotation per frame.

**4. Enumeration and hook (VERIFIED layouts)**
- `GameClient::m_entities` @516704 is a `LinkedList<Entity_Client>` (32 B: head @0, next @8, prev @16, owner @24). Each
  entity's node is `Entity_Client::link` @248.
- Once per frame, from the first Human_Client::Update of the frame (main thread, client frame), walk next→owner and
  keep entities where `m_pTemplate`(@32)→physicsEnabled(@157) is set. Track m_origin per frame, act only if moved.
- Hooking `Entity_Client::Update` also works: BasicEntity has no override, and Human/Door/... call the base (xref
  callers). But it runs for every entity. Walking the list from our existing hook is cheaper and adds no new hook.

**5. Gameplay (VERIFIED, read-only for us)**
Yes, they matter. Templates carry MOVEMENT_BLOCK/VISION_BLOCK/COVER flags, `Cover_IsInCoverFromEx` takes
Entity_Common** blockers, and `UpdatePathfindingData` runs on transform change. All of this is server-authoritative.
We only read client fields and run const queries.

**6. Recommendation (HYPOTHESIS until the log confirms)**
- Each frame, per moving object with displacement d (and AABB inflated by |d| + particle radius overlapping a ragdoll's
  AABB): wake that ragdoll.
- For each particle p inside the box, cast a relative-motion ray from p + d to p, filtered to that entity only
  (pFilterUserData = entity, flags = its own collisionFlags or 0x3F). A hit means the surface swept over p. Move p to
  hit + normal·radius and give it at least v_obj·n along the normal. The object is never written.
- ponytail ceiling: rotation is ignored (a spinning plank pushes like its centre). Upgrade with v + ω×r from the quat
  delta.
- Diagnostic, one line per moving physics entity, first 30 per mission:
  `MOVER name=%s type=%p phys=%d netsync=%d colFlags=0x%x eFlags=0x%x colIdx=%u d=(%.3f %.3f %.3f) win=(%.3f %.3f %.3f)/%ums srvUpd=%d aabb=(%.2f %.2f %.2f) rayHitSelf=%d`
  - name = m_szName @24; type = GetType() pointer; colFlags = template+148; eFlags = m_flags @176; d = frame delta of
    m_origin; win = target − source origin over the m_interpTime window; aabb = maxWorld − minWorld.
  - rayHitSelf: a down ray from m_origin + 1 m·up through the centre, with our current filter (2|4). It reports whether
    the pEntity returned is this object, which tests (b).
  - Run it in a replay with a grenade near furniture and a kill that drops a weapon.

Risks: all offsets are build 20072026; the interpolation gate reads unnamed GameClient::m_server slot fields
(@1071264 + k·136) and a file-static bool. The vtbl+0x98 = setGlobalPose identification is from the PhysX 4 vtable
order (HYPOTHESIS, but its args (pose, true) match). EquipmentPickup vs BasicEntity for dropped weapons is
unconfirmed.

## v113: game update 112 -> 113 (re-analyst, 2026-11-28, exe/pdb dated 2026-11-28 17:24, PDB GUID CD947A94-44D3-41E7-A687-C031C50B70A4 age 3)
Evidence: `llvm-pdbutil dump --publics` -> `re/publics_v113.txt`; `dump --types` -> `re/types_v113.txt`;
`dump --ids` -> `re/ids_v113.txt`; `dump --symbols --modi=892` (Human_Client.obj) -> `re/sym_hc_v113.txt`;
`tools/symtest.sh build/dk2_euphoria.dll` and `tools/symtest.sh --type <T>`; `llvm-objdump -d` of the v113 exe.
VAs below are v113 image VAs (base 0x140000000, .text at 0x140001000).

**Cause: inlining, not renames, not dbghelp (VERIFIED).**
- `Human_Client` (sizeof 4288, TPI 0x18116) still declares `Die` (type 0x17D3D, `void()`, private) and
  `AddHurtAnimation` (type 0x18096, returns `KHM::sRunningAnimation*`, 1 arg, private). Signatures unchanged.
- Neither has a public symbol nor an `S_GPROC32` in Human_Client.obj. Both exist only as `S_INLINESITE`:
  - `inlinee = 0xAA95 (Die)` inside `Human_Client::Net_SerializeStateRead` (S_GPROC32 0001:725200 = 0x1400B20D0,
    6453 bytes). Inline body starts at +0xCB4 (0x1400B2D84).
  - `inlinee = 0xAA69 (AddHurtAnimation)` inside `Human_Client::TakeDamage` (0001:746640 = 0x1400B7490).
  - Same for `UpdateLaserLight` (`inlinee = 0xABE5`, inside `Human_Client::Update`).
- It is systematic: excluding string/float literals, 790 publics vanished and 704 appeared between the v112 and v113
  PDBs (14 of the vanished are Human_Client methods, e.g. Die, AddHurtAnimation, UpdateLaserLight, UpdateAimDirection,
  UpdateBurningFX, UpdateFOV, UpdateTecTorchFX, WasFootPlanted, ShowPartiallyVisibleHintFX). `ImGui::SeparatorEx`,
  `ImGui::ButtonEx` and `Entity_Client::SetRedGhostEffect` still have LF_FUNC_ID / LF_MFUNC_ID records in the IPI
  (0x92E2, 0x92C5, 0x9083) but no public: same pattern (HYPOTHESIS for those three, inline sites not located).
- New in v113 (not ours): `Human_Client::SetSecondaryAnimation(const char*, int)` -> sRunningAnimation*, real function
  at 0001:743280. Not called by the inlined hurt code.

**Plugin names (VERIFIED, symtest dry run, "game version: 113").** Every Fn/Global/Field in plugin/Plugin.cpp resolves
except `Human_Client::Die` (required) and `Human_Client::AddHurtAnimation` (optional). Decorated names of
`Human_Client::Update`, `Human_Client::TakeDamage`, `KHM::CAnimationManager::UpdateTransforms`,
`CollisionWorld::RaycastClosestHit`, `g_pGameClient`, `Human_Client::typeList`, `KHM::sSkeletonNode::dummyRoot` are
byte-identical to v112.

**Layouts (VERIFIED, symtest --type).** Unchanged vs §1: Entity_Common (240; m_health @40, m_collisionEntityIndex
@44, m_origin @108, m_left @120, m_up @132, m_forward @144, m_scale @156), Entity_Client (464; m_pAnimManager @376,
m_bHiddenInFOW @400), Human_Client (4288; m_isCrouched @816, linkType @464, m_pDamageFX @3896), LinkedList (head @0,
next @8, owner @24), sSkeleton (16936, all fields), sSkeletonNode (168; matLocal @0, matGlobal @48, sNodeName @96,
pParent @160), StaticString<48> (m_szString @0, m_hash @48), List<T> (m_size @0, m_list @8, m_elements @16),
CAnimationManager (m_lRunningAnimations @27712), HashedString (m_pString @0), Entity_Common::Damage (104, all fields
as §1), Equipment_Template (type @32, name HashedString @40), GameCommon (m_gameTime @8).

**CHANGED: `KHM::sRunningAnimation` 88 -> 128 bytes (VERIFIED).**
- `name` is now `StaticString<48>` @0 (52 bytes, chars inline), was `HashedString` @0.
- pAnim @56, pMask @64, invertMask @72, ik @76, event @84, clipTime @88, clipEndTime @92, clipFrameDuration @96,
  firstClipFrame @100, numClipFrames @104, fWeight @108, fSpeed @112, bLoop @116, bPaused @117, bCompleted @118,
  bInPlace @119, bAdditive @120, bInterpolateFrames @121.
- Cross-check in code: the inlined hurt code in TakeDamage writes clipTime `0x58(%rdi)`, reads clipEndTime `0x5c`,
  clipFrameDuration `0x60`, numClipFrames `0x68`, fSpeed `0x70`, writes fWeight `0x6c` = 0.3, tests bCompleted
  `0x76`.
- Consequence: reading `HashedString::m_pString` at `ra + RA_name` (Plugin.cpp PrimaryAnimName) now treats the
  first 8 name chars as a pointer. Must read `ra + RA_name + SS_str` as an inline char array instead (as NodeName does).
  Offsets resolve by name so clipTime/clipEndTime/fSpeed fields keep working.

**Die replacement (VERIFIED code, HYPOTHESIS for timing equivalence).**
- Condition before the inlined Die (0x1400B2D4B..0x1400B2D84): `new = this->m_health (+0x28)`, `old` = health before
  the read; Die runs when `new != old && new <= 0 && (old > 0 || old == -10000.0f)` (constant 0xc61c4000 at
  0x14078FA70). Same rule as §2.
- `OnNewStateReceived` is called at 0x1400B2782, before the Die body, as in v112.
- Hook point: `Human_Client::Net_SerializeStateRead` (`?Net_SerializeStateRead@Human_Client@@UEAAXAEBVBitPacker@@@Z`,
  virtual, unique public). Pre: save m_health. Post: apply the rule above. Client-side and read-only, but it is the
  network state reader: observe only, never change args or skip the original (NETWORK-RELATED, flag).
- Difference from the old DiePre: the post-hook runs after the Die body (collision flags changed, FX/sounds stopped,
  inventory dropped, m_targetDeathOrientation set). HYPOTHESIS: nothing else in Net_SerializeStateRead after the Die
  inline matters to us.

**AddHurtAnimation replacement (VERIFIED code).** The inlined body: `CAnimationManager::GetAnimation(sAnimationInfo
const*)` (call at 0x1400B78B4, the only call to it in TakeDamage) -> if already in m_lRunningAnimations and
!bCompleted, nothing; otherwise reset clipTime (random frame), fWeight = 0.3, and append to m_lRunningAnimations.
- Simplest replacement: TakeDamage post-hook, scan m_lRunningAnimations for the hurt clip (names `hurt_forward`,
  `hurt_back`, `hurt_left`, `hurt_right` exist as literals; HYPOTHESIS that those are the clip names).
- Hooking `KHM::CAnimationManager::GetAnimation` is possible (public, unchanged decorated name) but it is shared by all
  animation code; filtering by return address would be build-specific. Not recommended.

## Shield hits and blast damage (2026-11-29)
(re-analyst, game v113, PDB GUID CD947A94 age 3.) Evidence: new v113 cache `re/v113/` (`text.asm` =
`llvm-objdump -d -M intel` of the v113 exe, `funcs.txt` = v113 publics demangled, `xref.py` copy; the old `re/text.asm`
is v112). Layouts via `tools/symtest.sh --type <T>`, enums from `re/types_v113.txt`, inline sites from
`llvm-pdbutil dump --symbols --modi=N` (`re/v113/sym_proj.txt` = Projectile_Server.obj, `sym_eqs.txt` =
Equipment_Server.obj). Data from `data/equipment/*.xml` (read-only). VAs are v113.

**Enums (VERIFIED, types_v113).** `EquipmentType::eType`: FIREARM 0, ARMOR 1, SHIELD 2, GRENADE 3, EXPLOSIVE_CHARGE 5,
SUICIDE_BOMB 12, HELMET 17. `eEquipmentState`: EQUIPMENT_STATE_EQUIPPED 3. `eDamageType`: BULLET 0, GRENADE 1,
EXPLOSIVE 2, MELEE 3, DESTROY 4, DELETE 5.

### Q1 flag_shieldHit (Damage @99)
- **Setter (VERIFIED, SERVER-SIDE).** Only `Human_Server::TakeDamage` @0x1402c2310 writes it (`mov [r15+0x63], al`
  @0x1402c2569). Sequence: `GetEquipmentByType(SHIELD)` @0x1402c24da; only when found **and** `Equipment::m_state` @44
  == EQUIPPED (3) it calls `Armor::TakeDamage` @0x1402e8a80 on the Shield (Shield is Armor with no extra fields,
  104 bytes) and stores the bool result in flag_shieldHit. Any damage type except DELETE goes through this: bullets,
  melee, GRENADE and EXPLOSIVE too. For GRENADE/EXPLOSIVE with ap 0, ap is forced to 15 first (@0x1402c2509).
- **What true means (VERIFIED, Armor::TakeDamage).** The incoming direction (-fromDir, XZ) lies inside one of the
  shield's `protectionArcs` @64 (3 x {degrees, coveragePercent, piercingProtectionLevel}) relative to the human's aim
  direction (`Human_Server::m_aimDirection` @564, arg = this+0x240), the coverage roll passed, and
  `ap <= piercingProtectionLevel`. Then out-damage = 0 and out-critChance = 0 (for non-HELMET items) and it returns
  true. If ap is higher: returns false, sets the "penetrated" out-bool and the server plays VOX_TRPR_SHIELD_PEN
  (@0x1402c2571); the bullet hits flesh. Missed arc / failed coverage: false.
  So true = **stopped by an equipped (held) shield, no flesh damage**. It is not "touched the shield".
- **Damage is 0 (VERIFIED).** The local damage from Armor::TakeDamage goes into Damage.damage @0
  (`movss [r15], xmm12` @0x1402c2a7c) before the network event. Crit is rolled with critChance 0 (@0x1402c2977), so
  flag_critHit is false. Shield-stopped hits also skip the friend-suppression block (@0x1402c26ac).
- **flag_armorHit can also be true (VERIFIED code path).** The body-armor call (`GetEquipmentByType(ARMOR)`,
  @0x1402c25be..0x1402c2626, only for type BULLET and !ignoreArmor) still runs after a shield stop, with damage 0, and
  writes flag_armorHit @97 from its own arc and coverage roll. The flags are not exclusive. Check shieldHit first.
- **Carried to the client (VERIFIED).** The server writes all four flags as 1 bit each after force, stun and burn
  (`WriteBits` @0x1402c2c4f..0x1402c2ca1) through `Entity_Common::Net_AddUnreliableEvent` @0x1402c2a8a.
  `Damage::Net_SerializeStateRead` has no symbol in v113 (inlined). Its body is inside
  `Entity_Client::Net_ReceiveEvent`: four `ReadBits`+`sete` into rbp-0x50..-0x4d @0x1400a7a19..0x1400a7a79, copied to
  Damage+0x60..0x63 (`movsd [rbp+0x40]`, Damage at rbp-0x20) and passed to virtual TakeDamage `call [rax+0x50]`
  @0x1400a7ab8. So our TakeDamagePre sees flag_shieldHit. It works in single player too: the M1 runtime test (§12)
  logged hits through this same hook. RISK: the event is *unreliable*, so in multiplayer it can be dropped.
- **Client reaction (VERIFIED, Human_Client::TakeDamage @0x1400b7490).**
  - The hurt voice and **AddHurtAnimation (inlined) only run when damage > 0** (`comiss xmm8,xmm11; jbe` @0x1400b7649,
    xmm8 = Damage.damage, xmm11 = 0). Blood particles are gated on damage > 0 too (@0x1400b82cd). A shield stop
    therefore plays **no hurt animation and no blood**.
  - When flag_shieldHit @0x1400b7e85 is set, the block @0x1400b7eae..0x1400b82b7 runs. It takes the
    shield's Equipment_Client through `GetEquipmentInventorySlot(SHIELD)`, spawns that template's particles
    (`GameRenderer::SpawnParticles`), spawns its debris runtime entities (`GameClient::CreateRuntimeEntity`), creates
    a RenderFX sprite, and plays sound "metal_hit" (string @0x1407658a0). All of it happens at hitPos pulled back
    along fromDir. There is no shield-specific animation.
  - flag_armorBroke @98 sets a member at this+0x7f8 (@0x1400b7e7e). Not traced further.
- **Holding a shield, client (VERIFIED layout, HYPOTHESIS that the state mirrors the server).**
  `Human_Client::GetEquipmentInventorySlot(EquipmentType::eType) const` @0x1400bbd40 (public,
  `?GetEquipmentInventorySlot@Human_Client@@QEBA?AW4eType@Inventory@@W4eType@EquipmentType@@@Z`) returns the slot of
  an item of that type with quantity != 0, or 0 if there is none. Then read `Human_Client::m_inventory` @1072
  (`Equipment_Client[27]`, 88 bytes each: pItem @0 Equipment_Template*, state @8, quantity @12) and test
  `state == 3` (EQUIPPED). Server side: `Human_Server::GetEquipmentByType(SHIELD)` + `Equipment::m_state` @44 == 3.

### Q2 Explosive deaths
All blast Damage is built server-side (SERVER-SIDE, read-only for us). Every builder calls virtual `TakeDamage`
(+0x50), which is then the same Human_Server::TakeDamage -> network event -> Human_Client::TakeDamage path as above.
Falloff below: "d" = 3D distance from the blast origin to the target's m_origin @108, unless stated otherwise.

| Source | Builder (VA) | fromPos @40 | fromDir @52 | type @4 / damage @0 | force @76 |
|---|---|---|---|---|---|
| Thrown grenades, 40mm/M203, RPG/rockets, **suicide vest** | `ProjectileDetonationHit` @0x1402e4410 (only caller `Projectile_Server::Detonate` @0x1402dc440) | blast origin (5th arg), copied @0x1402e46dc | normalized(target - origin) | from the first `sEffectRange` band with radiusMeters > horizontal distance: `sDamageEffect.type` / `.damage` (band+0x18 / +0x14, @0x1402e4ab1/0x1402e4abb). No damage effect = BULLET, 0 | `physicsDetonationForce / max(1, d^2)` (@0x1402e451c, stored @0x1402e470b) |
| Breaching / slap / demo charges | `ExplosiveCharge_Server::Detonate` @0x1402b6710 | charge m_origin (x, y, z) (@0x1402b6c1d..0x1402b6c2a) | charge m_forward flattened to XZ and normalized (not radial; HYPOTHESIS on the sign) | inside the area1 ellipse: param `damageType` / `area1Damage`; outside: GRENADE (1) / `area2Damage` (@0x1402b6e0f..0x1402b6e45) | `min(F, F / max(1, d_xz)^2)`, F = param `physicsDetonationForce` (@0x1402b6e9a..0x1402b6eb7) |
| Rocket backblast | `Projectile_Server::DoBackblast`, inlined in `Projectile_Server::Init` @0x1402daea0 (S_INLINESITE inlinee 0xA6C5 at +0x28F) | projectile spawn position (launcher) | normalized(target - spawn) | **BULLET, damage 0** (zeroed @0x1402db3b2) | constant **20.0** (@0x1402db3c5) |
| Map DamageArea entities | unnamed static helper @0x1402afc40, called from `DamageArea_Server::Trigger` @0x1402b029b/0x1402b035e (not from Update) | area origin | radial | `sData.damageType` / `damage` | `sData.pushForce / max(1, d^2)` (written @0x1402aff81) |

- **pWeapon @24 (VERIFIED for projectiles and charges).** Projectiles: `Projectile_Server::m_pEquipment` @320
  (passed @0x1402dc640). Charges: `ExplosiveCharge_Server::m_pEquipment` @320 (EqpExplosiveCharge_Template, type 5).
  Grenades come through `Grenade::Update` -> `GameServer::CreateProjectile`. Launchers come through `Firearm::Fire`
  -> inlined `FireProjectile` -> inlined `CreateProjectile` (inline sites in Equipment_Server.obj). The vest goes
  through `SuicideBomb::Update` -> inlined CreateProjectile + `Projectile_Server::Detonate`.
  HYPOTHESIS: for launchers pWeapon is the launcher's EqpFirearm_Template, and for vests the "Suicide Bomb"
  EqpGrenade_Template (type 12).
- **Data (VERIFIED, xml; weapon names are a heuristic match).** physicsDetonationForce: frag 60, flashbang 30,
  stinger 40, smoke and molotov 5, M203/40mm 100 (one NWS 110), RPG/RPG-26 100, Suicide Bomb 100. Charges: slap 25,
  NWS door 80, demo 150, breaching 200. Damage types: frag, flash and 40mm are GRENADE (1) in every band. RPGs and the
  vest are EXPLOSIVE (2) in the inner band (999 / 700 dmg) and GRENADE in the outer bands. Charges are EXPLOSIVE in
  area1 and GRENADE in area2. **So type == EXPLOSIVE means a rocket, vest or charge at close range. A frag grenade is
  never EXPLOSIVE.**
- **Per-explosion strength readable on the client (VERIFIED).**
  - Damage.force @76 carries the falloff force above. It is sent with
    `WriteFloatCompressed(force, 0, 100, 0.5)` (@0x1402c2c15) and **clamped to [0, 100]**, quantized in 0.5 steps
    (`BitPacker::WriteFloatCompressed` @0x140234f30 clamps; the client read @0x1400a79ae.. is ReadBits/200*100).
    So a breaching charge at d < 1.41 m and a rocket at d <= 1 m both arrive as 100.
  - Damage.radius @92 is 0 in ProjectileDetonationHit and is not sent. The band radius is not in the Damage.
  - Unclamped source values: for projectiles, `ProjectileParams::physicsDetonationForce` @564 (632-byte struct). Get the
    struct through pWeapon: `EqpGrenade_Template::projectileParams` @264 (inline, so the force is at template+828), or
    `EqpFirearm_Template::pProjectileParams` @408 (pointer). Band radii: `effectRanges` @328 (4 x 56,
    radiusMeters @0), `numEffectRanges` @552. Charges keep their values in the template's ModifiableParamsList (base @0)
    under hashed names; not traced.
- **Physics force the game applies (VERIFIED, SERVER-SIDE).** ProjectileDetonationHit, the DamageArea helper and
  DoBackblast each call `PxRigidBodyExt::addForceAtPos(actor, force, pos, PxForceMode::eFORCE (r9d = 0), wake = true)`.
  This happens only when the target's collision actor has type 5 (dynamic rigid body); humans never get it.
  - ProjectileDetonationHit @0x1402e46c0: force vector = normalized(applyPoint - origin) * F / max(1, d^2). applyPoint
    is the target origin plus a random sideways offset (about ±0.5 m, perpendicular to dir in XZ).
  - DamageArea @0x1402aff64: `pushForce / max(1, d^2)` in the same form. Map data uses pushForce 10-50.
  - Backblast @0x1402db5b4: 20 x dir.
  - Damage.force equals the magnitude given to props (before the 100 clamp), so pushing a body by Damage.force times
    a fixed gain matches the game's prop push one-to-one. eFORCE is applied for one step, so the impulse is about
    force x step-dt (HYPOTHESIS, PhysX step length not traced).
- **Knockback** (DamageArea only): `Human_Server::CmdKnockback(dir * 1.5, (int)(knockbackDistance * 500))`
  @0x1402afd98, only for Human_Server targets and only when knockbackDistance > 0.
- **Risks.** Every VA here is for v113. Damage::Net_Serialize*, DoBackblast, FireProjectile and CreateProjectile (at
  the launcher and vest sites) are inlined, so don't hook them. Read the fields by name (offsets may move between
  builds). The 0..100 force clamp and the BULLET/0 backblast mean you can't tell "no force info" apart from "far away".

## Nested attachments: scopes, suppressors, NVGs (re-analyst, 2026-11-30, build v113)
Evidence: `python3 re/v113/xref.py dis|callers ...` on the v113 .text cache. VAs are v113.
- **UpdateTransforms(-1) attachment loop (VERIFIED, 0x14023301a..0x14023305c):** `for i in 0..lAttachments.m_elements:
  att[i].matGlobal = att[i].pParent->matGlobal · att[i].matLocal`. List order, single pass, no parent check.
- **Parents can be other attachments (VERIFIED):**
  - `sSkeleton::AddAttachment(sModelDefinition*, int parentId)` (0x14022fb10) appends *every* node of the model
    (defs at model+0x90, stride 0xb8, count +0x88, plus root def at +0x80). New ids are `numNodes + listIndex`.
    The int parent index at node+0x98 is remapped. Model root (def parent -1) gets `parentId`; inner nodes get
    their model parent's new id (@0x14022fd6e..0x14022fdb3). Nodes are only placed after their parent
    (@0x14022fc83 repeat pass), so within a model, parents come first in the list.
  - Then pParent (node+0xa0) is rebuilt for all entries (@0x14022fdd3). Id < numNodes gives `sk+8+id*0xa8`, else
    `lAttachments[id-numNodes]`; out of range gives `sSkeletonNode::dummyRoot`.
  - `Entity_Client::AddAttachmentToSkeleton(roIdx, sk)` (0x1400a2d10) picks the parent with `sSkeleton::GetNodeByName`.
    That searches lAttachments first, then nodes (0x1400a23bc). It stores the id in sRenderObject.attachToNode
    (+0xa8), then tail-calls AddAttachment. Callers: `Human_Client::SetInventory` and
    `Entity_Client::RefreshSkeletonAttachments`. `SetInventory` and `PutEquipmentInHand` also call AddAttachment
    directly. So an accessory/NVG model can hang off a node of the weapon/helmet model. HYPOTHESIS that scope→weapon
    node and NVG→helmet node is the actual data, but it matches the symptom.
  - `sSkeleton::ChangeParentForNode` (0x14022fa30; PutEquipmentBack, Human_Client::Init, Net_ReceiveEvent) accepts
    any id, attachments included. It does not reorder the list.
- **Render (VERIFIED):** the inlined UpdateRenderData in `Entity_Client::Update` (0x1400a5af3..0x1400a5b3f) runs after
  UpdateTransforms. It does `ro.tr(+0x38) = ro.tr · node.matGlobal`, with node = nodes[id] if id < numNodes, else
  lAttachments[id-numNodes]. Accessories have no separate skeleton or anim manager. They are just deeper
  lAttachments entries.
- **Fix:** in the UpdateTransforms(-1) post hook, redo the loop exactly like the game: list order, for any pParent that
  lies in the nodes array, inside lAttachments (index < a, so it's already updated this pass), or equals dummyRoot.
  Skip anything else. No new hook is needed.
