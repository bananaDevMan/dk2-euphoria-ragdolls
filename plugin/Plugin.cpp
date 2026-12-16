// dk2_euphoria, milestone 2 (docs/DESIGN.md §9 M2): passive ragdoll on death. Thin adapter over the ragdoll library:
// hooks → read skeleton/pose → rd::Ragdoll → write bone matrices. Cosmetic and client-side only: it writes nothing but
// the bone matrices of dead humans' skeletons and only queries the client collision world. Every name below was checked
// with tools/symtest.sh (FINDINGS §1, §4, §11).
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <vector>
#include <functional>
#include <unordered_map>

#include "dk2ml.hpp"
#include "flinch.h"
#include "stumble.h"
#include "ragdoll.h"
#include "rdmath.h"
#include "skeleton.h"

DK2ML_PLUGIN_MANIFEST(1, "Euphoria Ragdolls", DK2_MOD_VERSION, "bananaDevMan", "", 115);

namespace {

using rd::Mat34;
using rd::Vec3;
using dk2ml::At;

const DK2ML_API* g_api = nullptr;

// --- game names ---
dk2ml::Fn<void(void* human, int dt)> HumanUpdate{"Human_Client::Update"};
dk2ml::Fn<void(void* animMgr, int node)> UpdateTransforms{"KHM::CAnimationManager::UpdateTransforms"};
dk2ml::Fn<void(void* human, const void* damage)> TakeDamage{"Human_Client::TakeDamage"};
// v113: Die and AddHurtAnimation are inlined (FINDINGS "v113"); Die runs inside Net_SerializeStateRead.
dk2ml::Fn<void(void* human, const void* packer)> NetStateRead{"Human_Client::Net_SerializeStateRead"};
// M3b: the flinch lasts as long as the game's hurt clip (FINDINGS "M3b: hit recovery time"). Optional: missing → fallback.
dk2ml::Fn<bool(const void* cw, const void* params, void* result)> RaycastClosestHit{"CollisionWorld::RaycastClosestHit"};

dk2ml::Global<void*> g_pGameClient{"g_pGameClient"};
dk2ml::Global<uint8_t> typeList{"Human_Client::typeList"};
dk2ml::Global<uint8_t> dummyRoot{"KHM::sSkeletonNode::dummyRoot"};

dk2ml::Field<float> E_health{"Entity_Common", "m_health"};
dk2ml::Field<uint32_t> E_colIndex{"Entity_Common", "m_collisionEntityIndex"};
dk2ml::Field<Vec3> E_origin{"Entity_Common", "m_origin"};
dk2ml::Field<Vec3> E_left{"Entity_Common", "m_left"};
dk2ml::Field<Vec3> E_up{"Entity_Common", "m_up"};
dk2ml::Field<Vec3> E_forward{"Entity_Common", "m_forward"};
dk2ml::Field<float> E_scale{"Entity_Common", "m_scale"};
dk2ml::Field<void*> EC_animMgr{"Entity_Client", "m_pAnimManager"};
dk2ml::Field<bool> H_crouched{"Human_Client", "m_isCrouched", dk2ml::Optional}; // M6 (FINDINGS §2)
dk2ml::Field<bool> EC_hiddenInFOW{"Entity_Client", "m_bHiddenInFOW"};

dk2ml::Field<void*> LL_head{"LinkedList<Human_Client>", "head"};
dk2ml::Field<void*> LL_next{"LinkedList<Human_Client>", "next"};
dk2ml::Field<void*> LL_owner{"LinkedList<Human_Client>", "owner"};

dk2ml::Field<int32_t> Sk_numNodes{"KHM::sSkeleton", "numNodes"};
dk2ml::Field<uint8_t> Sk_nodes{"KHM::sSkeleton", "nodes"};
dk2ml::Field<uint8_t> Sk_attachments{"KHM::sSkeleton", "lAttachments"};
dk2ml::Field<uint8_t> Sk_invBind{"KHM::sSkeleton", "matInitialGlobalInv"};
dk2ml::Field<uint8_t> Sk_skin{"KHM::sSkeleton", "nodeMatrices"};
dk2ml::Field<uint8_t> Sk_propR{"KHM::sSkeleton", "node_propR"};
dk2ml::Field<Mat34> N_local{"KHM::sSkeletonNode", "matLocal"};
dk2ml::Field<Mat34> N_global{"KHM::sSkeletonNode", "matGlobal"};
dk2ml::Field<uint8_t> N_name{"KHM::sSkeletonNode", "sNodeName"};
dk2ml::Field<char> SS_str{"StaticString<48>", "m_szString"};
dk2ml::Field<void*> N_parent{"KHM::sSkeletonNode", "pParent"};
dk2ml::Field<int32_t> LN_elements{"List<KHM::sSkeletonNode>", "m_elements"};
dk2ml::Field<int32_t> LN_size{"List<KHM::sSkeletonNode>", "m_size"};
dk2ml::Field<void*> LN_list{"List<KHM::sSkeletonNode>", "m_list"};

dk2ml::Field<uint8_t> AM_running{"KHM::CAnimationManager", "m_lRunningAnimations"};
dk2ml::Field<int32_t> LA_elements{"List<KHM::sRunningAnimation *>", "m_elements"};
dk2ml::Field<void**> LA_list{"List<KHM::sRunningAnimation *>", "m_list"};
dk2ml::Field<uint8_t> RA_name{"KHM::sRunningAnimation", "name"};
dk2ml::Field<float> RA_clipTime{"KHM::sRunningAnimation", "clipTime", dk2ml::Optional};
dk2ml::Field<float> RA_clipEnd{"KHM::sRunningAnimation", "clipEndTime", dk2ml::Optional};
dk2ml::Field<float> RA_speed{"KHM::sRunningAnimation", "fSpeed", dk2ml::Optional};
dk2ml::Field<const char*> HS_str{"HashedString", "m_pString"};

dk2ml::Field<float> D_damage{"Entity_Common::Damage", "damage"};
dk2ml::Field<int32_t> D_type{"Entity_Common::Damage", "type"};
dk2ml::Field<int32_t> D_ap{"Entity_Common::Damage", "ap"};
dk2ml::Field<const void*> D_weapon{"Entity_Common::Damage", "pWeapon"};
dk2ml::Field<Vec3> D_fromPos{"Entity_Common::Damage", "fromPos"};
dk2ml::Field<int32_t> D_stun{"Entity_Common::Damage", "stunTime", dk2ml::Optional}; // M6: ms
dk2ml::Field<Vec3> D_fromDir{"Entity_Common::Damage", "fromDir"};
dk2ml::Field<Vec3> D_hitPos{"Entity_Common::Damage", "hitPos"};
dk2ml::Field<float> D_force{"Entity_Common::Damage", "force"};
dk2ml::Field<bool> D_crit{"Entity_Common::Damage", "flag_critHit"};
dk2ml::Field<bool> D_armor{"Entity_Common::Damage", "flag_armorHit"};
dk2ml::Field<bool> D_armorBroke{"Entity_Common::Damage", "flag_armorBroke"};
dk2ml::Field<bool> D_shield{"Entity_Common::Damage", "flag_shieldHit"};
dk2ml::Field<int32_t> EQ_type{"Equipment_Template", "type"};
dk2ml::Field<uint8_t> EQ_name{"Equipment_Template", "name"};

dk2ml::Field<int32_t> GC_gameTime{"GameCommon", "m_gameTime"};
dk2ml::Field<const void*> GC_collision{"GameCommon", "m_pCollisionWorld"};
dk2ml::Field<Vec3> RP_origin{"CollisionWorld::sRaycastParams", "origin"};
dk2ml::Field<Vec3> RP_dir{"CollisionWorld::sRaycastParams", "unitDir"};
dk2ml::Field<float> RP_distance{"CollisionWorld::sRaycastParams", "distance"};
dk2ml::Field<uint32_t> RP_flags{"CollisionWorld::sRaycastParams", "flags"};
dk2ml::Field<uint32_t> RP_ignore{"CollisionWorld::sRaycastParams", "ignoreEntity"};
// Ray filter that skips humans (LOG A2b; FINDINGS "Raycast hits on humans"). Optional: missing → no filter, as before.
dk2ml::Field<void*> RP_filter{"CollisionWorld::sRaycastParams", "pFilterCallback", dk2ml::Optional};
dk2ml::Field<const void*> E_template{"Entity_Common", "m_pTemplate", dk2ml::Optional};
dk2ml::Global<const void*> HumanTemplateType{"Human_Template::Type", dk2ml::Optional};
dk2ml::Field<float> RR_distance{"CollisionWorld::sRaycastResult", "distance"};
dk2ml::Field<Vec3> RR_position{"CollisionWorld::sRaycastResult", "position"};
dk2ml::Field<Vec3> RR_normal{"CollisionWorld::sRaycastResult", "normal"};
dk2ml::Field<const void*> RR_entity{"CollisionWorld::sRaycastResult", "pEntity", dk2ml::Optional};
// physics objects (DESIGN "Moving objects"; FINDINGS "Moving physics objects"). Optional: off if missing.
dk2ml::Field<uint8_t> ET_phys{"Entity_Template", "physicalParams", dk2ml::Optional};
dk2ml::Field<bool> PP_enabled{"sPhysicalParams", "physicsEnabled", dk2ml::Optional};
dk2ml::TypeSize RaycastParamsSize{"CollisionWorld::sRaycastParams"};
dk2ml::TypeSize RaycastResultSize{"CollisionWorld::sRaycastResult"};

dk2ml::TypeSize NodeSize{"KHM::sSkeletonNode"};
dk2ml::TypeSize MatrixSize{"Matrix3x4"};
dk2ml::TypeSize Vector3Size{"Vector3"};
dk2ml::TypeSize NodeListSize{"List<KHM::sSkeletonNode>"};

dk2ml::Enum StateRunning{"GameClient::eCGameState", "CGAMESTATE_RUNNING"};
dk2ml::Enum ColSolid{"eCollisionFlags", "COL_SOLID"};
dk2ml::Enum ColMoveBlock{"eCollisionFlags", "COL_MOVEMENT_BLOCK"};
dk2ml::Enum ColWorld{"eCollisionFlags", "COL_WORLD", dk2ml::Optional}; // moving objects step 2
dk2ml::Enum DmgGrenade{"eDamageType", "DAMAGE_GRENADE"};
dk2ml::Enum DmgExplosive{"eDamageType", "DAMAGE_EXPLOSIVE"};
dk2ml::Enum DmgMelee{"eDamageType", "DAMAGE_MELEE", dk2ml::Optional}; // M6: melee stuns aren't grenades

// Our mirror of the game's List<T> (FINDINGS §1), checked against the PDB size at init (R7).
struct ListMirror {
    int32_t m_size;
    void* m_list;
    int32_t m_elements;
    bool m_bUserMemory;
};

constexpr int kMaxNodes = 256; // our scratch size; the game's N is checked against it at init
int g_nodeCount = 0;           // N, from the sanity check

// --- settings (Modloader screen; saved to GetConfigDir()/settings.ini, R16) ---
bool g_enabled = true;
bool g_adaptive = true;
bool g_verbose = false; // DESIGN §6: per-event lines (hits, deaths, ragdoll start/sleep, flinches) only when on
#define VLog(...) (g_verbose ? g_api->Log(__VA_ARGS__) : void())
int g_maxActive = 6; // simulating at once; older ones freeze (DESIGN §5)
float g_hitImpulse = 1.0f;                              // m/s at weapon force 10 (DESIGN M5)
int g_critLimpPercent = 30;
float g_wCns = 0.20f, g_wTorso = 0.55f, g_wLegs = 0.25f; // death zone weights (DESIGN §4)
bool g_catchFall = true; // DESIGN M4a
#ifdef DK2_DEV_TOOLS
int g_devCommands = 0;  // dev builds only (ini devCommands=1): devcmd.txt drives GUI items by name (LOG F)
int g_shadowTest = 0; // dev builds only (ini shadowTest=N, no menu): N invisible test ragdolls from living humans (LOG F)
#endif
float g_clutchChance = 0.6f; // DESIGN M4b: share of torso/leg deaths where one hand goes to the wound
bool g_flinch = true;          // DESIGN M3b: living humans jolt on non-lethal hits
float g_flinchStrength = 1.0f; // M3b menu slider (0 = off)
int g_flinchFallbackMs = 300;  // M3b: when no new hurt clip starts (ini flinchFallbackMs, 100-1000)
bool g_stumble = true;         // DESIGN M6/M7: grenade stuns daze (stagger and flail) or duck
bool g_stagger = true;         // DESIGN M7: hits push living humans back; fast fire stacks (user: GTA IV)
float g_duckChance = 0.35f;    // M6: share of standing stuns that duck instead of stepping
float g_softLimitK = 200.0f; // soft anatomical joint limits, N·m/rad; 0 = off (DESIGN M3a-B; user: looked good at 200)
float g_residualTone = 0.05f; // DESIGN M8: muscle tone left after the death reaction, fading out by g_residualEnd
float g_residualEnd = 3.0f;   // M8: s after death when that tone is gone
float g_neutralK = 3.0f;      // M13 (on since M14, LOG M13): passive pull of the arms towards a relaxed pose, N·m/rad; 0 = off
float g_shoulderK = 50.0f;    // M8: shoulder end-range resistance, N·m/rad; 0 = off
std::minstd_rand g_rng(GetTickCount()); // death reactions and M12 blast spin (looks only)
float g_fenceChance = 0.15f;  // DESIGN M9: share of head-shot deaths that tense the arms ("fencing response") first
float g_blastForce = 1.0f;    // DESIGN M11: explosive deaths pushed away from the blast; 0 = passive collapse
std::wstring g_settingsFile;
// One row per main menu setting, in menu order: ini key ([settings]), control, range. Drives load, save, the menu
// and Reset to defaults. Ini-only keys (flinchFallbackMs, dev keys) are read by hand in LoadSettings.
struct Setting {
    const wchar_t* key;
    DK2ML_OptionType type; // BOOL (bool*), INT (int*) or FLOAT (float*)
    void* v;
    const char* name;
    const char* tip;
    float lo = 0, hi = 0;
    const char* fmt = nullptr;
};
const Setting kSettings[] = {
    {L"enabled", DK2ML_OPTION_BOOL, &g_enabled, "Ragdolls on death",
     "Killed humans collapse physically instead of playing a canned death clip"},
    {L"adaptive", DK2ML_OPTION_BOOL, &g_adaptive, "Adaptive reactions",
     "Adapt steps, knee drops, bracing and body contact to posture and momentum. Applies to new reactions."},
    {L"maxActive", DK2ML_OPTION_INT, &g_maxActive, "Max simulating ragdolls",
     "More at once costs CPU; the oldest freeze in place", 1, 16, "%d"},
    {L"catchFall", DK2ML_OPTION_BOOL, &g_catchFall, "Catch fall",
     "Falling bodies put their arms out toward the ground (not on head/spine deaths)"},
    {L"flinch", DK2ML_OPTION_BOOL, &g_flinch, "Flinch on hits",
     "Living humans jolt away from non-lethal hits, as long as the game's own hurt clip"},
    {L"stumble", DK2ML_OPTION_BOOL, &g_stumble, "Stumble when stunned",
     "Flashbangs and frags: stunned humans stagger around dazed, shield their eyes and flail, or duck, as long as the "
     "game's stun"},
    {L"stagger", DK2ML_OPTION_BOOL, &g_stagger, "Stagger on hits",
     "GTA IV style: hits push living humans back a step; fast fire stacks and walks them backwards. Their real position "
     "and aim don't change"},
    {L"hitImpulse", DK2ML_OPTION_FLOAT, &g_hitImpulse, "Hit push",
     "Speed a killing bullet adds to the hit body part, per 10 of the weapon's force. At 1.0: 416 0.1, pistol 0.2, "
     "shotgun 0.3, sniper 0.5, AK 0.6 m/s. 1 = realistic default", 0, 3, "%.2f m/s"},
    {L"critLimpPercent", DK2ML_OPTION_INT, &g_critLimpPercent, "Critical hit limp chance",
     "Remaining critical kills use torso and leg weights. Set to 100% for the original behavior.", 0, 100, "%d%%"},
    {L"zoneCns", DK2ML_OPTION_FLOAT, &g_wCns, "Zone weight: head/spine",
     "Relative weight of instant limp reactions on non-critical kills only", 0, 1, "%.2f"},
    {L"zoneTorso", DK2ML_OPTION_FLOAT, &g_wTorso, "Zone weight: torso",
     "Relative weight of crumpling after a short hold, including non-limp critical kills", 0, 1, "%.2f"},
    {L"zoneLegs", DK2ML_OPTION_FLOAT, &g_wLegs, "Zone weight: legs",
     "Relative weight of leg buckling, including non-limp critical kills", 0, 1, "%.2f"},
    {L"softLimitK", DK2ML_OPTION_FLOAT, &g_softLimitK, "Joint realism (soft limits)",
     "Pulls hips, spine and neck back toward human ranges. 0 = off; 200 = default (tested)", 0, 1000, "%.0f"},
    {L"residualTone", DK2ML_OPTION_FLOAT, &g_residualTone, "Muscle tone after death",
     "Share of muscle tone kept after the death reaction, fading out over the time below. More = limbs resist more, "
     "less floppy. 0 = off (v1.0 feel); 0.05 = default", 0, 0.3f, "%.2f"},
    {L"residualEnd", DK2ML_OPTION_FLOAT, &g_residualEnd, "Muscle fade time",
     "Seconds after death when the remaining tone is gone. 3 = default", 1, 5, "%.1f s"},
    {L"shoulderK", DK2ML_OPTION_FLOAT, &g_shoulderK, "Shoulder resistance",
     "Shoulders stiffen in the last 10° before their limit instead of stopping dead. 0 = off; 50 = default", 0, 200,
     "%.0f"},
    {L"neutralK", DK2ML_OPTION_FLOAT, &g_neutralK, "Relaxed arm pull",
     "Dead arms drift gently towards a relaxed pose (shoulders forward, elbows bent) instead of resting over the head. "
     "Gravity still wins. 0 = off (v1.2 feel); 3 = default", 0, 6, "%.1f"},
    {L"fenceChance", DK2ML_OPTION_FLOAT, &g_fenceChance, "Head-shot tensing chance",
     "Share of head-shot deaths where the arms go rigid for 1-3 s (one out, one bent) and then relax over 2 s. Seen "
     "after head impacts; artistic licence for gunshots. 0 = off; 0.15 = default", 0, 1, "%.2f"},
    {L"clutchChance", DK2ML_OPTION_FLOAT, &g_clutchChance, "Clutch wound chance",
     "Share of torso/leg deaths where one hand goes to the wound. 0 = off", 0, 1, "%.2f"},
    {L"flinchStrength", DK2ML_OPTION_FLOAT, &g_flinchStrength, "Flinch strength",
     "How hard living humans jolt and stagger on a hit. 1 = default; the jolt is capped at 35° of spine bend. Stun "
     "reactions are not scaled", 0, 2, "%.2f"},
    {L"blastForce", DK2ML_OPTION_FLOAT, &g_blastForce, "Explosion force",
     "How hard grenades, rockets, vests and charges push the bodies they kill, from the game's own blast force and "
     "distance (capped at 4.5 m/s). 1 = default; 0 = bodies just collapse", 0, 2, "%.2f"},
    {L"duckChance", DK2ML_OPTION_FLOAT, &g_duckChance, "Stun duck chance",
     "Share of stunned humans that duck instead of stumbling", 0, 1, "%.2f"},
    {L"verboseLog", DK2ML_OPTION_BOOL, &g_verbose, "Verbose log",
     "Log every hit, death and ragdoll to dk2ml.log (for bug reports). Errors are always logged"},
};
constexpr size_t kSettingCount = sizeof(kSettings) / sizeof(kSettings[0]);
float GetSetting(const Setting& s)
{
    return s.type == DK2ML_OPTION_BOOL  ? float(*static_cast<bool*>(s.v))
           : s.type == DK2ML_OPTION_INT ? float(*static_cast<int*>(s.v))
                                        : *static_cast<float*>(s.v);
}
void SetSetting(const Setting& s, float x)
{
    if (s.type == DK2ML_OPTION_BOOL) *static_cast<bool*>(s.v) = x != 0;
    else if (s.type == DK2ML_OPTION_INT) *static_cast<int*>(s.v) = int(x);
    else *static_cast<float*>(s.v) = x;
}
// Reset to defaults: copied at static init, before LoadSettings, i.e. the literals above
struct SettingDefaults {
    float v[kSettingCount];
    SettingDefaults() { for (size_t i = 0; i < kSettingCount; ++i) v[i] = GetSetting(kSettings[i]); }
} const kDefaults;

float IniFloat(const wchar_t* key, float def, float lo, float hi)
{
    wchar_t buf[32];
    GetPrivateProfileStringW(L"settings", key, L"", buf, 32, g_settingsFile.c_str());
    wchar_t* end = nullptr;
    float v = std::wcstof(buf, &end);
    if (end == buf || !std::isfinite(v)) {
        return def;
    }
    return v < lo ? lo : v > hi ? hi : v;
}

void SaveSettings(const DK2ML_Option*, void*)
{
    if (g_settingsFile.empty()) {
        return;
    }
    for (const Setting& k : kSettings) { // bools as 1/0, ints as integers, floats as before (to_wstring)
        std::wstring v = k.type == DK2ML_OPTION_FLOAT ? std::to_wstring(*static_cast<float*>(k.v))
                                                      : std::to_wstring(int(GetSetting(k)));
        WritePrivateProfileStringW(L"settings", k.key, v.c_str(), g_settingsFile.c_str());
    }
}

// Advanced settings (DESIGN M5): settings.ini [advanced] and an "Advanced (physics)" menu section. Defaults come from
// rd::RagdollParams; one table drives the ini and the menu.
struct Advanced {
    float linDamp, angDamp, sFric, dFric, sleep, mass, tone[4]; // tone: head, trunk, arms, legs multipliers
} g_adv;
struct AdvKey {
    const wchar_t* key;
    const char* name;
    const char* tip;
    float* v;
    float lo, hi;
    const char* fmt;
};
const AdvKey kAdv[] = {
    {L"linearDamping", "Linear damping", "How fast body motion dies down. Higher = bodies settle sooner", &g_adv.linDamp, 0, 2, "%.2f /s"},
    {L"angularDamping", "Angular damping", "How fast spinning and flailing dies down", &g_adv.angDamp, 0, 5, "%.2f /s"},
    {L"staticFriction", "Static friction", "Grip before a body starts sliding. Lower = bodies slide more", &g_adv.sFric, 0.2f, 1.5f, "%.2f"},
    {L"dynamicFriction", "Sliding friction", "Grip while sliding (never above static friction)", &g_adv.dFric, 0.1f, 1.2f, "%.2f"},
    {L"sleepThreshold", "Rest threshold", "How still a body must be to stop simulating. Higher = rests sooner", &g_adv.sleep, 0.0005f, 0.02f, "%.4f J/kg"},
    {L"bodyMassKg", "Body mass", "Mass of an average-size human (bigger or smaller units scale with their size)", &g_adv.mass, 50, 120, "%.0f kg"},
    {L"toneHead", "Muscle tone: head/neck", "How stiffly the neck holds while dying. 0 = limp, 1 = default", &g_adv.tone[0], 0, 3, "%.2f"},
    {L"toneTrunk", "Muscle tone: trunk", "How stiffly the spine holds while dying. 0 = limp, 1 = default", &g_adv.tone[1], 0, 3, "%.2f"},
    {L"toneArms", "Muscle tone: arms", "How stiffly the arms hold while dying. 0 = limp, 1 = default", &g_adv.tone[2], 0, 3, "%.2f"},
    {L"toneLegs", "Muscle tone: legs", "How stiffly the legs hold while dying. 0 = limp, 1 = default", &g_adv.tone[3], 0, 3, "%.2f"},
};

void SaveAdvanced(const DK2ML_Option*, void*)
{
    if (g_settingsFile.empty()) {
        return;
    }
    for (const AdvKey& k : kAdv) {
        WritePrivateProfileStringW(L"advanced", k.key, std::to_wstring(*k.v).c_str(), g_settingsFile.c_str());
    }
}

Advanced AdvDefaults()
{
    const rd::RagdollParams d;
    return {float(d.solver.linearDamping), float(d.solver.angularDamping), float(d.solver.staticFriction),
            float(d.solver.dynamicFriction), float(d.sleepEnergyPerKg), float(d.massKg), {1, 1, 1, 1}};
}

void LoadAdvanced()
{
    g_adv = AdvDefaults();
    if (g_settingsFile.empty()) {
        return; // no config dir: defaults, never write (an empty path would write win.ini)
    }
    bool missing = false;
    for (const AdvKey& k : kAdv) {
        wchar_t buf[32];
        GetPrivateProfileStringW(L"advanced", k.key, L"", buf, 32, g_settingsFile.c_str());
        wchar_t* end = nullptr;
        float v = std::wcstof(buf, &end);
        if (end == buf || !std::isfinite(v)) {
            missing = true; // missing or unreadable: keep the default; written below so players can find the key
            continue;
        }
        float c = v < k.lo ? k.lo : v > k.hi ? k.hi : v;
        if (c != v) {
            g_api->Log("advanced %ls=%g out of range [%g, %g]: using %g", k.key, v, k.lo, k.hi, c);
        }
        *k.v = c;
    }
    if (missing) {
        SaveAdvanced(nullptr, nullptr); // rewrites all 10 keys (values reformatted, out-of-range ones clamped)
    }
    if (g_adv.dFric > g_adv.sFric) {
        g_api->Log("advanced dynamicFriction %g is above staticFriction %g: using %g", g_adv.dFric, g_adv.sFric, g_adv.sFric);
    }
}

void ResetDefaults(const DK2ML_Option*, void*)
{
    for (size_t i = 0; i < kSettingCount; ++i) SetSetting(kSettings[i], kDefaults.v[i]);
    g_adv = AdvDefaults();
    SaveSettings(nullptr, nullptr);
    SaveAdvanced(nullptr, nullptr);
    g_api->Log("settings reset to defaults");
}

// The ragdoll parameters for one body (real deaths and the shadow test).
rd::RagdollParams MakeParams(float scale)
{
    rd::RagdollParams p;
    p.massKg = g_adv.mass * std::pow(double(scale), 3.0);
    p.hitImpulse = g_hitImpulse;
    p.softLimitK = g_softLimitK;
    p.residualTone = g_residualTone; // DESIGN M8
    p.residualEnd = g_residualEnd;
    p.softZoneK = g_shoulderK;
    p.neutralK = g_neutralK; // DESIGN M13
    p.catchFall = g_catchFall;
    p.solver.linearDamping = g_adv.linDamp;
    p.solver.angularDamping = g_adv.angDamp;
    p.solver.staticFriction = g_adv.sFric;
    p.solver.dynamicFriction = std::fmin(g_adv.dFric, g_adv.sFric); // sliding grip never above static
    p.sleepEnergyPerKg = g_adv.sleep;
    const int group[rd::kGroupCount] = {0, 1, 2, 2, 3, 3}; // GHead, GTrunk, GArmL, GArmR, GLegL, GLegR
    for (int g = 0; g < rd::kGroupCount; ++g) {
        p.toneK[g] *= g_adv.tone[group[g]];
    }
    return p;
}

void LoadSettings()
{
    if (!g_api->GetConfigDir()[0]) {
        LoadAdvanced(); // defaults
        return;
    }
    g_settingsFile = std::wstring(g_api->GetConfigDir()) + L"settings.ini";
    for (const Setting& k : kSettings) {
        if (k.type == DK2ML_OPTION_FLOAT) {
            SetSetting(k, IniFloat(k.key, GetSetting(k), k.lo, k.hi));
            continue;
        }
        int v = GetPrivateProfileIntW(L"settings", k.key, int(GetSetting(k)), g_settingsFile.c_str());
        SetSetting(k, float(k.type == DK2ML_OPTION_BOOL ? v != 0 : std::clamp(v, int(k.lo), int(k.hi))));
    }
    g_flinchFallbackMs = GetPrivateProfileIntW(L"settings", L"flinchFallbackMs", g_flinchFallbackMs, g_settingsFile.c_str());
    g_flinchFallbackMs = g_flinchFallbackMs < 100 ? 100 : g_flinchFallbackMs > 1000 ? 1000 : g_flinchFallbackMs;
#ifdef DK2_DEV_TOOLS
    g_devCommands = GetPrivateProfileIntW(L"settings", L"devCommands", 0, g_settingsFile.c_str());
    g_shadowTest = GetPrivateProfileIntW(L"settings", L"shadowTest", 0, g_settingsFile.c_str());
    g_shadowTest = g_shadowTest < 0 ? 0 : g_shadowTest > 8 ? 8 : g_shadowTest;
#endif
    LoadAdvanced();
}

void AddOptions()
{
    DK2ML_Option header = {sizeof(DK2ML_Option), DK2ML_OPTION_HEADER, "Euphoria Ragdolls"};
    g_api->AddOption(&header);
    for (const Setting& k : kSettings) {
        DK2ML_Option o = {sizeof(DK2ML_Option), k.type, k.name, k.tip, k.v, k.lo, k.hi, k.fmt};
        o.onChange = SaveSettings;
        g_api->AddOption(&o);
    }
    DK2ML_Option adv = {sizeof(DK2ML_Option), DK2ML_OPTION_HEADER, "Advanced (physics)"};
    g_api->AddOption(&adv);
    for (const AdvKey& k : kAdv) { // DESIGN M5: the [advanced] keys; a change applies to the next ragdoll
        DK2ML_Option o = {sizeof(DK2ML_Option), DK2ML_OPTION_FLOAT, k.name, k.tip, k.v, k.lo, k.hi, k.fmt};
        o.onChange = SaveAdvanced;
        g_api->AddOption(&o);
    }
    DK2ML_Option reset = {sizeof(DK2ML_Option), DK2ML_OPTION_BUTTON, "Reset to defaults",
                          "Sets every setting above back to its default and saves. Reopen this screen to see the new values"};
    reset.onChange = ResetDefaults;
    g_api->AddOption(&reset);
}

// --- game access helpers (main thread) ---
void* Client() { return *g_pGameClient; }

int GameTimeMs()
{
    void* gc = Client();
    return gc ? GC_gameTime(gc) : 0;
}

char* NodeAt(void* skeleton, int i) { return static_cast<char*>(skeleton) + Sk_nodes.Offset() + i * NodeSize.Get(); }

const char* NodeName(const char* node) { return node + N_name.Offset() + SS_str.Offset(); }

Mat34 EntityTr(const void* h)
{
    return rd::EntityMatrix(E_left(h), E_up(h), E_forward(h), E_scale(h), E_origin(h));
}

// The skeleton of a human, or null. m_skeleton is at offset 0 of CAnimationManager (FINDINGS §4).
void* SkeletonOf(const void* h)
{
    void* am = EC_animMgr(h);
    if (!am) {
        return nullptr;
    }
    int n = Sk_numNodes(am);
    return (n >= 1 && n <= g_nodeCount) ? am : nullptr;
}

int FindNode(void* skeleton, const char* name)
{
    int n = Sk_numNodes(skeleton);
    for (int i = 0; i < n; ++i) {
        if (std::strncmp(NodeName(NodeAt(skeleton, i)), name, 47) == 0) {
            return i;
        }
    }
    return -1;
}

// An attachment may belong to a separate allocation. Compare integer addresses before indexing.
int NodeIndex(const char* p, const char* base, int count)
{
    const uintptr_t addr = reinterpret_cast<uintptr_t>(p), start = reinterpret_cast<uintptr_t>(base);
    if (!p || addr < start || count <= 0) return -1;
    const uintptr_t offset = addr - start, stride = NodeSize.Get(); // positive after SanityOk
    return offset % stride == 0 && offset / stride < uintptr_t(count) ? int(offset / stride) : -1;
}

// Parent indices from the game's pParent pointers, guarded (DESIGN §2). False if any pointer is outside the skeleton.
bool ParentIndices(void* skeleton, int n, int* parent)
{
    const char* base = NodeAt(skeleton, 0);
    const char* root = reinterpret_cast<const char*>(dummyRoot.Address());
    for (int i = 0; i < n; ++i) {
        const char* p = static_cast<const char*>(N_parent(NodeAt(skeleton, i)));
        if (p == root) {
            parent[i] = rd::kRootParent;
            continue;
        }
        parent[i] = NodeIndex(p, base, n);
        if (parent[i] < 0) return false;
    }
    return rd::ValidateParents(parent, n);
}

const char* PrimaryAnimName(const void* h)
{
    void* am = EC_animMgr(h);
    if (!am) {
        return "";
    }
    const char* list = static_cast<const char*>(am) + AM_running.Offset();
    if (LA_elements(list) < 1 || !LA_list(list) || !LA_list(list)[0]) {
        return "";
    }
    return static_cast<const char*>(LA_list(list)[0]) + RA_name.Offset() + SS_str.Offset(); // v113: inline chars
}

// Facing in degrees: of the entity (m_forward), and of the body relative to it (the L→R clavicle line in entity space,
// turned to forward). Displayed facing = entity + relative. Diagnostics for the snap at death (LOG 2026-11-28);
// 999 = no skeleton or bone.
float EntityYaw(const void* h)
{
    Vec3 f = E_forward(h);
    return float(std::atan2(f.x, f.z) * 57.29578);
}

float BodyRelYaw(const void* h)
{
    void* sk = SkeletonOf(h);
    int l = sk ? FindNode(sk, "Bip001 L Clavicle") : -1, rr = sk ? FindNode(sk, "Bip001 R Clavicle") : -1;
    if (l < 0 || rr < 0) {
        return 999;
    }
    Vec3 left = N_global(NodeAt(sk, l)).Translation() - N_global(NodeAt(sk, rr)).Translation(); // entity space
    return float(std::atan2(-left.z, left.x) * 57.29578); // forward = left turned -90° about up (+X left, +Z fwd)
}

// PhysX pre-filter for our rays: SKIP (0) humans, BLOCK (2) solid or movement-blocking shapes, and BLOCK WORLD-only
// shapes only for physics objects (dropped weapons, debris, knocked props: flags 0x1, LOG "Moving objects"). Other
// WORLD-only shapes (non-solid decor) are SKIPped so they can't hold bodies up (fix E). Living humans are COL_SOLID
// shapes that move between frames; as contact planes they wedge limbs into walls (LOG A2b). Runs inside the scene
// query: no world queries here. Signature from the PDB (FINDINGS): shapeFlags = the shape's query flags.
int g_humanRayCandidates = 0;
bool g_rayWorldOk = false; // set by Ray(): WORLD-only physics objects are queried
int RayFilter(const void* entity, unsigned shapeFlags, void* /*user*/)
{
    const uint8_t* tmpl = entity ? static_cast<const uint8_t*>(E_template(entity)) : nullptr;
    if (tmpl) {
        using GetTypeFn = const void* (*)(const void*);
        GetTypeFn getType = (*reinterpret_cast<GetTypeFn const* const*>(tmpl))[0]; // vtable slot 0
        if (getType(tmpl) == *HumanTemplateType) {
            ++g_humanRayCandidates;
            return 0;
        }
    }
    if (shapeFlags & static_cast<unsigned>(ColSolid.Get() | ColMoveBlock.Get())) {
        return 2;
    }
    return g_rayWorldOk && tmpl && PP_enabled(tmpl + ET_phys.Offset()) ? 2 : 0; // WORLD-only: physics objects only
}

// Raycast in the client collision world (const query). Returns the hit distance, or -1 for no hit.
float Ray(const void* self, Vec3 origin, Vec3 dir, float distance, Vec3* hitPos, Vec3* hitNormal = nullptr,
          const void** hitEntity = nullptr)
{
    void* gc = Client();
    const void* cw = gc ? GC_collision(gc) : nullptr;
    if (!cw) {
        return -1;
    }
    alignas(16) static uint8_t params[256], result[256]; // R15: not on the stack; sizes checked at init
    static const bool filterOk = RP_filter.Resolved() && E_template.Resolved() && HumanTemplateType.Resolved();
    // WORLD-only physics objects need the filter's physicsEnabled test; without it, keep the old mask (DESIGN step 2)
    static const bool worldOk = filterOk && ColWorld.Resolved() && ET_phys.Resolved() && PP_enabled.Resolved();
    g_rayWorldOk = worldOk;
    static bool said = false;
    if (!said) {
        said = true;
        g_api->Log("ray filter: physics objects %s", worldOk ? "on" : "off (a field is missing)");
    }
    std::memset(params, 0, RaycastParamsSize.Get());
    std::memset(result, 0, RaycastResultSize.Get());
    RP_origin(params) = origin;
    RP_dir(params) = dir;
    RP_distance(params) = distance;
    RP_flags(params) = static_cast<uint32_t>(ColSolid.Get() | ColMoveBlock.Get() | (worldOk ? ColWorld.Get() : 0));
    RP_ignore(params) = self ? E_colIndex(self) : 0xffffffffu;
    if (filterOk) {
        RP_filter(params) = reinterpret_cast<void*>(&RayFilter);
    }
    if (!RaycastClosestHit(cw, params, result)) {
        return -1;
    }
    if (hitPos) {
        *hitPos = RR_position(result);
    }
    if (hitNormal) {
        *hitNormal = RR_normal(result);
    }
    if (hitEntity) {
        *hitEntity = RR_entity.Resolved() ? RR_entity(result) : nullptr;
    }
    return RR_distance(result);
}

// --- per-mission state ---
int g_frameDtMs = 0; // this frame's game dt in ms (H1 arg; 0 while paused)
bool g_inMission = false;
bool g_needInventoryLog = false;
int g_missionStartMs = 0;
int g_hits = 0, g_deaths = 0;

const char* const kZone[] = {"none", "cns", "torso", "legL", "legR"}; // rd::Zone names for the log

struct LastHit {
    const void* human;
    int timeMs;
    bool explosive;
    Vec3 fromPos, hitPos;
    float damage;
    float force; // per-weapon (FINDINGS: constant per weapon), scales the death push (DESIGN M5)
    bool crit; // logged on ragdoll start: does crit mark only some kills? (user request 2026-11-26, FINDINGS §12)
    bool heavy; // DAMAGE_EXPLOSIVE: inner band of rockets/vests/charges (DESIGN M11)
};
std::unordered_map<const void*, LastHit> g_lastHits;

LastHit* FindHit(const void* h)
{
    auto it = g_lastHits.find(h);
    return it == g_lastHits.end() ? nullptr : &it->second;
}

void ResetMission()
{
    g_lastHits.clear();
    g_hits = g_deaths = 0;
}

// Is h still in the game's human list? Checked before a tracked human's memory is read (a destroyed human is unlinked).
bool HumanInList(const void* h)
{
    const uint8_t* L = typeList.Address();
    int guard = 0;
    for (void* n = LL_next(L); n && n != LL_head(L) && guard < 10000; n = LL_next(n), ++guard) {
        if (LL_owner(n) == h) {
            return true;
        }
    }
    return false;
}

void ResetFlinchers(); // below (M3b)
void ResetRagdolls(const char* why); // below (clears every tracked ragdoll: no pointers survive a mission, DESIGN §7)

void LogInventory(const void* any)
{
    int count = 0;
    const uint8_t* L = typeList.Address();
    const void* first = nullptr;
    for (void* n = LL_next(L); n && n != LL_head(L) && count < 10000; n = LL_next(n)) {
        void* h = LL_owner(n);
        if (h && !first && E_health(h) > 0 && SkeletonOf(h)) {
            first = h;
        }
        ++count;
    }
    if (!first) {
        first = any;
    }
    g_api->Log("mission: humans=%d gameTime=%dms", count, GameTimeMs());
    void* sk = first ? SkeletonOf(first) : nullptr;
    if (!sk) {
        g_api->Log("mission: no human with a skeleton to inspect");
        return;
    }
    int n = Sk_numNodes(sk);
    Vec3 o = E_origin(first);
    VLog("inspect h=%p numNodes=%d origin=(%.3f,%.3f,%.3f) scale=%.3f hidden=%d anim=%s", first, n, o.x, o.y,
               o.z, E_scale(first), EC_hiddenInFOW(first) ? 1 : 0, PrimaryAnimName(first));
    std::string names;
    for (int i = 0; i < n; ++i) {
        const char* s = NodeName(NodeAt(sk, i));
        names.append(s, strnlen(s, 48));
        names += i + 1 < n ? "|" : "";
    }
    VLog("inspect bones: %s", names.c_str());
    int pelvis = FindNode(sk, "Bip001 Pelvis");
    if (pelvis >= 0) {
        Vec3 w = rd::TransformPoint(EntityTr(first), N_global(NodeAt(sk, pelvis)).Translation());
        VLog("inspect pelvis world=(%.3f,%.3f,%.3f) heightAboveOrigin=%.3f", w.x, w.y, w.z, w.y - o.y);
    } else {
        g_api->Log("inspect: no 'Bip001 Pelvis' node");
    }
}

// --- hooks ---
int HumanUpdatePre(DK2ML_Regs* regs, void*)
{
    void* h = dk2ml::Arg<void*>(regs, 0);
    g_frameDtMs = dk2ml::Arg<int>(regs, 1); // same game dt for every human this frame
    if (g_needInventoryLog && h) {
        g_needInventoryLog = false;
        g_missionStartMs = GameTimeMs();
        LogInventory(h);
    }
    return DK2ML_CALL_ORIGINAL;
}

// --- ragdolls (DESIGN §2-§3, M2) ---
// The library's collision world, backed by the client collision world (FINDINGS §6, §12).
struct GameWorld : rd::World {
    const void* self = nullptr; // the dead human: its own shapes are ignored
    mutable int rays = 0;
    mutable long long rayTicks = 0;
    bool Raycast(rd::V3 from, rd::V3 dir, double maxDist, double* t, rd::V3* n) const override
    {
        ++rays;
        Vec3 nn{};
        const void* e = nullptr;
        LARGE_INTEGER before{}, after{};
        if (g_verbose) QueryPerformanceCounter(&before);
        float d = Ray(self, {float(from.x), float(from.y), float(from.z)}, {float(dir.x), float(dir.y), float(dir.z)},
                      float(maxDist), nullptr, &nn, &e);
        if (g_verbose) {
            QueryPerformanceCounter(&after);
            rayTicks += after.QuadPart - before.QuadPart;
        }
        if (d < 0) {
            return false;
        }
        // a physics object (dropped weapon, debris) moves: its planes are never kept (LOG "Moving objects")
        const uint8_t* tmpl = e && E_template.Resolved() && ET_phys.Resolved() && PP_enabled.Resolved() ? static_cast<const uint8_t*>(E_template(e)) : nullptr;
        hitDynamic = tmpl && PP_enabled(tmpl + ET_phys.Offset());
        *t = d;
        *n = {nn.x, nn.y, nn.z};
        return true;
    }
};

struct Tracked {
    const void* human = nullptr;
    const void* animMgr = nullptr;
    enum State { Capture0, Capture1, Simulating } state = Capture0;
    int n = 0;
    int parent[kMaxNodes];
    rd::BoneMap map;
    std::vector<Mat34> pose0, displayedPose;
    int time0 = 0, startMs = 0;
    double floorY = 0;
    rd::Ragdoll rag;
    bool sleepLogged = false, reachedSurface = false;
    rd::V3 startForward{};
    double minHeadGap = 0, peakBackSpeed = 0, peakRise = 0, startHipY = 0;
    int launchMs = 0;
    int turnMs = 0;
    double turn = 0, peakTurn = 0;
    Vec3 origin0{};
    double sumUs = 0, maxUs = 0;
    // The entity transform at Die: the game turns the corpse entity in the next 1-2 frames (often 90-225°), so the
    // pose is captured with this one to start from the last displayed pose (user's snap at death, LOG 2026-11-28)
    Mat34 trDie{};
    float entYawPre = 0, entYawDie = 0, relYawDie = 0; // LOG 2026-11-28 snap at death: entity yaw before/after Die,
                                                       // body-vs-entity yaw of the last displayed bones (deg)
    int maxUsDtMs = 0, maxUsRays = 0, maxUsStep = 0; // the slowest step: its frame dt, rays, index (performance)
    int sequence = 0, steps = 0, exchanges = 0;
    long rays = 0; // rays cast by this ragdoll's steps (cost, DESIGN fix F)
    double maxLimitDeg = 0, maxRoll = 0; // diagnostics for twisted limbs (LOG M3a issue B)
    int maxRollSeg = -1, maxLimitSeg = -1;
};
constexpr size_t kMaxTracked = 64; // ponytail: linear lookup in the hot path; fine for one map's corpses
std::vector<std::unique_ptr<Tracked>> g_tracked;
struct Stats {
    int started = 0, failed = 0, skipped = 0, evicted = 0;
    double maxUs = 0;
    int maxRaysPerFrame = 0, raysThisFrame = 0;
    int maxNeighbours = 0; // DESIGN M2c
} g_stats;

void ResetRagdolls(const char* why)
{
    if (!g_tracked.empty()) {
        g_api->Log("ragdoll reset: %zu tracked cleared (%s)", g_tracked.size(), why);
    }
    g_tracked.clear();
    g_stats = Stats{};
    ResetFlinchers();
    g_humanRayCandidates = 0;
}

// Biped bone names (FINDINGS §4, §11: exact, case-sensitive)
struct SegNames {
    const char* start;
    const char* end;
};
const SegNames kSegNames[rd::kSegCount] = {
    {"Bip001 Pelvis", "Bip001 Spine"},          {"Bip001 Spine", "Bip001 Spine1"},
    {"Bip001 Spine1", "Bip001 Neck"},           {"Bip001 Head", "Bip001 HeadNub"},
    {"Bip001 L UpperArm", "Bip001 L Forearm"},  {"Bip001 L Forearm", "Bip001 L Hand"},
    {"Bip001 R UpperArm", "Bip001 R Forearm"},  {"Bip001 R Forearm", "Bip001 R Hand"},
    {"Bip001 L Thigh", "Bip001 L Calf"},        {"Bip001 L Calf", "Bip001 L Foot"},
    {"Bip001 R Thigh", "Bip001 R Calf"},        {"Bip001 R Calf", "Bip001 R Foot"},
};

bool BuildMap(void* sk, rd::BoneMap* map, const char** missing)
{
    for (int s = 0; s < rd::kSegCount; ++s) {
        map->start[s] = FindNode(sk, kSegNames[s].start);
        map->end[s] = FindNode(sk, kSegNames[s].end);
        if (map->start[s] < 0 || map->end[s] < 0) {
            *missing = map->start[s] < 0 ? kSegNames[s].start : kSegNames[s].end;
            return false;
        }
    }
    const struct {
        const char* bone;
        rd::Seg seg;
    } followers[] = {{"Bip001", rd::Pelvis},           {"Bip001 Neck", rd::Chest},     {"Bip001 L Clavicle", rd::Chest},
                     {"Bip001 R Clavicle", rd::Chest}, {"Bip001 L Hand", rd::ForearmL}, {"Bip001 R Hand", rd::ForearmR},
                     {"Bip001 L Foot", rd::CalfL},     {"Bip001 R Foot", rd::CalfR}};
    map->followers.clear();
    for (const auto& f : followers) {
        int b = FindNode(sk, f.bone);
        if (b >= 0) {
            map->followers.push_back({b, f.seg});
        }
    }
    for (auto& e : map->extraContacts) {
        e.clear();
    }
    int toeL = FindNode(sk, "Bip001 L Toe0"), toeR = FindNode(sk, "Bip001 R Toe0");
    if (toeL >= 0) map->extraContacts[rd::CalfL].push_back(toeL);
    if (toeR >= 0) map->extraContacts[rd::CalfR].push_back(toeR);
    return true;
}

// tr: the entity transform to use (default: the current one)
void WorldPose(const void* h, void* sk, int n, Mat34* out, const Mat34* trUse = nullptr)
{
    Mat34 tr = trUse ? *trUse : EntityTr(h);
    for (int i = 0; i < n; ++i) {
        out[i] = rd::Mul(tr, N_global(NodeAt(sk, i)));
    }
}

bool IsDead(const void* h)
{
    float hp = E_health(h);
    return hp <= 0 && hp != -10000.0f; // -10000 = incapacitated (FINDINGS §2): not ragdolled in M2
}

Tracked* FindTracked(const void* animMgr)
{
    for (auto& t : g_tracked) {
        if (t->animMgr == animMgr) {
            return t.get();
        }
    }
    return nullptr;
}

void Release(const void* animMgr)
{
    for (size_t i = 0; i < g_tracked.size(); ++i) {
        if (g_tracked[i]->animMgr == animMgr) {
            g_tracked.erase(g_tracked.begin() + i);
            return;
        }
    }
}

int ActiveCount()
{
    int n = 0;
    for (auto& t : g_tracked) {
        n += t->state == Tracked::Simulating && t->rag.Running();
    }
    return n;
}

// Active cap: free a slot by freezing the pick of rd::PickFreeze (DESIGN M5). False if none qualifies (the caller
// then skips the new one).
bool FreezeOneSettled()
{
    std::vector<const rd::Ragdoll*> rags;
    std::vector<double> startMs;
    std::vector<Tracked*> who;
    for (auto& t : g_tracked) {
        if (t->state == Tracked::Simulating) {
            rags.push_back(&t->rag);
            startMs.push_back(t->startMs);
            who.push_back(t.get());
        }
    }
    const int i = rd::PickFreeze(rags.data(), startMs.data(), int(rags.size()), GameTimeMs(), 3000);
    if (i < 0) {
        return false;
    }
    who[i]->rag.Freeze();
    VLog("ragdoll freeze h=%p (cap %d active)", who[i]->human, g_maxActive);
    return true;
}

// Writes a full pose: matGlobal of every node, the skin matrices, then the attachments (the weapon) on top.
void WriteGlobals(void* sk, int n, const Mat34* global)
{
    for (int i = 0; i < n; ++i) {
        N_global(NodeAt(sk, i)) = global[i];
    }
    const Mat34* invBind = reinterpret_cast<const Mat34*>(static_cast<char*>(sk) + Sk_invBind.Offset());
    Mat34* skin = reinterpret_cast<Mat34*>(static_cast<char*>(sk) + Sk_skin.Offset());
    rd::SkinMatrices(global, invBind, n, skin);
    char* list = static_cast<char*>(sk) + Sk_attachments.Offset();
    char* att = static_cast<char*>(LN_list(list));
    int count = LN_elements(list);
    if (att && count >= 0 && count <= LN_size(list)) {
        // The game's own pass (FINDINGS "Nested attachments"): list order, and a parent may be a main node, another
        // entry (scope → weapon node, NVG → helmet node; usually earlier in the list) or dummyRoot.
        const char* base = NodeAt(sk, 0);
        const char* root = reinterpret_cast<const char*>(dummyRoot.Address());
        const ptrdiff_t stride = NodeSize.Get();
        for (int a = 0; a < count; ++a) {
            char* node = att + a * stride;
            const char* p = static_cast<const char*>(N_parent(node));
            if (p && (p == root || NodeIndex(p, base, n) >= 0 || NodeIndex(p, att, count) >= 0)) {
                N_global(node) = rd::Mul(N_global(p), N_local(node));
            }
        }
    }
}

// Write the ragdoll's pose into the skeleton (DESIGN §2 bone write): driven bones from the sim, everything else from
// its parent and its animated matLocal, then skinning matrices and attachments.
void WritePose(Tracked& t, void* sk)
{
    static Mat34 world[kMaxNodes], local[kMaxNodes], global[kMaxNodes];
    static bool driven[kMaxNodes];
    bool ok = false;
    Mat34 trInv = rd::Inverse(EntityTr(t.human), &ok);
    if (!ok) {
        return;
    }
    t.rag.BoneWorld(world, driven);
    for (int i = 0; i < t.n; ++i) {
        char* node = NodeAt(sk, i);
        local[i] = N_local(node);
        global[i] = driven[i] ? rd::Mul(trInv, world[i]) : N_global(node);
    }
    const Mat34 root = N_global(reinterpret_cast<const char*>(dummyRoot.Address()));
    rd::RecomputeGlobals(t.parent, t.n, local, driven, root, global);
    WriteGlobals(sk, t.n, global);
}

// Hold the last displayed bones in world space, including any flinch or stagger. Reading the
// current globals here would show the first frame of the game's death clip, even while paused.
void HoldDiePose(const Tracked& t, void* sk)
{
    static Mat34 global[kMaxNodes];
    bool ok = false;
    const Mat34 inv = rd::Inverse(EntityTr(t.human), &ok);
    if (!ok) {
        return;
    }
    for (int i = 0; i < t.n; ++i) {
        global[i] = rd::Mul(inv, t.displayedPose[i]);
    }
    WriteGlobals(sk, t.n, global);
}

// --- M3b FLINCH (DESIGN §9 M3b): living humans jolt on non-lethal hits. Bones only: no gameplay (FINDINGS 'M3b gate').
struct Flincher {
    const void* human = nullptr;
    const void* animMgr = nullptr;
    int n = 0;
    int parent[kMaxNodes];
    rd::MotionProfile profile;
    Vec3 accumulated{};
    rd::FlinchRig rig;
    rd::Flinch f;
    bool pending = false; // a hit waits for the next pose update (after AddHurtAnimation set its duration)
    bool lethal = false;  // that hit killed: stagger shove only (M7)
    bool killShoved = false;
    Vec3 push{};          // world, shooter → target
    float severity = 0, durS = 0;
    bool fromClip = false, armor = false;
    float dmg = 0;
    // M6 stun stumble
    rd::StumbleRig srig;
    rd::Stumble st;
    bool stunPending = false, crouched = false;
    Vec3 away{}; // world, blast → human
    float stunS = 0;
    Mat34 lastTr{};         // entity matrix last frame (M7: keep the stagger fixed in the world)
    bool haveTr = false;
    float maxTurnDeg = 0;   // largest per-frame turn while staggering (log)
    int stunType = 0;
    bool Busy() const { return pending || stunPending || f.Active() || st.Active(); }
};
std::vector<std::unique_ptr<Flincher>> g_flinchers;
constexpr size_t kMaxFlinchers = 16;
struct FlinchStats { int started = 0, fromClip = 0, fallback = 0, dropped = 0, noRig = 0, stuns = 0, ducks = 0, walls = 0; } g_flinchStats;
int g_hurtClipLogs = 0; // raw hurt clip values logged per mission (units UNVERIFIED, FINDINGS)

void ResetFlinchers()
{
    g_flinchers.clear(); // no pointers survive a mission (DESIGN §7)
    g_flinchStats = FlinchStats{};
    g_hurtClipLogs = 0;
}

Flincher* FindFlincher(const void* human)
{
    for (auto& f : g_flinchers) {
        if (f->human == human) {
            return f.get();
        }
    }
    return nullptr;
}

// Called from TakeDamagePre on a living human (hp after the hit > 0: m_health is already updated, LOG M3b).
// The per-human entry (M3b flinch + M6 stumble), created on the first hit; null if the rig is unusable.
Flincher* EntryFor(void* h)
{
    void* sk = SkeletonOf(h);
    if (!sk) {
        return nullptr;
    }
    Flincher* fl = FindFlincher(h);
    if (fl && (fl->animMgr != sk || fl->n != Sk_numNodes(sk))) {
        fl->human = nullptr; // stale: rebuild below
        fl = nullptr;
    }
    if (!fl) {
        g_flinchers.erase(std::remove_if(g_flinchers.begin(), g_flinchers.end(),
                                         [](const std::unique_ptr<Flincher>& f) { return !f->human; }),
                          g_flinchers.end());
        if (g_flinchers.size() >= kMaxFlinchers) { // drop an idle one (e.g. hidden in fog of war); all busy: skip
            auto idle = std::find_if(g_flinchers.begin(), g_flinchers.end(),
                                     [](const std::unique_ptr<Flincher>& f) { return !f->Busy(); });
            ++g_flinchStats.dropped;
            if (idle == g_flinchers.end()) {
                return nullptr; // never cut a running reaction short (it would snap)
            }
            g_flinchers.erase(idle);
        }
        auto nf = std::make_unique<Flincher>();
        nf->human = h;
        if (g_adaptive) nf->profile = rd::MotionProfile::For(E_colIndex(h));
        nf->animMgr = sk;
        nf->n = Sk_numNodes(sk);
        rd::FlinchRig& r = nf->rig;
        r.spine = FindNode(sk, "Bip001 Spine");
        r.spine1 = FindNode(sk, "Bip001 Spine1");
        r.neck = FindNode(sk, "Bip001 Neck");
        r.head = FindNode(sk, "Bip001 Head");
        r.clavL = FindNode(sk, "Bip001 L Clavicle");
        r.clavR = FindNode(sk, "Bip001 R Clavicle");
        r.thighL = FindNode(sk, "Bip001 L Thigh");
        r.thighR = FindNode(sk, "Bip001 R Thigh");
        if (r.spine < 0 || r.spine1 < 0 || nf->n > kMaxNodes || !ParentIndices(sk, nf->n, nf->parent)) {
            if (g_flinchStats.noRig++ == 0) {
                g_api->Log("flinch off for h=%p: spine bones or parents missing (spine %d spine1 %d n %d)", h, r.spine,
                           r.spine1, nf->n);
            }
            return nullptr;
        }
        rd::StumbleRig& sr = nf->srig;
        sr.spine = r.spine;
        sr.spine1 = r.spine1;
        sr.head = r.head;
        const char* const legs[2][3] = {{"Bip001 L Thigh", "Bip001 L Calf", "Bip001 L Foot"},
                                        {"Bip001 R Thigh", "Bip001 R Calf", "Bip001 R Foot"}};
        for (int side = 0; side < 2; ++side) {
            sr.thigh[side] = FindNode(sk, legs[side][0]);
            sr.calf[side] = FindNode(sk, legs[side][1]);
            sr.foot[side] = FindNode(sk, legs[side][2]);
        }
        sr.upperArmL = FindNode(sk, "Bip001 L UpperArm");
        sr.forearmL = FindNode(sk, "Bip001 L Forearm");
        sr.handL = FindNode(sk, "Bip001 L Hand");
        if (g_flinchStats.started == 0) { // once per mission: where the thighs hang (Biped may put them under the spine)
            auto pname = [&](int b) { return b >= 0 && nf->parent[b] >= 0 ? NodeName(NodeAt(sk, nf->parent[b])) : "-"; };
            g_api->Log("flinch rig: thigh parents %s / %s, clavicle parents %s / %s", pname(r.thighL), pname(r.thighR),
                       pname(r.clavL), pname(r.clavR));
        }
        g_flinchers.push_back(std::move(nf));
        fl = g_flinchers.back().get();
    }
    return fl;
}

// Called from TakeDamagePre on a living human (hp after the hit > 0: m_health is already updated, LOG M3b).
// A grenade stun (stunTime > 150 ms, not melee) stumbles (M6); any other hit flinches (M3b).
void QueueFlinch(void* h, const void* d, bool explosive)
{
    const int stun = D_stun.Resolved() ? D_stun(d) : 0;
    if (E_health(h) <= 0) {
        // the killing shot on a human already staggering: one more shove, so the ragdoll (which captures the next two
        // poses, FlinchFrame first) starts with the stagger's momentum and falls back (DESIGN M7; no new entry)
        Flincher* fl = FindFlincher(h);
        // (a real death with a ragdoll coming, once: not downed humans, not canned-death corpses; reviewer M7)
        if (fl && IsDead(h) && g_enabled && !fl->killShoved && fl->st.Active() && g_stagger && !explosive && !D_shield(d) && stun <= 150 &&
            g_flinchStrength > 0) {
            fl->killShoved = true;
            Vec3 hp = D_hitPos(d), fp = D_fromPos(d);
            fl->pending = true;
            fl->lethal = true;
            fl->push = {hp.x - fp.x, 0, hp.z - fp.z};
            fl->severity = 1.5f;
        }
        return;
    }
    const int type = D_type(d);
    if (stun > 150 && !(DmgMelee.Resolved() && type == DmgMelee.Get())) {
        if (!g_stumble || !DmgMelee.Resolved()) { // can't tell melee stuns apart: no stumble (logged at init)
            return; // a stun hit is not a flinch either way (FINDINGS: flashbang 2-3.5 m arrives as 0-damage bullet)
        }
        Flincher* fl = EntryFor(h);
        if (!fl) {
            return;
        }
        Vec3 o = E_origin(h), fp = D_fromPos(d);
        fl->stunPending = true;
        fl->away = {o.x - fp.x, 0, o.z - fp.z};
        fl->stunS = stun / 1000.0f;
        fl->stunType = type;
        const char* anim = PrimaryAnimName(h);
        fl->crouched = H_crouched.Resolved() ? H_crouched(h) : anim && std::strstr(anim, "crouch");
        const void* w = D_weapon(d);
        const char* wname = w ? HS_str(static_cast<const char*>(w) + EQ_name.Offset()) : nullptr;
        VLog("stun queued h=%p stunMs=%d type=%d weapon=%s anim=%s", h, stun, type, wname ? wname : "",
                   anim ? anim : "");
        return;
    }
    // DESIGN M10: a shield stop (damage 0, the game plays no hurt anim, FINDINGS "Shield hits") keeps the shield up
    if ((!g_flinch && !g_stagger) || g_flinchStrength <= 0 || explosive || D_shield(d)) {
        return;
    }
    Flincher* fl = EntryFor(h);
    if (!fl) {
        return;
    }
    Vec3 hp = D_hitPos(d), fp = D_fromPos(d);
    fl->pending = true;
    fl->lethal = false;
    fl->push = {hp.x - fp.x, 0, hp.z - fp.z};
    fl->armor = D_armor(d);
    fl->dmg = D_damage(d);
    // severity (DESIGN M3b): armor stops give a fixed medium jolt; flesh hits scale with damage
    fl->severity = fl->armor && fl->dmg <= 0 ? 0.6f : std::fmin(std::fmax(fl->dmg / 40.0f, 0.3f), 1.5f);
    // Combine hits received before the next skeleton update in world space.
    if (fl->profile.adaptive && rd::Length(fl->push) > 1e-4f)
        fl->accumulated = fl->accumulated + fl->push * (fl->severity / rd::Length(fl->push));
    fl->durS = g_flinchFallbackMs / 1000.0f;
    fl->fromClip = false;
    ++g_flinchStats.started;
}

// The hurt clip that TakeDamage just started (the inlined AddHurtAnimation appends it to m_lRunningAnimations, or
// leaves an unfinished one running): remaining length = (clipEndTime - clipTime) / fSpeed (FINDINGS; units UNVERIFIED,
// so seconds and milliseconds are both accepted by range and anything else keeps the fallback).
// Running hurt clips are "<set>_character_hurt_<dir>" (animation_sets.xml); name is a 48-char inline buffer.
bool IsHurtClip(const char* name) { return std::string_view(name, strnlen(name, 48)).find("_hurt_") != std::string_view::npos; }

void TakeDamagePost(DK2ML_Regs* regs, void*)
{
    const void* h = reinterpret_cast<const void*>(regs->scratch[0]);
    Flincher* fl = h ? FindFlincher(h) : nullptr;
    const char* ra = nullptr;
    if (fl && fl->pending) {
        void* am = EC_animMgr(h);
        const char* list = am ? static_cast<const char*>(am) + AM_running.Offset() : nullptr;
        for (int i = list && LA_list(list) ? LA_elements(list) - 1 : -1; i >= 0 && !ra; --i) {
            const char* a = static_cast<const char*>(LA_list(list)[i]);
            if (a && IsHurtClip(a + RA_name.Offset() + SS_str.Offset()) /* e.g. rifle_character_hurt_forward */) {
                ra = a;
            }
        }
    }
    if (!fl || !fl->pending || !ra || !RA_clipTime.Resolved() || !RA_clipEnd.Resolved() || !RA_speed.Resolved()) {
        return;
    }
    float t = RA_clipTime(ra), end = RA_clipEnd(ra), speed = RA_speed(ra);
    float rem = speed > 0.01f ? (end - t) / speed : -1;
    float s = rem >= 0.05f && rem <= 3.0f ? rem : rem >= 50 && rem <= 3000 ? rem / 1000 : -1;
    if (g_hurtClipLogs < 5) {
        ++g_hurtClipLogs;
        VLog("hurt clip h=%p clipTime=%.3f clipEndTime=%.3f fSpeed=%.2f -> %.3f s%s", h, t, end, speed, s,
                   s < 0 ? " (out of range: fallback)" : "");
    }
    if (s > 0) {
        fl->durS = std::fmin(s, 1.0f);
        fl->fromClip = true;
    }
}

// Pose update of a flinching human (UpdateTransformsPost, before any ragdoll capture: a death mid-flinch starts the
// ragdoll from the flinched pose).
void FlinchFrame(const void* am, void* sk)
{
    Flincher* fl = nullptr;
    auto drop = [&] {
        g_flinchers.erase(std::remove_if(g_flinchers.begin(), g_flinchers.end(),
                                         [&](const std::unique_ptr<Flincher>& f) { return f.get() == fl; }),
                          g_flinchers.end());
    };
    for (;;) { // a stale entry sharing a reused animMgr is dropped, then the search goes on
        fl = nullptr;
        for (auto& f : g_flinchers) {
            if (f->animMgr == am) {
                fl = f.get();
                break;
            }
        }
        if (!fl) {
            return;
        }
        if (HumanInList(fl->human) && EC_animMgr(fl->human) == am && Sk_numNodes(sk) == fl->n) {
            break;
        }
        drop();
    }
    Tracked* t = FindTracked(am);
    if (t && t->state == Tracked::Simulating) {
        drop(); // the ragdoll owns the pose now
        return;
    }
    Mat34 tr = EntityTr(fl->human);
    // before the new hits/stuns are converted with this frame's matrix (reviewer M7 LOW: they were turned twice)
    if (fl->st.Active() && fl->haveTr && g_frameDtMs > 0) { // the human turned: the body and planted feet stay put in the world
        bool okInv = false;
        Mat34 r = rd::Mul(rd::Inverse(tr, &okInv), fl->lastTr);
        if (okInv) {
            r.SetCol(3, {0, 0, 0});
            float c = std::fmin(std::fmax((r.m[0][0] + r.m[1][1] + r.m[2][2] - 1) / 2, -1.0f), 1.0f);
            fl->maxTurnDeg = std::fmax(fl->maxTurnDeg, std::acos(c) * 57.29578f);
            fl->st.Remap(r);
        }
    }
    if (g_frameDtMs > 0 || !fl->haveTr) { // a turn in a paused frame is applied on the next running one
        fl->lastTr = tr;
        fl->haveTr = true;
    }
    if (fl->pending) {
        fl->pending = false;
        if (fl->profile.adaptive && !fl->lethal) {
            fl->push = fl->accumulated;
            fl->severity = std::min(2.0f, rd::Length(fl->push));
        }
        fl->accumulated = {};
        bool ok = false;
        Mat34 inv = rd::Inverse(EntityTr(fl->human), &ok);
        if (ok) {
            Vec3 m = rd::TransformPoint(inv, fl->push) - rd::TransformPoint(inv, {0, 0, 0}); // world → model direction
            rd::FlinchParams p;
            p.strength = g_flinchStrength;
            // the jolt on top of the stagger lean: the spine bends ≤ 50° in all (reviewer M7: up to ~75° otherwise)
            p.maxBendDeg = std::fmin(p.maxBendDeg, std::fmax(10.0f, 50.0f - fl->st.LeanDeg()));
            if (g_flinch && !fl->lethal) {
                fl->f.Hit(m, fl->severity, fl->durS, p);
            }
            if (g_stagger) {
                fl->st.Push(m, fl->severity, g_flinchStrength, fl->profile); // stacks (DESIGN M7)
            }
            if (fl->lethal) {
                fl->lethal = false;
                VLog("stagger kill shove h=%p body=%.2fm push=(%.2f,%.2f)", fl->human,
                           rd::Length(fl->st.BodyOffset()), fl->push.x, fl->push.z);
            } else {
                fl->fromClip ? ++g_flinchStats.fromClip : ++g_flinchStats.fallback;
                VLog("flinch h=%p armor=%d dmg=%.1f severity=%.2f dur=%.0fms (%s) push=(%.2f,%.2f) body=%.2fm",
                           fl->human, fl->armor, fl->dmg, fl->severity, fl->durS * 1000,
                           fl->fromClip ? "hurt clip" : "fallback", fl->push.x, fl->push.z,
                           rd::Length(fl->st.BodyOffset()));
            }
        } else {
            fl->lethal = false;
            g_api->Log("flinch h=%p dropped: entity matrix not invertible", fl->human);
        }
    }
    if (fl->stunPending) {
        fl->stunPending = false;
        bool ok = false;
        Mat34 inv = rd::Inverse(EntityTr(fl->human), &ok);
        if (ok) {
            Vec3 m = rd::TransformPoint(inv, fl->away) - rd::TransformPoint(inv, {0, 0, 0}); // world → model direction
            rd::StumbleParams p;
            p.duckChance = g_duckChance;
            unsigned seed = unsigned(reinterpret_cast<uintptr_t>(fl->human) >> 4) ^ unsigned(GameTimeMs());
            if (fl->st.Stunned()) { // re-stun: never restart a running daze (that would snap the pose); a hit
                                    // stagger alone is layered under by Start
                bool ext = fl->st.Extend(fl->stunS);
                VLog("stun h=%p T=%.0fms again: %s", fl->human, fl->stunS * 1000, ext ? "extended" : "ignored (recovering)");
            } else {
                fl->st.Start(m, fl->stunS, fl->crouched, seed, p);
                ++g_flinchStats.stuns;
                fl->st.Ducking() ? ++g_flinchStats.ducks : 0;
                VLog("stun h=%p T=%.0fms type=%d crouched=%d style=%s away=(%.2f,%.2f)", fl->human,
                           fl->stunS * 1000, fl->stunType, fl->crouched, fl->st.Ducking() ? "duck" : "daze",
                           fl->away.x, fl->away.z);
            }
        } else {
            g_api->Log("stun h=%p dropped: entity matrix not invertible", fl->human);
        }
    }
    if (g_frameDtMs > 0) {
        if (fl->st.Active()) { // walls (DESIGN M7): the body stays 0.3 m short of what's behind it
            Vec3 b = fl->st.BodyOffset(), v = fl->st.BodyVelocity();
            Vec3 d = rd::Length(b) > 0.02f ? b : v;
            if (rd::Length(d) > 1e-3f) {
                Vec3 w = rd::TransformPoint(tr, d) - rd::TransformPoint(tr, {0, 0, 0}); // model → world direction
                w.y = 0;
                float wl = rd::Length(w);
                if (wl > 1e-4f) {
                    Vec3 o = E_origin(fl->human);
                    float sc = std::fmax(E_scale(fl->human), 0.01f); // B is model units: s·B in the world
                    float hit = Ray(fl->human, {o.x, o.y + 1.0f, o.z}, w * (1 / wl), rd::Stumble::kMaxBody * sc + 0.3f, nullptr);
                    if (hit >= 0) {
                        fl->st.Limit((hit - 0.3f) / sc);
                        ++g_flinchStats.walls;
                    }
                }
            }
        }
        fl->f.Step(g_frameDtMs / 1000.0f);
        fl->st.Step(g_frameDtMs / 1000.0f);
    }
    if (!fl->f.Active() && !fl->st.Active()) {
        if (!fl->pending && !fl->stunPending) {
            VLog("flinch end h=%p peakBend=%.1fdeg stagger peak=%.2fm steps=%d maxTurn=%.1fdeg/frame", fl->human,
                       fl->f.PeakBendDeg(), fl->st.PeakOffset(), fl->st.Steps(), fl->maxTurnDeg);
        }
        drop();
        return;
    }
    static Mat34 in[kMaxNodes], mid[kMaxNodes], out[kMaxNodes];
    for (int i = 0; i < fl->n; ++i) {
        in[i] = N_global(NodeAt(sk, i));
    }
    fl->st.Apply(fl->srig, fl->parent, fl->n, in, mid); // copies when inactive
    fl->f.Apply(fl->rig, fl->parent, fl->n, mid, out);  // the jolt on top
    WriteGlobals(sk, fl->n, out);
}

void StartRagdoll(Tracked& t, void* sk)
{
    const int running = ActiveCount();
    if (running > g_maxActive || (running == g_maxActive && !FreezeOneSettled())) {
        g_api->Log("ragdoll skipped h=%p: cap (%d active, none settled)", t.human, g_maxActive);
        ++g_stats.skipped;
        t.state = Tracked::Simulating; // with an inactive ragdoll: Release below
        return;
    }
    static Mat34 bind[kMaxNodes], pose1[kMaxNodes];
    const Mat34* invBind = reinterpret_cast<const Mat34*>(static_cast<char*>(sk) + Sk_invBind.Offset());
    for (int i = 0; i < t.n; ++i) {
        bind[i] = rd::Inverse(invBind[i]);
    }
    WorldPose(t.human, sk, t.n, pose1, &t.trDie);
    double dt1 = (GameTimeMs() - t.time0) / 1000.0;
    rd::RagdollParams params = MakeParams(E_scale(t.human));
    if (g_adaptive) {
        params.profile = rd::MotionProfile::For(E_colIndex(t.human));
        const Flincher* fl = FindFlincher(t.human);
        if (g_stagger && fl && fl->animMgr == t.animMgr && fl->st.Active())
            params.staggerFatigue = fl->st.Fatigue();
    }
    if (!t.rag.Init(t.map, t.n, bind, t.pose0.data(), pose1, dt1, t.floorY, params, t.displayedPose.data())) {
        g_api->Log("ragdoll skipped h=%p: Init rejected the skeleton (degenerate segment)", t.human);
        ++g_stats.skipped;
        t.state = Tracked::Simulating; // with an inactive ragdoll: Release below
        return;
    }
    t.state = Tracked::Simulating;
    t.startMs = GameTimeMs();
    if (g_verbose) {
        static Mat34 world[kMaxNodes];
        static bool driven[kMaxNodes];
        t.rag.BoneWorld(world, driven);
        float clipDelta = 0, startError = 0;
        for (int i = 0; i < t.n; ++i) {
            if (!driven[i]) continue;
            const Vec3 saved = t.displayedPose[i].Translation();
            clipDelta = std::max(clipDelta, rd::Length(pose1[i].Translation() - saved));
            startError = std::max(startError, rd::Length(world[i].Translation() - saved));
        }
        VLog("handoff h=%p clipDelta=%.3fm startError=%.6fm", t.human, clipDelta, startError);
    }
    t.displayedPose.clear();
    // death reaction (DESIGN M3a): the last hit within 1 s (FINDINGS §12: it may arrive just after Die)
    rd::Zone zone = rd::Zone::None;
    rd::V3 push{};
    double severity = 0;
    int crit = -1, hitDmg = -1; // -1: no hit on record
    rd::V3 blast{}; // DESIGN M11
    // explosive deaths: the blast push below (zone none, limp)
    if (const LastHit* hit = FindHit(t.human); hit && !hit->explosive && t.startMs - hit->timeMs <= 1000) {
        crit = hit->crit;
        hitDmg = int(hit->damage);
        rd::V3 d{double(hit->hitPos.x - hit->fromPos.x), 0, double(hit->hitPos.z - hit->fromPos.z)};
        if (rd::Len(d) > 1e-3) { // shooter → target (fromDir's sign is UNVERIFIED, DESIGN §4)
            std::minstd_rand& rng = g_rng;
            push = rd::Norm(d);
            severity = std::fmin(std::fmax(hit->force / 10.0, 0.05), 1.0); // DESIGN M5: the game's per-weapon force
            rd::ZoneWeights w{g_wCns, g_wTorso, g_wLegs};
            zone = rd::PickZone(std::uniform_real_distribution<double>(0, 1)(rng), w, push,
                                t.rag.LeftDir(), hit->crit, g_critLimpPercent);
            bool clutch = g_clutchChance > 0 && std::uniform_real_distribution<double>(0, 1)(rng) < g_clutchChance; // M4b
            t.rag.SetHit(zone, push, severity, clutch);
            if (zone == rd::Zone::Cns && g_fenceChance > 0 && std::uniform_real_distribution<double>(0, 1)(rng) < g_fenceChance) {
                // DESIGN M9: random arm (no side preference in the literature, RESEARCH §10), hold 1-3 s
                int arm = std::uniform_int_distribution<int>(0, 1)(rng) ? rd::UpperArmL : rd::UpperArmR;
                double hold = std::uniform_real_distribution<double>(1.0, 3.0)(rng);
                t.rag.SetFence(arm, hold);
                VLog("fence h=%p arm=%s hold=%.2fs", t.human, arm == rd::UpperArmL ? "L" : "R", hold);
            }
        }
    } else if (hit && hit->explosive && t.startMs - hit->timeMs <= 1000 && g_blastForce > 0) {
        // DESIGN M11: fromPos = blast origin, force = the game's F/max(1,d²) (FINDINGS "Shield hits and blast damage")
        Vec3 o = E_origin(t.human);
        blast = rd::BlastVelocity({double(o.x - hit->fromPos.x), 0, double(o.z - hit->fromPos.z)}, hit->force,
                                  hit->heavy, g_blastForce);
        std::uniform_real_distribution<double> u01(0, 1);
        const double u[4] = {u01(g_rng), u01(g_rng), u01(g_rng), u01(g_rng)}; // DESIGN M12: per-limb spin
        t.rag.AddBlast(blast, u);
    }
    t.origin0 = E_origin(t.human);
    t.sequence = ++g_stats.started;
    if (!g_verbose) return;
    GameWorld bw;
    bw.self = t.human;
    const auto& bodies = t.rag.Bodies();
    const auto fwd = t.rag.ChestForward();
    t.startForward = rd::Norm({fwd.x, 0, fwd.z});
    t.startHipY = bodies[rd::Pelvis].x.y;
    t.minHeadGap = bodies[rd::Head].x.y - t.startHipY;
    t.peakBackSpeed = std::max(0.0, -rd::Dot(bodies[rd::Pelvis].v, t.startForward));
    int behindSeg = -1, behind = t.rag.StartBehind(&bw, &behindSeg); // LOG F: limb starting inside/through geometry
    VLog("ragdoll start h=%p anim=%s nodes=%d floorY=%.3f dt1=%.3fs active=%d tracked=%zu zone=%s "
               "push=(%.2f,%.2f) sev=%.2f blend=%.1fm/s rest=%d crit=%d dmg=%d startBehind=%d(seg %d) "
               "yaw entity pre/die/start %.0f/%.0f/%.0f bodyRel die/start %.0f/%.0f blast=(%.2f,%.2f,%.2f) "
               "fatigue=%.2f persistence=%.2f startPitchRadS=%.3f startYawRadS=%.3f",
               t.human, PrimaryAnimName(t.human), t.n, t.floorY, dt1, ActiveCount(), g_tracked.size(),
               kZone[int(zone)], push.x, push.z, severity, t.rag.BlendSpeed(), t.rag.StartedAtRest(), crit, hitDmg, behind,
               behindSeg, t.entYawPre, t.entYawDie, EntityYaw(t.human), t.relYawDie, BodyRelYaw(t.human), blast.x, blast.y, blast.z,
               params.staggerFatigue, params.profile.persistence, t.rag.StartPitch(), t.rag.StartYaw());
}

// One log line with the contact planes (normal|d|mask) of a ragdoll, for blow-up forensics (LOG F)
void LogPlanes(const char* tag, const void* h, const rd::Ragdoll& rag)
{
    char buf[2048];
    int len = 0;
    for (const rd::ContactPlane& pl : rag.Planes()) {
        int w = std::snprintf(buf + len, sizeof(buf) - len, " (%.2f,%.2f,%.2f|%.2f|%llx%s)", pl.n.x, pl.n.y, pl.n.z, pl.d,
                              (unsigned long long)pl.shapeMask, pl.dynamic ? "|dynamic" : "");
        if (w < 0 || w >= int(sizeof(buf)) - len) break; // truncated: stop before the end (no overrun)
        len += w;
    }
    buf[len] = 0;
    const rd::Body& p = rag.Bodies()[rd::Pelvis];
    g_api->Log("%s planes h=%p pelvis=(%.2f,%.2f,%.2f):%s", tag, h, p.x.x, p.x.y, p.x.z, buf);
}

void UpdateTransformsPost(DK2ML_Regs* regs, void*)
{
    if ((g_tracked.empty() && g_flinchers.empty()) || static_cast<int>(regs->scratch[1]) != -1) {
        return; // hot path
    }
    const void* am = reinterpret_cast<const void*>(regs->scratch[0]);
    if (!g_flinchers.empty()) {
        FlinchFrame(am, const_cast<void*>(am)); // m_skeleton at offset 0 (FINDINGS §4)
    }
    Tracked* t = FindTracked(am);
    if (!t) {
        return;
    }
    // still the same dead human with this skeleton? (a reused address would belong to a living one)
    const bool inList = HumanInList(t->human);
    const bool dead = inList && IsDead(t->human);
    const bool sameAm = dead && EC_animMgr(t->human) == am;
    if (!sameAm) {
        VLog("ragdoll release h=%p after %dms: inList=%d dead=%d sameAnimMgr=%d state=%d asleep=%d", t->human,
                   t->startMs ? GameTimeMs() - t->startMs : -1, inList, dead, sameAm, int(t->state), t->rag.Asleep());
        Release(am);
        return;
    }
    void* sk = const_cast<void*>(am); // m_skeleton at offset 0 (FINDINGS §4)
    if (Sk_numNodes(sk) != t->n) {
        VLog("ragdoll release h=%p after %dms: node count %d -> %d state=%d asleep=%d", t->human,
                   t->startMs ? GameTimeMs() - t->startMs : -1, t->n, Sk_numNodes(sk), int(t->state), t->rag.Asleep());
        Release(am);
        return;
    }
    switch (t->state) {
    case Tracked::Capture0:
        t->pose0.resize(t->n);
        WorldPose(t->human, sk, t->n, t->pose0.data(), &t->trDie);
        // An uninitialized rig (e.g. joining a replay) has no usable previous pose.
        if (t->displayedPose.empty()) t->displayedPose = t->pose0;
        VLog("capture0 h=%p entity yaw die %.0f now %.0f", t->human, t->entYawDie, EntityYaw(t->human));
        t->time0 = GameTimeMs();
        t->state = Tracked::Capture1;
        HoldDiePose(*t, sk);
        return;
    case Tracked::Capture1:
        if (GameTimeMs() <= t->time0) {
            HoldDiePose(*t, sk);
            return; // paused: wait for a frame with game time passing (no dt = 0 velocity, DESIGN §3)
        }
        StartRagdoll(*t, sk);
        if (!t->rag.Active()) {
            Release(am);
            return;
        }
        break;
    case Tracked::Simulating:
        break;
    }
    if (!t->rag.Asleep() && !t->rag.Failed() && g_frameDtMs > 0) {
        GameWorld world;
        world.self = t->human;
        LARGE_INTEGER a, b, f;
        QueryPerformanceCounter(&a);
        // ragdoll vs ragdoll (DESIGN M2c): the nearest ≤ 4 other ragdolls within 3 m, as static capsules this frame
        static std::vector<rd::StaticCapsule> others;
        others.clear();
        {
            const rd::V3 me = t->rag.Bodies()[rd::Pelvis].x;
            std::pair<double, Tracked*> closest[4];
            int nNear = 0;
            for (const auto& o : g_tracked) {
                if (o.get() == t || o->state != Tracked::Simulating || !o->rag.Active() || o->rag.Failed()) {
                    continue;
                }
                double d = rd::Len(o->rag.Bodies()[rd::Pelvis].x - me);
                if (d > 3.0) {
                    continue;
                }
                if (nNear < 4) {
                    closest[nNear++] = {d, o.get()};
                } else { // replace the farthest kept one
                    int worst = 0;
                    for (int k = 1; k < 4; ++k) worst = closest[k].first > closest[worst].first ? k : worst;
                    if (d < closest[worst].first) closest[worst] = {d, o.get()};
                }
            }
            for (int k = 0; k < nNear; ++k) {
                Tracked& other = *closest[k].second;
                // Consistent pair ownership regardless of skeleton update order.
                if (closest[k].first < 2.5 && t->sequence > other.sequence &&
                    t->rag.ExchangeMomentum(other.rag, g_frameDtMs / 1000.0)) ++t->exchanges;
                other.rag.AppendWorldCapsules(others);
            }
            g_stats.maxNeighbours = std::max(g_stats.maxNeighbours, nNear);
        }
        t->rag.Step(g_frameDtMs / 1000.0, &world, others.empty() ? nullptr : &others);
        QueryPerformanceCounter(&b);
        QueryPerformanceFrequency(&f);
        double us = double(b.QuadPart - a.QuadPart) * 1e6 / double(f.QuadPart);
        if (us >= 1500) {
            VLog("slow step h=%p totalUs=%.0f rayUs=%.0f rays=%d planes=%zu neighbours=%zu dtMs=%d",
                 t->human, us, world.rayTicks * 1e6 / double(f.QuadPart), world.rays,
                 t->rag.Planes().size(), others.size() / rd::kSegCount, g_frameDtMs);
        }
        t->sumUs += us;
        if (us > t->maxUs) {
            t->maxUs = us;
            t->maxUsDtMs = g_frameDtMs;
            t->maxUsRays = world.rays;
            t->maxUsStep = t->steps;
        }
        ++t->steps;
        g_stats.maxUs = std::fmax(g_stats.maxUs, us);
        g_stats.raysThisFrame += world.rays;
        t->rays += world.rays;
        if (g_verbose) {
            // Record the launch before mission end can discard the sleep summary.
            if (t->launchMs < 400) {
                const auto& bodies = t->rag.Bodies();
                const auto& hip = bodies[rd::Pelvis];
                t->minHeadGap = std::min(t->minHeadGap, bodies[rd::Head].x.y - hip.x.y);
                t->peakRise = std::max(t->peakRise, hip.x.y - t->startHipY);
                t->peakBackSpeed = std::max(t->peakBackSpeed, -rd::Dot(hip.v, t->startForward));
                t->launchMs += std::min(50, g_frameDtMs);
                if (t->launchMs >= 400)
                    VLog("launch h=%p ms=%d minHeadAboveHip=%.3fm hipRise=%.3fm peakBackSpeed=%.2fm/s",
                         t->human, t->launchMs, t->minHeadGap, t->peakRise, t->peakBackSpeed);
            }
            t->reachedSurface |= t->rag.Supported();
            if (t->turnMs < 1000) {
                const int ms = std::min({50, g_frameDtMs, 1000 - t->turnMs});
                t->turnMs += ms;
                t->turn += t->rag.TorsoYawRate() * ms * 0.001;
                t->peakTurn = std::max(t->peakTurn, std::abs(t->turn));
                if (t->turnMs >= 1000)
                    VLog("turn h=%p peakTurnDeg=%.1f supportTurnDeg=%.1f gripTurnDeg=%.1f pivotRelease=%d",
                         t->human, t->peakTurn * 57.29578, t->rag.SupportTurn() * 57.29578,
                         t->rag.GripTurn() * 57.29578, t->rag.PivotRelease());
            }
            int worst = -1;
            double lim = t->rag.MaxLimitViolation(&worst) * 57.29578;
            if (lim > t->maxLimitDeg) {
                t->maxLimitDeg = lim;
                t->maxLimitSeg = worst; // child segment of the joint
            }
            for (int s = rd::UpperArmL; s < rd::kSegCount; ++s) {
                const rd::Body& b = t->rag.Bodies()[s];
                double roll = std::fabs(rd::Dot(b.omega, rd::Rotate(b.q, {0, 1, 0})));
                if (roll > t->maxRoll) {
                    t->maxRoll = roll;
                    t->maxRollSeg = s;
                }
            }
        }
    }
    if (t->rag.Failed()) {
        int seg = -1;
        double val = 0;
        const char* why = t->rag.FailReason(&seg, &val);
        g_api->Log("ragdoll failed h=%p after %dms (%s seg %d value %.1f, zone %s, startedAtRest %d, planes %zu, spinClamps %d, remoteDrops %d, retries %d): back to "
                   "the death animation",
                   t->human, GameTimeMs() - t->startMs, why, seg, val, kZone[int(t->rag.HitZone())], t->rag.StartedAtRest(),
                   t->rag.Planes().size(), t->rag.SpinClamps(), t->rag.RemoteDrops(), t->rag.ContactRetries());
        LogPlanes("ragdoll failed", t->human, t->rag);
        ++g_stats.failed;
        Release(am);
        return;
    }
    if (t->rag.Asleep() && !t->sleepLogged) {
        t->sleepLogged = true;
        VLog("recovery h=%p steps=%d surfaceReach=%d low=%d knee=%d slide=%.2f exchanges=%d peakLeanTargetDeg=%.1f "
             "initialTip=%d tipCleared=%d strongRecoil=%d yieldLeg=%d remoteDrops=%d retries=%d sideReach=%d "
             "braceArm=%d shieldArm=%d deskFold=%d wallSit=%d gripTurnDeg=%.1f pivotRelease=%d",
             t->human, t->rag.RecoverySteps(), t->reachedSurface, t->rag.LowStart(), t->rag.KneelingLeg(),
             t->rag.WallSlide(), t->exchanges, t->rag.PeakLean() * 57.29578,
             t->rag.InitialTip(), t->rag.TipCleared(), t->rag.StrongRecoil(), t->rag.YieldingLeg(), t->rag.RemoteDrops(),
             t->rag.ContactRetries(), t->rag.SideReach(), t->rag.BraceArm(), t->rag.ShieldArm(),
             t->rag.DeskFold(), t->rag.WallSit(), t->rag.GripTurn() * 57.29578, t->rag.PivotRelease());
        Vec3 o = E_origin(t->human);
        const rd::Body& pelvis = t->rag.Bodies()[rd::Pelvis];
        double drift = std::hypot(pelvis.x.x - o.x, pelvis.x.z - o.z);
        // levitation probe (user report 2026-11-26): pelvis height and the highest up-facing plane under it, above floorY
        double upPlane = -1;
        int upCount = 0;
        for (const rd::ContactPlane& pl : t->rag.Planes()) {
            if (pl.n.y > 0.7) {
                ++upCount;
                upPlane = std::fmax(upPlane, (pl.d - pl.n.x * pelvis.x.x - pl.n.z * pelvis.x.z) / pl.n.y - t->floorY);
            }
        }
        VLog("ragdoll sleep h=%p after %dms steps=%d avgUs=%.0f maxUs=%.0f pelvisFromOrigin=%.2fm planes=%zu "
                   "maxLimitDeg=%.1f(seg %d) maxRoll=%.0f(seg %d) spinClamps=%d softExcessDeg=%.1f reached=%d clutch=%s dist=%.2fm "
                   "pelvisAboveFloor=%.2fm upPlanes=%d highestUp=%.2fm maskedPlaneFrames=%d raysPerStep=%.0f frozenAt8s=%d "
                   "maxUsAt(step=%d dtMs=%d rays=%d)",
                   t->human, GameTimeMs() - t->startMs, t->steps, t->steps ? t->sumUs / t->steps : 0.0, t->maxUs,
                   drift, t->rag.Planes().size(), t->maxLimitDeg, t->maxLimitSeg, t->maxRoll, t->maxRollSeg, t->rag.SpinClamps(),
                   t->rag.MaxSoftLimitExcess() * 57.29578, t->rag.Reached(),
                   t->rag.ClutchArm() == rd::UpperArmL ? "L" : t->rag.ClutchArm() == rd::UpperArmR ? "R" : "0",
                   t->rag.ClutchDist(), pelvis.x.y - t->floorY, upCount, upPlane, t->rag.DroppedPlanes(),
                   t->steps ? double(t->rays) / t->steps : 0.0, t->rag.TimedOut(), t->maxUsStep, t->maxUsDtMs,
                   t->maxUsRays);
        if (t->rag.TimedOut()) { // LOG furniture: what still moved at the 8 s freeze, and where each segment is
            char buf[1024];
            int len = 0;
            const auto& B = t->rag.Bodies();
            for (size_t i = 0; i < B.size() && len < int(sizeof buf) - 64; ++i) {
                len += std::snprintf(buf + len, sizeof buf - len, " %zu:v%.2f w%.2f y%.2f", i, rd::Len(B[i].v),
                                     rd::Len(B[i].omega), B[i].x.y - t->floorY);
            }
            g_api->Log("frozen at 8 s h=%p zone=%d tone@freeze arms %.2f legs %.2f trunk %.2f segs(v m/s, w rad/s, y m):%s",
                       t->human, int(t->rag.HitZone()), t->rag.Tone(rd::GArmL), t->rag.Tone(rd::GLegL),
                       t->rag.Tone(rd::GTrunk), buf);
            LogPlanes("frozen", t->human, t->rag);
        }
    }
    WritePose(*t, sk);
}

int UpdateTransformsPre(DK2ML_Regs* regs, void*)
{
    // args are only valid in the pre (api-map: "Read arguments in the pre")
    regs->scratch[0] = reinterpret_cast<uint64_t>(dk2ml::Arg<void*>(regs, 0));
    regs->scratch[1] = static_cast<uint64_t>(static_cast<int64_t>(dk2ml::Arg<int>(regs, 1)));
    return DK2ML_CALL_ORIGINAL;
}

int TakeDamagePre(DK2ML_Regs* regs, void*)
{
    void* h = dk2ml::Arg<void*>(regs, 0);
    regs->scratch[0] = reinterpret_cast<uint64_t>(h);
    const void* d = dk2ml::Arg<const void*>(regs, 1);
    if (!h || !d) {
        return DK2ML_CALL_ORIGINAL;
    }
    ++g_hits;
    int now = GameTimeMs();
    int type = D_type(d);
    bool explosive = type == DmgGrenade.Get() || type == DmgExplosive.Get();
    g_lastHits[h] = {h, now, explosive, D_fromPos(d), D_hitPos(d), D_damage(d), D_force(d), D_crit(d),
                     type == DmgExplosive.Get()};
    QueueFlinch(h, d, explosive);
    if (!g_verbose) return DK2ML_CALL_ORIGINAL;

    const void* w = D_weapon(d);
    const char* wname = w ? HS_str(static_cast<const char*>(w) + EQ_name.Offset()) : nullptr;
    Vec3 hp = D_hitPos(d), fp = D_fromPos(d), fd = D_fromDir(d);
    float nearest = -1;
    const char* nearestName = "";
    if (void* sk = SkeletonOf(h)) {
        Mat34 tr = EntityTr(h);
        int n = Sk_numNodes(sk);
        for (int i = 0; i < n; ++i) {
            float dist = rd::Length(rd::TransformPoint(tr, N_global(NodeAt(sk, i)).Translation()) - hp);
            if (nearest < 0 || dist < nearest) {
                nearest = dist;
                nearestName = NodeName(NodeAt(sk, i));
            }
        }
    }
    VLog("hit h=%p t=%d hp=%.1f dmg=%.2f type=%d ap=%d force=%.3f crit=%d armor=%d armorBroke=%d shield=%d "
               "weapon=%p wtype=%d wname=%s hitPos=(%.3f,%.3f,%.3f) fromPos=(%.3f,%.3f,%.3f) fromDir=(%.3f,%.3f,%.3f) "
               "nearestBone=%s dist=%.3f",
               h, now, E_health(h), D_damage(d), type, D_ap(d), D_force(d), D_crit(d), D_armor(d), D_armorBroke(d),
               D_shield(d), w, w ? EQ_type(w) : -1, wname ? wname : "", hp.x, hp.y, hp.z, fp.x, fp.y, fp.z, fd.x,
               fd.y, fd.z, nearestName, nearest);
    return DK2ML_CALL_ORIGINAL;
}

// Runs right after the game's (inlined) Die, which used to be our pre-hook target.
void OnDie(void* h, float entYawPre)
{
    ++g_deaths;
    int now = GameTimeMs();
    LastHit* rec = FindHit(h);
    Vec3 o = E_origin(h);
    float floorD = -1;
    Vec3 floorHit{};
    if (g_verbose || !std::isfinite(o.y)) {
        Vec3 pelvisW = o;
        if (void* sk = SkeletonOf(h)) {
            int p = FindNode(sk, "Bip001 Pelvis");
            if (p >= 0) {
                pelvisW = rd::TransformPoint(EntityTr(h), N_global(NodeAt(sk, p)).Translation());
            }
        }
        Vec3 wallHit{};
        floorD = Ray(h, pelvisW, {0, -1, 0}, 3.0f, &floorHit);
        Vec3 fwd = E_forward(h);
        float wallD = g_verbose ? Ray(h, pelvisW, fwd, 3.0f, &wallHit) : -1;
        VLog("die h=%p t=%d sinceMissionStart=%dms hp=%.1f anim=%s sinceLastHit=%dms explosive=%d "
                   "fromPos=(%.3f,%.3f,%.3f) pelvis=(%.3f,%.3f,%.3f) floorRay=%.3f rayHitY=%.3f originY=%.3f wallRay(fwd)=%.3f",
                   h, now, now - g_missionStartMs, E_health(h), PrimaryAnimName(h), rec ? now - rec->timeMs : -1,
                   rec ? rec->explosive : 0, rec ? rec->fromPos.x : 0.f, rec ? rec->fromPos.y : 0.f,
                   rec ? rec->fromPos.z : 0.f, pelvisW.x, pelvisW.y, pelvisW.z, floorD, floorD >= 0 ? floorHit.y : 0.f,
                   o.y, wallD);
    }

    if (g_enabled && IsDead(h) && !FindTracked(EC_animMgr(h))) {
        void* sk = SkeletonOf(h);
        const char* missing = "";
        auto t = std::make_unique<Tracked>();
        t->human = h;
        t->entYawPre = entYawPre;
        t->entYawDie = EntityYaw(h);
        t->trDie = EntityTr(h);
        t->relYawDie = BodyRelYaw(h); // bones not yet updated since Die: the last displayed pose, relative to the entity
        t->animMgr = EC_animMgr(h);
        // the floor where the game stands the human, not the pelvis ray: a pelvis over furniture (or inside an
        // unwalkable gap's collision) at death made that the infinite floor plane, and bodies floated at bed height
        t->floorY = std::isfinite(o.y) ? o.y : floorD >= 0 ? floorHit.y : 0.f; // (LOG 2026-11-28 floating at bed height)
        if (!sk) {
            g_api->Log("ragdoll skipped h=%p: no skeleton", h);
            ++g_stats.skipped;
        } else if (t->n = Sk_numNodes(sk), !ParentIndices(sk, t->n, t->parent)) {
            g_api->Log("ragdoll skipped h=%p: skeleton parent pointers failed the guard", h);
            ++g_stats.skipped;
        } else if (!BuildMap(sk, &t->map, &missing)) {
            g_api->Log("ragdoll skipped h=%p: bone '%s' not found", h, missing);
            ++g_stats.skipped;
        } else {
            t->displayedPose.resize(t->n);
            WorldPose(h, sk, t->n, t->displayedPose.data(), &t->trDie);
            if (!rd::ValidStartPose(t->map, t->displayedPose)) {
                VLog("handoff h=%p no previous pose, using first capture", h);
                t->displayedPose.clear();
            }
            if (g_tracked.size() >= kMaxTracked) { // the oldest corpse goes back to its animated pose
                VLog("ragdoll evict h=%p (more than %zu tracked)", g_tracked.front()->human, kMaxTracked);
                g_tracked.erase(g_tracked.begin());
                ++g_stats.evicted;
            }
            g_tracked.push_back(std::move(t));
        }
    }
}

// v113: Die is inlined in Net_SerializeStateRead. Read-only observer: save hp before, and after the call fire OnDie on
// the inlined Die's own condition (hp changed, new <= 0, old > 0 or old == -10000 incapacitated; FINDINGS "v113").
int NetStateReadPre(DK2ML_Regs* regs, void*)
{
    void* h = dk2ml::Arg<void*>(regs, 0);
    regs->scratch[0] = reinterpret_cast<uint64_t>(h);
    float hp = h ? E_health(h) : 0.f;
    std::memcpy(&regs->scratch[1], &hp, sizeof hp);
    float yaw = h && hp > 0.f ? EntityYaw(h) : 0.f; // LOG 2026-11-28: facing before a possible death
    std::memcpy(&regs->scratch[2], &yaw, sizeof yaw);
    return DK2ML_CALL_ORIGINAL;
}

void NetStateReadPost(DK2ML_Regs* regs, void*)
{
    void* h = reinterpret_cast<void*>(regs->scratch[0]);
    if (!h) {
        return;
    }
    float before;
    std::memcpy(&before, &regs->scratch[1], sizeof before);
    float after = E_health(h);
    if (after != before && after <= 0.f && (before > 0.f || before == -10000.f)) {
        float yawPre;
        std::memcpy(&yawPre, &regs->scratch[2], sizeof yawPre);
        OnDie(h, yawPre);
    }
}

#ifdef DK2_DEV_TOOLS
// --- shadow test (dev only, LOG F): invisible ragdolls from living humans' poses, in the real map geometry ---
// Nothing is written to the game: no bones, no gameplay. Each run starts from a living human's last two poses, gets a
// random death reaction like a real death, and is simulated against the client collision world until it sleeps,
// fails or times out. Results go to the log, so blow-ups can be studied without deaths.
struct Shadow {
    const void* human = nullptr;
    int state = 0; // 0 idle, 1 captured pose0, 2 simulating
    int n = 0, time0 = 0, startMs = 0, lastMs = 0, behind = 0, behindSeg = -1;
    rd::BoneMap map;
    std::vector<Mat34> pose0;
    double floorY = 0;
    rd::Ragdoll rag;
    std::string label;
};
std::vector<Shadow> g_shadows;
int g_shadowNext = 0; // round-robin position in the human list
struct ShadowStats { int runs = 0, slept = 0, failed = 0, timeout = 0, lost = 0, frozen = 0; } g_shadowStats;

const void* PickShadowHuman()
{
    const uint8_t* L = typeList.Address();
    std::vector<const void*> alive;
    int guard = 0;
    for (void* n = LL_next(L); n && n != LL_head(L) && guard < 10000; n = LL_next(n), ++guard) {
        const void* h = LL_owner(n);
        if (h && E_health(h) > 0 && SkeletonOf(h)) {
            bool busy = false;
            for (const Shadow& s : g_shadows) busy = busy || (s.state && s.human == h);
            if (!busy) alive.push_back(h);
        }
    }
    if (alive.empty()) return nullptr;
    return alive[size_t(g_shadowNext++) % alive.size()];
}

void ShadowFrame()
{
    if (g_shadowTest <= 0 || !g_inMission) {
        return;
    }
    g_shadows.resize(size_t(g_shadowTest));
    static std::minstd_rand rng(12345);
    const int now = GameTimeMs();
    for (Shadow& s : g_shadows) {
        if (s.state && !HumanInList(s.human)) {
            ++g_shadowStats.lost;
            s.state = 0;
        }
        if (s.state == 0) {
            const void* h = PickShadowHuman();
            void* sk = h ? SkeletonOf(h) : nullptr;
            const char* missing = "";
            if (!sk || !BuildMap(sk, &s.map, &missing)) continue;
            s.human = h;
            s.n = Sk_numNodes(sk);
            s.pose0.resize(s.n);
            WorldPose(h, sk, s.n, s.pose0.data());
            s.time0 = now;
            Vec3 pw = rd::TransformPoint(EntityTr(h), N_global(NodeAt(sk, s.map.start[rd::Pelvis])).Translation());
            Vec3 fh{};
            float fd = Ray(h, pw, {0, -1, 0}, 3.0f, &fh);
            s.floorY = E_origin(h).y; // as real deaths (LOG 2026-11-28 floating at bed height)
            s.state = 1;
            continue;
        }
        if (s.state == 1) {
            if (now <= s.time0) continue; // paused
            void* sk = SkeletonOf(s.human);
            if (!sk || Sk_numNodes(sk) != s.n) { s.state = 0; continue; }
            static Mat34 bind[kMaxNodes], pose1[kMaxNodes];
            const Mat34* invBind = reinterpret_cast<const Mat34*>(static_cast<char*>(sk) + Sk_invBind.Offset());
            for (int i = 0; i < s.n; ++i) bind[i] = rd::Inverse(invBind[i]);
            WorldPose(s.human, sk, s.n, pose1);
            rd::RagdollParams params = MakeParams(E_scale(s.human));
            if (!s.rag.Init(s.map, s.n, bind, s.pose0.data(), pose1, (now - s.time0) / 1000.0, s.floorY, params)) {
                s.state = 0;
                continue;
            }
            std::uniform_real_distribution<double> u(0, 1);
            double a = u(rng) * 6.2831853;
            rd::V3 push{std::cos(a), 0, std::sin(a)};
            // Simulate a squad with about 80% critical kills, using the normal reaction settings.
            const bool critical = u(rng) < 0.8;
            rd::Zone zone = rd::PickZone(u(rng), {g_wCns, g_wTorso, g_wLegs}, push, s.rag.LeftDir(),
                                         critical, g_critLimpPercent);
            s.rag.SetHit(zone, push, 1.0, u(rng) < g_clutchChance);
            GameWorld bw;
            bw.self = s.human;
            s.behind = s.rag.StartBehind(&bw, &s.behindSeg);
            s.label = std::string(PrimaryAnimName(s.human)) + " zone=" + kZone[int(zone)];
            s.startMs = s.lastMs = now;
            s.state = 2;
            ++g_shadowStats.runs;
            continue;
        }
        int dt = now - s.lastMs;
        if (dt <= 0) continue;
        s.lastMs = now;
        GameWorld world;
        world.self = s.human;
        s.rag.Step(dt / 1000.0, &world);
        const rd::Body& p = s.rag.Bodies()[rd::Pelvis];
        if (s.rag.Failed()) {
            int seg = -1;
            double val = 0;
            const char* why = s.rag.FailReason(&seg, &val);
            ++g_shadowStats.failed;
            g_api->Log("shadow failed h=%p after %dms (%s seg %d value %.1f, %s, startBehind %d(seg %d), planes %zu, "
                       "spinClamps %d, blend %.1f)",
                       s.human, now - s.startMs, why, seg, val, s.label.c_str(), s.behind, s.behindSeg,
                       s.rag.Planes().size(), s.rag.SpinClamps(), s.rag.BlendSpeed());
            LogPlanes("shadow failed", s.human, s.rag);
            s.state = 0;
        } else if (s.rag.Asleep() || now - s.startMs > 10000) {
            bool slept = s.rag.Asleep() && !s.rag.TimedOut();
            if (s.rag.TimedOut()) ++g_shadowStats.frozen;
            ++(slept ? g_shadowStats.slept : g_shadowStats.timeout);
            g_api->Log("shadow %s h=%p after %dms (%s, startBehind %d(seg %d), planes %zu, spinClamps %d, "
                       "pelvisAboveFloor %.2f, ke/m %.4f)",
                       slept ? "slept" : "TIMEOUT", s.human, now - s.startMs, s.label.c_str(), s.behind, s.behindSeg,
                       s.rag.Planes().size(), s.rag.SpinClamps(), p.x.y - s.floorY, s.rag.KineticEnergy() / 80.0);
            if (!slept) {
                LogPlanes("shadow timeout", s.human, s.rag);
                int fs = 0;
                for (int b = 1; b < rd::kSegCount; ++b)
                    if (rd::Len(s.rag.Bodies()[b].v) > rd::Len(s.rag.Bodies()[fs].v)) fs = b;
                const rd::Body& fb = s.rag.Bodies()[fs];
                g_api->Log("shadow timeout detail h=%p fastest seg %d v=(%.2f,%.2f,%.2f) w=%.1f pelvisV=(%.2f,%.2f,%.2f) opposedDrops=%d "
                           "overflow=%d", s.human, fs, fb.v.x, fb.v.y, fb.v.z, rd::Len(fb.omega), p.v.x, p.v.y, p.v.z,
                           s.rag.OpposedDrops(), s.rag.PlaneOverflow());
            }
            s.state = 0;
        }
    }
    static int lastReport = 0;
    if (now - lastReport > 30000) {
        lastReport = now;
        g_api->Log("shadow stats: runs=%d slept=%d failed=%d timeout=%d (frozen at 8 s %d) lost=%d", g_shadowStats.runs, g_shadowStats.slept,
                   g_shadowStats.failed, g_shadowStats.timeout, g_shadowStats.frozen, g_shadowStats.lost);
    }
}

// --- dev command file (dev builds + ini devCommands=1, LOG F): drive the game's menus by GUI item name from outside.
// Clicking GUI items is input injection (it can give orders), so it is compiled out of normal builds. ---
// <config dir>devcmd.txt, one command per line: "click NAME", "find NAME", "tree NAME|- DEPTH". Read, run, deleted.
void LogTree(void* item, int depth, int maxDepth, int* lines)
{
    void* kids[256];
    int n = g_api->GuiChildren(item, kids, 256);
    for (int i = 0; i < n && i < 256 && *lines < 400; ++i) {
        const char* nm = g_api->GuiName(kids[i]);
        if (nm[0] || depth < maxDepth) {
            g_api->Log("devcmd tree %*s%s shown=%d kids=%d", depth * 2, "", nm[0] ? nm : "(unnamed)",
                       g_api->GuiIsShown(kids[i]), g_api->GuiChildren(kids[i], nullptr, 0));
            ++*lines;
        }
        if (depth < maxDepth && g_api->GuiIsShown(kids[i])) LogTree(kids[i], depth + 1, maxDepth, lines);
    }
}

void DevCommands()
{
    static int frame = 0;
    if (!g_devCommands || ++frame % 30 || g_settingsFile.empty()) {
        return;
    }
    std::wstring path = std::wstring(g_api->GetConfigDir()) + L"devcmd.txt";
    FILE* f = _wfopen(path.c_str(), L"rb");
    if (!f) {
        return;
    }
    char line[512];
    std::vector<std::string> cmds;
    while (std::fgets(line, sizeof(line), f)) {
        std::string c(line);
        while (!c.empty() && (c.back() == '\n' || c.back() == '\r' || c.back() == ' ')) c.pop_back();
        if (!c.empty()) cmds.push_back(c);
    }
    std::fclose(f);
    DeleteFileW(path.c_str());
    for (const std::string& c : cmds) {
        size_t sp = c.find(' ');
        std::string verb = c.substr(0, sp), arg = sp == std::string::npos ? "" : c.substr(sp + 1);
        if (verb == "clickchild") { // clickchild NAME INDEX: an unnamed child button
            size_t sp2 = arg.rfind(' ');
            void* it = g_api->GuiFind(nullptr, arg.substr(0, sp2).c_str());
            void* kids[64];
            int n = it ? g_api->GuiChildren(it, kids, 64) : 0, k = std::atoi(arg.c_str() + sp2 + 1);
            int st = k >= 0 && k < n && k < 64 ? int(g_api->GuiClick(kids[k])) : -99;
            g_api->Log("devcmd clickchild %s: item=%p kids=%d status=%d", arg.c_str(), it, n, st);
        } else if (verb == "click") {
            void* it = g_api->GuiFind(nullptr, arg.c_str());
            int st = it ? int(g_api->GuiClick(it)) : -99;
            g_api->Log("devcmd click %s: item=%p shown=%d status=%d", arg.c_str(), it, it ? g_api->GuiIsShown(it) : -1, st);
        } else if (verb == "find") {
            void* it = g_api->GuiFind(nullptr, arg.c_str());
            g_api->Log("devcmd find %s: item=%p shown=%d parentShown=%d", arg.c_str(), it, it ? g_api->GuiIsShown(it) : -1,
                       it && g_api->GuiParent(it) ? g_api->GuiIsShown(g_api->GuiParent(it)) : -1);
        } else if (verb == "tree") {
            size_t sp2 = arg.rfind(' ');
            std::string nm = arg.substr(0, sp2);
            int depth = sp2 == std::string::npos ? 1 : std::atoi(arg.c_str() + sp2 + 1);
            int up = 0; // leading '^' per level: start from the item's parent(s)
            while (up < int(nm.size()) && nm[up] == '^') ++up;
            void* it = nm == "-" ? nullptr : g_api->GuiFind(nullptr, nm.c_str() + up);
            for (int k = 0; k < up && it; ++k) it = g_api->GuiParent(it);
            int lines = 0;
            g_api->Log("devcmd tree %s (depth %d): item=%p", nm.c_str(), depth, it);
            LogTree(it, 0, depth, &lines);
        } else if (verb == "show" || verb == "hide") {
            void* it = g_api->GuiFind(nullptr, arg.c_str());
            if (it) g_api->GuiShow(it, verb == "show");
            g_api->Log("devcmd %s %s: item=%p", verb.c_str(), arg.c_str(), it);
        } else if (verb == "status") {
            std::string st;
            for (const Shadow& sh : g_shadows) st += char('0' + sh.state);
            g_api->Log("devcmd status: gameTime=%d inMission=%d frameDtMs=%d menuOpen=%d shadows=[%s] runs=%d tracked=%zu",
                       GameTimeMs(), g_inMission, g_frameDtMs, g_api->IsGameMenuOpen(), st.c_str(), g_shadowStats.runs,
                       g_tracked.size());
        } else {
            g_api->Log("devcmd unknown: %s", c.c_str());
        }
    }
    g_api->Log("devcmd done (%zu commands)", cmds.size());
}
#endif

// --- events ---
void OnFrame(const DK2ML_Event*, void*)
{
#ifdef DK2_DEV_TOOLS
    DevCommands();
    ShadowFrame();
#endif
    g_stats.maxRaysPerFrame = std::max(g_stats.maxRaysPerFrame, g_stats.raysThisFrame);
    g_stats.raysThisFrame = 0;
    if (!g_enabled && !g_tracked.empty()) {
        g_tracked.clear(); // switched off: corpses go back to their animated pose
    }
    if (!g_flinch && !g_stumble && !g_stagger && !g_flinchers.empty()) {
        g_flinchers.clear(); // the next pose update is the game's own
    }
    if (g_tracked.empty() && g_flinchers.empty() && g_lastHits.empty()) return;

    // One snapshot for cleanup only. Hooks still validate membership immediately before dereferencing.
    static std::vector<const void*> humans;
    humans.clear();
    const uint8_t* list = typeList.Address();
    for (void* n = LL_next(list); n && n != LL_head(list) && humans.size() < 10000; n = LL_next(n))
        humans.push_back(LL_owner(n));
    std::sort(humans.begin(), humans.end(), std::less<const void*>{});
    auto missing = [](const void* h) {
        return !std::binary_search(humans.begin(), humans.end(), h, std::less<const void*>{});
    };
    auto stale = [&](const auto& t) { return missing(t->human) || EC_animMgr(t->human) != t->animMgr; };
    g_tracked.erase(std::remove_if(g_tracked.begin(), g_tracked.end(), stale), g_tracked.end());
    g_flinchers.erase(std::remove_if(g_flinchers.begin(), g_flinchers.end(), stale), g_flinchers.end());
    const int now = GameTimeMs();
    for (auto it = g_lastHits.begin(); it != g_lastHits.end();) {
        const auto age = int64_t(now) - it->second.timeMs;
        if (age < 0 || age > 1000 || missing(it->first)) it = g_lastHits.erase(it);
        else ++it;
    }
    // Lowered in the menu: let fresh falls finish before freezing them.
    while (ActiveCount() > g_maxActive && FreezeOneSettled()) {}
}

void OnStateChanged(const DK2ML_Event* e, void*)
{
    g_api->Log("state %lld -> %lld (running=%lld) tracked=%zu", (long long)e->oldState, (long long)e->newState,
               (long long)StateRunning.Get(), g_tracked.size());
    if (e->newState == StateRunning.Get()) {
        g_inMission = true;
        g_needInventoryLog = true;
        ResetMission();
        ResetRagdolls("state -> running");
#ifdef DK2_DEV_TOOLS
        g_shadows.clear();
        g_shadowStats = {};
#endif
    } else if (e->oldState == StateRunning.Get()) {
        g_api->Log("mission over: hits=%d deaths=%d ragdolls started=%d failed=%d skipped=%d evicted=%d maxStepUs=%.0f "
                   "maxRaysPerFrame=%d humanRayCandidates=%d (human shapes near our rays, skipped) maxNeighbours=%d",
                   g_hits, g_deaths, g_stats.started, g_stats.failed, g_stats.skipped, g_stats.evicted, g_stats.maxUs,
                   g_stats.maxRaysPerFrame, g_humanRayCandidates, g_stats.maxNeighbours);
        g_api->Log("flinch stats: queued=%d applied hurtClip=%d fallback=%d dropped=%d noRig=%d stuns=%d ducks=%d "
                   "wallFrames=%d",
                   g_flinchStats.started, g_flinchStats.fromClip, g_flinchStats.fallback, g_flinchStats.dropped,
                   g_flinchStats.noRig, g_flinchStats.stuns, g_flinchStats.ducks, g_flinchStats.walls);
        g_inMission = false;
#ifdef DK2_DEV_TOOLS
        g_shadows.clear();
        g_api->Log("shadow stats: runs=%d slept=%d failed=%d timeout=%d (frozen at 8 s %d) lost=%d", g_shadowStats.runs, g_shadowStats.slept,
                   g_shadowStats.failed, g_shadowStats.timeout, g_shadowStats.frozen, g_shadowStats.lost);
#endif
        ResetMission();
        ResetRagdolls("state left running");
    }
}

void OnMapLoaded(const DK2ML_Event*, void*)
{
    ResetMission(); // the inventory log waits for STATE_CHANGED -> RUNNING (M1 criterion 2)
    ResetRagdolls("map loaded");
}

// --- init ---
// Layout invariants with no game constants (DESIGN §7). Guards against wrong duplicate layouts (Wine's dbghelp).
bool SanityOk()
{
    char forced[4] = {};
    if (GetEnvironmentVariableA("DK2_EUPHORIA_FORCE_SANITY_FAIL", forced, sizeof(forced)) && forced[0] == '1') {
        g_api->Log("sanity: forced failure (DK2_EUPHORIA_FORCE_SANITY_FAIL)");
        return false;
    }
    int node = static_cast<int>(NodeSize.Get()), mat = static_cast<int>(MatrixSize.Get());
    int a = Sk_attachments.Offset() - Sk_nodes.Offset();
    int b = Sk_skin.Offset() - Sk_invBind.Offset();
    int c = Sk_propR.Offset() - Sk_skin.Offset();
    bool ok = node > 0 && mat > 0 && Sk_nodes.Offset() % 8 == 0 && a % node == 0 && b % mat == 0 && c % mat == 0 &&
              a / node == b / mat && b / mat == c / mat && a / node >= 1 && a / node <= kMaxNodes &&
              mat == static_cast<int>(sizeof(Mat34)) && Vector3Size.Get() == sizeof(Vec3) &&
              NodeListSize.Get() == sizeof(ListMirror) && RaycastParamsSize.Get() <= 256 &&
              RaycastResultSize.Get() <= 256;
    g_api->Log("sanity: %s (nodes@%d N=%d/%d/%d node=%d mat=%d list=%u)", ok ? "ok" : "FAILED", Sk_nodes.Offset(),
               node ? a / node : -1, mat ? b / mat : -1, mat ? c / mat : -1, node, mat, NodeListSize.Get());
    if (!ok) {
        g_api->Log("sanity FAILED: layouts look wrong. On Linux/Proton run tools/proton-dbghelp.sh install "
                   "(Wine's dbghelp gives wrong layouts); otherwise report this log. Plugin disabled.");
        return false;
    }
    g_nodeCount = a / node;
    bool filter = RP_filter.Resolved() && E_template.Resolved() && HumanTemplateType.Resolved();
    g_api->Log("ray filter (skip humans): %s (pFilterCallback@%d m_pTemplate@%d)",
               filter ? "on" : "OFF (names missing): rays also hit living humans", RP_filter.Offset(), E_template.Offset());
    return true;
}

} // namespace

DK2ML_EXPORT int DK2ML_PluginInit(const DK2ML_API* api, const DK2ML_PluginInfo*)
{
    g_api = api;
    LoadSettings();
    if (!dk2ml::ResolveAll(api)) {
        api->Log("disabled: required names missing (listed above)");
        return 1;
    }
    if (!SanityOk()) {
        return 3;
    }

    struct H {
        const char* name;
        void* target;
        DK2ML_PreFn pre;
        DK2ML_PostFn post;
    } hooks[] = {
        {"Human_Client::Update", HumanUpdate.Address(), HumanUpdatePre, nullptr},
        {"KHM::CAnimationManager::UpdateTransforms", UpdateTransforms.Address(), UpdateTransformsPre,
         UpdateTransformsPost},
        {"Human_Client::TakeDamage", TakeDamage.Address(), TakeDamagePre, TakeDamagePost},
        {"Human_Client::Net_SerializeStateRead (Die)", NetStateRead.Address(), NetStateReadPre, NetStateReadPost},
    };
    for (const H& h : hooks) {
        bool ok = dk2ml::Hook(api, h.target, h.pre, h.post);
        api->Log("hook %s: %s", h.name, ok ? "ok" : "FAILED");
        if (!ok) {
            return 2;
        }
    }
    api->Log("M6 stumble: stunTime %s, DAMAGE_MELEE %s, m_isCrouched %s%s", D_stun.Resolved() ? "ok" : "MISSING",
             DmgMelee.Resolved() ? "ok" : "MISSING", H_crouched.Resolved() ? "ok" : "missing (anim name fallback)",
             D_stun.Resolved() && DmgMelee.Resolved() ? "" : ": stumble off");
    bool ok = dk2ml::On(api, DK2ML_EVENT_FRAME, OnFrame) && dk2ml::On(api, DK2ML_EVENT_STATE_CHANGED, OnStateChanged) &&
              dk2ml::On(api, DK2ML_EVENT_MAP_LOADED, OnMapLoaded);
    if (!ok) {
        api->Log("disabled: event subscription failed");
        return 2;
    }
    AddOptions();
    api->Log("Euphoria " DK2_MOD_VERSION " M45 adaptive=%d critLimpPercent=%d", int(g_adaptive), g_critLimpPercent);
    api->Log("ready: M7 stagger %d + M6 stumble %d (duck %.2f) + M3b flinch %d (strength %.2f, fallback %dms) + fix E + M4b clutch + M4a catchfall + M2c + M3a, game version %u, enabled %d, max simulating %d, hitImpulse "
             "%.2f, zones cns/torso/legs %.2f/%.2f/%.2f, softLimitK %.0f, catchFall %d, clutchChance %.2f, blastForce %.2f",
             g_stagger ? 1 : 0, g_stumble ? 1 : 0, g_duckChance, g_flinch ? 1 : 0, g_flinchStrength, g_flinchFallbackMs, api->GetGameVersion(), g_enabled ? 1 : 0, g_maxActive, g_hitImpulse, g_wCns, g_wTorso, g_wLegs, g_softLimitK,
             g_catchFall ? 1 : 0, g_clutchChance, g_blastForce);
    api->Log("advanced: linearDamping %.3f angularDamping %.3f friction %.2f/%.2f sleepThreshold %.4f bodyMassKg %.0f "
             "tone head/trunk/arms/legs %.2f/%.2f/%.2f/%.2f", g_adv.linDamp, g_adv.angDamp, g_adv.sFric, g_adv.dFric,
             g_adv.sleep, g_adv.mass, g_adv.tone[0], g_adv.tone[1], g_adv.tone[2], g_adv.tone[3]);
    api->Log("M8: residualTone %.2f residualEnd %.1f s shoulderK %.0f neutralK %.1f; M9 fenceChance %.2f", g_residualTone, g_residualEnd,
             g_shoulderK, g_neutralK, g_fenceChance);
    return 0;
}
