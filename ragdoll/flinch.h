// M3b FLINCH (DESIGN §9 M3b): an additive, spring-damped jolt of a living human's upper body on a non-lethal hit.
// Not a ragdoll: no collision, no solver. The game's animation stays the base pose; this rotates a few bones about
// their own joints in model space (Y up, Z forward, X left: the space of sSkeletonNode::matGlobal) and carries every
// child along, so the weapon and hands follow.
#pragma once
#include "rdmath.h"

namespace rd {

struct FlinchParams {
    float bendDeg = 24;    // spine bend at severity 1 (before strength; M7: 14 → 24, user: "not noticeable")
    float maxBendDeg = 35; // DESIGN clamp: spine bend (M7: 25 → 35)
    float maxHeadDeg = 22; // DESIGN clamp: head lag on top of the spine (M7: 15 → 22)
    float twistFrac = 0.4f; // side hits: twist (about up) as a share of the bend
    float hunchFrac = 0.35f; // shoulders lift as a share of the bend
    float strength = 1;     // menu slider; 0 = off
};

// Bones the flinch moves, as node indices (-1 = missing: skipped). Thighs never inherit the spine's rotation, in
// case the rig hangs them under the spine (Biped can).
struct FlinchRig {
    int spine = -1, spine1 = -1, neck = -1, head = -1, clavL = -1, clavR = -1;
    int thighL = -1, thighR = -1;
};

class Flinch {
public:
    // push: shooter → target, model space (only its horizontal part is used). duration: seconds until the jolt is
    // back under 1° (the game's hurt clip, DESIGN M3b). Hits during a flinch add up, within the clamps.
    void Hit(Vec3 push, float severity, float duration, const FlinchParams& p);
    void Step(float dt);
    bool Active() const { return active_; }
    float BendDeg() const;  // spine bend now, degrees
    float HeadDeg() const;  // head lag on top of the spine now, degrees
    float PeakBendDeg() const { return peakBend_; }

    // out = in with the flinch applied. parent: node parents (kRootParent = -1 for roots), n ≤ 256.
    void Apply(const FlinchRig& rig, const int* parent, int n, const Mat34* in, Mat34* out) const;

private:
    Vec3 x_, v_;   // spine: rotation vector (axis · angle, rad) and its rate
    Vec3 xh_, vh_; // head lag
    float w_ = 0;  // spring rate of the spine (1/s); the head's is 0.75 w_
    float maxBend_ = 0, maxHead_ = 0, hunch_ = 0;
    float peakBend_ = 0;
    float t_ = 0, dur_ = 0; // time since the last hit; its duration
    bool active_ = false;
};

// out[i] = D[i] · in[i], with D[i] = D[parent] · (rot[i] about in[i]'s origin). noInherit[i] → D[i] = identity.
// rot[i]: rotation only (identity = untouched). Parents need not come before children. n ≤ 256.
void ApplyBoneRotations(const int* parent, int n, const Mat34* in, const Mat34* rot, const bool* noInherit, Mat34* out);

} // namespace rd
