// M6/M7 STUMBLE (DESIGN §9 M7): a cosmetic stagger of a living human, layered on the game's animated pose like M3b
// (no ragdoll, no collision, re-applied to the fresh pose every frame). Two inputs drive one body-offset spring with
// procedural steps: hits push the body (pushes stack: fast fire walks them back), and a grenade stun dazes it (a
// wander, head lolling, the free hand to the eyes and flailing) for exactly the game's stun length. Model space:
// Y up, Z forward, X left. The game's position never changes; every offset returns to 0 before the entry ends.
#pragma once
#include "rdmath.h"
#include "profile.h"

namespace rd {

struct StumbleParams {
    float duckChance = 0.35f; // share of standing stuns that duck instead of staggering (user 2026-11-26: varied)
    float strength = 1;       // scales the whole stun reaction; 0 = off
};

// Node indices (-1 = missing). The legs must be complete for any body motion and the left arm for the hand.
struct StumbleRig {
    int spine = -1, spine1 = -1, head = -1;
    int thigh[2] = {-1, -1}, calf[2] = {-1, -1}, foot[2] = {-1, -1}; // 0 = left, 1 = right
    int upperArmL = -1, forearmL = -1, handL = -1;
};

class Stumble {
public:
    static constexpr float kMaxBody = 0.5f, kMaxFoot = 0.6f, kMaxDuck = 0.35f; // DESIGN bounds (m)

    // Stun daze. away: blast → human (horizontal part used). T: the game's stun length (s). crouched: the game already
    // shows the human crouched (always ducks, no extra drop). seed: variety per stun. Keeps any hit motion running.
    void Start(Vec3 away, float T, bool crouched, unsigned seed, const StumbleParams& p);
    // A new stun while one runs: stretches T if t < 0.5 T (every envelope still on its plateau), else ignored.
    bool Extend(float T);
    // A hit: dir = shooter → target (horizontal part used). Pushes stack.
    void Push(Vec3 dir, float severity, float strength, MotionProfile profile = {});
    float Fatigue() const { return fatigue_; }
    // This frame only: keep the body offset within maxBody (a wall behind them). Call before Step.
    void Limit(float maxBody) { limit_ = maxBody < 0 ? 0 : maxBody; }
    // The entity turned: r = inverse(model now) · model before (rotation only). Re-expresses the offsets so the
    // body and planted feet stay put in the world instead of swinging with the turn (reviewer M7).
    void Remap(const Mat34& r);
    void Step(float dt);

    bool Active() const { return active_; }
    bool Stunned() const { return stun_; }
    bool Ducking() const { return stun_ && duck_; }
    int Steps() const { return stepCount_; } // steps taken since it became active
    float PeakOffset() const { return peak_; }
    float Weight() const; // 1, or the end-of-stun fade to 0

    // offsets now (model space, Weight applied)
    Vec3 BodyOffset() const { return P_ * Weight(); }
    Vec3 BodyVelocity() const { return V_; }
    Vec3 FootOffset(int side) const { return foot_[side].pos * Weight(); }
    bool FootPlanted(int side) const { return !foot_[side].stepping; }
    float HandWeight() const;
    float LeanDeg() const;
    Vec3 HandTarget() const { return handTarget_; } // where the last Apply aimed the left hand (tests)

    // out = in with the stumble applied; parent as in rd::Flinch::Apply. n ≤ 256.
    void Apply(const StumbleRig& rig, const int* parent, int n, const Mat34* in, Mat34* out) const;

private:
    struct Foot {
        Vec3 pos{}, from{}, to{};
        float t0 = 0, dur = 0;
        bool stepping = false;
    };
    Foot foot_[2];
    Vec3 P_{}, V_{}, S_{}; // body offset, its velocity, the smoothed velocity (lean, flail)
    float flail_ = 0;      // the balance-flail weight, smoothed (a shotgun's pellets push in one frame)
    float fatigue_ = 0, pace_ = 1;
    float hold_ = 1e3f;    // s since the last hit: pushed bodies hold their ground 0.5 s before springing back
    Vec3 Lt_{}, L_{}, Lv_{}; // stacked lean from hits (rotation vector): its target, value and rate
    Vec3 away_{0, 0, -1};
    float clock_ = 0, lastStepEnd_ = -1;
    float t_ = 0, T_ = 0; // stun time and length
    float amp_ = 0, strength_ = 0, duckDepth_ = 0, phase_[4] = {};
    float limit_ = kMaxBody, peak_ = 0;
    int stepCount_ = 0;
    bool stun_ = false, duck_ = false, active_ = false;
    mutable Vec3 handTarget_{};

    float Daze() const;  // stun envelope: 0 → 1 by 0.3 s, back to 0 over 0.55-0.75 T
    Vec3 Goal() const;   // where the body is drawn to (stun wander; 0 otherwise)
    void Substep(float h);
    Vec3 LeanVector() const; // torso rotation vector (rad), before Weight
    float FlailWeight() const;
};

// Two-bone IK in model space for the chain a (root joint) → b (mid joint) → c (end). Returns rotations for the root
// and mid bones as rd::ApplyBoneRotations expects them (each about its own joint, mid in the root's pre-rotation
// frame), so that the end lands on `target` (or as close as the bone lengths allow). bendHint: the side the mid
// joint bends toward; always used (projected off the root→target line), so pass a stable one: a per-frame
// projection of a nearly straight limb flips sign (reviewer M6: knees popping 0.36 m).
void TwoBoneIK(Vec3 a, Vec3 b, Vec3 c, Vec3 target, Vec3 bendHint, Mat34* rootRot, Mat34* midRot);

} // namespace rd
