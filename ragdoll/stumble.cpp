#include "stumble.h"

#include <algorithm>
#include <cmath>

#include "flinch.h" // ApplyBoneRotations

namespace rd {
namespace {

constexpr float kDeg = 3.14159265f / 180;
const Vec3 kUp{0, 1, 0};

Vec3 Normalized(Vec3 a)
{
    float l = Length(a);
    return l > 1e-6f ? a * (1 / l) : Vec3{};
}

float Smooth(float e0, float e1, float x) // smoothstep
{
    if (e1 <= e0) return x >= e1 ? 1.0f : 0.0f;
    float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3 - 2 * t);
}

Vec3 ClampLen(Vec3 v, float max)
{
    float l = Length(v);
    return l > max ? v * (max / l) : v;
}

Mat34 RotationVector(Vec3 r)
{
    float a = Length(r);
    return a < 1e-7f ? Mat34{} : RotationAxisAngle(r * (1 / a), a);
}

Mat34 ShortestArc(Vec3 from, Vec3 to)
{
    Vec3 f = Normalized(from), t = Normalized(to);
    Vec3 axis = Cross(f, t);
    float s = Length(axis), c = Dot(f, t);
    if (s < 1e-7f) {
        if (c > 0) return Mat34{};
        axis = std::fabs(f.x) < 0.9f ? Cross(f, Vec3{1, 0, 0}) : Cross(f, Vec3{0, 1, 0});
        s = Length(axis);
        if (s < 1e-7f) return Mat34{};
    }
    return RotationAxisAngle(axis * (1 / s), std::atan2(s, c));
}

Mat34 Transposed(const Mat34& r) // rotation only
{
    Mat34 o;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) o.m[i][j] = r.m[j][i];
    return o;
}

Vec3 RotateVec(const Mat34& r, Vec3 v) { return TransformPoint(r, v) - r.Translation(); }

struct Rng { // tiny deterministic LCG: variety per stun, reproducible in tests
    unsigned s;
    float Next()
    {
        s = s * 1664525u + 1013904223u;
        return float((s >> 8) & 0xffffff) / float(0x1000000);
    }
};

} // namespace

void TwoBoneIK(Vec3 a, Vec3 b, Vec3 c, Vec3 target, Vec3 bendHint, Mat34* rootRot, Mat34* midRot)
{
    *rootRot = Mat34{};
    *midRot = Mat34{};
    float L1 = Length(b - a), L2 = Length(c - b);
    Vec3 tv = target - a;
    float D = Length(tv);
    if (L1 < 1e-5f || L2 < 1e-5f || D < 1e-5f) {
        return;
    }
    Vec3 u = tv * (1 / D);
    D = std::clamp(D, std::fabs(L1 - L2) + 1e-4f, L1 + L2 - 1e-4f);
    Vec3 v = Normalized(bendHint - u * Dot(bendHint, u));
    if (Length(v) < 0.5f) {
        v = Normalized(std::fabs(u.x) < 0.9f ? Cross(u, Vec3{1, 0, 0}) : Cross(u, Vec3{0, 1, 0}));
    }
    float cosA = std::clamp((L1 * L1 + D * D - L2 * L2) / (2 * L1 * D), -1.0f, 1.0f);
    float sinA = std::sqrt(std::max(0.0f, 1 - cosA * cosA));
    Vec3 b2 = a + u * (L1 * cosA) + v * (L1 * sinA);
    Vec3 c2 = a + u * D;
    *rootRot = ShortestArc(b - a, b2 - a);
    *midRot = ShortestArc(c - b, RotateVec(Transposed(*rootRot), c2 - b2)); // in the root's pre-rotation frame
}

namespace {

constexpr float kTwoPi = 6.2831853f;
constexpr float kReach = 0.3f; // m: the body stays this close (horizontally) to every planted foot

// critically damped spring x'' = -w²x - 2wx', exact over h (as rd::Flinch)
void SpringStep(Vec3& x, Vec3& v, float w, float h)
{
    float e = std::exp(-w * h);
    Vec3 a = v + x * w;
    Vec3 nx = (x + a * h) * e;
    Vec3 nv = (v - a * (w * h)) * e;
    x = nx;
    v = nv;
}

Vec3 Flat(Vec3 a) { return {a.x, 0, a.z}; }

} // namespace

void Stumble::Start(Vec3 away, float T, bool crouched, unsigned seed, const StumbleParams& p)
{
    if (!(p.strength > 0) || !(T > 0.15f)) {
        return;
    }
    if (!active_) {
        *this = Stumble{};
    } // else: hit motion keeps running under the daze
    Rng rng{seed * 2654435761u + 12345u};
    strength_ = std::min(p.strength, 2.0f);
    stun_ = true;
    t_ = 0;
    T_ = T;
    away_ = Normalized(Flat(away));
    if (Length(away_) < 0.5f) away_ = {0, 0, -1}; // blast straight overhead: recoil backward
    duck_ = crouched || rng.Next() < p.duckChance;
    duckDepth_ = crouched ? 0.0f : std::min((0.22f + 0.1f * rng.Next()) * strength_, kMaxDuck);
    amp_ = (duck_ ? 0.04f : 0.2f * std::min(1.0f, T / 2)) * strength_;
    for (float& ph : phase_) ph = kTwoPi * rng.Next();
    V_ = V_ + away_ * ((duck_ ? 0.4f : 0.8f) * strength_); // the blast's kick
    active_ = true;
}

bool Stumble::Extend(float T)
{
    if (!stun_ || t_ >= 0.5f * T_ || !(t_ + T > T_)) {
        return false;
    }
    T_ = t_ + T;
    return true;
}

void Stumble::Push(Vec3 dir, float severity, float strength, MotionProfile profile)
{
    Vec3 d = Normalized(Flat(dir));
    if (!(strength > 0) || !(severity > 0) || Length(d) < 0.5f) {
        return;
    }
    if (!active_) {
        *this = Stumble{};
        active_ = true;
    }
    float k = severity * std::min(strength, 2.0f);
    if (profile.adaptive) {
        pace_ = profile.pace;
        k *= (1 + 0.2f * fatigue_) / profile.strength;
        fatigue_ = std::min(1.0f, fatigue_ + 0.3f * severity);
    }
    // pushes stack (DESIGN M7): a quick shove (~0.2 m · severity, damped at 6/s) and 12° of lean each
    V_ = ClampLen(V_ + d * (1.2f * k), 2.0f);
    Lt_ = ClampLen(Lt_ + Cross(kUp, d) * (12 * kDeg * k), 30 * kDeg);
    hold_ = 0;
}

void Stumble::Remap(const Mat34& r)
{
    if (!active_) return;
    auto f = [&](Vec3& v) { // horizontal part turns, height stays
        float y = v.y;
        v = Flat(RotateVec(r, Flat(v)));
        v.y = y;
    };
    for (Vec3* v : {&P_, &V_, &S_, &away_, &Lt_, &L_, &Lv_}) f(*v);
    for (Foot& ft : foot_)
        for (Vec3* v : {&ft.pos, &ft.from, &ft.to}) f(*v);
}

float Stumble::Weight() const { return stun_ ? 1 - Smooth(0.86f * T_, 0.98f * T_, t_) : 1.0f; }

float Stumble::Daze() const { return stun_ ? Smooth(0, 0.3f, t_) * (1 - Smooth(0.55f * T_, 0.75f * T_, t_)) : 0.0f; }

Vec3 Stumble::Goal() const
{
    if (!stun_ || duck_) {
        return {};
    }
    Vec3 lat = Cross(kUp, away_);
    float rec = (t_ / 0.35f) * std::exp(1 - t_ / 0.35f); // pushed out by the blast, peaks at 0.35 s
    Vec3 g = away_ * (0.12f * strength_ * rec) +
             (lat * std::sin(kTwoPi * 0.37f * t_ + phase_[0]) + away_ * (0.7f * std::sin(kTwoPi * 0.53f * t_ + phase_[1]))) * amp_;
    return g * Daze();
}

void Stumble::Step(float dt)
{
    if (!active_ || !(dt > 0)) {
        return;
    }
    int n = std::max(1, int(std::ceil(dt * 120))); // ≤ 1/120 s substeps: the same motion at any frame rate
    for (int i = 0; i < n && active_; ++i) {
        Substep(dt / n);
    }
    limit_ = kMaxBody;
}

void Stumble::Substep(float h)
{
    clock_ += h;
    if (stun_) {
        t_ += h;
        if (t_ >= T_) {
            float peak = peak_;
            int steps = stepCount_;
            *this = Stumble{}; // every offset is faded to 0 by 0.98 T (DESIGN: seamless hand-back)
            peak_ = peak;      // kept for the end log
            stepCount_ = steps;
            return;
        }
    }
    const Vec3 G = Goal();
    hold_ += h;
    if (fatigue_ > 0) fatigue_ *= std::exp(-1.4f * h);
    if (!stun_ && hold_ < 0.5f) { // shoved: the push dies out where it got them (stacking hits walk them back)
        V_ = V_ * std::exp(-6 * h);
        P_ = Flat(P_ + V_ * h);
    } else { // springs back (by then the shove has decayed to 5%: no velocity jump)
        Vec3 x = P_ - G;
        SpringStep(x, V_, stun_ ? 3.0f : 2.5f / (pace_ + 0.3f * fatigue_), h);
        P_ = Flat(G + x);
    }
    if (hold_ > 0.4f) Lt_ = Lt_ * std::exp(-2.5f * h); // the stacked lean recovers once the hits stop
    Vec3 lx = L_ - Lt_;
    SpringStep(lx, Lv_, 14, h); // follows its target in ~0.15 s: no pop on a hit
    L_ = Lt_ + lx;
    V_ = Flat(V_);
    for (Foot& f : foot_) { // the body stays over the planted feet
        if (f.stepping) continue;
        Vec3 d = P_ - Flat(f.pos);
        float dl = Length(d);
        if (dl > kReach) {
            Vec3 u = d * (1 / dl);
            P_ = Flat(f.pos) + u * kReach;
            float o = Dot(V_, u);
            if (o > 0) V_ = V_ - u * o;
        }
    }
    // a wall (Limit) wins over the reach (the pelvis drop keeps a far planted foot reachable until it steps): pull
    // back gently; the hard bound: clamp
    float l = Length(P_), lim = std::min(kMaxBody, limit_);
    if (l > lim) {
        Vec3 u = P_ * (1 / l);
        P_ = u * (l - std::min(l - lim, 1.5f * h));
        float o = Dot(V_, u);
        if (o > 0) V_ = V_ - u * o;
    }
    P_ = ClampLen(P_, kMaxBody);
    S_ = S_ + (V_ - S_) * (1 - std::exp(-6 * h));
    flail_ += (Smooth(8 * kDeg, 22 * kDeg, Length(L_)) - flail_) * (1 - std::exp(-4 * h)); // ~0.25 s: no flung-arm pop
    peak_ = std::max(peak_, Length(P_));
    // swing the stepping foot
    for (Foot& f : foot_) {
        if (!f.stepping) continue;
        float k = (clock_ - f.t0) / f.dur;
        if (k >= 1) {
            f.pos = f.to;
            f.stepping = false;
            lastStepEnd_ = clock_;
        } else {
            float e = Smooth(0, 1, k), lift = 0.05f + 0.15f * Length(f.to - f.from);
            f.pos = f.from + (f.to - f.from) * e + kUp * (lift * std::sin(3.14159265f * k));
        }
    }
    // a new step: the foot farthest from under the body, once it's > 9 cm off (or any offset once settled)
    if (!foot_[0].stepping && !foot_[1].stepping && clock_ - lastStepEnd_ >= 0.02f) {
        bool moving = Length(V_) > 0.08f || Length(P_ - G) > 0.03f || Daze() > 0.05f;
        float err = moving ? 0.09f : 0.004f;
        int best = -1;
        for (int s = 0; s < 2; ++s) {
            float e = Length(Flat(foot_[s].pos) - (moving ? P_ : G));
            if (e > err) {
                err = e;
                best = s;
            }
        }
        if (best >= 0) {
            Foot& f = foot_[best];
            // settling, or a hit stagger springing back: straight to where the body comes to rest
            // (never > 0.25 m from the body: landing out of reach would yank it)
            Vec3 to = !moving                           ? G
                      : !stun_ && Dot(V_, P_ - G) < 0 ? P_ + ClampLen(G - P_, 0.25f)
                                                        : ClampLen(P_ + ClampLen(V_ * 0.25f, 0.18f), kMaxFoot);
            float dist = Length(to - f.pos);
            f.from = f.pos;
            f.to = to;
            f.t0 = clock_;
            f.dur = std::clamp(0.16f + 0.35f * dist, 0.16f, 0.3f) * (stun_ ? 1.15f : pace_);
            f.stepping = true;
            ++stepCount_;
        }
    }
    if (!stun_ && Length(P_) < 0.005f && Length(V_) < 0.01f && Length(S_) < 0.01f && flail_ < 0.01f && Length(L_) < 0.004f &&
        Length(Lv_) < 0.01f && !foot_[0].stepping &&
        !foot_[1].stepping && Length(foot_[0].pos) < 0.01f && Length(foot_[1].pos) < 0.01f) {
        float peak = peak_;
        int steps = stepCount_;
        *this = Stumble{}; // settled: within 1 cm of the game pose
        peak_ = peak;      // kept for the end log
        stepCount_ = steps;
    }
}

// the smoothed flail, and 0 near no lean (the target follows the lean's direction: it would flip)
float Stumble::FlailWeight() const { return std::min(flail_, Smooth(4 * kDeg, 10 * kDeg, Length(L_))); }

float Stumble::HandWeight() const
{
    if (!active_) return 0;
    float daze = stun_ ? Smooth(0.08f, 0.45f, t_) * (1 - Smooth(0.6f * T_, std::min(0.6f * T_ + 0.4f, 0.85f * T_), t_)) : 0;
    float flail = FlailWeight() * Weight(); // balance as the stagger speeds up
    return std::max(daze, flail);
}

Vec3 Stumble::LeanVector() const
{
    if (!active_) return {};
    Vec3 r = Cross(kUp, S_) * (26 * kDeg) + L_; // along the stagger (26° per m/s) plus the stacked hit lean
    if (stun_) {
        float s1 = std::min(strength_, 1.0f), e = Daze();
        const float w = 1 / 0.15f; // blast recoil peaks at 0.15 s
        r = r + Cross(kUp, away_) * (18 * kDeg * strength_ * (w * t_) * std::exp(1 - w * t_));
        float th = kTwoPi * 0.7f * t_ + phase_[2];
        r = r + Cross(kUp, Vec3{std::cos(th), 0, std::sin(th)}) * (12 * kDeg * s1 * e); // dazed sway
        r = r + Vec3{1, 0, 0} * ((duck_ ? 30 : 10) * kDeg * s1 * e);                     // hunched forward
    }
    return ClampLen(r, 40 * kDeg);
}

float Stumble::LeanDeg() const { return Length(LeanVector() * Weight()) / kDeg; }

void Stumble::Apply(const StumbleRig& rig, const int* parent, int n, const Mat34* in, Mat34* out) const
{
    static Mat34 moved[256], leaned[256], rot[256];
    static bool noInherit[256];
    if (n <= 0 || n > 256 || !active_) {
        for (int i = 0; i < n; ++i) out[i] = in[i];
        return;
    }
    auto ok = [&](int b) { return b >= 0 && b < n; };
    bool legs = true; // without both full legs the body can't move: moving it would move the feet
    for (int s = 0; s < 2; ++s) legs = legs && ok(rig.thigh[s]) && ok(rig.calf[s]) && ok(rig.foot[s]);
    const float W = Weight(), e = Daze() * W;
    const Vec3 B = legs ? BodyOffset() : Vec3{};
    // 0. the whole body over its offset, down as far as the stance needs (planted feet stay reachable) or the daze
    Vec3 ft[2] = {};
    float drop = 0;
    if (legs) {
        drop = stun_ ? (duck_ ? duckDepth_ : 0.05f * strength_) * e : 0.0f;
        for (int s = 0; s < 2; ++s) {
            ft[s] = in[rig.foot[s]].Translation() + FootOffset(s);
            Vec3 hip0 = in[rig.thigh[s]].Translation(), hip = hip0 + B;
            float L = Length(in[rig.calf[s]].Translation() - hip0) + Length(in[rig.foot[s]].Translation() - in[rig.calf[s]].Translation());
            L = std::max(0.985f * L, Length(in[rig.foot[s]].Translation() - hip0)); // never straighter than the game's pose needs
            float hz = std::hypot(hip.x - ft[s].x, hip.z - ft[s].z);
            float need = hz < L ? hip.y - (ft[s].y + std::sqrt(L * L - hz * hz)) : kMaxDuck;
            drop = std::max(drop, need);
        }
        drop = std::clamp(drop, 0.0f, kMaxDuck);
    }
    const Vec3 P{B.x, -drop, B.z};
    for (int i = 0; i < n; ++i) {
        moved[i] = in[i];
        moved[i].SetCol(3, in[i].Translation() + P);
    }
    // 1. torso lean and the dazed head; the legs don't inherit the spine (Biped hangs the thighs under it, LOG M3b)
    for (int i = 0; i < n; ++i) {
        rot[i] = Mat34{};
        noInherit[i] = false;
    }
    Vec3 lean = LeanVector() * W;
    if (ok(rig.spine)) rot[rig.spine] = RotationVector(lean * 0.45f);
    if (ok(rig.spine1)) rot[rig.spine1] = RotationVector(lean * 0.55f);
    float s1 = std::min(strength_, 1.0f);
    float yaw = 25 * kDeg * s1 * e * std::sin(kTwoPi * 0.45f * t_ + phase_[3]);
    if (ok(rig.head) && stun_)
        rot[rig.head] = RotationVector(kUp * yaw + Vec3{0, 0, 1} * (15 * kDeg * s1 * e * std::sin(kTwoPi * 0.6f * t_ + phase_[1])) +
                                       Vec3{1, 0, 0} * (12 * kDeg * s1 * e)); // lolling: turn, roll, chin down
    for (int s = 0; s < 2; ++s)
        if (ok(rig.thigh[s])) noInherit[rig.thigh[s]] = true;
    ApplyBoneRotations(parent, n, moved, rot, noInherit, leaned);
    // 2. leg IK to the planted / stepping foot targets, left hand to the eyes or flailing
    for (int i = 0; i < n; ++i) rot[i] = Mat34{};
    // stable bend side for a limb: its mid joint's offset from the root→end line in the game's pose, biased toward a
    // default so a straight limb still has one
    auto pole = [&](int a, int b, int c, Vec3 bias) {
        Vec3 pa = in[a].Translation(), pb = in[b].Translation(), pc = in[c].Translation();
        Vec3 line = Normalized(pc - pa);
        Vec3 off = (pb - pa) - line * Dot(pb - pa, line);
        return off + bias * 0.02f;
    };
    for (int s = 0; legs && s < 2; ++s) {
        Mat34 r1, r2;
        TwoBoneIK(leaned[rig.thigh[s]].Translation(), leaned[rig.calf[s]].Translation(),
                  leaned[rig.foot[s]].Translation(), ft[s], pole(rig.thigh[s], rig.calf[s], rig.foot[s], {0, 0, 1}),
                  &r1, &r2); // knees bend forward
        rot[rig.thigh[s]] = r1;
        rot[rig.calf[s]] = r2;
        rot[rig.foot[s]] = Transposed(Mul(r1, r2)); // the foot keeps its orientation (flat while planted)
    }
    float hw = HandWeight();
    if (hw > 0 && ok(rig.upperArmL) && ok(rig.forearmL) && ok(rig.handL) && ok(rig.head)) {
        float daze = stun_ ? Smooth(0.08f, 0.45f, t_) * (1 - Smooth(0.6f * T_, std::min(0.6f * T_ + 0.4f, 0.85f * T_), t_)) : 0;
        float flail = FlailWeight() * W;
        Vec3 head = leaned[rig.head].Translation(), shoulder = leaned[rig.upperArmL].Translation();
        Vec3 fwd = RotateVec(RotationAxisAngle(kUp, yaw), {0, 0, 1});
        Vec3 eyes = head + fwd * 0.11f + Vec3{0, -0.02f, 0};
        // dazed: from the eyes to flailing out and back (0.4 Hz from 0.9 s), the hand waving
        Vec3 wave = shoulder + Vec3{0.38f, 0.05f + 0.12f * std::sin(kTwoPi * 1.1f * t_ + phase_[0]),
                                    0.1f + 0.1f * std::sin(kTwoPi * 0.8f * t_ + phase_[2])};
        float m = stun_ && !duck_ ? 0.5f - 0.5f * std::cos(kTwoPi * 0.4f * std::max(0.0f, t_ - 0.9f)) : 0.0f;
        Vec3 dazeT = eyes + (wave - eyes) * m;
        // staggering: out to the side and toward the shooter, for balance
        // (always ≥ 25 cm out to the side: a push to the left put it on the shoulder and the IK flipped)
        Vec3 out = Vec3{0.3f, -0.05f, 0} - Normalized(Cross(L_, kUp)) * 0.28f; // Cross(L, up) = the push direction
        out.x = std::max(out.x, 0.25f);
        Vec3 hitT = shoulder + out;
        Vec3 target = (dazeT * daze + hitT * flail) * (1 / std::max(daze + flail, 1e-6f));
        Vec3 hand = leaned[rig.handL].Translation();
        handTarget_ = hand + (target - hand) * hw;
        Mat34 r1, r2;
        // elbow hint, blended like the target: to the eyes out and forward (about perpendicular to both a hanging
        // arm and shoulder → face; out-and-down flipped the elbow 0.24 m); flung out, down and back (out-and-forward
        // is nearly along shoulder → flung hand, where the projection degenerates and flips)
        float wEyes = daze * (1 - m), wOut = daze * m + flail;
        // ... and back to the game's own elbow side as the weight fades, so the arm lands on the game pose (with a
        // fixed hint the elbow ended 2 cm off at weight ~0)
        Vec3 want = Normalized(Vec3{0.6f, 0, 0.8f} * wEyes + Vec3{0, -0.53f, -0.85f} * wOut);
        Vec3 own = Normalized(pole(rig.upperArmL, rig.forearmL, rig.handL, want));
        Vec3 hint = Normalized(own * (1 - hw) + want * hw);
        TwoBoneIK(shoulder, leaned[rig.forearmL].Translation(), hand, handTarget_, hint, &r1, &r2);
        rot[rig.upperArmL] = r1;
        rot[rig.forearmL] = r2;
    }
    ApplyBoneRotations(parent, n, leaned, rot, nullptr, out);
}

} // namespace rd
