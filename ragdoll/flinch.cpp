#include "flinch.h"

#include <cmath>
#include <initializer_list>

namespace rd {
namespace {

constexpr float kDeg = 3.14159265f / 180;
constexpr float kE = 2.71828183f;
const Vec3 kUp{0, 1, 0};

Vec3 Normalized(Vec3 a)
{
    float l = Length(a);
    return l > 1e-6f ? a * (1 / l) : Vec3{};
}

// critically damped spring x'' = -w²x - 2wx', exact over h (any frame rate)
void SpringStep(Vec3& x, Vec3& v, float w, float h)
{
    float e = std::exp(-w * h);
    Vec3 a = v + x * w;
    Vec3 nx = (x + a * h) * e;
    Vec3 nv = (v - a * (w * h)) * e;
    x = nx;
    v = nv;
}

void Clamp(Vec3& x, Vec3& v, float maxAngle)
{
    float l = Length(x);
    if (l <= maxAngle || l < 1e-9f) {
        return;
    }
    Vec3 u = x * (1 / l);
    x = u * maxAngle;
    float out = Dot(v, u);
    if (out > 0) {
        v = v - u * out; // stop pushing further out
    }
}

Mat34 RotationVector(Vec3 r)
{
    float a = Length(r);
    return a < 1e-7f ? Mat34{} : RotationAxisAngle(r * (1 / a), a);
}

// rot about pivot p: x → R(x - p) + p
Mat34 About(const Mat34& R, Vec3 p)
{
    Mat34 o = R;
    Vec3 rp = TransformPoint(R, p);
    o.SetCol(3, p - rp);
    return o;
}

void Resolve(int i, const int* parent, const Mat34* in, const Mat34* rot, const bool* noInherit, Mat34* D,
             unsigned char* state)
{
    if (state[i] == 2) {
        return;
    }
    state[i] = 1;
    if (noInherit && noInherit[i]) {
        D[i] = Mat34{};
    } else {
        Mat34 own = About(rot[i], in[i].Translation());
        int p = parent[i];
        if (p >= 0 && state[p] != 1) { // state 1 = a cycle: treat as root (ValidateParents rules it out)
            Resolve(p, parent, in, rot, noInherit, D, state);
            D[i] = Mul(D[p], own);
        } else {
            D[i] = own;
        }
    }
    state[i] = 2;
}

} // namespace

void Flinch::Hit(Vec3 push, float severity, float duration, const FlinchParams& p)
{
    Vec3 d = Normalized({push.x, 0, push.z});
    float peak = std::fmin(p.bendDeg * severity * p.strength, p.maxBendDeg) * kDeg;
    if (peak <= 0 || Length(d) < 0.5f || !(duration > 0)) {
        return;
    }
    w_ = 9 / duration; // x(T)/peak = 9·e^-8 < 1%, head 6.75·e^-5.75 ≈ 2%: back under 1° at T even at the M7 peaks
    maxBend_ = p.maxBendDeg * kDeg;
    maxHead_ = p.maxHeadDeg * kDeg;
    hunch_ = p.hunchFrac;
    Vec3 bend = Cross(kUp, d);                    // rotates up toward d: the chest goes away from the shooter
    Vec3 twist = kUp * (p.twistFrac * -d.x);      // side hits turn the hit shoulder back (Dot(Cross(up, d), forward))
    v_ = v_ + (bend + twist) * (peak * w_ * kE);  // a kick v0 from rest peaks at v0 / (w e)
    float headPeak = std::fmin(peak * 0.8f, maxHead_);
    vh_ = vh_ + bend * (headPeak * 0.75f * w_ * kE);
    t_ = 0;
    dur_ = duration;
    active_ = true;
}

void Flinch::Step(float dt)
{
    if (!active_ || !(dt > 0)) {
        return;
    }
    SpringStep(x_, v_, w_, dt);
    SpringStep(xh_, vh_, 0.75f * w_, dt);
    Clamp(x_, v_, maxBend_);
    Clamp(xh_, vh_, maxHead_);
    peakBend_ = std::fmax(peakBend_, BendDeg());
    t_ += dt;
    if (t_ >= dur_ * 1.5f) {
        float peak = peakBend_;
        *this = Flinch{};
        peakBend_ = peak; // kept for the end-of-flinch log
    }
}

float Flinch::BendDeg() const { return Length(x_) / kDeg; }
float Flinch::HeadDeg() const { return Length(xh_) / kDeg; }

void Flinch::Apply(const FlinchRig& rig, const int* parent, int n, const Mat34* in, Mat34* out) const
{
    static Mat34 rot[256];
    static bool noInherit[256];
    if (n > 256 || n <= 0) {
        for (int i = 0; i < n; ++i) out[i] = in[i]; // too big for the scratch: untouched pose
        return;
    }
    for (int i = 0; i < n; ++i) {
        rot[i] = Mat34{};
        noInherit[i] = false;
    }
    auto set = [&](int b, Vec3 r) {
        if (b >= 0 && b < n) rot[b] = RotationVector(r);
    };
    set(rig.spine, x_ * 0.45f);
    set(rig.spine1, x_ * 0.55f);
    set(rig.head, xh_);
    if (rig.neck >= 0 && rig.neck < n) {
        float lift = hunch_ * Length(x_);
        for (int c : {rig.clavL, rig.clavR}) {
            if (c < 0 || c >= n) continue;
            Vec3 side = Normalized(in[c].Translation() - in[rig.neck].Translation());
            side = Normalized({side.x, 0, side.z});
            set(c, Normalized(Cross(side, kUp)) * lift); // rotates the side toward up: the shoulder lifts
        }
    }
    for (int t : {rig.thighL, rig.thighR}) {
        if (t >= 0 && t < n) noInherit[t] = true;
    }
    ApplyBoneRotations(parent, n, in, rot, noInherit, out);
}

void ApplyBoneRotations(const int* parent, int n, const Mat34* in, const Mat34* rot, const bool* noInherit, Mat34* out)
{
    static Mat34 D[256];
    unsigned char state[256] = {};
    if (n > 256) {
        for (int i = 0; i < n; ++i) out[i] = in[i]; // too big for the scratch: untouched pose
        return;
    }
    for (int i = 0; i < n; ++i) {
        Resolve(i, parent, in, rot, noInherit, D, state);
    }
    for (int i = 0; i < n; ++i) {
        out[i] = Mul(D[i], in[i]);
    }
}

} // namespace rd
