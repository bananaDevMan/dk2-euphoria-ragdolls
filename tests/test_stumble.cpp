// Plain-assert tests for ragdoll/stumble.h (DESIGN M6 offline acceptance). Run by ctest (host build).
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "skeleton.h"
#include "flinch.h"
#include "stumble.h"

using namespace rd;

namespace {

// model space: Y up, Z forward, X left; thighs under the spine, as in the game's Biped (LOG M3b)
enum { Root, Spine, Spine1, Neck, Head, ClavL, UpperArmL, ForearmL, HandL, ThighL, CalfL, FootL, ToeL, ThighR, CalfR,
       FootR, ToeR, N };
const int kParent[N] = {kRootParent, Root,  Spine,  Spine1, Neck,  Neck,   ClavL,  UpperArmL, ForearmL,
                        Spine,       ThighL, CalfL, FootL,  Spine, ThighR, CalfR, FootR};
const Vec3 kPos[N] = {{0, 1.0f, 0},        {0, 1.05f, 0},       {0, 1.3f, 0},       {0, 1.5f, 0},
                      {0, 1.6f, 0},        {0.05f, 1.48f, 0},   {0.18f, 1.45f, 0},  {0.21f, 1.18f, 0.03f},
                      {0.23f, 0.93f, 0.08f}, {0.1f, 0.95f, 0},  {0.1f, 0.52f, 0.03f}, {0.1f, 0.08f, 0},
                      {0.1f, 0.0f, 0.12f}, {-0.1f, 0.95f, 0},   {-0.1f, 0.52f, 0.03f}, {-0.1f, 0.08f, 0},
                      {-0.1f, 0.0f, 0.12f}};

StumbleRig Rig()
{
    StumbleRig r;
    r.spine = Spine; r.spine1 = Spine1; r.head = Head;
    r.thigh[0] = ThighL; r.calf[0] = CalfL; r.foot[0] = FootL;
    r.thigh[1] = ThighR; r.calf[1] = CalfR; r.foot[1] = FootR;
    r.upperArmL = UpperArmL; r.forearmL = ForearmL; r.handL = HandL;
    return r;
}

void Pose(Mat34* m)
{
    for (int i = 0; i < N; ++i) {
        m[i] = Mat34{};
        m[i].SetCol(3, kPos[i]);
    }
}

float Dist(Vec3 a, Vec3 b) { return Length(a - b); }

} // namespace

int main()
{
    Mat34 in[N], out[N];
    Pose(in);

    // TwoBoneIK lands the end on a reachable target and keeps bone lengths
    {
        Vec3 a = kPos[ThighL], b = kPos[CalfL], c = kPos[FootL], t = c + Vec3{0.1f, 0.15f, 0.05f};
        Mat34 r1, r2, rot[3];
        TwoBoneIK(a, b, c, t, {0, 0, 1}, &r1, &r2);
        int parent[3] = {kRootParent, 0, 1};
        Mat34 chain[3], res[3];
        for (int i = 0; i < 3; ++i) chain[i] = Mat34{};
        chain[0].SetCol(3, a); chain[1].SetCol(3, b); chain[2].SetCol(3, c);
        rot[0] = r1; rot[1] = r2; rot[2] = Mat34{};
        rd::ApplyBoneRotations(parent, 3, chain, rot, nullptr, res);
        assert(Dist(res[2].Translation(), t) < 1e-3f);
        assert(std::fabs(Dist(res[0].Translation(), res[1].Translation()) - Dist(a, b)) < 1e-4f);
    }

    // Per-frame invariants for any run (DESIGN M7): bounds, planted feet don't move and the IK'd foot is where the
    // plan says, the hand reaches its target at full weight, no pops at 144 fps.
    struct Frame {
        Mat34 prev[N];
        Vec3 lastFoot[2];
        bool first = true;
    };
    auto check = [&](Stumble& s, Frame& fr, float fps, const char* what) {
        s.Apply(Rig(), kParent, N, in, out);
        Vec3 B = s.BodyOffset();
        assert(std::hypot(B.x, B.z) <= Stumble::kMaxBody + 1e-4f);
        assert(in[Root].Translation().y - out[Root].Translation().y <= Stumble::kMaxDuck + 1e-4f);
        for (int f = 0; f < 2; ++f) {
            Vec3 off = s.FootOffset(f);
            assert(std::hypot(off.x, off.z) <= Stumble::kMaxFoot + 1e-4f);
            int node = f == 0 ? FootL : FootR;
            assert(Dist(out[node].Translation(), in[node].Translation() + off) < 0.01f); // reachable: the pelvis drops
            if (!fr.first && s.FootPlanted(f) && s.Weight() == 1 && s.Active())
                assert(Dist(off, fr.lastFoot[f]) < 1e-6f || off.y > 0 || fr.lastFoot[f].y > 0); // planted: still
            fr.lastFoot[f] = off;
        }
        if (s.HandWeight() > 0.99f) assert(Dist(out[HandL].Translation(), s.HandTarget()) < 0.05f);
        if (fps == 144.0f && !fr.first)
            for (int i = 0; i < N; ++i) {
                float d = Dist(out[i].Translation(), fr.prev[i].Translation());
                if (d >= 0.04f) std::fprintf(stderr, "jump %s node %d %.3f m hw %.2f S %.2f B %.2f lean %.1f\n", what, i, d, s.HandWeight(), Length(s.BodyVelocity()), Length(s.BodyOffset()), s.LeanDeg());
                assert(d < 0.04f);
            }
        for (int i = 0; i < N; ++i) fr.prev[i] = out[i];
        fr.first = false;
    };
    auto atGamePose = [&](Stumble& s) {
        s.Apply(Rig(), kParent, N, in, out);
        for (int i = 0; i < N; ++i)
            if (Dist(out[i].Translation(), in[i].Translation()) >= 0.01f) return false;
        return true;
    };

    // stuns: daze for exactly the game's T, both styles, many steps, seamless end
    int stepped = 0, ducked = 0;
    for (unsigned seed = 0; seed < 40; ++seed) {
        for (float T : {0.8f, 1.75f, 3.5f}) {
            for (float fps : {20.0f, 60.0f, 144.0f}) {
                Stumble s;
                StumbleParams p;
                s.Start({0.6f, 0, -0.8f}, T, false, seed, p);
                assert(s.Active() && s.Stunned());
                s.Ducking() ? ++ducked : ++stepped;
                bool duck = s.Ducking();
                Frame fr;
                float t = 0, minRoot = 0, maxHand = 0;
                bool lastOk = true;
                while (s.Active()) {
                    s.Step(1 / fps);
                    t += 1 / fps;
                    if (!s.Active()) break;
                    check(s, fr, fps, "stun");
                    minRoot = std::fmin(minRoot, out[Root].Translation().y - in[Root].Translation().y);
                    maxHand = std::fmax(maxHand, s.HandWeight());
                    lastOk = atGamePose(s);
                }
                assert(lastOk);               // the last active frame is the game's pose
                assert(t <= T + 1 / fps + 1e-4f); // and it ends at T
                assert(maxHand > 0.99f);
                if (duck) assert(minRoot < -0.2f);
            }
        }
    }
    assert(stepped > 0 && ducked > 0); // both styles happen (user: varied)
    std::printf("styles: %d staggering, %d ducking runs\n", stepped, ducked);

    // hits: one hit rocks them back a step; a burst stacks; both settle back to the game pose
    for (float fps : {20.0f, 60.0f, 144.0f}) {
        for (int hits : {1, 6}) {
            Stumble s;
            Frame fr;
            const Vec3 push{0, 0, -1}; // shooter in front
            float t = 0, peakAlong = 0, peak = 0, lastHit = 0.2f * (hits - 1);
            int nextHit = 0, maxSteps = 0;
            bool lastOk = true;
            while (nextHit < hits || s.Active()) {
                if (nextHit < hits && t >= 0.2f * nextHit - 1e-4f) {
                    s.Push(push, 1.0f, 1.0f);
                    ++nextHit;
                }
                s.Step(1 / fps);
                t += 1 / fps;
                assert(t < lastHit + 4.0f); // settles within 4 s of the last hit
                if (!s.Active()) break;
                check(s, fr, fps, hits == 1 ? "hit" : "burst");
                Vec3 B = s.BodyOffset();
                peak = std::fmax(peak, Length(B));
                peakAlong = std::fmax(peakAlong, Dot(B, push));
                maxSteps = std::max(maxSteps, s.Steps());
                lastOk = atGamePose(s);
            }
            assert(lastOk);
            if (hits == 1) {
                assert(peakAlong > 0.12f && peak < 0.25f && maxSteps >= 1);
            } else {
                assert(peakAlong >= 0.3f && maxSteps >= 3);
            }
            if (fps == 60.0f) std::printf("%d hit(s): peak %.2f m back, %d steps, settled at %.2f s\n", hits, peakAlong, maxSteps, t);
        }
    }

    // a stun's steps (counted while it runs)
    {
        int total = 0, runs = 0;
        for (unsigned seed = 0; seed < 40; ++seed) {
            Stumble s;
            s.Start({0, 0, 1}, 3.5f, false, seed, StumbleParams{});
            if (s.Ducking()) continue;
            int steps = 0;
            while (s.Active()) {
                steps = s.Steps();
                s.Step(1 / 60.0f);
            }
            total += steps;
            ++runs;
        }
        std::printf("stun 3.5 s: %.1f steps on average\n", float(total) / runs);
        assert(runs > 10 && total >= 3 * runs);
    }

    // a wall: Limit keeps the body short of it
    {
        Stumble s;
        for (int i = 0; i < 300; ++i) {
            if (i % 12 == 0 && i < 120) s.Push({0, 0, -1}, 1.0f, 1.0f);
            s.Limit(0.1f);
            s.Step(1 / 60.0f);
            Vec3 B = s.BodyOffset();
            assert(std::hypot(B.x, B.z) <= 0.11f);
        }
    }

    // strength 0 → off; crouched → duck without the drop; a hit during a stun still ends by T
    {
        Stumble off;
        StumbleParams p0;
        p0.strength = 0;
        off.Start({0, 0, 1}, 3.5f, false, 1, p0);
        off.Push({0, 0, 1}, 1, 0);
        assert(!off.Active());
        Stumble c;
        c.Start({0, 0, 1}, 3.5f, true, 1, StumbleParams{});
        assert(c.Ducking());
        for (int i = 0; i < 60; ++i) c.Step(1 / 60.0f);
        c.Apply(Rig(), kParent, N, in, out);
        assert(in[Root].Translation().y - out[Root].Translation().y < 0.05f); // stance drop only
    }

    // hits during a stun (one mid-stun, one in the end fade): they push, and the stun still ends by T on the game pose
    for (unsigned seed = 0; seed < 10; ++seed) {
        Stumble h;
        h.Start({0, 0, 1}, 1.75f, false, seed, StumbleParams{});
        Frame fr;
        bool lastOk = true;
        float before = 0;
        int frame = 0;
        while (h.Active()) {
            if (frame == 72) {
                before = h.PeakOffset();
                for (int k = 0; k < 4; ++k) h.Push({1, 0, 0}, 1.5f, 1);
            }
            if (frame == 227) h.Push({1, 0, 0}, 1.5f, 1); // 1.58 s ≈ 0.9 T
            h.Step(1 / 144.0f);
            ++frame;
            if (frame == 144) assert(h.PeakOffset() > before + 0.05f); // the push happened
            if (!h.Active()) break;
            check(h, fr, 144.0f, "stun+hit");
            lastOk = atGamePose(h);
        }
        assert(lastOk && frame <= int(1.75f * 144) + 1);
    }

    // a stun landing on a running hit stagger dazes (reviewer M7: it was thrown away) without a jump
    for (unsigned seed = 0; seed < 10; ++seed) {
        Stumble s;
        Frame fr;
        s.Push({0, 0, -1}, 1.0f, 1.0f);
        for (int i = 0; i < 43; ++i) {
            s.Step(1 / 144.0f);
            check(s, fr, 144.0f, "hit");
        }
        s.Start({0, 0, -1}, 1.75f, false, seed, StumbleParams{});
        assert(s.Stunned());
        int frame = 0;
        bool lastOk = true;
        while (s.Active()) {
            s.Step(1 / 144.0f);
            ++frame;
            if (!s.Active()) break;
            check(s, fr, 144.0f, "hit+stun");
            lastOk = atGamePose(s);
        }
        assert(lastOk && frame <= int(1.75f * 144) + 1);
    }

    // a wall that appears behind a body already pushed past it: B comes back within 0.5 s, no jumps
    {
        Stumble s;
        Frame fr;
        int i = 0;
        while (Length(s.BodyOffset()) < 0.35f && i < 1000) {
            if (i % 29 == 0 && i < 6 * 29) s.Push({0, 0, -1}, 1.0f, 1.0f); // the 6-hit burst
            s.Step(1 / 144.0f);
            check(s, fr, 144.0f, "push");
            ++i;
        }
        assert(Length(s.BodyOffset()) >= 0.35f);
        for (int k = 0; k < 400; ++k) {
            s.Limit(0.1f);
            s.Step(1 / 144.0f);
            check(s, fr, 144.0f, "wall");
            Vec3 B = s.BodyOffset();
            if (k >= 72) assert(std::hypot(B.x, B.z) <= 0.11f);
        }
    }

    // the human turns 90° mid-stagger: Remap keeps the offsets fixed in the world
    {
        Stumble s;
        for (int i = 0; i < 4; ++i) s.Push({0, 0, -1}, 1.0f, 1.0f);
        for (int i = 0; i < 30; ++i) s.Step(1 / 60.0f);
        Mat34 turn = RotationAxisAngle({0, 1, 0}, 3.14159265f / 2); // model before → model now
        Mat34 back = RotationAxisAngle({0, 1, 0}, -3.14159265f / 2);
        Vec3 B0 = s.BodyOffset(), F0 = s.FootOffset(0);
        s.Remap(back); // inverse(now) · before
        Vec3 wB = TransformPoint(turn, s.BodyOffset()), wF = TransformPoint(turn, s.FootOffset(0));
        assert(Dist(wB, B0) < 1e-4f && Dist(wF, F0) < 1e-4f);
    }

    // the gun arm only follows the torso: nodes the stumble doesn't drive keep their pose relative to Spine1
    {
        Stumble s;
        for (int i = 0; i < 4; ++i) s.Push({0, 0, -1}, 1.0f, 1.0f);
        s.Start({0.6f, 0, -0.8f}, 3.5f, false, 2, StumbleParams{});
        for (int i = 0; i < 90; ++i) s.Step(1 / 60.0f);
        s.Apply(Rig(), kParent, N, in, out);
        for (int node : {Neck, ClavL}) {
            Mat34 a = Mul(Inverse(in[Spine1]), in[node]), b = Mul(Inverse(out[Spine1]), out[node]);
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 4; ++c) assert(std::fabs(a.m[r][c] - b.m[r][c]) < 1e-4f);
        }
    }

    // legs missing: no body motion, the feet stay exactly where the game put them
    {
        StumbleRig r = Rig();
        r.calf[1] = -1;
        for (unsigned seed = 0; seed < 10; ++seed) {
            Stumble s;
            s.Start({0, 0, 1}, 2.0f, false, seed, StumbleParams{});
            s.Push({0, 0, 1}, 1, 1);
            for (int i = 0; i < 60; ++i) {
                s.Step(1 / 60.0f);
                s.Apply(r, kParent, N, in, out);
                assert(Dist(out[FootL].Translation(), in[FootL].Translation()) < 1e-5f);
                assert(Dist(out[FootR].Translation(), in[FootR].Translation()) < 1e-5f);
                assert(Dist(out[Root].Translation(), in[Root].Translation()) < 1e-5f);
            }
        }
    }

    // re-stun: extending mid-stun doesn't jump any offset; late re-stuns are ignored; it still ends at 0
    for (unsigned seed = 0; seed < 20; ++seed) {
        Stumble s;
        s.Start({0, 0, 1}, 2.0f, false, seed, StumbleParams{});
        for (int i = 0; i < 48; ++i) s.Step(1 / 60.0f); // 0.8 s < 0.5 T
        Mat34 a[N], b[N];
        s.Apply(Rig(), kParent, N, in, a);
        assert(s.Extend(3.0f));
        s.Apply(Rig(), kParent, N, in, b);
        for (int i = 0; i < N; ++i) assert(Dist(a[i].Translation(), b[i].Translation()) < 1e-4f);
        int frames = 0;
        bool lastOk = true;
        for (;;) {
            s.Step(1 / 60.0f);
            ++frames;
            if (!s.Active()) break;
            lastOk = atGamePose(s);
        }
        assert(frames >= 179 && frames <= 181); // ends at 0.8 + 3.0 s
        assert(lastOk);
        Stumble late;
        late.Start({0, 0, 1}, 2.0f, false, seed, StumbleParams{});
        for (int i = 0; i < 66; ++i) late.Step(1 / 60.0f); // 1.1 s > 0.5 T
        assert(!late.Extend(3.0f));
    }

    // Repeated hits build fatigue. Recovery and stance remain bounded at both profile extremes.
    for (unsigned id = 0; id < 40; ++id) {
        MotionProfile profile = MotionProfile::For(id);
        assert(profile.pace == MotionProfile::For(id).pace && profile.pace >= 0.9f && profile.pace <= 1.1f);
        assert(profile.persistence == MotionProfile::For(id).persistence);
        assert(profile.persistence >= 0 && profile.persistence <= 1);
        assert(profile.strength >= 0.9f && profile.strength <= 1.1f);
        Stumble s;
        s.Push({0, 0, 1}, 1, 1, profile);
        float first = s.Fatigue();
        s.Step(0.1f);
        assert(s.Fatigue() < first);
        s.Push({1, 0, 0}, 1, 1, profile);
        assert(s.Fatigue() > first && s.BodyVelocity().z > 0 && s.BodyVelocity().x > 0);
        for (int frame = 0; frame < 480; ++frame) {
            s.Step(1 / 60.f);
            assert(Length(s.BodyOffset()) <= Stumble::kMaxBody + 1e-5f);
        }
        assert(!s.Active() && s.Fatigue() == 0);
    }
    std::puts("test_stumble: ok");
    return 0;
}
