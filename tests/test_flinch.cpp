// Plain-assert tests for ragdoll/flinch.h (DESIGN M3b offline acceptance). Run by ctest (host build).
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

#include "flinch.h"
#include "skeleton.h"

using namespace rd;

namespace {

// model space: Y up, Z forward, X left. Thigh hangs under the spine on purpose (worst case for leg drift).
enum { Pelvis, Spine, Spine1, Neck, Head, ClavL, ClavR, HandL, ThighL, FootL, N };
const int kParent[N] = {kRootParent, Pelvis, Spine, Spine1, Neck, Neck, Neck, ClavL, Spine, ThighL};
const Vec3 kPos[N] = {{0, 1.0f, 0},     {0, 1.1f, 0},     {0, 1.3f, 0},  {0, 1.5f, 0},    {0, 1.6f, 0},
                      {0.1f, 1.48f, 0}, {-0.1f, 1.48f, 0}, {0.4f, 1.2f, 0}, {0.1f, 0.95f, 0}, {0.1f, 0.05f, 0}};

FlinchRig Rig()
{
    FlinchRig r;
    r.spine = Spine; r.spine1 = Spine1; r.neck = Neck; r.head = Head; r.clavL = ClavL; r.clavR = ClavR;
    r.thighL = ThighL;
    return r;
}

void Pose(Mat34* m)
{
    for (int i = 0; i < N; ++i) {
        m[i] = Mat34{};
        m[i].SetCol(3, kPos[i]);
    }
}

Vec3 Moved(const Flinch& f, int node)
{
    Mat34 in[N], out[N];
    Pose(in);
    f.Apply(Rig(), kParent, N, in, out);
    return out[node].Translation() - in[node].Translation();
}

} // namespace

int main()
{
    const FlinchParams p;

    // (1) sign: the chest goes away from the shooter; a side hit turns the shoulder facing the shooter back (-Z)
    const Vec3 dirs[4] = {{0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {-1, 0, 0}};
    for (Vec3 d : dirs) {
        Flinch f;
        f.Hit(d, 1, 0.3f, p);
        for (int i = 0; i < 4; ++i) f.Step(1 / 60.0f); // near the peak (T/8 ≈ 37 ms)
        Vec3 chest = Moved(f, Neck);
        assert(Dot(chest, d) > 0.02f);
        if (d.x != 0) {
            int facing = d.x < 0 ? ClavL : ClavR; // shooter at -d: the clavicle on that side
            assert(Moved(f, facing).z < -0.003f);
        }
        assert(Length(Moved(f, ThighL)) < 1e-5f && Length(Moved(f, FootL)) < 1e-5f); // legs stay
        assert(Moved(f, Pelvis).y == 0);
    }

    // shoulders lift (hunch) on a front hit, relative to the neck
    {
        Flinch f;
        f.Hit({0, 0, -1}, 1, 0.3f, p);
        for (int i = 0; i < 3; ++i) f.Step(1 / 60.0f);
        Mat34 in[N], out[N];
        Pose(in);
        f.Apply(Rig(), kParent, N, in, out);
        Flinch noHunch = f; // compare against the same flinch without the clavicle rotation
        FlinchRig r = Rig();
        r.clavL = -1;
        Mat34 out2[N];
        noHunch.Apply(r, kParent, N, in, out2);
        assert(out[HandL].Translation().y > out2[HandL].Translation().y + 0.005f);
    }

    // (2) clamps: one strong hit and a 10-hit burst at 60 ms
    for (int burst : {1, 10}) {
        Flinch f;
        float maxBend = 0, maxHead = 0;
        for (int step = 0; step < 120; ++step) {
            if (step % 4 == 0 && step / 4 < burst) f.Hit({0.6f, 0, 0.8f}, 1.5f, 0.3f, p);
            f.Step(1 / 66.0f);
            maxBend = std::fmax(maxBend, f.BendDeg());
            maxHead = std::fmax(maxHead, f.HeadDeg());
        }
        assert(maxBend <= p.maxBendDeg + 1e-3f && maxBend > 10);
        assert(maxHead <= p.maxHeadDeg + 1e-3f && maxHead > 5);
        std::printf("burst %d: peak bend %.1f°, head %.1f°\n", burst, maxBend, maxHead);
    }

    // the head lag peaks after the spine (whip)
    {
        Flinch f;
        f.Hit({0, 0, 1}, 1, 0.3f, p);
        float bestB = 0, bestH = 0;
        int tB = 0, tH = 0;
        for (int i = 1; i <= 60; ++i) {
            f.Step(1 / 240.0f);
            if (f.BendDeg() > bestB) { bestB = f.BendDeg(); tB = i; }
            if (f.HeadDeg() > bestH) { bestH = f.HeadDeg(); tH = i; }
        }
        assert(tH > tB);
    }

    // (3) back under 1° by the duration, at 20, 60 and 144 fps; inactive soon after
    for (float fps : {20.0f, 60.0f, 144.0f}) {
        for (float dur : {0.15f, 0.3f, 0.6f}) {
            Flinch f;
            f.Hit({0, 0, 1}, 1.5f, dur, p);
            float t = 0;
            while (t + 1 / fps <= dur) {
                f.Step(1 / fps);
                t += 1 / fps;
            }
            f.Step(dur - t); // land exactly on T
            assert(f.BendDeg() + f.HeadDeg() < 1.0f);
            for (int i = 0; i < int(fps * dur) + 2; ++i) f.Step(1 / fps);
            assert(!f.Active());
        }
    }

    // (4) strength 0: no flinch, and Apply leaves the pose alone
    {
        FlinchParams off = p;
        off.strength = 0;
        Flinch f;
        f.Hit({0, 0, 1}, 1, 0.3f, off);
        assert(!f.Active());
        assert(Length(Moved(f, Head)) < 1e-6f && Length(Moved(f, HandL)) < 1e-6f);
    }

    // ApplyBoneRotations: child listed before its parent; 90° about Z at the parent's origin carries the child
    {
        int parent[2] = {1, kRootParent};
        Mat34 in[2], rot[2], out[2];
        in[1].SetCol(3, {0, 1, 0});
        in[0].SetCol(3, {1, 1, 0});
        rot[1] = RotationAxisAngle({0, 0, 1}, 3.14159265f / 2);
        ApplyBoneRotations(parent, 2, in, rot, nullptr, out);
        Vec3 c = out[0].Translation();
        assert(std::fabs(c.x) < 1e-5f && std::fabs(c.y - 2) < 1e-5f);
        bool keep[2] = {true, false};
        ApplyBoneRotations(parent, 2, in, rot, keep, out);
        assert(std::fabs(out[0].Translation().x - 1) < 1e-5f);
    }

    std::puts("test_flinch: ok");
    return 0;
}
