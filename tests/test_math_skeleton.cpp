// Plain-assert tests for ragdoll/rdmath.h and ragdoll/skeleton.h. Run by ctest (host build).
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>

#include "rdmath.h"
#include "skeleton.h"

using namespace rd;

static bool Near(float a, float b, float eps = 1e-4f) { return std::fabs(a - b) < eps; }
static bool NearV(Vec3 a, Vec3 b, float eps = 1e-4f) { return Near(a.x, b.x, eps) && Near(a.y, b.y, eps) && Near(a.z, b.z, eps); }
static bool NearM(const Mat34& a, const Mat34& b, float eps = 1e-4f)
{
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c)
            if (!Near(a.m[r][c], b.m[r][c], eps)) return false;
    return true;
}
static Mat34 Translate(Vec3 t) { Mat34 m; m.SetCol(3, t); return m; }

int main()
{
    // Mul: column-vector affine composition, translation of B rotated by A
    Mat34 rz = RotationAxisAngle({0, 0, 1}, 1.5707963f); // +90 deg about Z: x -> y
    assert(NearV(TransformPoint(rz, {1, 0, 0}), {0, 1, 0}));
    Mat34 ab = Mul(Translate({5, 0, 0}), Mul(rz, Translate({1, 0, 0})));
    assert(NearV(TransformPoint(ab, {0, 0, 0}), {5, 1, 0}));

    // Inverse with scale (entity matrix carries m_scale)
    Mat34 e = EntityMatrix({1, 0, 0}, {0, 1, 0}, {0, 0, 1}, 1.3f, {2, 0, -4});
    e = Mul(e, RotationAxisAngle({0, 1, 0}, 0.7f));
    bool ok = false;
    Mat34 ei = Inverse(e, &ok);
    assert(ok && NearM(Mul(e, ei), Mat34{}) && NearM(Mul(ei, e), Mat34{}));
    Mat34 zero;
    zero.m[0][0] = zero.m[1][1] = zero.m[2][2] = 0;
    Inverse(zero, &ok);
    assert(!ok);

    // DESIGN §2 bone write with scale: matGlobal = inv(tr)·W·S(s) renders tr·matGlobal = W·S(s)
    Mat34 W = Mul(Translate({1, 1, 1}), RotationAxisAngle({1, 0, 0}, 0.4f));
    Mat34 g = Mul(Mul(ei, W), Scale(1.3f));
    assert(NearM(Mul(e, g), Mul(W, Scale(1.3f))));

    // ValidateParents: chain, out of range, cycle
    int chain[4] = {kRootParent, 0, 1, 1};
    assert(ValidateParents(chain, 4));
    int bad[3] = {kRootParent, 7, 0};
    assert(!ValidateParents(bad, 3));
    int cycle[3] = {kRootParent, 2, 1};
    assert(!ValidateParents(cycle, 3));
    assert(!ValidateParents(chain, 0));

    // RecomputeGlobals: children follow a pinned parent; order-independent (child listed before parent)
    int parent[3] = {2, kRootParent, 1}; // 1 root, 2 child of 1, 0 child of 2
    Mat34 local[3] = {Translate({0, 0, 1}), Translate({0, 1, 0}), Translate({1, 0, 0})};
    Mat34 global[3];
    bool pinned[3] = {false, false, false};
    RecomputeGlobals(parent, 3, local, pinned, Mat34{}, global);
    assert(NearV(global[0].Translation(), {1, 1, 1}));
    pinned[2] = true;
    global[2] = Translate({9, 9, 9});
    RecomputeGlobals(parent, 3, local, pinned, Mat34{}, global);
    assert(NearV(global[2].Translation(), {9, 9, 9}) && NearV(global[0].Translation(), {9, 9, 10}));

    // SkinMatrices = global · invBind
    Mat34 skin[3], inv[3] = {Translate({0, 0, -1}), Mat34{}, Mat34{}};
    SkinMatrices(global, inv, 3, skin);
    assert(NearV(skin[0].Translation(), {9, 9, 9}));

    std::puts("test_math_skeleton: ok");
    return 0;
}
