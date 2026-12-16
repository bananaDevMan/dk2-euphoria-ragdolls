// Plain-assert tests for ragdoll/xpbd (the RESEARCH §9.2 sign caveat is settled here: corrections must shrink errors).
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>

#include "ragdoll.h"
#include "xpbd.h"

using namespace rd;

static const double kPi = 3.14159265358979323846;

static Body Box(V3 x, double mass, V3 halfExtents)
{
    Body b;
    b.x = b.xPrev = x;
    b.invMass = 1.0 / mass;
    double ex = 2 * halfExtents.x, ey = 2 * halfExtents.y, ez = 2 * halfExtents.z;
    b.invInertia = {12.0 / (mass * (ey * ey + ez * ez)), 12.0 / (mass * (ex * ex + ez * ez)),
                    12.0 / (mass * (ex * ex + ey * ey))};
    return b;
}

static double AngleBetween(V3 a, V3 b) { return std::acos(std::fmax(-1.0, std::fmin(1.0, Dot(Norm(a), Norm(b))))); }

static bool Finite(const std::vector<Body>& bs)
{
    for (const Body& b : bs) {
        if (!std::isfinite(b.x.x + b.x.y + b.x.z + b.q.w + b.v.x + b.omega.y)) return false;
    }
    return true;
}

int main()
{
    { // Stratified draws give exact counts without depending on a random seed.
        const V3 left{1, 0, 0};
        int limp = 0, torso = 0, legs = 0, normalLimp = 0;
        for (int i = 0; i < 1600; ++i) {
            const double u = (i + 0.5) / 1600;
            Zone z = PickZone(u, {}, -left, left, true, 30);
            limp += z == Zone::Cns;
            torso += z == Zone::Torso;
            legs += z == Zone::LegL;
            normalLimp += PickZone(u, {}, left, left, false, 100) == Zone::Cns;
        }
        assert(limp == 480 && torso == 770 && legs == 350 && normalLimp == 320);
        assert(PickZone(0, {}, left, left, true, 0) == Zone::Torso);
        assert(PickZone(0.999, {}, left, left, true, 100) == Zone::Cns);
        assert(PickZone(0.3, {1, 0, 1}, left, left, true, 30) == Zone::LegR);
        assert(PickZone(0.9, {1, 1, 0}, left, left, true, 30) == Zone::Torso);
        assert(PickZone(0.5, {1, 0, 0}, left, left, true, 30) == Zone::Torso);
        assert(PickZone(0.5, {0, 0, 0}, left, left, false, 30) == Zone::None);
    }
    SolverParams noGravity;
    noGravity.gravity = {0, 0, 0};

    // 1. attachment error shrinks: two free boxes with anchors 0.3 m apart close the gap
    {
        std::vector<Body> bs = {Box({0, 0, 0}, 5, {0.1, 0.2, 0.1}), Box({0.5, 0, 0}, 3, {0.1, 0.2, 0.1})};
        Joint j;
        j.a = 0; j.b = 1; j.ra = {0.1, 0, 0}; j.rb = {-0.1, 0, 0};
        j.axisA = j.axisB = {1, 0, 0}; j.refA = j.refB = {0, 1, 0}; j.swingMax = kPi; j.twistMin = -kPi + 0.01; j.twistMax = kPi - 0.01;
        double e0 = JointError(bs, j);
        StepFrame(bs, {j}, {}, {}, noGravity, 1.0 / 60);
        assert(JointError(bs, j) < 1e-3 && e0 > 0.29);
        // momentum: COM of the pair doesn't drift (equal and opposite impulses)
        double comX = (bs[0].x.x * 5 + bs[1].x.x * 3) / 8;
        assert(std::fabs(comX - (0 * 5 + 0.5 * 3) / 8.0) < 1e-6);
    }

    // 2. pendulum under gravity from a static anchor (extreme case: 0.5 m lever on a small box, full swing).
    //    The swing error is the h² discretization error (LOG 2026-11-25): it must converge ~4x per doubling of the
    //    substeps. Energy must not grow (XPBD only loses energy), and there must be no NaN over 10k frames.
    {
        auto run = [](int substeps, int frames, double* maxErr) {
            Body anchor;
            anchor.x = anchor.xPrev = {0, 2, 0};
            std::vector<Body> bs = {anchor, Box({0.5, 2, 0}, 2, {0.05, 0.05, 0.05})};
            Joint j;
            j.a = 0; j.b = 1; j.ra = {0, 0, 0}; j.rb = {-0.5, 0, 0};
            j.axisA = {1, 0, 0}; j.axisB = {1, 0, 0}; j.refA = j.refB = {0, 0, 1}; j.swingMax = kPi; j.twistMin = -kPi + 0.01; j.twistMax = kPi - 0.01;
            SolverParams p;
            p.substepDt = (1.0 / 60) / substeps;
            p.linearDamping = p.angularDamping = p.jointAngularDamping = 0;
            const double e0 = 2 * 9.81 * 2.0; // potential at the start (height 2)
            *maxErr = 0;
            for (int f = 0; f < frames; ++f) {
                StepFrame(bs, {j}, {}, {}, p, 1.0 / 60);
                *maxErr = std::fmax(*maxErr, JointError(bs, j));
                assert(KineticEnergy(bs) + 2 * 9.81 * bs[1].x.y < e0 + 1e-6);
            }
            return Finite(bs);
        };
        double e8, e16, e32;
        assert(run(8, 600, &e8) && run(16, 600, &e16) && run(32, 600, &e32));
        assert(e16 < e8 / 3 && e32 < e16 / 3 && e16 < 0.005);
        double eLong;
        assert(run(16, 10000, &eLong) && eLong < 0.006);
    }

    // 3. hinge: axes align; the angle is held inside [0, 90°] when the child is spun past it
    {
        std::vector<Body> bs = {Box({0, 0, 0}, 1e9, {0.1, 0.1, 0.1}), Box({0, -0.4, 0}, 2, {0.05, 0.2, 0.05})};
        bs[0].invMass = 0; bs[0].invInertia = {0, 0, 0}; // static parent
        Joint j;
        j.type = Joint::Hinge; j.a = 0; j.b = 1; j.ra = {0, -0.1, 0}; j.rb = {0, 0.3, 0};
        j.axisA = j.axisB = {1, 0, 0}; j.refA = {0, -1, 0}; j.refB = {0, -1, 0}; j.hingeMin = 0; j.hingeMax = kPi / 2;
        bs[1].omega = {6, 2, 0}; // spin about the hinge axis (and off-axis, which the alignment removes)
        for (int f = 0; f < 120; ++f) {
            StepFrame(bs, {j}, {}, {}, noGravity, 1.0 / 60);
            V3 down = Rotate(bs[1].q, {0, -1, 0});
            double angle = std::atan2(Dot(Cross(V3{0, -1, 0}, down), V3{1, 0, 0}), Dot(V3{0, -1, 0}, down));
            assert(angle > -0.04 && angle < kPi / 2 + 0.04);
            assert(AngleBetween(Rotate(bs[1].q, {1, 0, 0}), {1, 0, 0}) < 0.03);
        }
        assert(JointError(bs, j) < 1e-3);
    }

    // 4. ball joint: a child started 60° off the cone axis is pulled back inside a 30° cone; twist held in ±20°
    {
        std::vector<Body> bs = {Box({0, 0, 0}, 1, {0.1, 0.1, 0.1}), Box({0, -0.4, 0}, 2, {0.05, 0.2, 0.05})};
        bs[0].invMass = 0; bs[0].invInertia = {0, 0, 0};
        bs[1].q = AxisAngle({0, 0, 1}, kPi / 3) * AxisAngle({0, 1, 0}, 0.8); // 60° swing, 46° twist
        Joint j;
        j.a = 0; j.b = 1; j.ra = {0, -0.1, 0}; j.rb = {0, 0.3, 0};
        j.axisA = {0, -1, 0}; j.axisB = {0, -1, 0}; j.refA = j.refB = {0, 0, 1};
        j.swingMax = kPi / 6; j.twistMin = -0.35; j.twistMax = 0.35;
        for (int f = 0; f < 60; ++f) StepFrame(bs, {j}, {}, {}, noGravity, 1.0 / 60);
        V3 a2 = Rotate(bs[1].q, {0, -1, 0});
        assert(AngleBetween(a2, {0, -1, 0}) < kPi / 6 + 0.035);
        // twist: angle between the projected references about the cone axis
        V3 n = Norm(V3{0, -1, 0} + a2);
        V3 b2 = Rotate(bs[1].q, {0, 0, 1});
        V3 n1 = Norm(V3{0, 0, 1} - n * Dot(n, V3{0, 0, 1})), n2 = Norm(b2 - n * Dot(n, b2));
        assert(AngleBetween(n1, n2) < 0.35 + 0.035);
        assert(JointError(bs, j) < 1e-3);
    }

    // 5. contact: a box dropped on the floor comes to rest on it (no penetration > 1 cm, still within 3 s)
    {
        std::vector<Body> bs = {Box({0, 1.0, 0}, 3, {0.1, 0.1, 0.1})};
        bs[0].omega = {1, 2, 0.5};
        std::vector<ShapePoint> shapes;
        for (int i = 0; i < 8; ++i) shapes.push_back({0, {i & 1 ? 0.1 : -0.1, i & 2 ? 0.1 : -0.1, i & 4 ? 0.1 : -0.1}, 0.0});
        std::vector<ContactPlane> floor = {{{0, 1, 0}, 0.0}};
        SolverParams p;
        double minY = 1;
        for (int f = 0; f < 180; ++f) {
            StepFrame(bs, {}, shapes, floor, p, 1.0 / 60);
            for (const ShapePoint& s : shapes) minY = std::fmin(minY, bs[0].WorldPoint(s.local).y);
        }
        assert(minY > -0.01);
        assert(Len(bs[0].v) < 0.05 && Len(bs[0].omega) < 0.2);
        assert(std::fabs(bs[0].x.y - 0.1) < 0.02); // resting on a face
    }

    // 6. dynamic friction: a box sliding at 3 m/s stops, and sooner with more friction
    {
        auto slide = [](double mu) {
            std::vector<Body> bs = {Box({0, 0.1, 0}, 3, {0.1, 0.1, 0.1})};
            bs[0].v = {3, 0, 0};
            std::vector<ShapePoint> shapes;
            for (int i = 0; i < 4; ++i) shapes.push_back({0, {i & 1 ? 0.1 : -0.1, -0.1, i & 2 ? 0.1 : -0.1}, 0.0});
            SolverParams p;
            p.staticFriction = p.dynamicFriction = mu;
            p.linearDamping = p.angularDamping = 0;
            for (int f = 0; f < 180; ++f) StepFrame(bs, {}, shapes, {{{0, 1, 0}, 0.0}}, p, 1.0 / 60);
            return bs[0].x.x;
        };
        double far = slide(0.2), near = slide(0.8);
        assert(near < far && near > 0.3 && far < 3.0 * 3.0);
    }

    // 7. free spin about a principal axis keeps ω (gyro term + ω-from-q extraction keep the sign and magnitude)
    {
        std::vector<Body> bs = {Box({0, 0, 0}, 1, {0.3, 0.1, 0.05})};
        bs[0].omega = {0, 0, 4};
        SolverParams p = noGravity;
        p.linearDamping = p.angularDamping = 0;
        for (int f = 0; f < 60; ++f) StepFrame(bs, {}, {}, {}, p, 1.0 / 60);
        assert(std::fabs(bs[0].omega.z - 4) < 0.05 && std::fabs(bs[0].omega.x) < 0.05);
        // after 1 s at 4 rad/s the body has turned 4 rad about +z (right-handed)
        V3 xAxis = Rotate(bs[0].q, {1, 0, 0});
        assert(std::fabs(std::atan2(xAxis.y, xAxis.x) - (4 - 2 * kPi)) < 0.05);
    }

    // DESIGN M3a joint drive: pulls a pendulum to its target at tone 1, no effect at tone 0
    {
        auto run = [&](double k, bool gravity, Q target) {
            Body anchor;
            anchor.x = anchor.xPrev = {0, 2, 0};
            std::vector<Body> bs = {anchor, Box({0.5, 2, 0}, 2, {0.25, 0.05, 0.05})};
            Joint j;
            j.a = 0; j.b = 1; j.ra = {0, 0, 0}; j.rb = {-0.5, 0, 0};
            j.axisA = {1, 0, 0}; j.axisB = {1, 0, 0}; j.refA = j.refB = {0, 0, 1};
            j.swingMax = kPi; j.twistMin = -kPi + 0.01; j.twistMax = kPi - 0.01;
            j.driveTarget = target;
            j.driveStiffness = k;
            SolverParams p = gravity ? SolverParams{} : noGravity;
            for (int f = 0; f < 60; ++f) StepFrame(bs, {j}, {}, {}, p, 1.0 / 60);
            assert(Finite(bs));
            return AngleBetween(Rotate(bs[1].q, {1, 0, 0}), Rotate(target, {1, 0, 0}));
        };
        assert(run(1000, true, Q{}) < 2 * kPi / 180);                              // holds against gravity
        assert(run(1000, false, AxisAngle({0, 0, 1}, 0.8)) < 2 * kPi / 180);       // reaches a rotated target
        assert(run(0, false, AxisAngle({0, 0, 1}, 0.8)) > 0.79);                    // tone 0: no effect
    }

    // DESIGN M3a-B elliptical swing limit: a hanging "thigh" (axis -Y, forward +Z, outward +X) pulled far past its
    // limits by a stiff drive stops at the ellipse edge in each direction
    {
        double compliance = 0; // rigid: the ellipse edge exactly
        auto lean = [&](Q target, double driveK = 2000) {
            Body anchor;
            anchor.x = anchor.xPrev = {0, 2, 0};
            std::vector<Body> bs = {anchor, Box({0, 1.75, 0}, 2, {0.05, 0.25, 0.05})};
            Joint j;
            j.a = 0; j.b = 1; j.ra = {0, 0, 0}; j.rb = {0, 0.25, 0};
            j.axisA = {0, -1, 0}; j.axisB = {0, -1, 0}; j.refA = j.refB = {0, 0, 1};
            j.twistMin = -0.6; j.twistMax = 0.6;
            j.swingMax = kPi; // hard cone out of the way: this tests the ellipse
            j.ellipse = true;
            j.ellipseAxisA = {0, -1, 0};
            j.ellipseCompliance = compliance;
            j.fwdA = {0, 0, 1}; j.outA = {1, 0, 0};
            j.fwdMax = 130 * kPi / 180; j.backMax = 20 * kPi / 180; j.outMax = 45 * kPi / 180; j.inMax = 30 * kPi / 180;
            j.driveTarget = target;
            j.driveStiffness = driveK;
            for (int f = 0; f < 120; ++f) StepFrame(bs, {j}, {}, {}, noGravity, 1.0 / 60);
            assert(Finite(bs));
            return AngleBetween(Rotate(bs[1].q, {0, -1, 0}), {0, -1, 0}) * 180 / kPi;
        };
        // about +Z by +θ leans -Y towards +X (out); about X by -θ leans towards +Z (forward)
        double out = lean(AxisAngle({0, 0, 1}, 1.4)), in = lean(AxisAngle({0, 0, 1}, -1.4));
        double fwd = lean(AxisAngle({1, 0, 0}, -2.1)), back = lean(AxisAngle({1, 0, 0}, 1.0));
        assert(std::fabs(out - 45) < 2 && std::fabs(in - 30) < 2 && fwd >= 120 && std::fabs(back - 20) < 2);
        // soft (k = 200 N·m/rad): a weak pull stays near the edge, a strong one goes past it
        compliance = 1.0 / 200;
        double weak = lean(AxisAngle({0, 0, 1}, 1.4), 50), strong = lean(AxisAngle({0, 0, 1}, 1.4), 5000);
        assert(weak < 55 && strong > 60);
    }

    // DESIGN M2b self-collision
    {   // a capsule dropped across a static capsule rests on top of it (no pass-through)
        Body ground; // static (invMass 0)
        std::vector<Body> bs = {ground, Box({0, 0.5, 0}, 1, {0.05, 0.05, 0.3})};
        std::vector<Capsule> caps = {{0, {-0.5, 0, 0}, {0.5, 0, 0}, 0.05}, {1, {0, 0, -0.3}, {0, 0, 0.3}, 0.05}};
        std::vector<CapsulePair> pairs = {{0, 1}};
        SolverParams p;
        double minY = 1;
        for (int f = 0; f < 120; ++f) {
            StepFrame(bs, {}, {}, {}, p, 1.0 / 60, caps, pairs);
            minY = std::fmin(minY, bs[1].x.y);
        }
        assert(Finite(bs) && minY > 0.09 && std::fabs(bs[1].x.y - 0.1) < 0.005);
    }
    {   // two overlapping free capsules separate and keep their (zero) linear momentum
        std::vector<Body> bs = {Box({0, 0, 0}, 1, {0.3, 0.05, 0.05}), Box({0, 0.06, 0.01}, 3, {0.3, 0.05, 0.05})};
        std::vector<Capsule> caps = {{0, {-0.3, 0, 0}, {0.3, 0, 0}, 0.05}, {1, {-0.3, 0, 0}, {0.3, 0, 0}, 0.05}};
        std::vector<CapsulePair> pairs = {{0, 1}};
        SolverParams p = noGravity;
        for (int f = 0; f < 60; ++f) StepFrame(bs, {}, {}, {}, p, 1.0 / 60, caps, pairs);
        V3 mom = bs[0].v * 1.0 + bs[1].v * 3.0;
        assert(Finite(bs) && CapsulePenetration(bs, caps[0], caps[1]) < 1e-3 && Len(mom) < 1e-9);
        V3 c1, c2; // segment closest points: crossing segments meet at the crossing
        ClosestSegmentPoints({-1, 0, 0}, {1, 0, 0}, {0.2, -1, 0.5}, {0.2, 1, 0.5}, &c1, &c2);
        assert(Len(c1 - V3{0.2, 0, 0}) < 1e-9 && Len(c2 - V3{0.2, 0, 0.5}) < 1e-9);
    }

    // DESIGN M2c ragdoll vs ragdoll: our capsule against a static obstacle capsule
    {   // dropped across an obstacle: rests on top of it
        std::vector<Body> bs = {Box({0, 0.5, 0}, 1, {0.05, 0.05, 0.3})};
        std::vector<Capsule> caps = {{0, {0, 0, -0.3}, {0, 0, 0.3}, 0.05}};
        std::vector<StaticCapsule> obs = {{{-0.5, 0, 0}, {0.5, 0, 0}, 0.05}};
        SolverParams p;
        double minY = 1;
        for (int f = 0; f < 120; ++f) {
            StepFrame(bs, {}, {}, {}, p, 1.0 / 60, caps, {}, obs);
            minY = std::fmin(minY, bs[0].x.y);
        }
        assert(Finite(bs) && minY > 0.09 && std::fabs(bs[0].x.y - 0.1) < 0.005);
    }
    {   // starting 5 cm inside an obstacle: separates no faster than maxDepenetrationSpeed (SS eq. 10)
        std::vector<Body> bs = {Box({0, 0.05, 0}, 1, {0.05, 0.05, 0.3})};
        std::vector<Capsule> caps = {{0, {0, 0, -0.3}, {0, 0, 0.3}, 0.05}};
        std::vector<StaticCapsule> obs = {{{-0.5, 0, 0}, {0.5, 0, 0}, 0.05}};
        SolverParams p = noGravity;
        StepFrame(bs, {}, {}, {}, p, 1.0 / 60, caps, {}, obs);
        assert(Len(bs[0].v) <= p.maxDepenetrationSpeed + 1e-6);
        for (int f = 0; f < 60; ++f) StepFrame(bs, {}, {}, {}, p, 1.0 / 60, caps, {}, obs);
        assert(bs[0].x.y > 0.099);
    }

    { // fix F (LOG F): MergePlane ORs the masks of an identical plane; a new plane past the cap is dropped
        std::vector<ContactPlane> pl = {{{0, 1, 0}, 0.0}};
        assert(MergePlane(pl, {{1, 0, 0}, -0.45, 0, 1u << 2}, 3));
        assert(MergePlane(pl, {{1, 0, 0}, -0.455, 1u << 5, 1u << 5}, 3)); // same surface found by sphere 5
        assert(pl.size() == 2 && pl[1].shapeMask == ((1u << 2) | (1u << 5)) && pl[1].pelvisMask == (1u << 5));
        assert(MergePlane(pl, {{0, 0, 1}, 0.1, 0, 1}, 3) && !MergePlane(pl, {{0, 0, -1}, 0.1, 0, 1}, 3));
    }
    { // fix F: two opposed planes with no room for sphere 0 (a 1 cm thin wall at x = 0); sphere 1 has room
        // plane 1: x >= 0.005 (the face its pelvis ray found), plane 2: x <= -0.005 (its own ray, the far face)
        std::vector<ContactPlane> pl = {{{0, 1, 0}, 0.0}, {{1, 0, 0}, 0.005, 1, 3}, {{-1, 0, 0}, 0.005, 0, 3}};
        std::vector<V3> c = {{-0.02, 0.5, 0}, {-0.02, 0.5, 0}};
        std::vector<double> r = {0.05, 0.05};
        int drops = ResolveOpposedPlanes(pl, c, r);
        assert(drops == 2); // the planes overlap: no room for either sphere
        assert((pl[1].shapeMask & 1) && !(pl[2].shapeMask & 1)); // sphere 0 keeps the face its pelvis ray found
        assert(!(pl[1].shapeMask & 2) && (pl[2].shapeMask & 2)); // sphere 1 keeps the face its centre is in front of
        // a 0.6 m gap (a doorway's jambs): room for a 0.05 m sphere, nothing dropped
        std::vector<ContactPlane> room = {{{0, 1, 0}, 0.0}, {{1, 0, 0}, -0.3, 0, 1}, {{-1, 0, 0}, -0.3, 0, 1}};
        assert(ResolveOpposedPlanes(room, {{0, 0.5, 0}}, {0.05}) == 0 && room[1].shapeMask == 1 && room[2].shapeMask == 1);
        // no pelvis-ray face: the one the centre is more in front of stays (centre x = -0.02 is in front of plane 2)
        std::vector<ContactPlane> q = {{{0, 1, 0}, 0.0}, {{1, 0, 0}, 0.005, 0, 1}, {{-1, 0, 0}, 0.005, 0, 1}};
        ResolveOpposedPlanes(q, {c[0]}, {0.05});
        assert(!(q[1].shapeMask & 1) && (q[2].shapeMask & 1));
        // the floor is never dropped, even against an opposed plane with no room
        std::vector<ContactPlane> f = {{{0, 1, 0}, 0.0}, {{0, -1, 0}, 0.02, 0, 1}};
        ResolveOpposedPlanes(f, {{0, 0.01, 0}}, {0.05});
        assert((f[0].shapeMask & 1) && !(f[1].shapeMask & 1));
    }

    { // A prop flush with a wall must not give its sphere a permanent wall contact.
        std::vector<ContactPlane> pl = {{{1,0,0}, 0, 0, 1}};
        assert(MergePlane(pl, {{1,0,0}, 0.005, 0, 2, true}, 3));
        assert(pl.size() == 2 && pl[0].shapeMask == 1 && pl[1].dynamic && pl[1].shapeMask == 2);
    }
    // A slightly angled gap must give the same answer anywhere on the map.
    for (double z : {-50., 0., 50.}) {
        std::vector<ContactPlane> angled = {{{0,1,0},0}, {{1,0,0},-0.03,1,1},
                                           {{-0.96,0,0.28},0.28*z-0.03,0,1}};
        assert(ResolveOpposedPlanes(angled, {{0,1,z}}, {0.05}) == 1);
        assert(angled[1].shapeMask == 1 && angled[2].shapeMask == 0);
    }
    {
        std::vector<ContactPlane> dense = {{{0,1,0},0}};
        for (int i=0; i<55; ++i) dense.push_back({{1,0,0}, -0.001*i, 0, 1});
        dense[1].pelvisMask = 1;
        assert(ResolveOpposedPlanes(dense, {{0,1,0}}, {0.05}) == 51);
        assert(dense[0].shapeMask && dense[1].shapeMask && dense[51].shapeMask);
    }
    // DESIGN M8: a shoulder-like ball joint swung toward its 60° cone meets resistance inside the 10° soft zone (slower
    // there than without it) and never passes the hard stop by more than a degree.
    {
        auto run = [&](bool zone, double* speedInBand, double* maxSwing) {
            Body anchor;
            std::vector<Body> bs = {anchor, Box({0, -0.15, 0}, 2, {0.04, 0.15, 0.04})};
            bs[1].omega = {0, 0, 8};
            Joint j;
            j.a = 0; j.b = 1; j.ra = {0, 0, 0}; j.rb = {0, 0.15, 0};
            j.axisA = j.axisB = {0, -1, 0}; j.refA = j.refB = {1, 0, 0};
            j.swingMax = 60 * kPi / 180; j.twistMin = -75 * kPi / 180; j.twistMax = 75 * kPi / 180;
            if (zone) {
                j.softMargin = 10 * kPi / 180;
                j.softCompliance = 1.0 / 50;
            }
            *speedInBand = -1;
            *maxSwing = 0;
            for (int f = 0; f < 120; ++f) {
                StepFrame(bs, {j}, {}, {}, noGravity, 1.0 / 60);
                double sw = AngleBetween(Rotate(bs[0].q, j.axisA), Rotate(bs[1].q, j.axisB)) * 180 / kPi;
                if (*speedInBand < 0 && sw >= 57) *speedInBand = Len(bs[1].omega);
                *maxSwing = std::fmax(*maxSwing, sw);
            }
            return Finite(bs);
        };
        double vOn, vOff, mOn, mOff;
        assert(run(true, &vOn, &mOn) && run(false, &vOff, &mOff));
        std::fprintf(stderr, "M8 zone: speed at 57° on %.3f off %.3f, max swing on %.2f off %.2f\n", vOn, vOff, mOn, mOff);
        assert(vOff > 0 && (vOn < 0 || vOn < 0.9 * vOff)); // slowed (or stopped) inside the band
        assert(mOff > 59 && mOff <= 61 && mOn > 50 && mOn < 58); // off: hits the stop; on: held inside the band
        assert(SoftLimitExcess({Body{}, Body{}}, Joint{}) == 0); // no zone, no ellipse: nothing
    }

    { // DESIGN M11 BlastVelocity
        V3 f1 = BlastVelocity({2, 0, 0}, 60, false, 1);   // frag, close (force 60)
        assert(std::fabs(f1.x - 1.5) < 1e-9 && std::fabs(f1.y - 0.45) < 1e-9 && f1.z == 0);
        V3 f2 = BlastVelocity({0, 0, -3}, 15, false, 1);  // frag at 2 m: weaker, pointing away
        assert(f2.z < 0 && -f2.z < f1.x);
        V3 r = BlastVelocity({1, 0.5, 1}, 100, true, 1);  // rocket inner band: 4 m/s horizontal
        assert(std::fabs(std::hypot(r.x, r.z) - 4.0) < 1e-9);
        V3 c = BlastVelocity({1, 0, 0}, 1000, true, 2);   // cap 4.5
        assert(std::fabs(c.x - 4.5) < 1e-9);
        V3 z = BlastVelocity({1, 0, 0}, 100, true, 0);    // slider 0: none
        assert(z.x == 0 && z.y == 0 && z.z == 0);
        V3 o = BlastVelocity({0, -1, 0}, 60, false, 1);   // overhead: lift only, finite
        assert(o.x == 0 && o.z == 0 && std::isfinite(o.y) && o.y > 0);
        V3 n = BlastVelocity({1, 0, 0}, std::nan(""), true, 1); // NaN force: none
        assert(n.x == 0 && n.y == 0 && n.z == 0);
    }
    std::puts("test_xpbd: ok");
    return 0;
}
