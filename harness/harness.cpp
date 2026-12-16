// Offline harness for the passive ragdoll (DESIGN §9 M2). Builds a synthetic Biped-like skeleton (bone frames
// randomly rotated, so nothing depends on the game's bone axis conventions), runs scenarios, prints a summary and
// optionally writes CSV per frame.
//   harness --check            run all scenarios, exit 1 if any DESIGN M2 criterion fails
//   harness --csv <dir>        also write <dir>/<scenario>.csv
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <tuple>
#include <vector>

#include "ragdoll.h"

using namespace rd;

namespace {

bool g_verbose = false;

struct Bone {
    const char* name;
    int parent;
    Vec3 pos; // bind, model space (+X left, +Y up, +Z forward), T-pose
};

// Biped-style hierarchy (names as in the game, FINDINGS §4/§11), T-pose, about 1.8 m tall.
const std::vector<Bone> kBones = {
    {"Bip001", -1, {0, 0.95f, 0}},          // 0
    {"Bip001 Pelvis", 0, {0, 0.95f, 0}},    // 1
    {"Bip001 Spine", 1, {0, 1.05f, 0}},     // 2
    {"Bip001 Spine1", 2, {0, 1.25f, 0}},    // 3
    {"Bip001 Neck", 3, {0, 1.47f, 0}},      // 4
    {"Bip001 Head", 4, {0, 1.56f, 0}},      // 5
    {"Bip001 HeadNub", 5, {0, 1.78f, 0}},   // 6
    {"Bip001 L Clavicle", 4, {0.03f, 1.43f, 0}},  // 7
    {"Bip001 L UpperArm", 7, {0.18f, 1.43f, 0}},  // 8
    {"Bip001 L Forearm", 8, {0.46f, 1.43f, 0}},   // 9
    {"Bip001 L Hand", 9, {0.72f, 1.43f, 0}},      // 10
    {"Bip001 R Clavicle", 4, {-0.03f, 1.43f, 0}}, // 11
    {"Bip001 R UpperArm", 11, {-0.18f, 1.43f, 0}},// 12
    {"Bip001 R Forearm", 12, {-0.46f, 1.43f, 0}}, // 13
    {"Bip001 R Hand", 13, {-0.72f, 1.43f, 0}},    // 14
    {"Bip001 L Thigh", 1, {0.10f, 0.92f, 0}},     // 15
    {"Bip001 L Calf", 15, {0.10f, 0.50f, 0}},     // 16
    {"Bip001 L Foot", 16, {0.10f, 0.08f, 0}},     // 17
    {"Bip001 L Toe0", 17, {0.10f, 0.02f, 0.15f}}, // 18
    {"Bip001 R Thigh", 1, {-0.10f, 0.92f, 0}},    // 19
    {"Bip001 R Calf", 19, {-0.10f, 0.50f, 0}},    // 20
    {"Bip001 R Foot", 20, {-0.10f, 0.08f, 0}},    // 21
    {"Bip001 R Toe0", 21, {-0.10f, 0.02f, 0.15f}},// 22
};

BoneMap MakeMap()
{
    BoneMap m;
    const int start[kSegCount] = {1, 2, 3, 5, 8, 9, 12, 13, 15, 16, 19, 20};
    const int end[kSegCount] = {2, 3, 4, 6, 9, 10, 13, 14, 16, 17, 20, 21};
    for (int s = 0; s < kSegCount; ++s) {
        m.start[s] = start[s];
        m.end[s] = end[s];
    }
    m.followers = {{0, Pelvis}, {4, Chest}, {7, Chest}, {11, Chest}, {10, ForearmL}, {14, ForearmR},
                   {17, CalfL}, {21, CalfR}};
    m.extraContacts[CalfL] = {18};
    m.extraContacts[CalfR] = {22};
    return m;
}

Mat34 Translate(Vec3 t)
{
    Mat34 m;
    m.SetCol(3, t);
    return m;
}

struct ZeroNormalWorld : World { // every ray hits at half range with a degenerate normal (reviewer item 4)
    bool Raycast(V3, V3, double maxDist, double* t, V3* n) const override
    {
        *t = maxDist / 2;
        *n = {0, 0, 0};
        return true;
    }
};

struct Box { V3 lo, hi; }; // axis-aligned, solid (furniture probe, LOG E)

struct OBox { V3 c, ax[3], h; }; // oriented box (a moving physics object, LOG "Moving objects")

struct PlanesWorld : World {
    std::vector<ContactPlane> planes;
    std::vector<Box> boxes;
    std::vector<OBox> oboxes;
    bool boxesDynamic = std::getenv("BOX_DYNAMIC") != nullptr;
    bool Raycast(V3 from, V3 dir, double maxDist, double* t, V3* n) const override
    {
        bool hit = false;
        double best = maxDist;
        for (const OBox& b : oboxes) { // slab test in the box frame, rays starting outside only (inside = no hit)
            double t0 = 0, t1 = best;
            int axis = -1;
            double sgnHit = 0;
            bool ok = true;
            for (int a = 0; a < 3 && ok; ++a) {
                double o = Dot(from - b.c, b.ax[a]), d = Dot(dir, b.ax[a]), hh = a == 0 ? b.h.x : a == 1 ? b.h.y : b.h.z;
                if (std::fabs(d) < 1e-12) {
                    ok = o >= -hh && o <= hh;
                    continue;
                }
                double ta = (-hh - o) / d, tb = (hh - o) / d, sgn = -1;
                if (ta > tb) std::swap(ta, tb), sgn = 1;
                if (ta > t0) t0 = ta, axis = a, sgnHit = sgn;
                t1 = std::fmin(t1, tb);
                ok = t0 <= t1;
            }
            if (ok && axis >= 0 && t0 <= best) {
                best = t0;
                *n = b.ax[axis] * sgnHit;
                hit = true;
                hitDynamic = true;
            }
        }
        for (const Box& b : boxes) { // slab test, rays starting outside only
            double t0 = 0, t1 = best;
            V3 nn{};
            bool ok = true;
            for (int a = 0; a < 3 && ok; ++a) {
                double o = a == 0 ? from.x : a == 1 ? from.y : from.z, d = a == 0 ? dir.x : a == 1 ? dir.y : dir.z;
                double lo = a == 0 ? b.lo.x : a == 1 ? b.lo.y : b.lo.z, hi = a == 0 ? b.hi.x : a == 1 ? b.hi.y : b.hi.z;
                if (std::fabs(d) < 1e-12) {
                    ok = o >= lo && o <= hi;
                    continue;
                }
                double ta = (lo - o) / d, tb = (hi - o) / d;
                double sgn = -1;
                if (ta > tb) std::swap(ta, tb), sgn = 1;
                if (ta > t0) {
                    t0 = ta;
                    nn = {a == 0 ? sgn : 0, a == 1 ? sgn : 0, a == 2 ? sgn : 0};
                }
                t1 = std::fmin(t1, tb);
                ok = t0 <= t1;
            }
            if (ok && Len(nn) > 0 && t0 <= best) {
                best = t0;
                *n = nn;
                hit = true;
                hitDynamic = boxesDynamic; // probe: furniture that could be shoved (LOG "Moving objects")
            }
        }
        for (const ContactPlane& p : planes) {
            double outside = Dot(p.n, from) - p.d, denom = Dot(p.n, dir);
            if (outside < 0 || denom >= 0) {
                continue;
            }
            double tt = outside / -denom;
            if (tt <= best) {
                best = tt;
                *n = p.n;
                hit = true;
                hitDynamic = false;
            }
        }
        *t = best;
        return hit;
    }
};

struct Scenario {
    std::string name;
    float scale = 1;
    float tiltPerFrame = 0.010f; // rad between pose0 and pose1 (initial fall speed, forward about +X)
    bool armsDown = false;
    float yaw = 0;
    std::vector<ContactPlane> walls;
    double dt = 1.0 / 60;  // frame dt while stepping (Init always uses 1/60, so the start motion is the same)
    bool jitterDt = false; // dt varies per frame in 10-50 ms (deterministic)
    double floorY = 0.0;
    bool zeroNormals = false; // use ZeroNormalWorld instead of the walls
    std::vector<Box> boxes;   // furniture (LOG E)
    // M3a death reaction: zone, push (+1 = +X, -1 = -X, 0 = none; for a leg zone: +1 = shot from the body's left)
    Zone zone = Zone::None;
    int push = 0;
    double hitImpulse = -1; // < 0: default
    double pose0Shift = 0;  // m along X: pose discontinuity between the captures (replay seek, LOG A1)
    double maxBlendSpeed = -1; // < 0: default
    V3 elbowRAxis{};          // start pose: right forearm+hand rotated about the elbow (probe for LOG A2a)
    double elbowRAngle = 0;
    double limitSpeed = -1; // < 0: default maxLimitCorrectionSpeed
    Vec3 offset{0, 0, 0};   // where the body stands (entity translation)
    bool catchFall = true;  // DESIGN M4a
    bool clutch = false;    // DESIGN M4b: force the clutch on
    float lieBack = 0;      // LOG furniture: start lying face up (rotate -lieBack about X; 1.5708 = flat), at rest
    int fenceArm = -1;      // DESIGN M9: SetFence(fenceArm, fenceHold) after SetHit
    double fenceHold = 1.5;
    double maxSimTime = -1; // < 0: default (fix F freeze)
    double settleRamp = -1; // < 0: default (settle ramp check)
    V3 blast{};             // DESIGN M11: rag.AddBlast(blast) at the start (BlastVelocity values)
    bool pile = false;      // DESIGN M2c: first run a body (yaw 0) to rest, then drop this one onto its capsules
};

struct Result {
    bool ok = true;
    double settleTime = -1, minFloor = 1e9, maxWallPen = 0, jointErrAfter = 0, maxLimitDeg = 0, roundTrip = 0;
    bool finite = true, failed = false;
    double keEnd = 0, handPen = 0, cnsResidual = 0; // m, max hand-tip penetration after 0.5 s (LOG hands)
    int worstJoint = -1, worstFrame = -1;
    double restTime = -1, maxLimbRoll = 0; // rest: start of the calm window that led to sleep; roll: |ω·axis| on limbs
    double minFloorEarly = 1e9;
    size_t maxPlanes = 0;
    double topRestY = 0; // highest of pelvis/chest/head at the end (LOG E)
    bool timedOut = false;    // fix F: asleep by maxSimTime
    int ghosts1 = 0, ghostsEnd = 0; // fix F ghost spheres: after the first frame / at the end
    double maxBoxPen = 0; // LOG F: deepest sphere surface into a box (m; 0 = never inside a box)
    int onAirAtTop = 0; // LOG E: spheres > 0.15 m off a box, resting at its top height
    double pelvisRestZ = 0, outsideBoxY = -1; // LOG E: at the end, max height above the floor of spheres > 0.15 m off a box
    double maxObstaclePen = 0, pelvisRestY = 0, obstacleGapRest = 1e9; // DESIGN M2c
    bool reached = false; // DESIGN M4a: catchfall engaged
    double handFloorT = -1, trunkFloorT = -1, handAhead = 0; // DESIGN M4a: first floor contacts (s), hand lead (m)
    int touchingRest = 0, maxTouching = 0; // own capsules within 1 cm of the other body: at the end / most at once
    double activeStepUs = 0; int activeSteps = 0; // cost per simulating step
    // DESIGN M9, deg: means over 0.4-1.4 s (a landing bumps the arm for a frame or two), tone samples
    double fenceExtElbow = 0, fenceExtFwd = 0, fenceFlexElbow = 0, fenceN = 0, fenceToneHold = 0, fenceToneAfter = 1;
    double fenceExtMax = 0, fenceFlexMin = 1e9, fenceToneMid = -1; // per-sample bounds (a real flail), tone at hold+0.15
    bool fenceIgnoredOk = true;
    double fenceRelMaxW = 0, fenceChestY0 = -1, fenceChestRise = 0; // release: max arm |ω| (throw), chest lift (push-up)
    double headDispX = 0, headDispLeft = 0, pelvisDispX = 0, pelvisDispLeft = 0, pelvisDrop03 = 0, maxToneAt50ms = 0;
    double maxSelfPen = 0;
    int spinClamps = 0;
    double clutchMin06 = 1e9, clutchRest = -1; // DESIGN M4b: hand-to-wound distance, min before 0.6 s / at the end
    int armsUp = 0; // DESIGN M13: upper arms pointing up the spine at rest (elbow beyond the shoulder, "arms over head")
    double softExcessRest = 0; // deg past the anatomical ellipse at the end (DESIGN M3a-B)
    int softSeg = -1;
    std::string failWhy;
    int failSeg = -1;
    double failValue = 0;
    int rollSeg = -1;
    double rollT = 0, rollOmega = 0; // after the start window (DESIGN M2b)
    std::string worstSelfPair;
    std::vector<double> finalState;
};

bool g_robust = false; // --robust: robustness sweeps (RD_ADV), exit 1 only on blow-up, NaN or never asleep
int g_robustFails = 0;
double g_handPenMax = 0; int g_handPenRuns = 0; // LOG hands: hand-tip penetration into non-adjacent capsules
long long g_nearStopFrames = 0, g_nearStopSeg[rd::kSegCount] = {}; // DESIGN M8: joint-frames within 2° of a hard stop

// Probe for DESIGN M5 advanced settings: RD_ADV="key=value" sets one plugin [advanced] key on every ragdoll.
int g_armsUp = 0, g_arms = 0, g_sleepN = 0; // DESIGN M13 report
double g_stepUs = 0; long long g_steps = 0; // DESIGN M14 cost
double g_sleepSum = 0, g_elbowSum = 0, g_kneeSum = 0;

void ApplyAdvEnv(RagdollParams& p)
{
    const char* e = std::getenv("RD_ADV"); // "k=v" or "k=v,k=v"
    if (!e) return;
    for (std::string rest = e; !rest.empty();) {
    size_t c = rest.find(',');
    std::string kv = rest.substr(0, c), k = kv.substr(0, kv.find('='));
    rest = c == std::string::npos ? "" : rest.substr(c + 1);
    double v = std::atof(kv.substr(kv.find('=') + 1).c_str());
    if (k == "linearDamping") p.solver.linearDamping = v;
    else if (k == "angularDamping") p.solver.angularDamping = v;
    else if (k == "staticFriction") p.solver.staticFriction = v, p.solver.dynamicFriction = std::fmin(p.solver.dynamicFriction, v);
    else if (k == "dynamicFriction") p.solver.dynamicFriction = std::fmin(v, p.solver.staticFriction);
    else if (k == "sleepThreshold") p.sleepEnergyPerKg = v;
    else if (k == "bodyMassKg") p.massKg *= v / 80;
    else if (k == "toneHead") p.toneK[GHead] *= v;
    else if (k == "toneTrunk") p.toneK[GTrunk] *= v;
    else if (k == "toneArms") p.toneK[GArmL] *= v, p.toneK[GArmR] *= v;
    else if (k == "toneLegs") p.toneK[GLegL] *= v, p.toneK[GLegR] *= v;
    else if (k == "softMarginDeg") p.softMarginDeg = v; // DESIGN M8
    else if (k == "softZoneK") p.softZoneK = v;
    else if (k == "settleRamp") p.settleRamp = v;
    else if (k == "handFrac") p.handFrac = v;
    else if (k == "neutralK") p.neutralK = v;
    else if (k == "residualTone") p.residualTone = v;
    else if (k == "residualEnd") p.residualEnd = v;
    else if (k == "jointDamping") p.solver.jointAngularDamping = v;
    else std::fprintf(stderr, "RD_ADV: unknown key %s\n", k.c_str()), std::exit(2);
    }
}

Result Run(const Scenario& sc, const char* csvDir)
{
    const int n = int(kBones.size());
    std::mt19937 rng(1234);
    std::uniform_real_distribution<float> u(-3.14159f, 3.14159f);
    std::vector<Mat34> bind(n), pose0(n), pose1(n);
    for (int i = 0; i < n; ++i) { // random bone frame per bone: G = T(pos) · R_random
        Vec3 axis{u(rng), u(rng), u(rng)};
        float l = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
        bind[i] = Mul(Translate(kBones[i].pos), RotationAxisAngle({axis.x / l, axis.y / l, axis.z / l}, u(rng)));
    }
    auto posed = [&](float tilt, float yaw, bool offset = true) { // offset: sc.offset (false for the pile's base body)
        std::vector<Mat34> w(n);
        Mat34 entity = Mul(Translate(offset ? sc.offset : Vec3{0, 0, 0}), Mul(RotationAxisAngle({0, 1, 0}, yaw), Scale(sc.scale)));
        // tilt about the ankles (forward fall: +Z goes down, rotate about +X by +tilt moves +Y towards +Z)
        Mat34 tiltM = Mul(Translate({0, 0.05f, 0}), Mul(RotationAxisAngle({1, 0, 0}, tilt), Translate({0, -0.05f, 0})));
        for (int i = 0; i < n; ++i) {
            Mat34 g = bind[i];
            if (sc.armsDown && (i >= 8 && i <= 10)) { // left arm down about the shoulder
                g = Mul(Mul(Translate({0.18f, 1.43f, 0}), Mul(RotationAxisAngle({0, 0, 1}, -1.3f), Translate({-0.18f, -1.43f, 0}))), g);
            }
            if (sc.armsDown && (i >= 12 && i <= 14)) {
                g = Mul(Mul(Translate({-0.18f, 1.43f, 0}), Mul(RotationAxisAngle({0, 0, 1}, 1.3f), Translate({0.18f, -1.43f, 0}))), g);
            }
            if (sc.elbowRAngle != 0 && (i == 13 || i == 14)) {
                Vec3 ax{float(sc.elbowRAxis.x), float(sc.elbowRAxis.y), float(sc.elbowRAxis.z)};
                g = Mul(Mul(Translate({-0.46f, 1.43f, 0}), Mul(RotationAxisAngle(ax, float(sc.elbowRAngle)), Translate({0.46f, -1.43f, 0}))), g);
            }
            w[i] = Mul(entity, Mul(tiltM, Mul(RotationAxisAngle({1, 0, 0}, -sc.lieBack), g)));
        }
        return w;
    };
    pose0 = posed(0, sc.yaw);
    for (Mat34& m : pose0) m = Mul(Translate({float(sc.pose0Shift), 0, 0}), m);
    pose1 = posed(sc.tiltPerFrame, sc.yaw);

    RagdollParams params;
    if (std::getenv("RD_ADAPTIVE")) params.profile = MotionProfile::For(19);
    params.massKg = 80 * sc.scale * sc.scale * sc.scale;
    if (sc.hitImpulse >= 0) params.hitImpulse = sc.hitImpulse;
    params.catchFall = sc.catchFall;
    if (sc.maxSimTime > 0) params.maxSimTime = sc.maxSimTime;
    if (sc.settleRamp >= 0) params.settleRamp = sc.settleRamp;
    if (sc.maxBlendSpeed >= 0) params.maxBlendSpeed = sc.maxBlendSpeed;
    if (sc.limitSpeed >= 0) params.solver.maxLimitCorrectionSpeed = sc.limitSpeed;
    ApplyAdvEnv(params);
    PlanesWorld world;
    world.planes = sc.walls;
    world.boxes = sc.boxes;
    Ragdoll rag;
    Result r;
    std::vector<StaticCapsule> obs; // DESIGN M2c pile: the first body's capsules at rest
    if (sc.pile) {
        std::vector<Mat34> b0 = posed(0, 0, false), b1 = posed(0.010f, 0, false);
        Ragdoll base;
        if (base.Init(MakeMap(), n, bind.data(), b0.data(), b1.data(), 1.0 / 60, sc.floorY, params)) {
            for (int f = 0; f < 300; ++f) base.Step(1.0 / 60, &world);
            base.AppendWorldCapsules(obs);
        }
    }
    if (!rag.Init(MakeMap(), n, bind.data(), pose0.data(), pose1.data(), 1.0 / 60, sc.floorY, params)) {
        std::printf("%s: Init failed\n", sc.name.c_str());
        r.ok = false;
        return r;
    }
    if (g_verbose && sc.name == "drop_forward") { // DESIGN M2b: list the excluded pairs
        std::printf("  self pairs enabled=%zu, excluded:", rag.SelfPairs().size());
        for (int i = 0; i < kSegCount; ++i)
            for (int k = i + 1; k < kSegCount; ++k) {
                bool on = false;
                for (const CapsulePair& pr : rag.SelfPairs()) on = on || (pr.i == i && pr.j == k);
                if (!on) std::printf(" %d-%d", i, k);
            }
        std::printf("\n");
    }
    const V3 pelvis0 = rag.Bodies()[Pelvis].x, head0 = rag.Bodies()[Head].x, left0 = rag.LeftDir();
    if (Len(sc.blast) > 0) {
        const double u[4] = {0.2, 0.9, 0.5, 0.7}; // DESIGN M12: fixed per-limb spin factors (deterministic)
        rag.AddBlast(sc.blast, u);
    }
    if (sc.zone != Zone::None) {
        bool leg = sc.zone == Zone::LegL || sc.zone == Zone::LegR;
        V3 push = leg ? left0 * -double(sc.push) : V3{double(sc.push), 0, 0}; // from the left = pushed rightward
        rag.SetHit(sc.zone, push, 1.0, sc.clutch);
        if (sc.fenceArm >= 0) {
            rag.SetFence(Head, sc.fenceHold);     // DESIGN M9: a bad arm and a zero hold are ignored
            rag.SetFence(sc.fenceArm, 0);
            r.fenceIgnoredOk = rag.FenceArm() < 0;
            rag.SetFence(sc.fenceArm, sc.fenceHold);
        } else if (sc.zone == Zone::Torso) {
            rag.SetFence(UpperArmL, 1.0); // ignored: not a head shot
            if (rag.FenceArm() >= 0) r.fenceIgnoredOk = false;
        }
    }
    bool did50 = false;
    { // round trip: before any step, the driven bones reproduce pose1
        std::vector<Mat34> out(n);
        std::vector<char> drivenC(n);
        bool driven[64];
        rag.BoneWorld(out.data(), driven);
        for (int i = 0; i < n; ++i) {
            if (!driven[i]) continue;
            for (int rr = 0; rr < 3; ++rr)
                for (int c = 0; c < 4; ++c) r.roundTrip = std::fmax(r.roundTrip, std::fabs(out[i].m[rr][c] - pose1[i].m[rr][c]));
        }
    }
    FILE* csv = nullptr;
    if (csvDir) {
        std::string path = std::string(csvDir) + "/" + sc.name + ".csv";
        csv = std::fopen(path.c_str(), "w");
        if (csv) std::fprintf(csv, "frame,t,ke,lowest,jointErr,limitDeg,pelvisX,pelvisY,pelvisZ,asleep\n");
    }
    double t = 0;
    unsigned lcg = 12345;
    for (int f = 0; t < (sc.fenceArm >= 0 ? 8.0 : 5.0); ++f) { // DESIGN M9: 3 s hold + 2 s release, then settle
        double dt = sc.dt;
        if (sc.jitterDt) {
            lcg = lcg * 1664525u + 1013904223u;
            dt = 0.010 + 0.040 * (lcg >> 8) / double(1u << 24);
        }
        ZeroNormalWorld zero;
        bool wasActive = !rag.Asleep() && !rag.Failed();
        auto ts = std::chrono::steady_clock::now();
        rag.Step(dt, sc.zeroNormals ? static_cast<const World*>(&zero) : &world, obs.empty() ? nullptr : &obs);
        if (f == 0) r.ghosts1 = __builtin_popcountll(rag.Ghosts()); // fix F: spheres ghosted on the first frame
        if (wasActive) {
            r.activeStepUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - ts).count();
            ++r.activeSteps;
        }
        if (!obs.empty() && t > 10.0 / 60) {
            r.maxObstaclePen = std::fmax(r.maxObstaclePen, rag.MaxObstaclePenetration(obs));
            r.maxTouching = std::max(r.maxTouching, rag.CapsulesTouching(obs, 0.01));
        }
        if (!did50 && t + dt >= 0.05) { // tone at the first frame end at or after 50 ms (DESIGN M3a LIMP)
            did50 = true;
            for (int g = 0; g < kGroupCount; ++g) r.maxToneAt50ms = std::fmax(r.maxToneAt50ms, rag.Tone(Group(g)));
        }
        if (sc.fenceArm >= 0) { // DESIGN M9: the pose during the hold (after 0.4 s to reach it), the tone around it
            const auto& B = rag.Bodies();
            auto ang = [](V3 a, V3 b) { return std::acos(std::fmax(-1.0, std::fmin(1.0, Dot(Norm(a), Norm(b))))) * 57.29578; };
            auto axis = [&](int s) { return Rotate(B[s].q, {0, 1, 0}); };
            int ext = sc.fenceArm, flx = ext == UpperArmL ? UpperArmR : UpperArmL;
            if (t >= 0.4 && t <= 1.4) {
                r.fenceExtMax = std::fmax(r.fenceExtMax, ang(axis(ext), axis(ext + 1)));
                r.fenceFlexMin = std::fmin(r.fenceFlexMin, ang(axis(flx), axis(flx + 1)));
                r.fenceExtElbow += ang(axis(ext), axis(ext + 1));
                r.fenceExtFwd += ang(axis(ext), rag.ChestForward());
                r.fenceFlexElbow += ang(axis(flx), axis(flx + 1));
                ++r.fenceN;
            }
            const double hd = sc.fenceHold;
            if (t >= hd - 0.1 && t <= hd) r.fenceToneHold = std::fmax(r.fenceToneHold, rag.Tone(GArmL));
            const double ts = t + dt; // the ragdoll's clock after this step (t is advanced at the end of the frame)
            if (ts > hd && ts <= hd + Ragdoll::kFenceRelease) { // the release (after it the arm is limp: up to 16 rad/s settling, LOG M9): user 2026-11-28 "throw", "push-up"
                for (int s : {UpperArmL, ForearmL, UpperArmR, ForearmR})
                    r.fenceRelMaxW = std::fmax(r.fenceRelMaxW, Len(B[s].omega - B[Chest].omega));
                if (r.fenceChestY0 < 0) r.fenceChestY0 = B[Chest].x.y;
                r.fenceChestRise = std::fmax(r.fenceChestRise, B[Chest].x.y - r.fenceChestY0);
            }
            const double rel = Ragdoll::kFenceRelease;
            if (r.fenceToneMid < 0 && ts > hd + 0.1 * rel && ts < hd + rel) // on the ramp: error vs the exact value
                r.fenceToneMid = std::fabs(rag.Tone(GArmL) - (1 - (ts - hd) / rel) * (1 - (ts - hd) / rel) * (1 + 2 * (ts - hd) / rel));
            if (ts >= hd + Ragdoll::kFenceRelease + 0.1 && ts <= hd + Ragdoll::kFenceRelease + 0.2) r.fenceToneAfter = std::fmin(r.fenceToneAfter, rag.Tone(GArmL));
        }
        for (int g = 0; g < kGroupCount; ++g) r.cnsResidual = std::fmax(r.cnsResidual, sc.zone == Zone::Cns ? rag.ResidualTone(Group(g)) : 0.0);
        if (t + dt <= 0.3) // max pelvis drop over the first 0.3 s (DESIGN M3a hold)
            r.pelvisDrop03 = std::fmax(r.pelvisDrop03, pelvis0.y - rag.Bodies()[Pelvis].x.y);
        r.maxPlanes = std::max(r.maxPlanes, rag.Planes().size());
        { // DESIGN M4a: who touches the floor first, hands or trunk
            const auto& caps = rag.Capsules();
            auto low = [&](int seg, V3* where) {
                const Capsule& c = caps[seg];
                const Body& b = rag.Bodies()[c.body];
                V3 p1 = b.WorldPoint(c.a), p2 = b.WorldPoint(c.b);
                V3 p = p1.y < p2.y ? p1 : p2;
                if (where) *where = p;
                return p.y - c.radius - sc.floorY;
            };
            const Body& chest = rag.Bodies()[Chest];
            V3 hl, hr;
            // a clutching hand doesn't count (DESIGN M4b: the free hand lands first)
            double handL = rag.ClutchArm() == UpperArmL ? 1e9 : low(ForearmL, &hl);
            double handR = rag.ClutchArm() == UpperArmR ? 1e9 : low(ForearmR, &hr);
            double hand = std::fmin(handL, handR);
            double trunk = std::fmin(std::fmin(low(Chest, nullptr), low(Head, nullptr)), low(Spine, nullptr));
            if (r.handFloorT < 0 && hand < 0.01) {
                r.handFloorT = t;
                V3 fall{chest.v.x, 0, chest.v.z};
                V3 h = handL < handR ? hl : hr;
                if (Len(fall) > 1e-3) r.handAhead = Dot(h - chest.x, fall * (1.0 / Len(fall)));
            }
            if (r.trunkFloorT < 0 && trunk < 0.01) r.trunkFloorT = t;
        }
        if (rag.ClutchArm() >= 0 && t <= 0.6) r.clutchMin06 = std::fmin(r.clutchMin06, rag.ClutchDist());
        t += dt;
        if (rag.Failed()) {
            r.failed = true;
            r.failWhy = rag.FailReason(&r.failSeg, &r.failValue);
            if (g_verbose) {
                std::printf("  %s blew up at frame %d:\n", sc.name.c_str(), f);
                const char* segNames[kSegCount] = {"pelvis", "spine", "chest", "head", "uarmL", "farmL",
                                                   "uarmR", "farmR", "thighL", "calfL", "thighR", "calfR"};
                for (int b = 0; b < kSegCount; ++b) {
                    const Body& body = rag.Bodies()[b];
                    std::printf("    %-7s |v|=%8.3f |w|=%8.3f wLong=%8.3f y=%7.3f dPelvis=%6.3f\n", segNames[b],
                                Len(body.v), Len(body.omega), Dot(body.omega, Rotate(body.q, {0, 1, 0})), body.x.y,
                                Len(body.x - rag.Bodies()[Pelvis].x));
                }
            }
            break;
        }
        const bool early = t <= 10.0 / 60; // the first 10 frames at 60 fps: start overlap
        if (!early) {
            int wp = -1;
            double sp = rag.MaxSelfPenetration(&wp);
            if (sp > r.maxSelfPen) {
                r.maxSelfPen = sp;
                const CapsulePair& pr = rag.SelfPairs()[wp];
                r.worstSelfPair = std::to_string(pr.i) + "-" + std::to_string(pr.j) + "@f" + std::to_string(f);
            }
        }
        if (!early) r.minFloor = std::fmin(r.minFloor, rag.LowestContactHeight(0.0)); // frames 0-9: start overlap
        for (const ShapePoint& sp : rag.Shapes()) // depth of spheres inside boxes (LOG F)
            for (const Box& b : sc.boxes) {
                V3 c = rag.Bodies()[sp.body].WorldPoint(sp.local);
                V3 q{std::clamp(c.x, b.lo.x, b.hi.x), std::clamp(c.y, b.lo.y, b.hi.y), std::clamp(c.z, b.lo.z, b.hi.z)};
                double out = Len(c - q); // true distance outside; 0 when the centre is inside
                double dx = std::fmin(c.x - b.lo.x, b.hi.x - c.x), dy = std::fmin(c.y - b.lo.y, b.hi.y - c.y),
                       dz = std::fmin(c.z - b.lo.z, b.hi.z - c.z);
                double depth = out > 0 ? -out : std::fmin(dx, std::fmin(dy, dz)); // > 0: centre inside
                r.maxBoxPen = std::fmax(r.maxBoxPen, depth + sp.radius);
            }
        for (const ContactPlane& w : sc.walls) { // every sphere surface, every frame
            for (const ShapePoint& sp : rag.Shapes()) {
                V3 c = rag.Bodies()[sp.body].WorldPoint(sp.local);
                double pen = sp.radius - (Dot(w.n, c) - w.d);
                if (g_verbose && pen > 0.005) {
                    bool havePlane = false;
                    for (const ContactPlane& pl : rag.Planes()) havePlane = havePlane || Dot(pl.n, w.n) > 0.95;
                    std::printf("    wallpen frame=%d body=%d r=%.3f pen=%.4f wallPlane=%d planes=%zu |v|=%.2f\n", f,
                                sp.body, sp.radius, pen, havePlane, rag.Planes().size(), Len(rag.Bodies()[sp.body].v));
                }
                r.maxWallPen = std::fmax(r.maxWallPen, pen);
            }
        }
        if (t > 0.5) { // LOG hands: palm centre 0.09 m past the wrist, whatever the capsule covers
            const auto& C = rag.Capsules();
            const auto& B = rag.Bodies();
            for (int fa : {ForearmL, ForearmR}) {
                if (rag.ClutchArm() + 1 == fa) continue; // that hand is meant to press on the wound (M4b)
                const double ext = 0.09; // palm centre 0.09 m past the wrist (Capsules() end at the wrist)
                V3 tip = B[fa].WorldPoint(C[fa].b + V3{0, ext, 0});
                for (int k = 0; k < kSegCount; ++k) {
                    if (k == fa || k == fa - 1) continue; // own forearm and upper arm
                    V3 a = B[k].WorldPoint(C[k].a), b = B[k].WorldPoint(C[k].b), c1, c2;
                    ClosestSegmentPoints(tip, tip, a, b, &c1, &c2);
                    r.handPen = std::fmax(r.handPen, 0.04 + C[k].radius - Len(c2 - c1));
                }
            }
        }
        g_nearStopFrames += rag.JointsNearStop(2 * 3.14159265 / 180, g_nearStopSeg); // DESIGN M8: joint-frames at a hard stop
        int worst = -1;
        double lim = rag.MaxLimitViolation(&worst) * 180 / 3.14159265;
        if (lim > r.maxLimitDeg) {
            r.maxLimitDeg = lim;
            r.worstJoint = worst;
            r.worstFrame = f;
        }
        if (early) r.minFloorEarly = std::fmin(r.minFloorEarly, rag.LowestContactHeight(0.0));
        if (!rag.Calm()) r.restTime = -1;
        else if (r.restTime < 0) r.restTime = t;
        if (r.settleTime < 0 && rag.Asleep()) r.settleTime = t;
        for (int s = UpperArmL; s < kSegCount; ++s) {
            const Body& b = rag.Bodies()[s];
            double roll = std::fabs(Dot(b.omega, Rotate(b.q, {0, 1, 0})));
            if (roll > r.maxLimbRoll) {
                r.maxLimbRoll = roll;
                r.rollSeg = s;
                r.rollT = t;
                r.rollOmega = Len(b.omega);
            }
        }
        if (r.settleTime >= 0) r.jointErrAfter = std::fmax(r.jointErrAfter, rag.MaxJointError());
        const Body& pelvis = rag.Bodies()[Pelvis];
        if (csv) std::fprintf(csv, "%d,%.4f,%.5f,%.5f,%.6f,%.3f,%.4f,%.4f,%.4f,%d\n", f, t, rag.KineticEnergy(),
                              rag.LowestContactHeight(0.0), rag.MaxJointError(), rag.MaxLimitViolation() * 57.29578,
                              pelvis.x.x, pelvis.x.y, pelvis.x.z, rag.Asleep() ? 1 : 0);
    }
    if (csv) std::fclose(csv);
    // wall penetration: every contact sphere's surface against every wall plane, at the end and (via planes) during
    for (const Body& b : rag.Bodies()) {
        r.finite = r.finite && std::isfinite(b.x.x + b.x.y + b.x.z + b.q.w);
        r.finalState.insert(r.finalState.end(), {b.x.x, b.x.y, b.x.z, b.q.x, b.q.y, b.q.z, b.q.w});
    }
    if (rag.Asleep() && r.jointErrAfter == 0) r.jointErrAfter = rag.MaxJointError();
    r.spinClamps = rag.SpinClamps();
    r.clutchRest = rag.ClutchDist();
    r.timedOut = rag.TimedOut();
    r.keEnd = rag.KineticEnergy() / rag.Bodies().size(); // J per body at the end (settle ramp check)
    r.ghostsEnd = __builtin_popcountll(rag.Ghosts());
    r.softExcessRest = rag.MaxSoftLimitExcess(&r.softSeg) * 57.29578;
    V3 disp = rag.Bodies()[Pelvis].x - pelvis0;
    r.pelvisDispX = disp.x;
    r.pelvisRestY = rag.Bodies()[Pelvis].x.y;
    r.topRestY = std::fmax(r.pelvisRestY, std::fmax(rag.Bodies()[Chest].x.y, rag.Bodies()[Head].x.y));
    r.pelvisRestZ = rag.Bodies()[Pelvis].x.z;
    for (const ShapePoint& sp : rag.Shapes()) {
        V3 c = rag.Bodies()[sp.body].WorldPoint(sp.local);
        bool near = false; // within 0.15 m of a box footprint: may lean on its edge
        for (const Box& b : sc.boxes)
            near = near || (c.x >= b.lo.x - 0.15 && c.x <= b.hi.x + 0.15 && c.z >= b.lo.z - 0.15 && c.z <= b.hi.z + 0.15);
        if (!near && !sc.boxes.empty()) r.outsideBoxY = std::fmax(r.outsideBoxY, c.y - sp.radius - sc.floorY);
        for (const Box& b : sc.boxes) // resting on air at the box-top height, away from the box: the levitation bug
            if (!near && std::fabs(c.y - sp.radius - b.hi.y) < 0.03) ++r.onAirAtTop;
    }
    r.reached = rag.Reached();
    r.obstacleGapRest = obs.empty() ? 1e9 : -rag.MaxObstaclePenetration(obs); // closest capsule gap at the end
    r.touchingRest = obs.empty() ? 0 : rag.CapsulesTouching(obs, 0.01);
    r.pelvisDispLeft = Dot(disp, left0);
    V3 hd = rag.Bodies()[Head].x - head0;
    r.headDispX = hd.x;
    { // DESIGN M13 end pose: upper arm (shoulder → elbow, via COMs) along the spine (pelvis → chest)
        const auto& B = rag.Bodies();
        V3 up = Norm(B[Chest].x - B[Pelvis].x);
        for (Seg ua : {UpperArmL, UpperArmR}) r.armsUp += Dot(Norm(B[ua + 1].x - B[ua].x), up) > 0.5;
        auto ang = [&](Seg s) { const Joint& j = rag.Joints()[s - 1]; return HingeAngle(j, B[j.a].q, B[j.b].q) * 57.2958; };
        g_elbowSum += ang(ForearmL) + ang(ForearmR), g_kneeSum += ang(CalfL) + ang(CalfR);
    }
    r.headDispLeft = Dot(hd, left0);
    if (r.failed && std::getenv("RD_ADV")) std::printf("ADV-BLOWUP %s: %s\n", sc.name.c_str(), r.failWhy.c_str());
    return r;
}

} // namespace

// LOG "Moving objects": a dropped rifle (0.89 x 0.28 x 0.06 m) falls at the logged 0.86 m/s from hand height and
// tilts flat while a body falls forward; 180 placements and spawn times. invisible: rays never see it (the old build).
struct RifleStats { int runs = 0, fails = 0; long insideFrames = 0, restInside = 0; };
RifleStats RunRifle(bool invisible, bool verbose)
{
        const int n = int(kBones.size());
    RifleStats r;
    for (int yawI = 0; yawI < 2; ++yawI)
        for (double x0 : {-0.45, -0.2, 0.0, 0.2, 0.45})
            for (double z0 : {0.0, 0.3, 0.6, 0.9, 1.2, 1.5})
                for (double spawn : {0.0, 0.4, 1.5}) {
                    std::vector<Mat34> bind(n), p0(n), p1(n);
                    Mat34 tiltM = Mul(Translate({0, 0.05f, 0}), Mul(RotationAxisAngle({1, 0, 0}, 0.010f), Translate({0, -0.05f, 0})));
                    for (int i = 0; i < n; ++i) {
                        bind[i] = Translate(kBones[i].pos);
                        p0[i] = bind[i];
                        p1[i] = Mul(tiltM, bind[i]);
                    }
                    RagdollParams params;
                    ApplyAdvEnv(params);
                    Ragdoll rag;
                    PlanesWorld world;
                    if (!rag.Init(MakeMap(), n, bind.data(), p0.data(), p1.data(), 1.0 / 60, 0.0, params)) continue;
                    V3 longAx = yawI ? V3{0, 0, 1} : V3{1, 0, 0};
                    const double dt = 1.0 / 144, vFall = 0.86, y0 = 1.46, yRest = 0.03, fallT = (y0 - yRest) / vFall;
                    bool failed = false;
                    for (int f = 0; f < 144 * 6 && !failed; ++f) {
                        double tt = f * dt - spawn;
                        world.oboxes.clear();
                        if (tt >= 0) {
                            double a = std::min(tt / fallT, 1.0); // fall and tilt from upright to flat together
                            double th = a * 1.5708;
                            V3 up{0, 1, 0}, side = Cross(up, longAx); // rotate (up, side) about the long axis
                            V3 a1 = up * std::cos(th) + side * std::sin(th), a2 = side * std::cos(th) - up * std::sin(th);
                            OBox b{{x0, y0 - vFall * std::min(tt, fallT), z0}, {longAx, a1, a2}, {0.445, 0.14, 0.03}};
                            b.c.y = std::max(b.c.y, 0.14 * std::cos(th) + 0.03 * std::sin(th));
                            world.oboxes.push_back(b);
                        }
                        std::vector<OBox> keep = world.oboxes;
                        if (invisible) world.oboxes.clear();
                        rag.Step(dt, &world);
                        world.oboxes = keep;
                        failed = rag.Failed();
                        if (!keep.empty() && !failed) { // spheres that overlap the rifle (clipping)
                            int in = 0;
                            for (const ShapePoint& sp : rag.Shapes()) {
                                V3 c = rag.Bodies()[sp.body].WorldPoint(sp.local) - keep[0].c;
                                double ex[3] = {keep[0].h.x, keep[0].h.y, keep[0].h.z};
                                double dsq = 0;
                                for (int a = 0; a < 3; ++a) {
                                    double o = std::fabs(Dot(c, keep[0].ax[a])) - ex[a];
                                    if (o > 0) dsq += o * o;
                                }
                                in += dsq < 0.5 * sp.radius * 0.5 * sp.radius; // half a radius deep or more
                            }
                            r.insideFrames += in > 0;
                            if (f == 144 * 6 - 1) r.restInside += in > 0;
                        }
                    }
                    ++r.runs;
                    if (failed) {
                        ++r.fails;
                        int seg; double v;
                        const char* why = rag.FailReason(&seg, &v);
                        if (verbose) std::printf("  FAIL yaw%d x=%.2f z=%.2f spawn=%.1f: %s seg %d %.1f planes %zu\n", yawI, x0, z0, spawn, why, seg, v, rag.Planes().size());
                    }
                }
    return r;
}

// DESIGN M13 review: a reused Ragdoll (Init twice, as the plugin's shadow slots do) behaves like a fresh one
bool CheckReuse()
{
    const int n = int(std::size(kBones));
    std::vector<Mat34> bind(n), tilt(n);
    for (int i = 0; i < n; ++i) bind[i] = Translate(kBones[i].pos), tilt[i] = Mul(RotationAxisAngle({1, 0, 0}, 0.3f), bind[i]);
    RagdollParams params;
    PlanesWorld world;
    world.planes = {{{0, 1, 0}, 0.0}};
    auto run = [&](Ragdoll& r, const std::vector<Mat34>& pose) {
        if (!r.Init(MakeMap(), n, bind.data(), pose.data(), pose.data(), 1.0 / 60, 0.0, params)) return false;
        r.SetHit(Zone::Torso, {1, 0, 0}, 0.5, false);
        for (int f = 0; f < 120; ++f) r.Step(1.0 / 60, &world);
        return true;
    };
    Ragdoll reused, fresh;
    bool ok = run(reused, tilt) && run(reused, bind) && run(fresh, bind);
    double d = 0;
    for (int s = 0; ok && s < kSegCount; ++s) d = std::fmax(d, Len(reused.Bodies()[s].x - fresh.Bodies()[s].x));
    ok = ok && d < 1e-9;
    std::printf("M13 reuse check: %s (max body difference %.2e m)\n", ok ? "PASS" : "FAIL", d);
    return ok;
}

// DESIGN M12 unit check: AddBlast keeps the COM velocity, legs lag, arm/thigh spin signs, randomness, overhead uniform
bool CheckAddBlast()
{
    const int n = int(std::size(kBones));
    auto make = [&](Ragdoll& rag) {
        std::vector<Mat34> bind(n);
        for (int i = 0; i < n; ++i) bind[i] = Translate(kBones[i].pos);
        RagdollParams params;
        return rag.Init(MakeMap(), n, bind.data(), bind.data(), bind.data(), 1.0 / 60, 0.0, params);
    };
    auto com = [](const Ragdoll& r) {
        V3 p{};
        double m = 0;
        for (const Body& b : r.Bodies()) if (b.invMass > 0) p += b.v * (1 / b.invMass), m += 1 / b.invMass;
        return p * (1 / m);
    };
    Ragdoll a, b, c, z;
    if (!make(a) || !make(b) || !make(c) || !make(z)) return false;
    const V3 v0a = com(a);
    const double u1[4] = {0, 0.3, 0.6, 1}, u2[4] = {1, 0.7, 0.4, 0};
    const V3 v{3, 1, 0};
    a.AddBlast(v, u1), b.AddBlast(v, u2), c.AddBlast({0, 2, 0}, u1), z.AddBlast({}, u1);
    const auto& A = a.Bodies();
    bool ok = Len(com(a) - v0a - v) < 1e-9 && A[CalfL].v.x < A[Chest].v.x && A[Chest].v.x > v.x;
    // arm hanging down, blast along +x: ω about cross(-up, x) = +z... tip moves +x; thighs the other way
    ok = ok && A[UpperArmL].omega.z > 0 && A[UpperArmR].omega.z > 0 && A[ThighL].omega.z < 0 && A[ThighR].omega.z < 0;
    ok = ok && std::fabs(A[UpperArmL].omega.z - b.Bodies()[UpperArmL].omega.z) > 1;
    for (const Body& x : c.Bodies()) ok = ok && std::fabs(x.v.y - 2) < 1e-9 && Len(x.omega) < 1e-12; // overhead: uniform
    for (const Body& x : z.Bodies()) ok = ok && Len(x.v) < 1e-12 && Len(x.omega) < 1e-12;
    for (const Body& x : A) ok = ok && std::isfinite(x.v.x) && std::isfinite(x.omega.z);
    std::printf("M12 AddBlast unit check: %s (chest %.2f calf %.2f armL w %.2f thighL w %.2f)\n", ok ? "PASS" : "FAIL",
                A[Chest].v.x, A[CalfL].v.x, A[UpperArmL].omega.z, A[ThighL].omega.z);
    return ok;
}

// A rapidly pitching animation can contribute enough angular momentum to
// invert a body at handoff even when every segment passes the speed checks.
static bool LaunchChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    for (int fps : {30, 60, 144}) for (float yaw : {0.f, 1.4f, -2.7f}) {
        const double dt = 1.0 / fps;
        const auto facing = RotationAxisAngle({0, 1, 0}, yaw);
        for (double pitch : {-6.0, 2.0, 9.0}) {
            const auto prev = Mul(Translate({0, 1, float(1.5 * dt)}),
                Mul(RotationAxisAngle({1, 0, 0}, float(pitch * dt)), Translate({0, float(-1 - 1.5 * dt), 0})));
            std::vector<Mat34> a, b;
            for (const auto& bone : bind) {
                a.push_back(Mul(facing, Mul(prev, bone)));
                b.push_back(Mul(facing, bone));
            }
            Ragdoll raw, saved;
            RagdollParams p;
            p.profile = MotionProfile::For(19);
            const int n = int(bind.size());
            if (!raw.Init(MakeMap(), n, bind.data(), a.data(), b.data(), dt, 0, p) ||
                !saved.Init(MakeMap(), n, bind.data(), a.data(), b.data(), dt, 0, p, b.data())) return false;
            if (saved.StartedAtRest() || std::abs(saved.StartPitch() - pitch) > 0.2) return false;
            V3 delta{};
            const V3 correction = raw.Bodies()[Pelvis].omega - saved.Bodies()[Pelvis].omega;
            for (int s = 0; s < kSegCount; ++s) {
                const Body& x = raw.Bodies()[s];
                const Body& y = saved.Bodies()[s];
                delta += (x.v - y.v) * (1 / x.invMass);
                if (Len(x.x - y.x) > 1e-8 || Len(x.omega - y.omega - correction) > 1e-8) return false;
                if (pitch < 3.5 && (Len(x.v - y.v) > 1e-8 || Len(correction) > 1e-8)) return false;
            }
            if (Len(delta) > 1e-6) return false;
            if (pitch < 3.5) continue;
            if (Len(correction) < 5.0) return false;
            PlanesWorld world;
            saved.SetHit(Zone::Torso, -saved.ChestForward(), 0.2);
            for (int f = 1; f <= 9 * fps && saved.Running(); ++f) {
                saved.Step(dt, &world);
                const auto& bodies = saved.Bodies();
                if (f * dt <= 0.4 && bodies[Head].x.y < bodies[Pelvis].x.y - 0.30) return false;
            }
            if (!saved.Asleep() || saved.Failed() || saved.TimedOut()) return false;
        }
    }
    return true;
}

// Compare the same moving pose with and without saved-pose spin control.
// Then let a fast turn carry the wrist into a fixed wall or desk.
static bool YawChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    const int n = int(bind.size());
    RagdollParams p;
    p.profile = MotionProfile::For(11);
    for (int fps : {30, 60, 144}) for (bool desk : {false, true}) {
        const double dt = 1.0 / fps;
        const double angle = desk ? -0.3 : 0.3;
        const V3 v{std::sin(angle), 0, std::cos(angle)};
        for (double rate : {-6.0, -1.0, 1.0, 6.0}) {
            auto before = bind;
            const auto prev = Mul(Translate({float(-v.x * dt), 0, float(-v.z * dt)}),
                                  RotationAxisAngle({0, 1, 0}, float(-rate * dt)));
            for (auto& bone : before) bone = Mul(prev, bone);
            Ragdoll raw, saved;
            if (!raw.Init(MakeMap(), n, bind.data(), before.data(), bind.data(), dt, 0, p) ||
                !saved.Init(MakeMap(), n, bind.data(), before.data(), bind.data(), dt, 0, p, bind.data())) return false;
            if (saved.StartedAtRest() || std::abs(saved.StartYaw() - rate) > 0.2) return false;
            const V3 correction{0, saved.StartYaw() - std::clamp(saved.StartYaw(), -1.6, 1.6), 0};
            V3 delta{};
            for (int s = 0; s < kSegCount; ++s) {
                const Body& x = raw.Bodies()[s];
                const Body& y = saved.Bodies()[s];
                delta += (x.v - y.v) * (1 / x.invMass);
                if (Len(x.x - y.x) > 1e-8 || Len(x.omega - y.omega - correction) > 1e-8) return false;
                if (std::abs(rate) < 1.6 && Len(x.v - y.v) > 1e-8) return false;
            }
            if (Len(delta) > 1e-6) return false;
            if (rate != 6.0) continue;

            PlanesWorld world;
            world.boxesDynamic = false;
            if (desk) world.boxes = {{{-0.18, 0, 0.38}, {2, 0.9, 1}}};
            else world.boxes = {{{-2, 0, 0.45}, {2, 2, 0.55}}};
            saved.SetHit(Zone::Torso, Norm(v), 0.15, false);
            double turn = 0, peak = 0;
            bool held = false;
            for (int f = 0; f < 9 * fps && saved.Running(); ++f) {
                saved.Step(dt, &world);
                held |= saved.Gripping();
                if (f < fps) {
                    turn += saved.TorsoYawRate() * dt;
                    peak = std::max(peak, std::abs(turn));
                }
            }
            std::printf("yaw: %s %d Hz peak=%.1f grip=%.1f release=%d\n", desk ? "desk" : "wall",
                        fps, peak * 57.29578, saved.GripTurn() * 57.29578, saved.PivotRelease());
            if (!held || saved.Supported() || !saved.Asleep() || saved.TimedOut() || saved.Failed()) return false;
            if (std::abs(saved.GripTurn()) > 0.8 || peak > (desk ? 2.6 : 1.6)) return false;
            if (desk && fps == 60 && !saved.PivotRelease()) return false;
        }
    }
    return true;
}

// A death clip can move and turn the whole skeleton during the two velocity samples.
static bool HandoffCheck()
{
    const BoneMap map = MakeMap();
    const int n = int(kBones.size());
    std::vector<Mat34> bind, saved, a, b, out(n);
    const Mat34 tr = Mul(Translate({6, 0, -4}), RotationAxisAngle({0, 1, 0}, 1.2f));
    for (const auto& bone : kBones) {
        bind.push_back(Translate(bone.pos));
        saved.push_back(Mul(tr, bind.back()));
        a.push_back(Mul(Translate({6.3f, 0, -4}), bind.back()));
        b.push_back(Mul(Translate({6.31f, 0, -4}), Mul(RotationAxisAngle({0, 1, 0}, 0.01f), bind.back())));
    }
    if (!ValidStartPose(map, saved) || ValidStartPose(map, out)) return false;
    Ragdoll animated, anchored;
    if (!animated.Init(map, n, bind.data(), a.data(), b.data(), 0.01, 0, {}) ||
        !anchored.Init(map, n, bind.data(), a.data(), b.data(), 0.01, 0, {}, saved.data())) return false;
    bool driven[256]{};
    anchored.BoneWorld(out.data(), driven);
    double error = 0;
    for (int i = 0; i < n; ++i) {
        if (!driven[i]) continue;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 4; ++c) error = std::max(error, double(std::abs(out[i].m[r][c] - saved[i].m[r][c])));
    }
    if (error > 1e-4 || anchored.StartedAtRest() || anchored.BlendSpeed() < 0.5) return false;
    for (int i = 0; i < kSegCount; ++i) {
        const auto& x = animated.Bodies()[i];
        const auto& y = anchored.Bodies()[i];
        if (Len(x.v - y.v) > 1e-4 || Len(x.omega - y.omega) > 1e-4) return false;
    }
    for (auto& m : a) m = Mul(Translate({2, 0, 0}), m);
    if (!anchored.Init(map, n, bind.data(), a.data(), b.data(), 0.01, 0, {}, saved.data()) ||
        !anchored.StartedAtRest()) return false;
    std::printf("handoff: saved pose error %.8f, motion and discontinuity checks passed\n", error);
    return true;
}

// Exercise controller decisions and the resulting movement with the same XPBD solver as the DLL.
static bool AdaptiveChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    bool ok = true;
    for (int fps : {30, 60, 120}) {
        enum Case { Forward, Wall, Moving, Rear, Limp, CatchOff, Clutch, Legacy, Desk, Side, MovableSide };
        for (Case scenario : {Forward, Wall, Moving, Rear, Limp, CatchOff, Clutch, Legacy, Desk, Side, MovableSide}) {
            const double dt = 1.0 / fps;
            RagdollParams p;
            if (scenario != Legacy) p.profile = MotionProfile::For(19);
            p.catchFall = scenario != CatchOff;
            PlanesWorld world;
            if (scenario == Wall || scenario == Moving || scenario == Limp || scenario == CatchOff || scenario == Clutch)
                world.boxes.push_back({{-2, 0, 0.43}, {2, 2, 0.55}});
            if (scenario == Desk) world.boxes.push_back({{-2, 0, 0.38}, {2, 0.9, 1.0}});
            const bool side = scenario == Side || scenario == MovableSide;
            world.boxesDynamic = scenario == Moving || scenario == MovableSide;
            const bool rear = scenario == Rear;
            std::vector<Mat34> before = bind;
            for (auto& b : before) b = Mul(Translate({0, 0, float((rear ? 0.85 : -0.85) * dt)}), b);
            Ragdoll rag;
            if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), before.data(), bind.data(), dt, 0, p)) return false;
            rag.SetHit(scenario == Limp ? Zone::Cns : Zone::Torso, {0, 0, rear ? -1.0 : 1.0}, side ? 0.1 : 0.5, side || scenario == Clutch);
            bool support = false, grip = false, contact = false;
            double wrist = 0, stride = 0;
            for (int frame = 0; frame < fps * 9 && rag.Running(); ++frame) {
                if (side && frame == fps / 4) world.boxes.push_back({{0.49, 0, -1}, {0.59, 2, 3}});
                rag.Step(dt, &world);
                support |= rag.Supported();
                grip |= rag.Gripping();
                auto end = [&](Seg s) { return rag.Bodies()[s].WorldPoint(rag.Capsules()[s].b); };
                if (rag.Supported()) {
                    if (rag.SupportArm() == rag.ClutchArm()) return false;
                    V3 hand = end(Seg(rag.SupportArm() + 1));
                    wrist = std::max(wrist, hand.z);
                    // Include the wrist contact sphere (4 cm radius).
                    if (scenario == Desk) contact |= hand.z >= 0.38 && hand.z <= 1 && std::abs(hand.y - 0.94) < 0.01;
                    else if (side) contact |= std::abs(hand.x - 0.45) < 0.01;
                    else contact |= std::abs(hand.z - 0.39) < 0.01;
                }
                if (frame < fps / 3) stride = std::max(stride, std::fabs(end(CalfL).z - end(CalfR).z));
            }
            bool pass = !rag.TimedOut() && rag.Asleep() && !rag.Failed() && !rag.Supported() && rag.RecoverySteps() <= 2;
            if (scenario == Wall || scenario == Clutch || scenario == Desk) pass &= support && grip && contact;
            else if (scenario == Side) pass &= rag.SideReach() && support && grip && contact;
            else pass &= !support;
            if (scenario == Forward || scenario == Clutch) pass &= rag.RecoverySteps() > 0 && stride > 0.04 && rag.Reached();
            if (scenario == Rear) pass &= rag.Reached();
            if (scenario == Limp || scenario == Legacy) pass &= rag.RecoverySteps() == 0;
            if (scenario == Limp || scenario == CatchOff) pass &= !rag.Reached();
            std::printf("adaptive %d Hz case %d: %s steps %d spread %.3f wrist %.3f support %d grip %d reach %d timeout %d\n",
                        fps, scenario, pass ? "PASS" : "FAIL", rag.RecoverySteps(), stride, wrist, support, grip,
                        rag.Reached(), rag.TimedOut());
            ok &= pass;
        }
    }
    return ok;
}

// M24–M29. Observe actual body motion as well as controller decisions.
static bool ReactionChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    auto start = [&](Ragdoll& rag, V3 offset, V3 velocity, bool adaptive = true) {
        std::vector<Mat34> pose, before;
        for (const auto& b : bind) {
            auto position = [&](V3 v) { return Mul(Translate({float(v.x), float(v.y), float(v.z)}), b); };
            pose.push_back(position(offset));
            before.push_back(position(offset - velocity * (1.0 / 60)));
        }
        RagdollParams p;
        if (adaptive) p.profile = MotionProfile::For(19);
        return rag.Init(MakeMap(), int(bind.size()), bind.data(), before.data(), pose.data(), 1.0 / 60, 0, p);
    };
    bool ok = true;
    for (int fps : {30, 60, 120}) {
        enum Trial { Slow, Diagonal, Low, Wall, Vanish, Run };
        for (Trial trial : {Slow, Diagonal, Low, Wall, Vanish, Run}) {
            PlanesWorld world;
            world.boxesDynamic = false;
            if (trial == Wall || trial == Vanish) world.boxes.push_back({{-2,0,0.43}, {2,2,0.55}});
            const V3 v = trial == Slow ? V3{} : trial == Diagonal ? V3{0.64,0,0.64} :
                         trial == Run ? V3{0,0,1.6} : V3{0,0,0.85};
            Ragdoll rag;
            if (!start(rag, {}, v)) return false;
            rag.SetHit(Zone::Torso, Norm(v), 0.5);
            if (trial == Low) {
                // Rotate the entire body about the pelvis into a low, horizontal starting posture.
                std::vector<Mat34> low;
                Mat34 turn = Mul(Translate({0,0.44f,0}), Mul(RotationAxisAngle({1,0,0},1.25f), Translate({0,-0.95f,0})));
                for (const auto& b : bind) low.push_back(Mul(turn,b));
                RagdollParams p;
                p.profile = MotionProfile::For(19);
                if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), low.data(), low.data(), 1.0/60, 0, p)) return false;
                rag.SetHit(Zone::Torso, {0,0,1}, 1);
            }
            double tuck = 0, roll = 0, kneeHeight = 2, lostAt = -1, release = -1;
            for (int frame = 0; frame < 9*fps && rag.Running(); ++frame) {
                const double t = double(frame) / fps;
                rag.Step(1.0 / fps, &world);
                tuck = std::max(tuck, rag.HeadTuck());
                roll = std::max(roll, std::abs(rag.ShoulderRoll()));
                if (rag.KneelingLeg() >= 0 && t < 1.25 && rag.Bodies()[Chest].x.y > 0.5) {
                    const int s = rag.KneelingLeg();
                    kneeHeight = std::min(kneeHeight, rag.Bodies()[s].WorldPoint(rag.Capsules()[s].a).y);
                }
                if (trial == Vanish && rag.Supported() && lostAt < 0) {
                    world.boxes.clear();
                    lostAt = t;
                }
                if (lostAt >= 0 && release < 0 && !rag.Supported()) release = t - lostAt;
            }
            bool pass = rag.Asleep() && !rag.Failed() && !rag.TimedOut();
            if (trial == Slow) pass &= rag.KneelingLeg() >= 0 && kneeHeight < 0.15;
            if (trial == Diagonal) pass &= roll > 0.05 && tuck > 0.25;
            if (trial == Low) pass &= rag.LowStart() && rag.RecoverySteps() == 0 && rag.KneelingLeg() < 0;
            if (trial == Wall) pass &= rag.WallSlide() > 0.03;
            if (trial == Vanish) pass &= release >= 0 && release < 0.1;
            if (trial == Run) pass &= rag.RecoverySteps() > 0 && rag.KneelingLeg() < 0;
            std::printf("motion %d Hz trial %d %s tuck %.2f roll %.2f knee %.3f slide %.3f release %.3f steps %d timeout %d\n",
                        fps, trial, pass ? "PASS" : "FAIL", tuck, roll, kneeHeight, rag.WallSlide(), release,
                        rag.RecoverySteps(), rag.TimedOut());
            ok &= pass;
        }
    }
    Ragdoll a,b;
    auto momentum = [](const Ragdoll& rag) {
        V3 total{};
        for (const Body& body : rag.Bodies()) total += body.v * (1 / body.invMass);
        return total;
    };
    if (!start(a, {}, {0,0,1}) || !start(b, {0,0,0.23}, {})) return false;
    const V3 before = momentum(a) + momentum(b);
    const double energy = a.KineticEnergy() + b.KineticEnergy();
    bool exchange = a.ExchangeMomentum(b, 1.0 / 60) && momentum(b).z > 0 &&
                    Len(momentum(a) + momentum(b) - before) < 1e-8 && a.KineticEnergy() + b.KineticEnergy() < energy;
    b.Freeze();
    exchange &= !a.ExchangeMomentum(b, 1.0 / 60);
    if (!start(b, {0,0,0.23}, {}, false)) return false;
    exchange &= !a.ExchangeMomentum(b, 1.0 / 60);
    if (!start(b, {0,0,0.23}, {0,0,2})) return false;
    exchange &= !a.ExchangeMomentum(b, 1.0 / 60);
    std::printf("momentum transfer and exclusions %s\n", exchange ? "PASS" : "FAIL");
    // Two closing bodies, with each seeing the other as an obstacle as in the game adapter.
    for (int fps : {30, 60, 120}) {
        if (!start(a, {}, {0,0,0.8}) || !start(b, {0,0,0.54}, {0,0,-0.8})) return false;
        a.SetHit(Zone::Torso, {0,0,1}, 0.35);
        b.SetHit(Zone::Torso, {0,0,-1}, 0.35);
        PlanesWorld world;
        std::vector<StaticCapsule> obstacles;
        int count = 0;
        for (int frame = 0; frame < 9*fps && (a.Running() || b.Running()); ++frame) {
            count += a.ExchangeMomentum(b, 1.0 / fps);
            obstacles.clear();
            b.AppendWorldCapsules(obstacles);
            a.Step(1.0 / fps, &world, &obstacles);
            obstacles.clear();
            a.AppendWorldCapsules(obstacles);
            b.Step(1.0 / fps, &world, &obstacles);
            if (a.Failed() || b.Failed()) break;
        }
        bool pass = count > 0 && a.Asleep() && b.Asleep() && !a.TimedOut() && !b.TimedOut();
        std::printf("pair %d Hz %s exchanges %d failed %d timeout %d\n", fps, pass ? "PASS" : "FAIL",
                    count, a.Failed() || b.Failed(), a.TimedOut() || b.TimedOut());
        ok &= pass;
    }
    return ok && exchange;
}

// Walking and stationary starts with one arm occupied. Measure the solved pose
// separately from the controller's peak lean request.
static bool WeightTransferChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    for (int fps : {30, 60, 120}) {
        const double dt = 1.0 / fps;
        for (int id : {0, 19}) {
            enum Start { Standing, Walking, Turning, Pitching };
            for (Start start : {Standing, Walking, Turning, Pitching}) {
                const bool walking = start != Standing;
                RagdollParams p;
                p.profile = MotionProfile::For(id);
                std::vector<Mat34> before = bind;
                if (walking) {
                    Mat34 previous = Translate({0, 0, float(-0.85 * dt)});
                    if (start == Turning) previous = Mul(previous, RotationAxisAngle({0, 1, 0}, float(-2 * dt)));
                    if (start == Pitching) {
                        // Brief pitch around chest height that subsides while the body is still upright.
                        const auto turn = RotationAxisAngle({1, 0, 0}, float(-2 * dt));
                        previous = Mul(previous, Mul(Translate({0, 1.3f, 0}), Mul(turn, Translate({0, -1.3f, 0}))));
                    }
                    for (auto& bone : before) bone = Mul(previous, bone);
                }
                Ragdoll rag;
                PlanesWorld world;
                if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), before.data(), bind.data(), dt, 0, p)) return false;
                rag.SetHit(Zone::Torso, {0, 0, 1}, 0.1, true);
                double stride = 0, kneeHeight = 2, shift = 0;
                for (int f = 1; f <= fps * 9 && rag.Running(); ++f) {
                    rag.Step(dt, &world);
                    const auto& b = rag.Bodies();
                    const int knee = rag.KneelingLeg();
                    if (knee >= 0 && b[Chest].x.y > 0.5 && f <= fps) {
                        kneeHeight = std::min(kneeHeight, b[knee].WorldPoint(rag.Capsules()[knee].a).y);
                    }
                    if (f <= fps / 3) {
                        auto foot = [&](Seg s) { return b[s].WorldPoint(rag.Capsules()[s].b); };
                        stride = std::max(stride, std::abs(foot(CalfL).z - foot(CalfR).z));
                    }
                    // In this symmetric forward start the right leg swings or bends first.
                    if (f == fps / 5) shift = b[Chest].x.x - b[Pelvis].x.x;
                }
                bool pass = rag.Asleep() && !rag.TimedOut() && !rag.Failed() && rag.ClutchArm() >= 0 &&
                            rag.PeakLean() > 0.05 && rag.PeakLean() <= 0.16;
                if (walking) pass &= rag.RecoverySteps() > 0 && rag.RecoverySteps() <= 2 &&
                                     rag.KneelingLeg() < 0 && stride > 0.10;
                else pass &= rag.RecoverySteps() == 0 && kneeHeight < 0.15;
                if (start == Walking) pass &= shift > 0;
                if (start == Turning) pass &= !rag.InitialTip();
                if (start == Pitching) pass &= rag.TipCleared();
                std::printf("transfer %d Hz profile %d start %d %s stride %.3f knee %.3f shift %.4f lean %.3f\n",
                            fps, id, int(start), pass ? "PASS" : "FAIL", stride, kneeHeight, shift, rag.PeakLean());
                if (!pass) return false;
            }
        }
    }
    return true;
}

// Same walking speed and occupied hand. Only the initial pitch rate changes.
static bool PitchRecoveryChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    for (int fps : {30, 60, 120}) {
        const double dt = 1.0 / fps;
        for (bool rapid : {false, true}) {
            auto pitch = RotationAxisAngle({1, 0, 0}, float(-(rapid ? 3.0 : 1.5) * dt));
            auto pivot = Mul(Translate({0, 0.95f, 0}), Mul(pitch, Translate({0, -0.95f, 0})));
            std::vector<Mat34> before;
            for (const auto& bone : bind)
                before.push_back(Mul(Translate({0, 0, float(-0.85 * dt)}), Mul(pivot, bone)));
            RagdollParams p;
            p.profile = MotionProfile::For(19);
            PlanesWorld world;
            Ragdoll rag;
            if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), before.data(), bind.data(), dt, 0, p)) return false;
            rag.SetHit(Zone::Torso, {0, 0, 1}, 0.1, true);
            double initial = -1, flex = 0, tone = 1;
            for (int f = 0; f < 9 * fps && rag.Running(); ++f) {
                rag.Step(dt, &world);
                const int leg = rag.YieldingLeg();
                if (leg < 0 || f >= fps) continue;
                const Joint& knee = rag.Joints()[leg - 1];
                const auto& b = rag.Bodies();
                double angle = HingeAngle(knee, b[knee.a].q, b[knee.b].q);
                if (initial < 0) initial = std::max(0.0, angle);
                flex = std::max(flex, angle - initial);
                double active = rag.Tone(leg == CalfL ? GLegL : GLegR);
                if (active > tone + 1e-6) return false;
                tone = active;
            }
            std::printf("yield %d flex %.3f tone %.3f\n", rag.YieldingLeg(), flex, tone);
            bool pass = rag.InitialTip() && rag.Asleep() && !rag.Failed() && !rag.TimedOut();
            if (rapid) pass &= !rag.TipCleared() && !rag.RecoverySteps() && rag.YieldingLeg() < 0;
            else pass &= rag.TipCleared() && rag.RecoverySteps() == 1 && rag.PeakLean() > 0.05 &&
                         rag.YieldingLeg() >= 0 && flex > 0.25 && tone == 0;
            std::printf("pitch %d Hz rapid %d steps %d %s\n", fps, rapid, rag.RecoverySteps(), pass ? "PASS" : "FAIL");
            if (!pass) return false;
        }
    }
    return true;
}

static bool GuardChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    for (int fps : {30, 60, 120}) for (bool leg : {false, true}) for (int side : {-1, 1}) {
        RagdollParams p;
        p.profile = MotionProfile::For(19);
        Ragdoll rag;
        PlanesWorld world;
        const double dt = 1.0 / fps;
        if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), bind.data(), bind.data(), dt, 0, p)) return false;
        rag.SetHit(leg ? (side > 0 ? Zone::LegL : Zone::LegR) : Zone::Torso, {-double(side), 0, 0}, 0.1, true);
        double turn = 0, distance = 1;
        for (int f = 1; f <= 9 * fps && rag.Running(); ++f) {
            rag.Step(dt, &world);
            if (leg && rag.DriveTone(side > 0 ? GLegL : GLegR) != 0) return false;
            if (f <= fps / 2) distance = std::min(distance, rag.ClutchDist());
            if (f == fps / 5) {
                const auto& b = rag.Bodies();
                const Joint& j = rag.Joints()[Chest - 1];
                const Q delta = Conj(b[j.a].q) * b[j.b].q * Conj(j.restTarget);
                turn = -side * (delta.w < 0 ? -delta.y : delta.y);
            }
        }
        if (turn < 0.04 || distance > 0.12 || !rag.Asleep() || rag.TimedOut() || rag.Failed()) {
            std::printf("guard failed %d Hz leg %d side %d turn %.3f distance %.3f\n", fps, leg, side, turn, distance);
            return false;
        }
    }
    return true;
}

static bool FatigueChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    for (int fps : {30, 60, 120}) {
        const double dt = 1.0 / fps;
        for (Zone zone : {Zone::Torso, Zone::LegL, Zone::Cns}) {
            double previousLeg = 2, previousTrunk = 2;
            V3 fresh{};
            for (double fatigue : {0.0, 0.5, 1.0}) {
                RagdollParams p;
                p.profile = MotionProfile::For(19);
                p.staggerFatigue = fatigue;
                PlanesWorld world;
                Ragdoll rag;
                if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), bind.data(), bind.data(), dt, 0, p)) return false;
                rag.SetHit(zone, {0, 0, 1}, 0.1, true);
                for (int f = 1; f <= 9 * fps && rag.Running(); ++f) {
                    rag.Step(dt, &world);
                    if (f == fps / 10) {
                        const V3 x = rag.Bodies()[Chest].x;
                        if (fatigue == 0) fresh = x;
                        else if (Len(x - fresh) > 1e-8) return false;
                    }
                    if (zone == Zone::LegL && rag.DriveTone(GLegL) != 0) return false;
                    if (f == fps / 2) {
                        const double leg = rag.Tone(GLegR), trunk = rag.Tone(GTrunk);
                        std::printf("fatigue %.1f zone %d %d Hz leg %.3f trunk %.3f\n", fatigue, int(zone), fps, leg, trunk);
                        if (zone == Zone::Cns) {
                            if (leg != 0 || trunk != 0 || rag.ClutchArm() >= 0) return false;
                        } else if (!(leg < previousLeg && trunk < previousTrunk)) return false;
                        previousLeg = leg;
                        previousTrunk = trunk;
                    }
                }
                if (!rag.Asleep() || rag.TimedOut() || rag.Failed()) return false;
            }
        }
    }
    return true;
}

// M40–M43. Compare actual motion in addition to controller flags.
static bool LandingChecks()
{
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    enum Scenario { Persistent, Brief, Diagonal, Desk, BackWall, Removed, Moving, Disabled, Limp, Clutch };
    for (int fps : {30, 60, 120}) {
        for (Scenario trial : {Persistent, Brief, Diagonal, Desk, BackWall, Removed, Moving, Disabled, Limp, Clutch}) {
            const double dt = 1.0 / fps;
            RagdollParams p;
            p.profile = MotionProfile::For(19);
            p.profile.persistence = trial == Brief ? 0 : 1;
            p.catchFall = trial != Disabled;
            const bool rear = trial == BackWall || trial == Removed || trial == Moving;
            PlanesWorld world;
            world.boxesDynamic = trial == Moving;
            if (rear) world.boxes.push_back({{-2, 0, -0.55}, {2, 2, -0.43}});
            if (trial == Desk) world.boxes.push_back({{-2, 0, 0.38}, {2, 0.90, 1.0}});
            const V3 v = trial == Diagonal || trial == Clutch ? V3{0.7, 0, 0.7} : V3{0, 0, rear ? -0.85 : 0.85};
            auto before = bind;
            for (auto& b : before) b = Mul(Translate({float(-v.x * dt), 0, float(-v.z * dt)}), b);
            Ragdoll rag;
            if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), before.data(), bind.data(), dt, 0, p)) return false;
            rag.SetHit(trial == Limp ? Zone::Cns : Zone::Torso, Norm(v), 0.5, trial == Clutch);
            double start = -1, angle = 0, extension = 0, wristGap = 2, hip = 2, fold = 0;
            for (int frame = 1; frame <= 9 * fps && rag.Running(); ++frame) {
                rag.Step(dt, &world);
                const double t = frame * dt;
                const auto& b = rag.Bodies();
                if (trial == Removed && rag.WallSit()) world.boxes.clear();
                if (t < 0.8) {
                    hip = std::min(hip, b[Pelvis].x.y);
                    fold = std::max(fold, b[Chest].x.z - b[Pelvis].x.z);
                }
                if (rag.BraceArm() >= 0) {
                    if (rag.BraceArm() == rag.ClutchArm() || rag.BraceArm() == rag.ShieldArm()) return false;
                    const auto& j = rag.Joints()[rag.BraceArm()];
                    const double flex = HingeAngle(j, b[j.a].q, b[j.b].q);
                    if (start < 0) { start = t; angle = flex; }
                    if (t - start <= 0.18) extension = std::max(extension, angle - flex);
                }
                if (rag.ShieldArm() >= 0 && b[Head].x.y > 0.18 && b[Head].v.y < 0) {
                    const int arm = rag.ShieldArm() + 1;
                    const V3 wrist = b[arm].WorldPoint(rag.Capsules()[arm].b);
                    wristGap = std::min(wristGap, Len(wrist - b[Head].x));
                }
            }
            bool ok = rag.Asleep() && !rag.TimedOut() && !rag.Failed() && !rag.Supported();
            if (trial == Persistent) ok &= extension > 0.10 && rag.RecoverySteps() == 2;
            if (trial == Brief) ok &= rag.BraceArm() < 0 && rag.RecoverySteps() == 1;
            if (trial == Diagonal) ok &= wristGap < 0.25;
            if (trial == Clutch) ok &= rag.ShieldArm() < 0;
            if (trial == Desk) ok &= rag.DeskFold() && fold > 0.25;
            if (trial == BackWall) ok &= rag.WallSit() && hip < 0.90;
            if (trial == Removed) ok &= rag.WallSit() && world.boxes.empty() && rag.Bodies()[Pelvis].x.y < 0.4;
            // A moving prop cannot support the body. A later floor brace is still valid.
            if (trial == Moving) ok &= !rag.WallSit() && !rag.DeskFold() && !rag.SideReach();
            if (trial == Limp || trial == Disabled)
                ok &= !rag.WallSit() && !rag.DeskFold() && rag.BraceArm() < 0 && rag.ShieldArm() < 0;
            std::printf("landing %d Hz trial %d %s steps %d elbow %.2f wrist %.2f hip %.2f fold %.2f\n",
                        fps, int(trial), ok ? "PASS" : "FAIL", rag.RecoverySteps(), extension, wristGap, hip, fold);
            if (!ok) return false;
        }
    }
    return true;
}

static bool SettlingChecks()
{
    constexpr double dt = 1.0 / 144;
    std::vector<Mat34> bind;
    for (const auto& bone : kBones) bind.push_back(Translate(bone.pos));
    // Multiple small tilted props simultaneously overlap the right arm.
    // Seed 118 produced a 64.76 m/s forearm spike before contact retries.
    {
        Ragdoll rag;
        PlanesWorld world;
        if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), bind.data(), bind.data(), dt, 0, {})) return false;
        rag.SetHit(Zone::Cns, {1, 0, 0}, 0.1);
        rag.Step(dt, &world);
        std::minstd_rand rng(118);
        auto unit = [&] { return rng() / double(rng.max()); };
        for (int i = 0; i < 6; ++i) {
            double a = unit() * 6.28;
            V3 x{std::cos(a), std::sin(a), 0}, y{-std::sin(a), std::cos(a), 0};
            world.oboxes.push_back({{-0.45 + 0.35 * unit(), 1.2 + 0.28 * unit(), 0.12 * unit() - 0.06},
                                    {x, y, {0, 0, 1}}, {0.15, 0.03, 0.12}});
        }
        for (int f = 0; f < 32; ++f) {
            rag.Step(dt, &world);
            for (const auto& body : rag.Bodies()) if (!(Len(body.v) < 25)) return false;
        }
        if (!rag.Running() || !rag.ContactRetries()) return false;
        world.oboxes.clear();
        for (int f = 0; f < 144 * 9 && rag.Running(); ++f) rag.Step(dt, &world);
        if (!rag.Asleep() || rag.TimedOut() || rag.Failed()) return false;
    }
    // A small prop moves into the line from the pelvis to the wrist, well below
    // the outstretched arm. It must not push the wrist back toward the pelvis.
    {
        Ragdoll rag;
        PlanesWorld world;
        world.boxesDynamic = true;
        if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), bind.data(), bind.data(), dt, 0, {})) return false;
        rag.Step(dt, &world);
        world.boxes = {{{0.33, 1.17, -0.04}, {0.39, 1.25, 0.04}}};
        for (int i = 0; i < 4; ++i) {
            rag.Step(dt, &world);
            for (const auto& plane : rag.Planes()) {
                if (plane.dynamic && plane.shapeMask) {
                    std::printf("Distant prop created contact mask %llx\n", (unsigned long long)plane.shapeMask);
                    return false;
                }
            }
        }
        if (!rag.RemoteDrops()) return false;
    }
    // Wall and ledge at varying offsets. Both can move, but stay still during the fall.
    for (int id : {7, 8, 9, 19, 20, 21, 22, 30, 31, 33, 43, 44, 54, 55, 56, 57, 58, 59}) {
        const double d = 0.25 + 0.08 * (id / 12);
        PlanesWorld world;
        world.boxesDynamic = true;
        world.boxes = {{{-2, 0, d}, {2, 3, d + 0.1}}, {{0.33, 0, -0.44}, {1, 0.56, d}}};
        const Mat34 rot = RotationAxisAngle({0, 1, 0}, (id % 12) * 3.14159265 / 6);
        std::vector<Mat34> a, b;
        for (const auto& bone : bind) {
            b.push_back(Mul(rot, bone));
            a.push_back(Mul(Translate({0, 0, float(-0.75 * dt)}), b.back()));
        }
        Ragdoll rag;
        RagdollParams p;
        p.profile = MotionProfile::For(id);
        if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), a.data(), b.data(), dt, 0, p)) return false;
        rag.SetHit(Zone::Torso, {0, 0, 1}, 0.3, id % 2);
        for (int f = 0; f < 144 * 9 && rag.Running(); ++f) rag.Step(dt, &world);
        if (rag.Failed() || rag.TimedOut() || !rag.Asleep()) {
            std::printf("Movable ledge case %d failed to settle\n", id);
            return false;
        }
    }

    // Pull the platform away while the body is still active.
    PlanesWorld world;
    world.boxesDynamic = true;
    world.boxes = {{{-3, 0, -3}, {3, 0.56, 3}}};
    std::vector<Mat34> pose;
    for (const auto& bone : bind) pose.push_back(Mul(Translate({0, 0.56, 0}), bone));
    Ragdoll rag;
    if (!rag.Init(MakeMap(), int(bind.size()), bind.data(), pose.data(), pose.data(), dt, 0, {})) return false;
    for (int f = 0; f < 36; ++f) rag.Step(dt, &world);
    if (!rag.Running() || rag.ContactRetries() || rag.Planes().size() < 2) return false;
    world.boxes.clear();
    rag.Step(dt, &world);
    if (rag.Planes().size() != 1) return false;
    for (int f = 0; f < 144 * 9 && rag.Running(); ++f) rag.Step(dt, &world);
    return rag.Asleep() && !rag.Failed() && !rag.TimedOut() && rag.Bodies()[Pelvis].x.y < 0.56;
}

int main(int argc, char** argv)
{
    if (argc == 2 && !std::strcmp(argv[1], "--settling")) return SettlingChecks() ? 0 : 1;
    if (argc == 2 && !std::strcmp(argv[1], "--reactions"))
        return ReactionChecks() && WeightTransferChecks() && PitchRecoveryChecks() && GuardChecks() ? 0 : 1;
    if (argc == 2 && !std::strcmp(argv[1], "--landing")) return LandingChecks() ? 0 : 1;
    if (argc == 2 && !std::strcmp(argv[1], "--fatigue")) return FatigueChecks() ? 0 : 1;
    if (argc == 2 && !std::strcmp(argv[1], "--handoff")) return HandoffCheck() && LaunchChecks() && YawChecks() ? 0 : 1;
    if (argc == 2 && !std::strcmp(argv[1], "--adaptive")) return AdaptiveChecks() ? 0 : 1;
    bool check = false;
    const char* csvDir = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--check")) check = true;
        if (!std::strcmp(argv[i], "--robust")) check = g_robust = true; // exit 1 only on blow-up, NaN or never asleep
        else if (!std::strcmp(argv[i], "--verbose")) g_verbose = true;
        else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) csvDir = argv[++i];
    }
    std::vector<Scenario> scenarios(5);
    scenarios[0].name = "drop_forward";
    scenarios[1].name = "drop_arms_down_scaled";
    scenarios[1].armsDown = true;
    scenarios[1].scale = 1.2f;
    scenarios[1].yaw = 0.7f;
    scenarios[2].name = "fall_into_wall";
    scenarios[2].tiltPerFrame = 0.03f;
    scenarios[2].walls = {{{0, 0, -1}, -0.6}}; // wall at z = 0.6, the room is z < 0.6
    scenarios[3].name = "drop_backward";
    scenarios[3].tiltPerFrame = -0.012f;
    scenarios[4].name = "drop_forward_head_first";
    scenarios[4].tiltPerFrame = 0.045f; // fast fall
    scenarios.push_back({});
    scenarios[5].name = "drop_forward_arms_down"; // arms land under the torso (DESIGN M2b)
    scenarios[5].armsDown = true;
    auto hit = [&](const char* name, Zone z, int push, double impulse = -1) {
        Scenario sc;
        sc.name = name;
        sc.tiltPerFrame = 0; // standing, at rest
        sc.zone = z;
        sc.push = push;
        sc.hitImpulse = impulse;
        scenarios.push_back(sc);
    };
    hit("hit_torso_push_px", Zone::Torso, +1);
    hit("hit_torso_push_nx", Zone::Torso, -1);
    hit("hit_leg_left", Zone::LegL, +1);
    hit("hit_leg_right", Zone::LegR, -1);
    hit("hit_cns", Zone::Cns, +1);
    hit("fence_cns", Zone::Cns, +1); // DESIGN M9
    scenarios.back().fenceArm = UpperArmL;
    hit("fence_cns_right", Zone::Cns, -1); // DESIGN M9: falling to the other side, the right arm extends
    scenarios.back().fenceArm = UpperArmR;
    for (float yaw : {1.5707963f, -1.5707963f}) { // DESIGN M9 (review): face-down and face-up falls, the longest hold
        hit(yaw > 0 ? "fence_cns_yawp" : "fence_cns_yawn", Zone::Cns, +1);
        scenarios.back().yaw = yaw;
        scenarios.back().fenceArm = UpperArmL;
        scenarios.back().fenceHold = 3.0;
    }
    hit("hold_torso_no_impulse", Zone::Torso, 0, 0.0);
    scenarios.push_back({}); // DESIGN M4a: arms down, tips forward
    scenarios.back().name = "catch_forward";
    scenarios.back().armsDown = true;
    scenarios.back().tiltPerFrame = 0.012f;
    hit("catch_side", Zone::Torso, +1); // arms down, torso hit pushing sideways (+X)
    scenarios.back().armsDown = true;
    hit("clutch_torso", Zone::Torso, +1); // DESIGN M4b
    scenarios.back().clutch = true;
    hit("clutch_leg", Zone::LegL, +1);
    scenarios.back().clutch = true;
    hit("catch_side_clutch", Zone::Torso, +1); // catch_side, the other arm clutching
    scenarios.back().armsDown = true;
    scenarios.back().clutch = true;
    hit("catch_forward_clutch", Zone::Torso, 0, 0.0); // catch_forward tip, torso zone without impulse
    scenarios.back().armsDown = true;
    scenarios.back().tiltPerFrame = 0.012f;
    scenarios.back().clutch = true;
    scenarios.push_back({}); // LOG E: a seat-height box beside the fall must not hold the body up
    scenarios.back().name = "fall_beside_seat";
    scenarios.back().armsDown = true;
    scenarios.back().tiltPerFrame = 0.02f;
    scenarios.back().boxes = {{{0.4, 0, -1.0}, {1.4, 0.47, 2.0}}};
    scenarios.push_back({}); // LOG E: falling onto a seat-height box, the trunk rests on it
    scenarios.back().name = "fall_onto_seat";
    scenarios.back().armsDown = true;
    scenarios.back().tiltPerFrame = 0.02f;
    scenarios.back().boxes = {{{-0.7, 0, 0.6}, {0.7, 0.47, 1.6}}};
    for (int e = 0; e < 3; ++e) { // LOG furniture (user): lying face up on a desk, hips at its edge, legs out
        scenarios.push_back({});
        scenarios.back().name = std::string("desk_supine") + char('0' + e);
        scenarios.back().armsDown = true;
        scenarios.back().tiltPerFrame = 0;
        scenarios.back().lieBack = 1.5708f;
        scenarios.back().offset = {0, 0.92f, 0};
        double edge = -0.85 - 0.15 * e; // hips (z ≈ -1.0) 0.15 m onto / on / 0.15 m past the edge
        scenarios.back().boxes = {{{-0.6, 0, -2.4}, {0.6, 0.75, edge}}};
    }
    scenarios.push_back({});
    scenarios.back().name = "replay_seek_start"; // pose0 2 m away from pose1 (LOG A1)
    scenarios.back().pose0Shift = 2.0;
    scenarios.push_back({});
    scenarios.back().name = "pile"; // DESIGN M2c: falls onto a resting body
    scenarios.back().pile = true;
    scenarios.back().yaw = 1.57f; // crosswise: stands beside the first body's torso and falls across it (+X)
    scenarios.back().offset = {-0.9f, 0, 0.9f};
    for (auto [name, v, wall] : {std::tuple{"blast_frag", BlastVelocity({1, 0, 0}, 60, false, 1), false}, // DESIGN M11
                                 std::tuple{"blast_rocket", BlastVelocity({1, 0, 0}, 100, true, 1), false},
                                 std::tuple{"blast_rocket_back", BlastVelocity({-1, 0, 0}, 100, true, 1), false},
                                 std::tuple{"blast_rocket_wall", BlastVelocity({0, 0, 1}, 100, true, 1), true},
                                 std::tuple{"blast_max_wall", BlastVelocity({0, 0, 1}, 100, true, 2), true}}) {
        scenarios.push_back({});
        scenarios.back().name = name;
        scenarios.back().tiltPerFrame = 0;
        scenarios.back().blast = v;
        if (wall) scenarios.back().walls = {{{0, 0, -1}, -0.6}}; // wall at z = 0.6
    }

    if (std::getenv("PROBE_RIFLE")) {
        RifleStats r = RunRifle(std::getenv("RIFLE_INVISIBLE") != nullptr, true);
        std::printf("rifle probe: %d/%d failed; frames with a sphere >= r/2 inside the rifle %ld; at the end %ld runs\n",
                    r.fails, r.runs, r.insideFrames, r.restInside);
        return 0;
    }
    bool allOk = CheckAddBlast() && CheckReuse();
    Result first;
    std::vector<Scenario> runs = scenarios; // 60 fps, then 30 fps, 20 fps and variable dt (reviewer fix 1)
    for (int mode = 1; mode <= 3; ++mode)
        for (Scenario sc : scenarios) {
            sc.name += mode == 1 ? "@30fps" : mode == 2 ? "@20fps" : "@var";
            sc.dt = mode == 1 ? 1.0 / 30 : 1.0 / 20;
            sc.jitterDt = mode == 3;
            runs.push_back(sc);
        }
    for (size_t i = 0; i < runs.size(); ++i) {
        const Scenario& sc = runs[i];
        Result r = Run(sc, csvDir);
        // DESIGN §9 M2 offline criteria
        // at rest, then asleep. Standing starts 3.5 s (user, M3a). The variable-dt stress mode: 3.5 s for all, overlap
        // 1.5 cm and no leg-direction check (user OK 2026-11-26 with soft limits at 200, LOG M3a-B)
        bool settle = r.settleTime > 0 && r.restTime > 0 && r.restTime <= 6.0; // user 2026-11-28: no 3 s limit, they must settle (DESIGN M8; residualEnd slider max 5) // was 3.0/3.5/4.0; reached: catchfall arms (user OK, M4a) // pile: rolls off the other body (user OK, DESIGN M2c)
        bool floorOk = r.minFloor > -0.01;
        bool wallOk = r.maxWallPen <= 0.01;
        bool jointOk = r.jointErrAfter < 0.001;
        bool limitOk = r.maxLimitDeg < 2.0;
        bool trip = r.roundTrip < 1e-4;
        bool selfOk = r.maxSelfPen < (sc.jitterDt ? 0.015 : 0.01); // DESIGN M2b
        bool pileOk = true; // DESIGN M2c: no sinking into the other body; at fixed frame rates ≥ 3 parts touch it at once
        if (sc.pile) {
            pileOk = r.maxObstaclePen < 0.01 && (sc.jitterDt || r.maxTouching >= 3);
            std::printf("    %s: obstaclePen=%.4fm gapAtRest=%.4fm touching=%d/12 (max %d) pelvisY=%.3f\n", sc.name.c_str(),
                        r.maxObstaclePen, r.obstacleGapRest, r.touchingRest, r.maxTouching, r.pelvisRestY);
        }
        bool hitOk = true; // DESIGN M3a
        std::string base = sc.name.substr(0, sc.name.find('@'));
        if (base == "fall_beside_seat") hitOk = r.topRestY < 0.3;  // on the floor (LOG E)
        // falls onto it: it may rest on it or slide off, but nothing away from the box floats (user OK 2026-11-26, LOG E)
        if (base == "fall_onto_seat") hitOk = r.onAirAtTop == 0 && r.outsideBoxY < 0.45; // 0.40 = torso draped floor→box edge
        if (!sc.boxes.empty())
            std::printf("    %s: topRestY=%.3f pelvisRestY=%.3f pelvisZ=%.2f offBoxMaxY=%.3f onAirAtTop=%d\n", sc.name.c_str(),
                        r.topRestY, r.pelvisRestY, r.pelvisRestZ, r.outsideBoxY, r.onAirAtTop);
        if (base == "hit_torso_push_px") hitOk = r.headDispX > 0.3;
        if (base == "hit_torso_push_nx") hitOk = r.headDispX < -0.3;
        if (base == "hit_leg_left" && !sc.jitterDt) hitOk = r.headDispLeft > 0;
        if (base == "hit_leg_right" && !sc.jitterDt) hitOk = r.headDispLeft < 0;
        if (base == "hit_cns") hitOk = r.maxToneAt50ms <= 0.01;
        if (base == "blast_frag" || base == "blast_rocket") hitOk = r.pelvisDispX > 0.05; // DESIGN M11: away from the blast
        if (base == "blast_rocket_back") hitOk = r.pelvisDispX < -0.05;
        if (base == "blast_rocket" || base == "blast_rocket_back") hitOk = hitOk && r.pelvisDrop03 > 0.05; // M12: tips over
        // DESIGN M8: residual tone keeps torso/leg deaths awake until residualEnd (3 s); head shots get none
        if ((sc.zone == Zone::Torso || sc.zone == Zone::LegL || sc.zone == Zone::LegR) && r.settleTime < 3.0) hitOk = false;
        if (sc.zone == Zone::Cns && r.cnsResidual > 0) hitOk = false; // head shots get no residual (direct, not settle time)
        if (sc.fenceArm >= 0) { // DESIGN M9
            if (r.fenceN > 0) r.fenceExtElbow /= r.fenceN, r.fenceExtFwd /= r.fenceN, r.fenceFlexElbow /= r.fenceN;
            std::printf("    fence %s (means 0.4-1.4 s): extended elbow %.0f° upper arm to chest fwd %.0f° flexed elbow %.0f° tone hold %.2f after %.2f\n",
                        sc.name.c_str(), r.fenceExtElbow, r.fenceExtFwd, r.fenceFlexElbow, r.fenceToneHold, r.fenceToneAfter);
            std::printf("    fence %s: max extended elbow %.0f° min flexed elbow %.0f° ramp tone error %.3f ignoredOk %d release "
                        "max arm w %.1f rad/s chest rise %.3f m\n",
                        sc.name.c_str(), r.fenceExtMax, r.fenceFlexMin, r.fenceToneMid, r.fenceIgnoredOk, r.fenceRelMaxW,
                        r.fenceChestRise);
            hitOk = r.fenceExtElbow < 20 && r.fenceExtFwd < 35 && r.fenceFlexElbow > 80 && r.fenceToneHold > 0.99 &&
                    r.fenceToneAfter < 0.01 && r.fenceExtMax < 60 && r.fenceFlexMin > 50 && r.fenceToneMid >= 0 &&
                    r.fenceToneMid < 0.02 && r.fenceIgnoredOk &&
                    r.fenceRelMaxW < 15 && r.fenceChestRise < 0.05; // smooth release: no throw, no push-up (LOG M9)
        }
        if (!r.fenceIgnoredOk) {
            hitOk = false;
        }
        if (base == "hold_torso_no_impulse") hitOk = r.pelvisDrop03 < 0.10;
        if ((base == "clutch_torso" || base == "clutch_leg") && !sc.jitterDt) // DESIGN M4b
            hitOk = hitOk && r.clutchMin06 <= 0.12 && r.clutchRest <= 0.2;
        if (sc.clutch)
            std::printf("    clutch %s: zone %d min<0.6s %.3fm rest %.3fm\n", sc.name.c_str(), int(sc.zone), r.clutchMin06, r.clutchRest);
        if ((base == "catch_forward" || base == "catch_side" || base == "catch_side_clutch" || base == "catch_forward_clutch") && !sc.jitterDt &&
            sc.name != "catch_side_clutch@20fps") // reported only: chaotic miss, user OK 2026-11-26 (LOG M4b) // DESIGN M4a: hand first, ahead
            hitOk = r.handFloorT > 0 && (r.trunkFloorT < 0 || r.handFloorT < r.trunkFloorT) &&
                    r.handAhead >= ((base == "catch_side" || base == "catch_side_clutch") ? 0.05 : 0.15); // user OK
            // DESIGN M8 exception (user OK 2026-11-28): with the residual tone the trunk is held up longer
            // and a sideways catch lands the hand 0.07-0.13 m ahead (was >= 0.15); it must still land hand first
        if (g_verbose || std::getenv("PROBE_CATCH"))
            std::printf("    catch %s: hand %.2fs trunk %.2fs handAhead %+.2fm\n", sc.name.c_str(), r.handFloorT,
                        r.trunkFloorT, r.handAhead);
        if (sc.zone != Zone::None || Len(sc.blast) > 0)
            std::printf("    %s: headX=%+.3f headLeft=%+.3f rest=%.2f dispX=%+.3f dispLeft=%+.3f drop@0.3s=%.3f tone@50ms=%.3f\n", sc.name.c_str(),
                        r.headDispX, r.headDispLeft, r.restTime, r.pelvisDispX, r.pelvisDispLeft, r.pelvisDrop03, r.maxToneAt50ms);
        bool ghostOk = sc.pile || r.ghosts1 == 0; // fix F: touching the floor/walls is not "behind geometry" (pile: on a body)
        if (!ghostOk) std::printf("    %s: %d spheres ghosted on frame 1 (touching is not behind)\n", sc.name.c_str(), r.ghosts1);
        if (r.failed || !r.finite || r.settleTime <= 0) ++g_robustFails;
        g_handPenMax = std::fmax(g_handPenMax, r.handPen);
        g_handPenRuns += r.handPen > 0.02;
        bool ok = ghostOk && r.ok && !r.failed && r.finite && settle && floorOk && wallOk && jointOk && limitOk && trip && selfOk && hitOk && pileOk;
        if (!ok) { // which check failed
            std::printf("    why %s:%s%s%s%s%s%s%s%s%s%s%s%s\n", sc.name.c_str(), r.ok ? "" : " run", r.failed ? " blowup" : "",
                        r.finite ? "" : " nan", settle ? "" : " settle", floorOk ? "" : " floor", wallOk ? "" : " wall",
                        jointOk ? "" : " joint", limitOk ? "" : " limit", trip ? "" : " trip", selfOk ? "" : " self",
                        hitOk ? "" : " hit", pileOk ? "" : " pile");
        }
        std::printf("%-24s %s rest=%.2fs sleep=%.2fs roll=%.0frad/s minFloor=%+.4fm wallPen=%+.4fm jointErr=%.5fm limit=%.2fdeg roundTrip=%.1e self=%.4fm(%s)%s\n",
                    sc.name.c_str(), ok ? "PASS" : "FAIL", r.restTime, r.settleTime, r.maxLimbRoll, r.minFloor, r.maxWallPen, r.jointErrAfter,
                    r.maxLimitDeg, r.roundTrip, r.maxSelfPen, r.worstSelfPair.c_str(), r.failed ? " BLOWUP" : "");
        if (g_verbose)
            std::printf("    worst limit: joint above seg %d at frame %d; minFloor in frames 0-9: %+.4f; max roll seg %d at "
                        "%.2fs (|w| %.0f)\n", r.worstJoint, r.worstFrame, r.minFloorEarly, r.rollSeg, r.rollT, r.rollOmega);
        g_stepUs += r.activeStepUs, g_steps += r.activeSteps;
        g_armsUp += r.armsUp, g_arms += 2, g_sleepSum += r.settleTime, ++g_sleepN;
        if (r.armsUp && g_verbose) std::printf("    %s: %d arm(s) over the head at rest\n", sc.name.c_str(), r.armsUp);
        allOk = allOk && ok;
        if (i == 0) first = r;
    }
    std::printf("M14 cost: %.1f us per simulating step (reported)\n", g_stepUs / std::max<long long>(g_steps, 1));
    std::printf("M13 arms over the head at rest: %d/%d; mean sleep %.2fs, mean bend at rest elbow %.0f° knee %.0f° (reported)\n", g_armsUp, g_arms, g_sleepSum / std::max(g_sleepN, 1), g_elbowSum / std::max(g_arms, 1), g_kneeSum / std::max(g_arms, 1));
    Scenario zs = scenarios[0];
    zs.zeroNormals = true;
    Result rz = Run(zs, nullptr);
    bool zeroOk = rz.maxPlanes == 1 && rz.finalState == first.finalState;
    std::printf("zero_normals: %s (planes=%zu)\n", zeroOk ? "PASS" : "FAIL", rz.maxPlanes);
    allOk = allOk && zeroOk;
    struct ElbowCase { double ang; bool noEasing; }; // right elbow hyperextended 34°/69° at the start (LOG A2a)
    for (ElbowCase ec : {ElbowCase{-0.6, false}, ElbowCase{-1.2, false}, ElbowCase{-1.2, true}}) {
        double ang = ec.ang;
        for (int mode = 0; mode < 4; ++mode) { // noEasing: limit easing off, so only the spin cap saves it
            Scenario sc;
            sc.name = "start_elbow_hyperextended";
            if (ec.noEasing) sc.limitSpeed = 0;
            if (ec.noEasing) sc.catchFall = false; // this one tests the spin cap: toned arms never spin
            sc.elbowRAxis = {0, 1, 0};
            sc.elbowRAngle = ang;
            sc.dt = mode == 1 ? 1.0 / 30 : mode == 2 ? 1.0 / 20 : 1.0 / 60;
            sc.jitterDt = mode == 3;
            Result r = Run(sc, nullptr);
            // the cap must have fired where this case blew up without it (60 fps and variable dt, LOG A2a review)
            bool ok = !r.failed && r.settleTime > 0 && (!ec.noEasing || (mode != 0 && mode != 3) || r.spinClamps > 0);
            std::printf("start_elbow_hyperextended %.0fdeg%s mode %d: %s%s\n", -ang * 57.3, sc.limitSpeed == 0 ? " (no easing, spin cap)" : "", mode, ok ? "PASS" : "FAIL",
                        r.failed ? (" (" + r.failWhy + ")").c_str() : "");
            allOk = allOk && ok;
        }
    }
    { // DESIGN M3a-B: how far past the anatomical ellipse bodies come to rest (all check runs)
        double worst = 0, sum = 0;
        int n = 0;
        for (const Scenario& sc : runs) {
            Result r = Run(sc, nullptr);
            worst = std::fmax(worst, r.softExcessRest);
            sum += r.softExcessRest;
            ++n;
        }
        std::printf("soft limit excess at rest: mean %.1f deg, worst %.1f deg (over %d runs)\n", sum / n, worst, n);
    }
    { // fix F (LOG F): doorway falls at 60 fps. T-pose (hands start inside the walls, like death clips clipping into
      // walls): no blow-ups; the old code blew up 8/24. Arms down: no blow-ups and every body sleeps.
        int blowT = 0, blowA = 0, awakeA = 0, ghostT = 0, ghostA = 0, cleared = 0;
        for (int yd = 0; yd < 360; yd += 30)
            for (double ox : {0.0, 0.3})
                for (bool arms : {false, true}) {
                    Scenario sc;
                    sc.name = "doorway";
                    sc.armsDown = arms;
                    sc.yaw = float(yd * 3.14159265 / 180);
                    sc.tiltPerFrame = 0.02f;
                    sc.offset = {float(ox), 0, 0};
                    sc.boxes = {{{-3, 0, -0.1}, {-0.45, 3, 0.1}}, {{0.45, 0, -0.1}, {3, 3, 0.1}}};
                    Result r = Run(sc, nullptr);
                    (arms ? blowA : blowT) += r.failed;
                    if (arms && ox == 0) ghostA += r.ghosts1; // centred, arms down: nothing starts inside a wall
                    if (!arms) ghostT += r.ghosts1;              // (offset 0.3 puts a hand inside the jamb wall)
                    cleared += r.ghostsEnd < r.ghosts1;
                    awakeA += arms && !r.failed && r.settleTime < 0;
                }
        // ghosts: arms down nothing starts behind a wall; T-pose hands inside the walls do, and some come back out
        bool doorOk = blowT == 0 && blowA == 0 && awakeA == 0 && ghostA == 0 && ghostT > 0 && cleared > 0;
        std::printf("fix F doorway: %s (T-pose blow-ups %d/24, arms-down blow-ups %d/24, never slept %d; ghosts on frame 1: "
                    "T-pose %d, arms-down centred %d; runs where ghosts cleared %d)\n",
                    doorOk ? "PASS" : "FAIL", blowT, blowA, awakeA, ghostT, ghostA, cleared);
        allOk = allOk && doorOk;
    }
    { // settle ramp (LOG 2026-11-28): a body still moving near maxSimTime slows to sleep instead of freezing mid-motion
        Scenario a;
        for (const Scenario& s : scenarios) if (s.name == "drop_backward") a = s;
        a.maxSimTime = 1.4; // drop_backward is still moving at 1.4 s: the freeze stops it mid-motion
        a.settleRamp = 0.7;
        Scenario b = a;
        b.settleRamp = 0;
        Result ra = Run(a, nullptr), rb = Run(b, nullptr);
        // DESIGN M13/M14: or calm and the ramp still removes half (M13 lowers both runs: 0.052 vs 0.156 J/body), reviewer
        bool rampOk = !ra.failed && !rb.failed && rb.keEnd > 0 &&
                      (ra.keEnd < 0.3 * rb.keEnd || (ra.keEnd < 0.1 && ra.keEnd < 0.5 * rb.keEnd));
        std::printf("settle ramp: %s (kinetic energy at the %.1f s freeze, J/body: ramp %.4f, off %.4f)\n",
                    rampOk ? "PASS" : "FAIL", a.maxSimTime, ra.keEnd, rb.keEnd);
        allOk = allOk && rampOk;
    }
    { // fix F: the maxSimTime freeze fires on a body still falling
        Scenario fz = scenarios[0];
        fz.maxSimTime = 0.3;
        Result rf = Run(fz, nullptr);
        bool freezeOk = rf.timedOut && rf.settleTime > 0 && rf.settleTime <= 0.35;
        std::printf("fix F freeze at maxSimTime: %s (timedOut %d sleep %.2fs)\n", freezeOk ? "PASS" : "FAIL", rf.timedOut,
                    rf.settleTime);
        allOk = allOk && freezeOk;
    }
    { // DESIGN M5: the active cap with many deaths (rd::PickFreeze, the same call the DLL makes)
        const int kBodies = 12, kCap = 6, n = int(kBones.size());
        auto capRun = [&](double gapS, int* maxRunning, int* freezes, int* skips, bool* ok, double* maxMs) {
            std::vector<Ragdoll> rags(kBodies);
            std::vector<double> startS(kBodies, -1);
            std::vector<char> frozen(kBodies, 0), slept(kBodies, 0);
            PlanesWorld world;
            RagdollParams params;
            *maxRunning = *freezes = *skips = 0;
            *ok = true;
            *maxMs = 0;
            const double dt = 1.0 / 60;
            for (int f = 0; f < 60 * 12; ++f) {
                const double now = f * dt;
                for (int b = 0; b < kBodies; ++b) {
                    if (startS[b] >= 0 || now < b * gapS) continue;
                    startS[b] = now; // its death frame, started or skipped
                    std::vector<const Ragdoll*> live;
                    std::vector<double> liveS;
                    std::vector<int> idx;
                    int running = 0;
                    for (int k = 0; k < kBodies; ++k) {
                        if (!rags[k].Active()) continue;
                        running += rags[k].Running();
                        live.push_back(&rags[k]);
                        liveS.push_back(startS[k]);
                        idx.push_back(k);
                    }
                    if (running >= kCap) {
                        int p = PickFreeze(live.data(), liveS.data(), int(live.size()), now, 3.0);
                        if (p < 0) {
                            ++*skips;
                            continue;
                        }
                        int k = idx[p];
                        *ok = *ok && (rags[k].Calm() || now - startS[k] >= 3.0);
                        for (int q = 0; q < kBodies; ++q) // oldest first: no eligible running body started earlier
                            *ok = *ok && !(rags[q].Running() && (rags[q].Calm() || now - startS[q] >= 3.0) && startS[q] < startS[k]);
                        rags[k].Freeze();
                        frozen[k] = 1;
                        ++*freezes;
                    }
                    std::vector<Mat34> bind(n), p0(n), p1(n);
                    float tilt = 0.006f + 0.004f * (b % 4); // varied falls, so they settle at different times
                    Mat34 at = Translate({3.0f * b, 0, 0});
                    Mat34 tiltM = Mul(Translate({0, 0.05f, 0}), Mul(RotationAxisAngle({1, 0, 0}, tilt), Translate({0, -0.05f, 0})));
                    for (int i = 0; i < n; ++i) {
                        bind[i] = Translate(kBones[i].pos);
                        p0[i] = Mul(at, bind[i]);
                        p1[i] = Mul(at, Mul(tiltM, bind[i]));
                    }
                    *ok = *ok && rags[b].Init(MakeMap(), n, bind.data(), p0.data(), p1.data(), dt, 0.0, params);
                }
                auto t0 = std::chrono::steady_clock::now();
                int running = 0;
                for (int b = 0; b < kBodies; ++b) {
                    running += rags[b].Running();
                    rags[b].Step(dt, &world);
                    *ok = *ok && !rags[b].Failed();
                    if (rags[b].Active() && rags[b].Asleep() && !slept[b]) {
                        slept[b] = 1;
                        *ok = *ok && now - startS[b] <= 8.5;
                    }
                }
                *maxMs = std::max(*maxMs, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
                *maxRunning = std::max(*maxRunning, running);
            }
            for (int b = 0; b < kBodies; ++b) *ok = *ok && (!rags[b].Active() || slept[b]);
        };
        int runA, frzA, skipA, runB, frzB, skipB;
        bool okA, okB;
        double msA, msB;
        capRun(0, &runA, &frzA, &skipA, &okA, &msA);
        capRun(0.25, &runB, &frzB, &skipB, &okB, &msB);
        bool capOk = okA && runA == kCap && skipA == kBodies - kCap && frzA == 0 && okB && runB <= kCap && frzB >= 1 && skipB >= 1;
        std::printf("cap: %s (same frame: running %d skipped %d frozen %d; every 0.25 s: running %d frozen %d skipped %d; "
                    "max frame %.2f / %.2f ms)\n",
                    capOk ? "PASS" : "FAIL", runA, skipA, frzA, runB, frzB, skipB, msA, msB);
        allOk = allOk && capOk;
    }
    { // LOG "Moving objects": a falling, tilting rifle never blows the body up and clips far less than when unseen
        RifleStats seen = RunRifle(false, false), unseen = RunRifle(true, false);
        bool rifleOk = seen.fails == 0 && unseen.fails == 0 && seen.insideFrames * 2 < unseen.insideFrames;
        std::printf("moving rifle: %s (failed %d/%d; frames clipping %ld vs %ld unseen; ending inside %ld vs %ld)\n",
                    rifleOk ? "PASS" : "FAIL", seen.fails, seen.runs, seen.insideFrames, unseen.insideFrames, seen.restInside,
                    unseen.restInside);
        allOk = allOk && rifleOk;
    }
    Result again = Run(scenarios[0], nullptr); // determinism
    bool det = again.finalState == first.finalState;
    std::printf("determinism: %s\n", det ? "PASS" : "FAIL");
    allOk = allOk && det;
    std::printf("hands: max hand-tip penetration %.3f m, runs > 2 cm %d (reported, LOG hands)\n", g_handPenMax, g_handPenRuns);
    std::printf("M8 hard-stop joint-frames: %lld (reported; must drop vs HEAD); by child segment:", g_nearStopFrames);
    for (long long c : g_nearStopSeg) std::printf(" %lld", c);
    std::printf("\n");
    if (g_robust) {
        std::printf("robust: %d scenario runs blew up, went NaN or never slept\n", g_robustFails);
        return g_robustFails ? 1 : 0;
    }
    return check && !allOk ? 1 : 0;
}
