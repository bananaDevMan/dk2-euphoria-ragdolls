// Adaptive reactions. Controllers choose joint targets once per frame. Only the solver moves bodies.
#include "ragdoll.h"

namespace rd {
namespace {
V3 Flat(V3 v) { return {v.x, 0, v.z}; }
double Smooth(double x)
{
    x = std::clamp(x, 0.0, 1.0);
    return x * x * (3 - 2 * x);
}
} // namespace

void Ragdoll::UpdateMotion(const World* world, double dt)
{
    // The clutch reserves one arm. Surface support can supersede a floor reach on the free arm.
    UpdateCatch();
    UpdateClutch();
    UpdateFence();
    if (!params_.profile.adaptive || zone_ == Zone::None || zone_ == Zone::Cns) return;
    // A step only writes the spine during swing. Release its last target on landing.
    if (motion_.swing >= 0 || motion_.deskBend > 0) joints_[Spine - 1].driveTarget = joints_[Spine - 1].restTarget;
    // A brief pitch or roll in the animation may already have stopped. Recheck
    // while the torso still has leg support.
    if (CanRecover() && motion_.tipping && !motion_.recoil && time_ >= 0.08 && time_ <= 0.36) {
        const Body& chest = bodies_[Chest];
        const Body& hip = bodies_[Pelvis];
        const V3 axis = chest.x - hip.x;
        const V3 relative = chest.v - hip.v;
        const double rotation = Len(Flat(chest.omega));
        const bool steady = rotation < 0.55 && Len(relative) < 0.35;
        // Allow a walking character to attempt a step before rotation fully
        // stops, provided the projected trunk stays within 20 degrees of vertical.
        const V3 ahead = axis + relative * 0.12;
        const bool walking = motion_.approach > 0.75 && rotation < 1.25 &&
                             Len(relative) < 0.6 && ahead.y > 0.94 * Len(ahead);
        if ((steady || walking) && hip.x.y > floorY_ + 0.68 && hip.v.y > -0.8 &&
            axis.y > 0.94 * Len(axis)) {
            motion_.tipping = false;
        }
    }
    if (CanRecover() && !WallSit() && (clutchArm_ < 0 || !motion_.tipping)) {
        Balance();
        Kneel();
        YieldKnee();
    }
    if (CanBalance() && params_.catchFall) Protect(dt);
    if (params_.catchFall) {
        Support(world);
        SurfacePose(world, dt);
        ShieldHead();
        LandingBrace();
    }
    if (clutchArm_ >= 0 && !motion_.low && (zone_ != Zone::Torso || !motion_.initialTip)) GuardWound();
}

// A hand on a desktop allows a forward fold. A hand reaching behind
// is not enough to sit: confirm a static wall immediately behind the hip.
void Ragdoll::SurfacePose(const World* world, double dt)
{
    auto& m = motion_;
    if (!CanRecover() || m.knee >= 0 || m.yieldLeg >= 0 || time_ > 1.1) {
        m.deskBend = 0;
        return;
    }
    const Body& hip = bodies_[Pelvis];
    const bool table = Gripping() && m.normal.y > 0.75 &&
                       m.anchor.y > floorY_ + 0.45 && m.anchor.y < bodies_[Chest].x.y;
    if (table || m.deskBend > 0) {
        m.deskBend += ((table ? 0.23 : 0) - m.deskBend) * (1 - std::exp(-dt * 18));
        if (m.deskBend < 0.001) m.deskBend = 0;
        const V3 toward = Flat(m.anchor - hip.x);
        Joint& spine = joints_[Spine - 1];
        const V3 axis = InvRotate(hip.q, Cross({0, 1, 0}, toward));
        spine.driveTarget = AxisAngle(axis, m.deskBend) * spine.restTarget;
        m.deskFold |= m.deskBend > 0.04;
        return;
    }
    if (!WallSit()) {
        if (!world || !Supported() || time_ > 0.50 || std::abs(m.normal.y) > 0.25 ||
            Dot(m.normal, ChestForward()) < 0.7 || hip.x.y < floorY_ + 0.65 ||
            Dot(hip.x - m.anchor, m.normal) > 0.20) return;
        V3 n;
        double distance = 0;
        world->hitDynamic = false;
        if (!world->Raycast(hip.x, -m.normal, 0.24, &distance, &n) ||
            world->hitDynamic || Dot(Norm(n), m.normal) < 0.95) return;
        m.sitStart = time_;
        for (int s = ThighL; s <= CalfR; ++s) m.sitPose[s - ThighL] = joints_[s - 1].driveTarget;
    }
    // Once the knees give, the solver alone determines the slide and the
    // final position, including a fall if the wall moves out of the way.
    const double u = Smooth((time_ - m.sitStart) / 0.48);
    const V3 axis = InvRotate(hip.q, LeftDir());
    for (Seg thigh : {ThighL, ThighR}) {
        Joint& knee = joints_[thigh];
        const Q base = m.sitPose[thigh + 1 - ThighL];
        const double bend = std::max(0.0, 1.25 - HingeAngle(knee, {}, base));
        knee.driveTarget = AxisAngle(knee.axisA, u * bend) * base;
        joints_[thigh - 1].driveTarget = AxisAngle(axis, -1.15 * u) * m.sitPose[thigh - ThighL];
    }
}

// The leading hand still catches the body. Blend the trailing arm from
// its current floor reach each frame, then let the normal catch fade it.
void Ragdoll::ShieldHead()
{
    auto& m = motion_;
    if (!CanBalance() || m.low || Supported() || m.released || catch_ != 1 || !reachOk_) return;
    const auto& head = bodies_[Head];
    if (m.shieldArm < 0) {
        const double lateral = Dot(fallDir_, m.initialLeft);
        const double height = head.x.y - floorY_ - capsules_[Head].radius;
        if (std::abs(lateral) < 0.35 || std::abs(lateral) > 0.94 ||
            head.v.y > -1.0 || height > -0.40 * head.v.y) return;
        m.shieldArm = lateral > 0 ? UpperArmR : UpperArmL;
        m.shieldStart = time_;
    }
    const Seg arm = Seg(m.shieldArm);
    const V3 outside = LeftDir() * (arm == UpperArmL ? 1 : -1);
    const V3 target = head.x + outside * 0.17 + ChestForward() * 0.12;
    Joint& shoulder = joints_[arm - 1];
    Joint& elbow = joints_[arm];
    const Q sh = shoulder.driveTarget, el = elbow.driveTarget;
    AimLimb(arm, target);
    const double u = Smooth((time_ - m.shieldStart) / 0.11);
    auto blend = [u](Q a, Q b) {
        const double k = (a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w < 0) ? -u : u;
        return Normalize({a.x*(1-u) + b.x*k, a.y*(1-u) + b.y*k,
                          a.z*(1-u) + b.z*k, a.w*(1-u) + b.w*k});
    };
    shoulder.driveTarget = blend(sh, shoulder.driveTarget);
    elbow.driveTarget = blend(el, elbow.driveTarget);
}

// One elbow extension inside the existing hand-contact hold. No extra
// upward impulse or renewed muscle tone after the brace ends.
void Ragdoll::LandingBrace()
{
    auto& m = motion_;
    if (m.braceDone || !CanRecover() || WallSit() || Supported() || (!m.steps && m.knee < 0)) return;
    auto gap = [&](int arm) {
        const auto& forearm = capsules_[arm + 1];
        return bodies_[arm + 1].WorldPoint(forearm.b).y - forearm.radius - floorY_;
    };
    if (m.braceArm < 0) {
        if (catch_ != 2 || time_ - catchT0_ > 0.22 || bodies_[Pelvis].x.y > floorY_ + 0.5 ||
            bodies_[Chest].x.y < floorY_ + 0.16 || Persistence() < 0.35) return;
        for (Seg arm : {UpperArmL, UpperArmR}) {
            if (!ArmCatches(arm) || arm == m.shieldArm || gap(arm) > 0.015) continue;
            const Q pose = joints_[arm].driveTarget; // elbow joint, forearm index minus one
            if (HingeAngle(joints_[arm], {}, pose) < 0.35) continue;
            m.braceArm = arm;
            m.braceStart = time_;
            m.bracePose = pose;
            break;
        }
    }
    if (m.braceArm < 0) return;
    Joint& elbow = joints_[m.braceArm];
    const double phase = (time_ - m.braceStart) / (0.18 + 0.09 * Persistence());
    if (catch_ != 2 || phase >= 1 || gap(m.braceArm) > 0.06) {
        elbow.driveTarget = m.bracePose;
        m.braceDone = true;
        return;
    }
    const double push = Smooth(phase / 0.45) * Smooth((1 - phase) / 0.55);
    elbow.driveTarget = AxisAngle(elbow.axisA, -(0.18 + 0.16 * Persistence()) * push) * m.bracePose;
}

// A clutch reserves one hand. Bring that shoulder forward while the free
// hand remains available. Rebuild from the captured target on every frame.
void Ragdoll::GuardWound()
{
    Joint& chest = joints_[Chest - 1];
    const double t = time_ / params_.profile.pace;
    const double blend = Smooth((t - 0.04) / 0.15) * Smooth((0.55 - t) / 0.28);
    const Q base = motion_.knee >= 0 ? chest.driveTarget : chest.restTarget;
    if (blend <= 0 || Supported()) {
        chest.driveTarget = base;
        return;
    }
    const double side = clutchArm_ == UpperArmL ? 1 : -1;
    const V3 left = LeftDir();
    const V3 forward = Norm(Flat(ChestForward()));
    const V3 turn = Cross(left, forward) * (0.15 * side);
    const V3 curl = Cross({0, 1, 0}, forward * (zone_ == Zone::Torso ? 0.09 : 0.16) + left * (0.09 * side));
    const V3 axis = turn + curl;
    chest.driveTarget = AxisAngle(InvRotate(bodies_[chest.a].q, axis), Len(axis) * blend) * base;
}

// Fatigue affects the ability to keep supporting weight. Keep the initial
// reaction and the hand and head controllers on their original clocks.
double Ragdoll::FadeTime(Group g, double t) const
{
    if (!params_.profile.adaptive || params_.staggerFatigue <= 0 ||
        (g != GTrunk && g != GLegL && g != GLegR) || zone_ == Zone::Cns || zone_ == Zone::None) return t;
    const double age = std::max(0.0, time_ - 0.10);
    return t + 0.45 * std::min(1.0, params_.staggerFatigue) * age * Smooth(age / 0.30);
}

double Ragdoll::MotionTone(Group g) const
{
    // The stance leg holds a little longer. Never restore a deliberately limp leg.
    double t = time_ / params_.profile.pace;
    if (motion_.knee >= 0 && (g == GLegL || g == GLegR || g == GTrunk)) {
        // Ease into the longer hold without restoring tone lost before the knee started bending.
        t -= 0.42 * std::min(0.65, time_ - motion_.kneeStart);
    }
    if (g == GLegL || g == GLegR) {
        bool left = g == GLegL;
        bool early = motion_.knee >= 0 ? left == (motion_.knee == CalfL) :
                     motion_.swing >= 0 ? left == (motion_.swing == ThighL) : left == (params_.profile.pace < 1);
        t *= early ? 1.12 : 0.92;
    }
    double tone = std::min(1.0, params_.profile.strength * ToneAt(zone_, g, FadeTime(g, t)));
    if (motion_.yieldLeg >= 0 && g == (motion_.yieldLeg == CalfL ? GLegL : GLegR))
        tone *= 1 - Smooth((time_ - motion_.yieldStart) / 0.28);
    return tone;
}

// Lean toward the loaded foot as the other leg unloads. Use the same mass
// distribution as the solver, with a shorter look-ahead than foot placement.
V3 Ragdoll::PredictedCentre(double ahead) const
{
    V3 sum{};
    double mass = 0;
    for (const Body& b : bodies_) {
        sum += (b.x + b.v * ahead) * (1 / b.invMass);
        mass += 1 / b.invMass;
    }
    return sum * (1 / mass);
}

void Ragdoll::ShiftWeight(Seg stance, double phase)
{
    // When a hand braces, the foot alone no longer describes the support.
    if (motion_.tipping || Supported() || phase >= 1) return;
    const Body& leg = bodies_[stance];
    const V3 foot = leg.WorldPoint(capsules_[stance].b);
    double gap = foot.y - capsules_[stance].radius - floorY_;
    // Include toe contacts below the ankle, excluding the knee end of the capsule.
    for (const ShapePoint& point : shapes_) {
        if (point.body == stance && point.local.y >= capsules_[stance].b.y) {
            gap = std::min(gap, leg.WorldPoint(point.local).y - point.radius - floorY_);
        }
    }
    const double load = (1 - Smooth(gap / 0.08)) * Smooth(phase / 0.35) * Smooth((1 - phase) / 0.45);
    if (load <= 0) return;
    const V3 error = Flat(foot - PredictedCentre(0.10));
    const double lean = load * std::min(0.16, Len(error) * 1.25);
    const V3 axis = Cross({0, 1, 0}, error);
    Joint& spine = joints_[Spine - 1];
    const Q base = motion_.knee >= 0 ? spine.driveTarget : spine.restTarget;
    spine.driveTarget = AxisAngle(InvRotate(bodies_[spine.a].q, axis), lean) * base;
    motion_.peakLean = std::max(motion_.peakLean, lean);
}

// After the last step, let the loaded knee yield if the hips are still
// descending. Capture the target once so the bend cannot accumulate.
void Ragdoll::YieldKnee()
{
    auto& m = motion_;
    if (!m.steps || m.tipping || m.recoil || time_ > 0.85) return;
    if (m.yieldLeg < 0) {
        const Body& hip = bodies_[Pelvis];
        if (Supported() || time_ <= 0.46 || time_ - m.start < StepDuration() ||
            time_ > 0.65 || hip.v.y > -0.15 || hip.x.y < floorY_ + 0.60) return;
        auto height = [&](Seg leg) { return bodies_[leg].WorldPoint(capsules_[leg].b).y - floorY_; };
        const double l = height(CalfL), r = height(CalfR);
        if (std::min(l, r) > 0.16) return;
        m.yieldLeg = l < r ? CalfL : CalfR;
        m.yieldStart = time_;
        m.yieldPose = joints_[m.yieldLeg - 1].driveTarget;
    }
    Joint& knee = joints_[m.yieldLeg - 1];
    const double bend = std::clamp(1.1 - HingeAngle(knee, {}, m.yieldPose), 0.0, 0.85);
    knee.driveTarget = AxisAngle(knee.axisA, bend * Smooth((time_ - m.yieldStart) / 0.18)) * m.yieldPose;
}

double Ragdoll::Persistence() const
{
    return std::clamp(params_.profile.persistence - 0.55 * params_.staggerFatigue, 0.0, 1.0);
}

double Ragdoll::StepDuration() const
{
    return 0.24 * params_.profile.pace / std::clamp(motion_.approach, 1.0, 1.3);
}

void Ragdoll::Balance()
{
    auto& m = motion_;
    if (m.knee >= 0 || time_ > 0.75 || bodies_[Pelvis].x.y < floorY_ + 0.62) return;
    auto foot = [&](Seg s) { return bodies_[s].WorldPoint(capsules_[s].b); };
    const V3 l = foot(CalfL), r = foot(CalfR);
    const double duration = StepDuration();
    if (m.swing >= 0 && time_ - m.start < duration) {
        double u = (time_ - m.start) / duration;
        V3 goal = m.from + (m.to - m.from) * Smooth(u);
        goal.y += 0.055 * std::sin(3.141592653589793 * u);
        AimLimb(Seg(m.swing), goal);
        ShiftWeight(m.swing == ThighL ? CalfR : CalfL, u);
        return;
    }
    if (m.steps >= 2 || (m.steps == 1 && Persistence() < 0.20) || time_ > 0.46 || time_ < 0.045 ||
        std::min(l.y, r.y) > floorY_ + 0.14) return;

    // Extrapolate the mass centre and measure the miss from the support segment between the feet.
    V3 offset = Flat(PredictedCentre(0.22) - r), span = Flat(l - r);
    V3 miss = offset - span * std::clamp(Dot(offset, span) / std::max(1e-6, Dot(span, span)), 0.0, 1.0);
    if (Len(miss) < 0.065 * params_.profile.strength) return;

    bool left = m.steps ? m.swing == ThighR : Dot(miss, LeftDir()) > 0;
    // In mid-stride, keep the planted foot down. Never swing the same leg twice.
    if (std::abs(l.y - r.y) > 0.065) {
        left = l.y > r.y;
        if (m.swing == (left ? ThighL : ThighR)) return;
    }
    m.swing = left ? ThighL : ThighR;
    m.start = time_;
    m.from = left ? l : r;
    m.to = m.from + Norm(miss) * std::min(0.23, Len(miss));
    m.to.y = floorY_ + capsules_[left ? CalfL : CalfR].radius;
    ++m.steps;
}

// M24/M27. Tuck the chin as the head descends. On diagonal falls, lead with the nearer
// shoulder. Use the captured rest rotations every frame so a held target never accumulates.
void Ragdoll::Protect(double dt)
{
    auto& m = motion_;
    const Body& head = bodies_[Head];
    const double gap = head.x.y - floorY_ - capsules_[Head].radius;
    const double risk = Smooth((0.32 * -head.v.y - gap + 0.12) / 0.35) * Smooth(gap / 0.14);
    const double fade = 1 - Smooth((time_ - 1.0) / 0.35);
    if (time_ > 1.35 && m.tuck == 0 && m.roll == 0) return;
    const double blend = 1 - std::exp(-dt * 16);
    m.tuck = (m.tuck + (risk - m.tuck) * blend) * fade;
    const auto& chest = bodies_[Chest];
    const V3 left = LeftDir();
    const V3 travel = Norm(Flat(chest.v));
    const double diagonal = std::clamp(2 * Dot(left, travel) * Dot(Norm(Flat(ChestForward())), travel), -1.0, 1.0);
    const double roll = Supported() ? 0 : risk * diagonal * Smooth(Len(Flat(chest.v)) / 0.6);
    m.roll = (m.roll + (roll - m.roll) * blend) * fade;
    Joint& neck = joints_[Head - 1];
    neck.driveTarget = AxisAngle(InvRotate(chest.q, left), 0.24 * m.tuck) * neck.restTarget;
    Joint& trunk = joints_[Chest - 1];
    const Q base = m.knee >= 0 && time_ <= 1.35 ? trunk.driveTarget : trunk.restTarget;
    trunk.driveTarget = base * AxisAngle({0, 1, 0}, 0.23 * m.roll);
}

// M25. A slow upright collapse can settle onto a knee. Leave a stepping or already
// crouched body alone. The other knee flexes less and continues carrying weight.
void Ragdoll::Kneel()
{
    auto& m = motion_;
    if (m.knee < 0) {
        if (time_ < 0.085 || time_ > 0.28 || m.steps || m.approach > 0.60 || m.chestSpeed > 0.75 ||
            Len(Flat(bodies_[Chest].v)) > 0.65 || bodies_[Pelvis].x.y < floorY_ + 0.68 ||
            Len(bodies_[Pelvis].v) > 1.1 || bodies_[Chest].x.y - bodies_[Pelvis].x.y < 0.24) return;
        m.knee = Dot(LeftDir(), bodies_[Chest].v) > 0 ? CalfL : CalfR;
        m.kneeStart = time_;
    }
    if (time_ > 1.35) return;
    const double bend = Smooth((time_ - m.kneeStart) / 0.46);
    const V3 axis = LeftDir();
    for (Seg seg : {Spine, Chest, ThighL, ThighR}) {
        Joint& j = joints_[seg - 1];
        const double angle = seg == Spine || seg == Chest ? 0.10 :
                             seg + 1 == m.knee ? 0.0 : -1.15;
        j.driveTarget = AxisAngle(InvRotate(bodies_[j.a].q, axis), angle * bend) * j.restTarget;
    }
    ShiftWeight(m.knee == CalfL ? CalfR : CalfL, (time_ - m.kneeStart) / 0.55);
    for (Seg calf : {CalfL, CalfR}) {
        Joint& j = joints_[calf - 1];
        const double rest = HingeAngle(j, {}, j.restTarget);
        const double goal = calf == m.knee ? 1.85 : 1.4;
        j.driveTarget = AxisAngle(j.axisA, std::max(0.0, goal - rest) * bend) * j.restTarget;
    }
}

void Ragdoll::Support(const World* world)
{
    auto& m = motion_;
    if (m.released) return;
    auto shoulder = [&](int arm) { return bodies_[arm].WorldPoint(capsules_[arm].a); };
    auto reach = [&](int arm) {
        const auto& a = capsules_[arm];
        const auto& b = capsules_[arm + 1];
        return Len(a.b - a.a) + Len(b.b - b.a);
    };
    if (m.supportArm >= 0) {
        const int arm = m.supportArm;
        // Once the wrist reaches its target, increase static grip only there. The solver still
        // requires normal contact, so a hand that slips free cannot suspend a body in mid-air.
        const auto& forearm = capsules_[arm + 1];
        const V3 wrist = bodies_[arm + 1].WorldPoint(forearm.b);
        const double age = time_ - m.supportStart;
        const bool wall = std::abs(m.normal.y) < 0.35;
        // A wall lets the hand slide down as the shoulder drops. A tabletop bears weight at fixed height.
        if (wall) {
            const V3 down = V3{0, -1, 0} + m.normal * m.normal.y;
            const double slide = 0.17 * Smooth((age - 0.08) / 0.32);
            m.anchor += down * (slide - m.slide);
            m.slide = slide;
        }
        // Release a brace before the shoulder swings around a planted hand.
        // The ordinary floor catch can take over on the next frame.
        m.pivotRelease = std::abs(m.gripTurn) >= 0.60 || (m.grip && std::abs(m.supportTurn) >= 0.85);
        bool release = !world || m.pivotRelease || age >= 0.4 ||
                       Len(m.anchor - shoulder(arm)) > reach(arm) * 1.12;
        if (!release && time_ >= m.probeAt) {
            // Recheck the original face. Release on an edge, disappearing support or moving debris.
            double d = 0;
            V3 n;
            world->hitDynamic = false;
            release = !world->Raycast(m.anchor + m.normal * 0.05, -m.normal, 0.14, &d, &n) ||
                      world->hitDynamic || std::abs(d - 0.05 - forearm.radius) > 0.025 ||
                      Dot(Norm(n), m.normal) < 0.9;
            m.probeAt = time_ + 0.05;
        }
        m.grip = !release && Len(wrist - m.anchor) < 0.08;
        for (auto& shape : shapes_) {
            if (shape.body == arm + 1 && Len(shape.local - forearm.b) < 1e-5)
                shape.friction = m.grip ? 1 + (wall ? -0.35 : 0.6) * Smooth((0.4 - age) / 0.15) : 1;
        }
        if (release) {
            m.released = true;
            m.supportArm = -1;
        } else {
            AimLimb(Seg(arm), m.anchor);
        }
        return;
    }
    const Body& chest = bodies_[Chest];
    if (!world || catch_ != 1 || time_ > 0.95) return;
    const V3 travel = Flat(chest.v);
    const V3 dir = Norm(travel), left = LeftDir();
    auto tryReach = [&](Seg arm, V3 ray, bool side) {
        const V3 origin = shoulder(arm);
        V3 normal;
        double distance = 0;
        world->hitDynamic = false;
        if (!world->Raycast(origin, ray, reach(arm), &distance, &normal) || world->hitDynamic ||
            !(distance > 0.14 && distance <= reach(arm)) || !(Dot(ray, normal) < -0.25)) return false;
        V3 hit = origin + ray * distance;
        if (hit.y <= floorY_ + 0.15) return false;
        m.normal = Norm(normal);
        m.anchor = hit + m.normal * capsules_[arm + 1].radius;
        m.probeAt = time_ + 0.05;
        m.supportStart = time_;
        m.supportArm = arm;
        m.sideReach = side;
        AimLimb(arm, m.anchor);
        return true;
    };
    const bool towardLeft = Dot(dir, left) >= 0;
    if (time_ <= 0.85 && Len(travel) >= 0.22) {
        for (Seg arm : {towardLeft ? UpperArmL : UpperArmR, towardLeft ? UpperArmR : UpperArmL}) {
            if (!ArmCatches(arm)) continue;
            for (double slope : {2.5, 1.4, 0.25}) {
                if (tryReach(arm, Norm(dir + V3{0, -slope, 0}), false)) return;
            }
        }
    }
    // A wall parallel to travel is invisible to the forward rays. Check each
    // free arm's own side at most once per 80 ms while losing balance.
    if (m.low || time_ < 0.30 - 0.08 * Persistence() || time_ < m.sideProbeAt || (m.steps == 0 && chest.v.y > -0.8)) return;
    m.sideProbeAt = time_ + 0.08;
    for (Seg arm : {UpperArmL, UpperArmR}) {
        if (!ArmCatches(arm)) continue;
        const V3 outward = arm == UpperArmL ? left : -left;
        if (tryReach(arm, Norm(outward + dir * 0.25 + V3{0, -0.6, 0}), true)) return;
    }
}
// M28. Exchange a single closing impulse at the strongest contact, before the existing
// nonpenetration solve. The common impulse point conserves both linear and angular momentum.
bool Ragdoll::ExchangeMomentum(Ragdoll& other, double dt)
{
    if (!(dt > 0) || this == &other || !Running() || !other.Running() ||
        !params_.profile.adaptive || !other.params_.profile.adaptive) return false;
    dt = std::min(0.05, dt);
    constexpr double margin = 0.05;
    Body* first = nullptr;
    Body* second = nullptr;
    V3 ra{}, rb{}, normal{};
    double strongest = 0;
    for (const auto& a : capsules_) {
        Body& one = bodies_[a.body];
        const V3 a0 = one.WorldPoint(a.a), a1 = one.WorldPoint(a.b);
        const double radius = std::max(Len(a.a), Len(a.b)) + a.radius;
        for (const auto& b : other.capsules_) {
            Body& two = other.bodies_[b.body];
            const double bound = radius + std::max(Len(b.a), Len(b.b)) + b.radius + margin;
            V3 delta = two.x - one.x;
            if (Dot(delta, delta) > bound * bound) continue;
            V3 x, y;
            ClosestSegmentPoints(a0, a1, two.WorldPoint(b.a), two.WorldPoint(b.b), &x, &y);
            const double dist = Len(y - x);
            const double gap = std::max(0.0, dist - a.radius - b.radius);
            if (gap > margin || dist < 1e-6) continue;
            const V3 n = (y - x) * (1 / dist);
            const V3 point = (x + y + n * (a.radius - b.radius)) * 0.5;
            const V3 r1 = point - one.x, r2 = point - two.x;
            const double closing = Dot(one.v + Cross(one.omega, r1) - two.v - Cross(two.omega, r2), n) - gap / dt;
            if (closing <= 0.15) continue;
            const double mass = GenInvMass(one, r1, n) + GenInvMass(two, r2, n);
            const double impulse = std::min(0.45 * closing, 0.75) / mass;
            if (impulse > strongest) {
                strongest = impulse;
                first = &one;
                second = &two;
                normal = n;
                ra = r1;
                rb = r2;
            }
        }
    }
    if (!first) return false;
    const V3 impulse = normal * strongest;
    first->v -= impulse * first->invMass;
    second->v += impulse * second->invMass;
    first->omega -= first->InvI(Cross(ra, impulse));
    second->omega += second->InvI(Cross(rb, impulse));
    calmTime_ = other.calmTime_ = 0;
    return true;
}
} // namespace rd
