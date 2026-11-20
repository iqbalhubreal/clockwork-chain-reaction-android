#include "engine.hpp"

#include <algorithm>
#include <cmath>

namespace clockwork {

namespace {

inline double clamp(double x, double a, double b) {
    return std::max(a, std::min(b, x));
}

inline double mix(double a, double b, double u) {
    return a + (b - a) * u;
}

inline double eIn(double u) {
    return u * u;
}

inline double eOut(double u) {
    return 1.0 - (1.0 - u) * (1.0 - u);
}

inline double sm(double u) {
    return u * u * (3.0 - 2.0 * u);
}

struct Rng {
    uint32_t seed;
    explicit Rng(uint32_t s) : seed(s) {}
    double next() {
        seed += 0x6D2B79F5u;
        uint32_t t = (seed ^ (seed >> 15)) * (1u | seed);
        t = (t + ((t ^ (t >> 7)) * (61u | t))) ^ t;
        return static_cast<double>(t ^ (t >> 14)) / 4294967296.0;
    }
};

template <typename HitFn>
FlightResult computeFlight(Vec2 p0, Vec2 v0, double G, HitFn hit, double maxT = 5.0) {
    const double st = 1.0 / 240.0;
    auto pos = [&](double s) -> Vec2 {
        return {p0.x + v0.x * s, p0.y + v0.y * s - 0.5 * G * s * s};
    };
    for (double s = st; s < maxT; s += st) {
        Vec2 q = pos(s);
        if (hit(q.x, q.y)) {
            double a = s - st;
            double b = s;
            for (int i = 0; i < 24; ++i) {
                double m = 0.5 * (a + b);
                Vec2 pm = pos(m);
                if (hit(pm.x, pm.y)) b = m;
                else a = m;
            }
            FlightResult res;
            res.p0 = p0;
            res.v0 = v0;
            res.d = b;
            res.p = pos(b);
            res.v = {v0.x, v0.y - G * b};
            return res;
        }
    }
    return FlightResult{};
}

RollResult computeRoll(Vec2 P, Vec2 Q, double v0, double a) {
    double dx = Q.x - P.x;
    double dy = Q.y - P.y;
    double L = std::hypot(dx, dy);
    double ux = dx / L;
    double uy = dy / L;
    double d = (std::abs(a) < 1e-6) ? (L / v0) : ((-v0 + std::sqrt(v0 * v0 + 2.0 * a * L)) / a);
    RollResult res;
    res.P = P;
    res.u = {ux, uy};
    res.d = d;
    res.v = v0 + a * d;
    res.v0 = v0;
    res.a = a;
    return res;
}

std::vector<BounceSeg> computeBounceSim(Vec2 p0, Vec2 v0, double G, double floorY, double e, int n) {
    std::vector<BounceSeg> segs;
    Vec2 p = p0;
    Vec2 v = v0;
    double t = 0.0;
    for (int k = 0; k < n; ++k) {
        double s = (v.y + std::sqrt(v.y * v.y + 2.0 * G * (p.y - floorY))) / G;
        BounceSeg seg;
        seg.t = t;
        seg.d = s;
        seg.p = p;
        seg.v = v;
        segs.push_back(seg);
        p = {p.x + v.x * s, floorY};
        v = {v.x * 0.85, -e * (v.y - G * s)};
        t += s;
        if (v.y < 1.2) break;
    }
    BounceSeg endSeg;
    endSeg.t = t;
    endSeg.d = 1e9;
    endSeg.isRollout = true;
    endSeg.x0 = p.x;
    endSeg.vx = v.x;
    endSeg.floorY = floorY;
    segs.push_back(endSeg);
    return segs;
}

}  // namespace

Vec2 RollResult::eval(double s) const {
    s = std::min(s, d);
    double q = v0 * s + 0.5 * a * s * s;
    return {P.x + u.x * q, P.y + u.y * q};
}

Vec2 FlightResult::eval(double s) const {
    s = std::min(s, d);
    return {p0.x + v0.x * s, p0.y + v0.y * s - 0.5 * 11.0 * s * s};
}

Vec2 BounceSeg::eval(double u) const {
    if (isRollout) {
        return {x0 + vx * 0.6 * (1.0 - std::exp(-u / 0.6)), floorY};
    }
    return {p.x + v.x * u, p.y + v.y * u - 0.5 * 11.0 * u * u};
}

ChainReactionEngine::ChainReactionEngine() {
    tEdge_ = tHit_ + (xEdge_ - b1x0_) / v1_;

    double aAng = std::atan2(rA0_.y - rA1_.y, rA1_.x - rA0_.x);
    Vec2 uA{std::cos(aAng), -std::sin(aAng)};
    auto yLineA = [&](double x) {
        return rA0_.y + (rA1_.y - rA0_.y) / (rA1_.x - rA0_.x) * (x - rA0_.x);
    };
    f1_ = computeFlight({xEdge_, b1y_}, {v1_, 0.0}, G, [&](double x, double y) { return y <= yLineA(x); });
    tRamp_ = tEdge_ + f1_.d;

    double vt1 = (f1_.v.x * uA.x + f1_.v.y * uA.y) * 0.85;
    rr_ = computeRoll(f1_.p, rA1_, vt1, (5.0 / 7.0) * G * std::sin(aAng));
    tRampEnd_ = tRamp_ + rr_.d;

    double yC = SP_Y_ + locR_.x * std::sin(TH0_) + locR_.y * std::cos(TH0_);
    Vec2 vEnd{rr_.u.x * rr_.v, rr_.u.y * rr_.v};
    f2_ = computeFlight(rA1_, vEnd, G, [&](double, double y) { return y <= yC; });
    SP_X_ = f2_.p.x - (locR_.x * std::cos(TH0_) - locR_.y * std::sin(TH0_));
    tLand_ = tRampEnd_ + f2_.d;

    tL_ = tLand_ + 0.2;
    p0L_ = seeW(tL_, locB_);
    Vec2 tgtB{BX_, YB0_ - 0.12};
    vL_ = {(tgtB.x - p0L_.x) / dFl_, (tgtB.y - p0L_.y + 0.5 * G * dFl_ * dFl_) / dFl_};
    tB_ = tL_ + dFl_;
    tD_ = tB_ + 0.5;
    tStop_ = tD_ + dDrop_;
    tT_ = tStop_ + 0.35;

    tPour_ = tT_;
    for (int q = 0; q < 2000; ++q) {
        tPour_ = tT_ + q * 0.001;
        if (std::abs(phi(tPour_)) >= 0.62) break;
    }

    Vec2 p0P = inB(tPour_);
    Vec2 vP{2.4, -0.4};
    double cAng = std::atan2(C1_.y - C2_.y, C2_.x - C1_.x);
    Vec2 uC{std::cos(cAng), -std::sin(cAng)};
    auto yLineC = [&](double x) {
        return C1_.y + (C2_.y - C1_.y) / (C2_.x - C1_.x) * (x - C1_.x);
    };
    f3_ = computeFlight(p0P, vP, G, [&](double x, double y) { return y <= yLineC(x); });
    tChute_ = tPour_ + f3_.d;
    rc_ = computeRoll(f3_.p, C2_, (f3_.v.x * uC.x + f3_.v.y * uC.y) * 0.8, (5.0 / 7.0) * G * std::sin(cAng));
    tShelf_ = tChute_ + rc_.d;

    auto DX = [](int i) { return -0.4 + 0.7 * i; };
    xc2_ = DX(0) - DW_ / 2.0 - R2;
    rs_ = computeRoll(C2_, {xc2_, C2_.y}, rc_.v, -0.3);
    tDom_ = tShelf_ + rs_.d;
    tHit7_ = tDi(7) + 0.33;

    double xEnd = 5.6;
    rg_ = computeRoll({GBX_, GBY_}, {xEnd, GBY_}, 1.8, 0.0);
    f4_ = computeFlight({xEnd, GBY_}, {1.8, 0.0}, G, [&](double x, double y) {
        return std::hypot(x - G1_.x, y - G1_.y) <= GR_[0] + 0.14 + R3;
    });
    tG_ = tHit7_ + rg_.d + f4_.d;

    double dx = f4_.p.x - G1_.x;
    double dy = f4_.p.y - G1_.y;
    double l = std::hypot(dx, dy);
    Vec2 nrm{dx / l, dy / l};
    double vn = f4_.v.x * nrm.x + f4_.v.y * nrm.y;
    Vec2 vB{f4_.v.x - 1.25 * vn * nrm.x, f4_.v.y - 1.25 * vn * nrm.y};
    bs_ = computeBounceSim(f4_.p, vB, G, R3, 0.35, 4);

    tF_ = tG_ + 2.7;
    tConf_ = tF_ + 0.25;
    tEnd_ = tG_ + 10.5;

    Rng rnd(7);
    confetti_.reserve(kNumConfetti);
    for (int k = 0; k < kNumConfetti; ++k) {
        double an = PI / 2.0 + (rnd.next() - 0.5) * 1.7;
        double sp2 = 6.0 + rnd.next() * 7.0;
        ConfettiData c;
        c.vx = std::cos(an) * sp2 * 0.9;
        c.vy = std::sin(an) * sp2;
        c.vz = (rnd.next() - 0.3) * 5.0;
        c.rx = rnd.next() * PI;
        c.sp = (rnd.next() - 0.5) * 14.0;
        c.ph = rnd.next() * 6.0;
        confetti_.push_back(c);
    }

    puffs_ = {
        {tRamp_, f1_.p.x, f1_.p.y - 0.3, 0.8},
        {tLand_, f2_.p.x, f2_.p.y - 0.4, 1.2},
        {tL_, p0L_.x, p0L_.y, 1.0},
        {tB_, BX_, YB0_ + 0.2, 1.0},
        {tStop_, BX_, YB0_ - DROP_ - 0.6, 1.3},
        {tChute_, f3_.p.x, f3_.p.y - 0.3, 0.8},
        {tDom_, DX(0) - DW_, SHELF_Y_ + 0.5, 1.0},
        {tHit7_, GBX_ - 0.4, GBY_, 1.1},
        {tG_, f4_.p.x, f4_.p.y - 0.2, 1.3},
        {tF_, SX_, 2.6, 3.0}
    };

    stageTimes_ = {
        0.0, tHit_ - 0.45, tHit_ + 0.2, tRamp_, tLand_, tL_ + 0.3, tB_, tT_,
        tChute_, tDom_, tHit7_, tG_, tG_ + 1.2, tF_, tF_ + 0.7
    };

    shots_ = {
        {-9.0, 0.0, 13.0, 33.0, 22.0},
        {tHit_ - 1.0, -5.6, 23.4, 9.5, 12.0},
        {tEdge_ - 0.1, -1.2, 22.6, 10.5, 12.0},
        {tRampEnd_ - 0.4, 1.4, 19.6, 11.5, 12.0},
        {tL_, -1.6, 16.0, 14.0, 13.0},
        {tStop_ - 0.6, -3.6, 10.4, 10.0, 12.0},
        {tPour_ - 0.3, -2.8, 8.2, 9.0, 11.0},
        {tDom_ - 0.8, 1.6, 6.2, 8.5, 12.0},
        {tHit7_ - 0.3, 4.4, 4.6, 9.0, 12.0},
        {tG_ + 0.8, 1.2, 3.2, 8.5, 16.0},
        {tF_ + 0.3, -2.2, 3.9, 9.5, 17.0},
        {tF_ + 4.5, 0.0, 12.6, 33.0, 22.0}
    };

    events_.push_back({tHit_, SoundType::Thunk, 0.0});
    events_.push_back({tHit_ + 0.05, SoundType::Roll, tEdge_ - tHit_});
    events_.push_back({tRamp_, SoundType::Land, 0.0});
    events_.push_back({tRamp_ + 0.05, SoundType::Roll, rr_.d});
    events_.push_back({tLand_, SoundType::Boing, 0.0});
    events_.push_back({tL_, SoundType::Whoosh, 0.0});
    events_.push_back({tB_, SoundType::Plop, 0.0});
    events_.push_back({tD_, SoundType::Creak, dDrop_});
    events_.push_back({tStop_, SoundType::Thud, 0.0});
    events_.push_back({tPour_, SoundType::Pour, 0.0});
    events_.push_back({tChute_, SoundType::Tick, 0.0});
    events_.push_back({tChute_ + 0.05, SoundType::Roll, rc_.d + rs_.d});
    for (int i = 0; i < kNumDominoes; ++i) {
        events_.push_back({tDi(i) + 0.28, SoundType::Clack, static_cast<double>(i)});
    }
    events_.push_back({tHit7_, SoundType::Clack, 3.0});
    events_.push_back({tHit7_ + 0.1, SoundType::Roll, rg_.d});
    events_.push_back({tG_, SoundType::Thud, 0.0});
    for (int i = 0; i < 13; ++i) {
        events_.push_back({tG_ + 0.1 + i * 0.2 + i * i * 0.012, SoundType::Ratchet, 0.0});
    }
    events_.push_back({tF_, SoundType::Tada, 0.0});
    events_.push_back({tF_ + 0.1, SoundType::Sparkle, 0.0});
    events_.push_back({tF_ + 1.2, SoundType::Sparkle, 0.0});
    std::sort(events_.begin(), events_.end(), [](const SoundEvent& a, const SoundEvent& b) {
        return a.t < b.t;
    });
}

double ChainReactionEngine::seeAng(double t) const {
    double s = t - tLand_;
    if (s < 0.0) return TH0_;
    if (s < 0.26) return mix(TH0_, TH1_, eIn(s / 0.26));
    s -= 0.26;
    return TH1_ + 0.05 * std::exp(-9.0 * s) * std::cos(22.0 * s);
}

Vec2 ChainReactionEngine::seeW(double t, Vec2 l) const {
    double a = seeAng(t);
    double c = std::cos(a);
    double s = std::sin(a);
    return {SP_X_ + l.x * c - l.y * s, SP_Y_ + l.x * s + l.y * c};
}

double ChainReactionEngine::Yb(double t) const {
    double y = YB0_ - DROP_ * sm(clamp((t - tD_) / dDrop_, 0.0, 1.0));
    if (t >= tB_ && t < tB_ + 0.4) {
        y -= 0.22 * std::sin(PI * (t - tB_) / 0.4);
    }
    double s = t - tStop_;
    if (s > 0.0) {
        y += 0.12 * std::exp(-7.0 * s) * std::sin(14.0 * s);
    }
    return y;
}

double ChainReactionEngine::phi(double t) const {
    double s = t - tT_;
    double u = clamp(s / 0.8, 0.0, 1.0);
    double v = -1.15 * sm(u);
    if (s > 0.8) {
        v += 0.06 * std::exp(-6.0 * (s - 0.8)) * std::sin(16.0 * (s - 0.8));
    }
    return v;
}

Vec2 ChainReactionEngine::bucketW(double t, Vec2 l) const {
    double f = phi(t);
    double c = std::cos(f);
    double s = std::sin(f);
    double rx = l.x;
    double ry = l.y - 1.6;
    return {BX_ + rx * c - ry * s, Yb(t) + 1.6 + rx * s + ry * c};
}

Vec2 ChainReactionEngine::inB(double t) const {
    double k = clamp(std::abs(phi(t)) / 0.62, 0.0, 1.0);
    return bucketW(t, {mix(0.0, 0.42, k), -0.12 + 0.3 * k});
}

double ChainReactionEngine::tDi(int i) const {
    return tDom_ + 0.05 + i * 0.14;
}

double ChainReactionEngine::gf(double t) const {
    double u = clamp((t - tG_) / tGd_, 0.0, 1.0);
    return 1.0 - (1.0 - u) * (1.0 - u);
}

double ChainReactionEngine::gAng(int k, double t) const {
    double th = TH_G1_ * gf(t);
    if (k == 0) return th;
    if (k == 1) return -1.25 * th;
    if (k == 2) return 0.8333 * th;
    return -1.25 * th;
}

double ChainReactionEngine::prog(double t) const {
    return clamp(std::abs(gAng(3, t)) / (1.25 * TH_G1_), 0.0, 1.0);
}

double ChainReactionEngine::rise(double t) const {
    return eOut(clamp((t - tF_) / 1.2, 0.0, 1.0));
}

double ChainReactionEngine::tipX(double t) const {
    if (t < tHit_ - 0.45) return -8.2;
    if (t < tHit_) return -8.2 + 0.675 * eIn((t - tHit_ + 0.45) / 0.45);
    double tr = tHit_ + 0.5;
    if (t < tr) return -7.525 + v1_ * std::min(t - tHit_, 0.2);
    double u = clamp((t - tr) / 0.6, 0.0, 1.0);
    return mix(-7.525 + v1_ * 0.2, -8.2, sm(u));
}

int ChainReactionEngine::stageIdx(double t) const {
    int k = 0;
    for (int i = 0; i < static_cast<int>(stageTimes_.size()); ++i) {
        if (stageTimes_[i] <= t) k = i;
    }
    return k;
}

Shot ChainReactionEngine::targetShot(double t) const {
    Shot s = shots_[0];
    for (const auto& candidate : shots_) {
        if (candidate.t <= t) s = candidate;
    }
    return s;
}

const char* ChainReactionEngine::stageName(int idx) const {
    static constexpr const char* kNames[] = {
        "Ready",
        "Plunger push",
        "Ball rolls off the ledge",
        "Ramp",
        "Catapult",
        "Flight to the bucket",
        "Counterweight lift",
        "Bucket tips",
        "Chute",
        "Dominoes",
        "The last ball drops",
        "Gear train",
        "Curtain opens",
        "The trophy rises",
        "Confetti and lights"
    };
    if (idx < 0 || idx >= 15) return "Ready";
    return kNames[idx];
}

void ChainReactionEngine::step(double dt, bool playing, double speed, float* outBuffer) {
    double prev = time_;
    playing_ = playing;
    if (playing_) {
        time_ += dt * speed;
        if (time_ >= tEnd_) {
            time_ = tEnd_;
            playing_ = false;
        }
    }
    evaluateFrame(prev, playing, outBuffer);
}

void ChainReactionEngine::seek(double t, float* outBuffer) {
    time_ = clamp(t, 0.0, tEnd_);
    evaluateFrame(time_, false, outBuffer);
}

void ChainReactionEngine::evaluateFrame(double prevTime, bool fireSound, float* out) const {
    const double t = time_;

    out[0] = static_cast<float>(t);
    out[1] = playing_ ? 1.0f : 0.0f;
    out[2] = static_cast<float>(stageIdx(t));
    out[3] = static_cast<float>(tipX(t));

    Vec2 p1{b1x0_, b1y_};
    if (t >= tLand_) p1 = seeW(t, locR_);
    else if (t >= tRampEnd_) p1 = f2_.eval(t - tRampEnd_);
    else if (t >= tRamp_) p1 = rr_.eval(t - tRamp_);
    else if (t >= tEdge_) p1 = f1_.eval(t - tEdge_);
    else if (t >= tHit_) p1 = {b1x0_ + v1_ * (t - tHit_), b1y_};
    out[4] = static_cast<float>(p1.x);
    out[5] = static_cast<float>(p1.y);
    out[6] = static_cast<float>(-p1.x / R1);

    out[7] = static_cast<float>(seeAng(t));

    Vec2 p2{};
    if (t < tL_) p2 = seeW(t, locB_);
    else if (t < tB_) {
        double s = t - tL_;
        p2 = {p0L_.x + vL_.x * s, p0L_.y + vL_.y * s - 0.5 * G * s * s};
    } else if (t < tPour_) p2 = inB(t);
    else if (t < tChute_) p2 = f3_.eval(t - tPour_);
    else if (t < tShelf_) p2 = rc_.eval(t - tChute_);
    else if (t < tDom_) p2 = rs_.eval(t - tShelf_);
    else {
        double s = t - tDom_;
        p2 = {xc2_ + 0.25 * eOut(clamp(s / 0.6, 0.0, 1.0)), C2_.y};
    }
    out[8] = static_cast<float>(p2.x);
    out[9] = static_cast<float>(p2.y);
    out[10] = static_cast<float>(-p2.x / R2);

    double y = Yb(t);
    double f = phi(t);
    double yc = 24.4 - y;
    out[11] = static_cast<float>(BX_);
    out[12] = static_cast<float>(y + 1.6);
    out[13] = static_cast<float>(f);
    out[14] = static_cast<float>(yc);
    out[15] = static_cast<float>(std::max(0.01, WH_.y - (y + 1.6)));
    out[16] = static_cast<float>((WH_.y + y + 1.6) / 2.0);
    out[17] = static_cast<float>(std::max(0.01, WH_.y - (yc + 0.6)));
    out[18] = static_cast<float>((WH_.y + yc + 0.6) / 2.0);
    out[19] = static_cast<float>(-(YB0_ - y));

    for (int i = 0; i < kNumDominoes; ++i) {
        double dt0 = tDi(i);
        double rot = 0.0;
        if (t >= dt0) {
            double u = clamp((t - dt0) / 0.5, 0.0, 1.0);
            rot = -(i == kNumDominoes - 1 ? 1.4 : 1.2) * std::pow(u, 1.7);
        }
        out[20 + i] = static_cast<float>(rot);
    }

    Vec2 p3{GBX_, GBY_};
    if (t >= tHit7_ && t < tHit7_ + rg_.d) p3 = rg_.eval(t - tHit7_);
    else if (t >= tHit7_ + rg_.d && t < tG_) p3 = f4_.eval(t - tHit7_ - rg_.d);
    else if (t >= tG_) {
        double s = t - tG_;
        for (size_t i = 0; i < bs_.size(); ++i) {
            if (s >= bs_[i].t && (i + 1 == bs_.size() || s < bs_[i + 1].t)) {
                p3 = bs_[i].eval(s - bs_[i].t);
                break;
            }
        }
    }
    out[28] = static_cast<float>(p3.x);
    out[29] = static_cast<float>(p3.y);
    out[30] = static_cast<float>(-p3.x / R3);

    for (int i = 0; i < kNumGears; ++i) {
        out[31 + i] = static_cast<float>(gAng(i, t));
    }

    double th3 = gAng(3, t);
    out[35] = static_cast<float>(th3);
    out[36] = static_cast<float>(th3 * 1.2);
    out[37] = static_cast<float>(std::max(0.05, 1.0 - 0.95 * prog(t)));

    double r = rise(t);
    out[38] = static_cast<float>(mix(1.5, 2.75, r));
    out[39] = static_cast<float>(t > tF_ ? (t - tF_) * 1.7 : 0.0);
    out[40] = static_cast<float>(mix(0.95, 1.5, r));
    out[41] = static_cast<float>(mix(0.5, 1.0, r));
    out[42] = static_cast<float>(0.9 * r * (0.85 + 0.15 * std::sin(t * 5.0)));

    for (int i = 0; i < kNumPuffs; ++i) {
        const auto& pf = puffs_[i];
        float sc = 0.0f;
        float op = 0.0f;
        if (t >= pf.t0) {
            double u = clamp((t - pf.t0) / 0.45, 0.0, 1.0);
            sc = static_cast<float>(pf.sz * (0.4 + 1.4 * eOut(u)));
            op = static_cast<float>(0.85 * (1.0 - u));
        }
        out[43 + i * 2] = sc;
        out[43 + i * 2 + 1] = op;
    }

    Shot sh = targetShot(t);
    out[63] = static_cast<float>(sh.x);
    out[64] = static_cast<float>(sh.y);
    out[65] = static_cast<float>(sh.h);
    out[66] = static_cast<float>(sh.w);
    out[67] = static_cast<float>(kNumBulbs);

    double bs = t - (tF_ - 0.3);
    for (int i = 0; i < kNumBulbs; ++i) {
        double on = bs - i * 0.04;
        double val = (on < 0.0) ? 0.0 : (1.3 + 0.4 * std::sin(t * 6.0 + i * 1.3)) * clamp(on * 6.0, 0.0, 1.0);
        out[68 + i] = static_cast<float>(val);
    }

    int confBase = 68 + kNumBulbs;
    double cs = t - tConf_;
    out[confBase] = (cs >= 0.0) ? 1.0f : 0.0f;
    int cPtr = confBase + 1;
    for (int k = 0; k < kNumConfetti; ++k) {
        if (cs < 0.0) {
            out[cPtr++] = 0.0f;
            out[cPtr++] = 0.0f;
            out[cPtr++] = 0.0f;
            out[cPtr++] = 0.0f;
            out[cPtr++] = 0.0f;
            out[cPtr++] = 0.0f;
        } else {
            const auto& c = confetti_[k];
            double T = 0.9;
            double e = 1.0 - std::exp(-cs / T);
            double x = SX_ + c.vx * T * e + std::sin(cs * 3.0 + c.ph) * 0.25 * (1.0 - std::exp(-cs));
            double cy = 3.9 + (c.vy + 9.0 * T) * T * e - 9.0 * T * cs;
            double z = 0.7 + c.vz * T * e;
            if (cy <= 0.08) {
                cy = 0.08;
                out[cPtr++] = static_cast<float>(x);
                out[cPtr++] = static_cast<float>(cy);
                out[cPtr++] = static_cast<float>(z);
                out[cPtr++] = static_cast<float>(-PI / 2.0);
                out[cPtr++] = 0.0f;
                out[cPtr++] = static_cast<float>(c.ph);
            } else {
                out[cPtr++] = static_cast<float>(x);
                out[cPtr++] = static_cast<float>(cy);
                out[cPtr++] = static_cast<float>(z);
                out[cPtr++] = static_cast<float>(c.rx + c.sp * cs);
                out[cPtr++] = static_cast<float>(c.sp * cs * 0.5);
                out[cPtr++] = static_cast<float>(c.ph);
            }
        }
    }

    int evBase = confBase + 1 + kNumConfetti * 6;
    int evCount = 0;
    if (fireSound && t > prevTime) {
        for (const auto& ev : events_) {
            if (ev.t > prevTime && ev.t <= t && evCount < kMaxEventsPerFrame) {
                out[evBase + 1 + evCount * 2] = static_cast<float>(static_cast<int>(ev.type));
                out[evBase + 1 + evCount * 2 + 1] = static_cast<float>(ev.arg);
                evCount++;
            }
        }
    }
    out[evBase] = static_cast<float>(evCount);
}

}  // namespace clockwork
