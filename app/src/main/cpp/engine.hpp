#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace clockwork {

constexpr int kNumDominoes = 8;
constexpr int kNumGears = 4;
constexpr int kNumPuffs = 10;
constexpr int kNumBulbs = 55;
constexpr int kNumConfetti = 170;
constexpr int kMaxEventsPerFrame = 16;
constexpr int kFrameFloatCount = 68 + kNumBulbs + 1 + (kNumConfetti * 6) + 1 + (kMaxEventsPerFrame * 2);

enum class SoundType : int {
    Thunk = 0,
    Land = 1,
    Boing = 2,
    Whoosh = 3,
    Plop = 4,
    Thud = 5,
    Pour = 6,
    Tick = 7,
    Clack = 8,
    Ratchet = 9,
    Roll = 10,
    Creak = 11,
    Tada = 12,
    Sparkle = 13
};

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

struct RollResult {
    Vec2 P{};
    Vec2 u{};
    double d = 0.0;
    double v = 0.0;
    double v0 = 0.0;
    double a = 0.0;

    Vec2 eval(double s) const;
};

struct FlightResult {
    Vec2 p0{};
    Vec2 v0{};
    double d = 0.0;
    Vec2 p{};
    Vec2 v{};

    Vec2 eval(double s) const;
};

struct BounceSeg {
    double t = 0.0;
    double d = 0.0;
    Vec2 p{};
    Vec2 v{};
    bool isRollout = false;
    double x0 = 0.0;
    double vx = 0.0;
    double floorY = 0.0;

    Vec2 eval(double u) const;
};

struct ConfettiData {
    double vx = 0.0;
    double vy = 0.0;
    double vz = 0.0;
    double rx = 0.0;
    double sp = 0.0;
    double ph = 0.0;
};

struct SoundEvent {
    double t = 0.0;
    SoundType type = SoundType::Thunk;
    double arg = 0.0;
};

struct Shot {
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double h = 0.0;
    double w = 0.0;
};

struct PuffSpec {
    double t0 = 0.0;
    double x = 0.0;
    double y = 0.0;
    double sz = 1.0;
};

class ChainReactionEngine {
public:
    ChainReactionEngine();

    void step(double dt, bool playing, double speed, float* outBuffer);
    void seek(double t, float* outBuffer);

    double duration() const { return tEnd_; }
    double currentTime() const { return time_; }
    bool isPlaying() const { return playing_; }
    int stageCount() const { return static_cast<int>(stageTimes_.size()); }
    double stageTime(int idx) const { return stageTimes_.at(idx); }
    const char* stageName(int idx) const;

private:
    static constexpr double G = 11.0;
    static constexpr double PI = 3.14159265358979323846;
    static constexpr double R1 = 0.5;
    static constexpr double R2 = 0.36;
    static constexpr double R3 = 0.42;

    double time_ = 0.0;
    bool playing_ = false;

    double tHit_ = 1.2;
    double b1x0_ = -7.0, b1y_ = 24.5, v1_ = 3.0, xEdge_ = -4.2;
    double tEdge_ = 0.0;
    Vec2 rA0_{-3.4, 22.95}, rA1_{1.9, 21.6};
    FlightResult f1_{};
    double tRamp_ = 0.0;
    RollResult rr_{};
    double tRampEnd_ = 0.0;

    double SP_Y_ = 17.0, TH0_ = 0.24, TH1_ = -0.28, STH_ = 0.24;
    Vec2 locR_{1.7, STH_ / 2.0 + R1};
    Vec2 locB_{-1.95, STH_ / 2.0 + R2};
    FlightResult f2_{};
    double SP_X_ = 0.0;
    double tLand_ = 0.0;

    double tL_ = 0.0, dFl_ = 1.15;
    double BX_ = -4.4, YB0_ = 15.2, DROP_ = 6.0, CWX_ = -6.4;
    Vec2 WH_{-5.4, 19.2};
    Vec2 p0L_{}, vL_{};
    double tB_ = 0.0, tD_ = 0.0, dDrop_ = 2.3, tStop_ = 0.0, tT_ = 0.0, tPour_ = 0.0;

    Vec2 C1_{-5.0, 7.55}, C2_{-2.4, 6.36};
    FlightResult f3_{};
    double tChute_ = 0.0;
    RollResult rc_{};
    double tShelf_ = 0.0;

    double DW_ = 0.28, SHELF_Y_ = 6.0;
    double xc2_ = 0.0;
    RollResult rs_{};
    double tDom_ = 0.0;
    double tHit7_ = 0.0;

    double GBX_ = 5.3, GBY_ = 6.0 + R3;
    Vec2 G1_{6.8, 2.6};
    std::array<double, 4> GR_{1.4, 1.12, 1.68, 1.12};
    RollResult rg_{};
    FlightResult f4_{};
    double tG_ = 0.0;
    std::vector<BounceSeg> bs_;

    double TH_G1_ = 2.57, tGd_ = 3.0;
    double SX_ = -4.7;
    double tF_ = 0.0, tConf_ = 0.0, tEnd_ = 0.0;

    std::vector<ConfettiData> confetti_;
    std::vector<SoundEvent> events_;
    std::vector<Shot> shots_;
    std::vector<PuffSpec> puffs_;
    std::vector<double> stageTimes_;

    double seeAng(double t) const;
    Vec2 seeW(double t, Vec2 l) const;
    double Yb(double t) const;
    double phi(double t) const;
    Vec2 bucketW(double t, Vec2 l) const;
    Vec2 inB(double t) const;
    double tDi(int i) const;
    double gf(double t) const;
    double gAng(int k, double t) const;
    double prog(double t) const;
    double rise(double t) const;
    double tipX(double t) const;
    int stageIdx(double t) const;
    Shot targetShot(double t) const;

    void evaluateFrame(double prevTime, bool fireSound, float* outBuffer) const;
};

}  // namespace clockwork
