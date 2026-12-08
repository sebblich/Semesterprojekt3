#include "simulator.hpp"
#include <cmath>

namespace {
struct Gen {
    const SimConfig& c;
    std::vector<SimFrame> out;
    double accL = 0, accR = 0;            // rest af ticks, så afrunding ikke samler sig
    uint16_t ticksL, ticksR;
    uint8_t seq = 0;
    double t = 0;
    double mmPerTick;

    explicit Gen(const SimConfig& cfg)
        : c(cfg), ticksL(cfg.startTicks), ticksR(cfg.startTicks), mmPerTick(M_PI * cfg.wheelDiameterMm / cfg.ticksPerRev) {}

    void emit(msg::State st, uint8_t colour = 0) {
        msg::Telemetry m;
        m.seq = seq++;
        m.ticksLeft = ticksL;
        m.ticksRight = ticksR;
        m.state = st;
        m.colour = colour;
        out.push_back({t, m});
        t += 1.0 / c.hz;
    }
    // Flytter hjulene: mm pr. skridt for hver side
    void move(double mmL, double mmR, msg::State st, uint8_t colour = 0) {
        accL += mmL / mmPerTick;
        accR += mmR / mmPerTick;
        const long tl = std::lround(accL), tr = std::lround(accR);
        accL -= tl; accR -= tr;
        ticksL = static_cast<uint16_t>(ticksL + tl);
        ticksR = static_cast<uint16_t>(ticksR + tr);
        emit(st, colour);
    }
    // Kører mm ligeud. De sidste 5 beskeder ses farvemarkeringen markerColour (0 = ingen).
    void straightMm(double mm, msg::State st, uint8_t markerColour) {
        const int n = static_cast<int>(std::lround(mm / (c.speedMmS / c.hz)));
        const double step = mm / n;
        for (int i = 0; i < n; ++i) move(step, step, st, i >= n - 5 ? markerColour : 0);
    }
    void pause(msg::State st, double seconds, uint8_t colour = 0) {
        const int n = static_cast<int>(seconds * c.hz);
        for (int i = 0; i < n; ++i) move(0, 0, st, colour);
    }
};
}  // namespace

std::vector<SimFrame> simulateStraightRun(const SimConfig& cfg) {
    Gen g(cfg);
    g.emit(msg::State::Standby);                  // første besked: hjulenes tællere, før bilen kører
    g.straightMm(cfg.pickupMm, msg::State::FollowToPickup, msg::kColourPickup);
    g.pause(msg::State::Pickup, cfg.pickupPauseS);
    g.straightMm(cfg.lengthMm - cfg.pickupMm, msg::State::FollowToDropoff, msg::kColourEnd);
    g.pause(msg::State::Dropoff, cfg.pauseS, msg::kColourEnd);          // står stille på den gule markering
    g.emit(msg::State::Standby, msg::kColourEnd);
    return g.out;
}

std::vector<uint8_t> toBytes(const std::vector<SimFrame>& frames, long skipIndex) {
    std::vector<uint8_t> bytes;
    for (size_t i = 0; i < frames.size(); ++i) {
        if (static_cast<long>(i) == skipIndex) continue;
        auto f = msg::encodeTelemetry(frames[i].t);
        bytes.insert(bytes.end(), f.begin(), f.end());
    }
    return bytes;
}
