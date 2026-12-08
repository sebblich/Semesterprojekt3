#include "pipeline.hpp"
#include <cmath>
#include "route_logger.hpp"
#include "ticks.hpp"

void Pipeline::onTelemetry(const msg::Telemetry& t, double nowS) {
    double speed = 0.0;
    if (prev_) {
        const uint8_t gap = static_cast<uint8_t>(t.seq - prev_->seq - 1);   // 0 hvis ingen er tabt
        lost_ += gap;
        const Pose before = odo_.pose();
        odo_.update(tickDelta(prev_->ticksLeft, t.ticksLeft), tickDelta(prev_->ticksRight, t.ticksRight));
        const double dt = nowS - prevTimeS_;
        if (dt > 0.0) speed = std::hypot(odo_.pose().x_mm - before.x_mm, odo_.pose().y_mm - before.y_mm) / dt;
    }
    Snapshot s;
    s.pose = odo_.pose();
    s.speedMmS = speed;
    s.state = t.state;
    s.flags = t.flags;
    s.colour = t.colour;
    s.obstacleMm = t.obstacleMm;
    s.seq = t.seq;
    s.lostMessages = lost_;
    s.lastRxS = nowS;
    s.hasData = true;
    state_.update(s);
    if (logger_) logger_->logSample(s, nowS);
    if (t.state != prevState_ && (t.state == msg::State::Pickup || t.state == msg::State::Dropoff ||
                                  t.state == msg::State::Obstacle || t.state == msg::State::Fault))
        addEvent(RouteLogger::stateName(t.state), s, nowS);
    if (t.colour == msg::kColourEnd && prevColour_ != msg::kColourEnd)
        addEvent("END_REACHED", s, nowS);                                  // slutpunktet (slutmarkeringen) er nået
    const bool wasPaused = (prevFlags_ & msg::kFlagPaused) != 0, isPaused = (t.flags & msg::kFlagPaused) != 0;
    if (isPaused && !wasPaused) addEvent("PAUSED", s, nowS);
    if (!isPaused && wasPaused) addEvent("RESUMED", s, nowS);
    const bool wasFull = (prevFlags_ & msg::kFlagContainerFull) != 0, isFull = (t.flags & msg::kFlagContainerFull) != 0;
    if (isFull && !wasFull) addEvent("CONTAINER_FULL", s, nowS);                // beholderen er blevet fuld
    prevFlags_ = t.flags;
    prevColour_ = t.colour;
    prevState_ = t.state;
    prev_ = t;
    prevTimeS_ = nowS;
}

void Pipeline::addEvent(const char* name, const Snapshot& s, double nowS) {
    if (events_) events_->add({nowS, name, s.pose.x_mm, s.pose.y_mm});
    if (logger_) logger_->logEvent(name, s, nowS);
}
