#include "route_logger.hpp"

RouteLogger::RouteLogger(const std::string& path, int runId, double minSampleIntervalS)
    : f_(std::fopen(path.c_str(), "a")), run_(runId), minInterval_(minSampleIntervalS) {
    if (!f_) ++errors_;                       // programmet kører videre uden logning
}

RouteLogger::~RouteLogger() { if (f_) std::fclose(f_); }

const char* RouteLogger::stateName(msg::State s) {
    switch (s) {
        case msg::State::Standby:         return "STANDBY";
        case msg::State::FollowToPickup:  return "TO_PICKUP";
        case msg::State::Pickup:          return "PICKUP";
        case msg::State::FollowToDropoff: return "TO_DROPOFF";
        case msg::State::Dropoff:         return "DROPOFF";
        case msg::State::Obstacle:        return "OBSTACLE";
        case msg::State::Fault:           return "FAULT";
    }
    return "UNKNOWN";
}

void RouteLogger::logSample(const Snapshot& s, double tS) {
    if (!f_ || tS - lastSampleS_ < minInterval_) return;
    lastSampleS_ = tS;
    if (std::fprintf(f_, "{\"run\":%d,\"t\":%.2f,\"x\":%.1f,\"y\":%.1f,\"theta\":%.3f,\"v\":%.1f,\"status\":\"%s\"}\n",
                     run_, tS, s.pose.x_mm, s.pose.y_mm, s.pose.theta_rad, s.speedMmS, stateName(s.state)) < 0) ++errors_;
    std::fflush(f_);
}

void RouteLogger::logEvent(const std::string& name, const Snapshot& s, double tS) {
    if (!f_) return;
    if (std::fprintf(f_, "{\"run\":%d,\"t\":%.2f,\"event\":\"%s\",\"x\":%.1f,\"y\":%.1f}\n",
                     run_, tS, name.c_str(), s.pose.x_mm, s.pose.y_mm) < 0) ++errors_;
    std::fflush(f_);
}
