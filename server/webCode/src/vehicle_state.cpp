#include "vehicle_state.hpp"
#include <cmath>

void VehicleState::update(const Snapshot& s) {
    std::lock_guard<std::mutex> lock(m_);
    s_ = s;
    const bool first = track_.empty();
    if (first || std::hypot(s.pose.x_mm - track_.back().x_mm, s.pose.y_mm - track_.back().y_mm) >= kMinStepMm) {
        if (track_.size() < kMaxTrack) track_.push_back(s.pose);
    }
}

Snapshot VehicleState::get() const {
    std::lock_guard<std::mutex> lock(m_);
    return s_;
}

std::vector<Pose> VehicleState::track() const {
    std::lock_guard<std::mutex> lock(m_);
    return track_;
}

void VehicleState::clearTrack() {
    std::lock_guard<std::mutex> lock(m_);
    track_.clear();
}
