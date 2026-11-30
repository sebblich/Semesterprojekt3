#include "odometry.hpp"
#include <cmath>

Odometry::Odometry(double wheelDiameterMm, double wheelBaseMm, double ticksPerRev)
    : mmPerTick_(M_PI * wheelDiameterMm / ticksPerRev), wheelBaseMm_(wheelBaseMm) {}

void Odometry::update(int dl, int dr) {
    const double sl = dl * mmPerTick_;
    const double sr = dr * mmPerTick_;
    const double ds = (sl + sr) / 2.0;
    const double dth = (sr - sl) / wheelBaseMm_;
    pose_.x_mm += ds * std::cos(pose_.theta_rad + dth / 2.0);
    pose_.y_mm += ds * std::sin(pose_.theta_rad + dth / 2.0);
    pose_.theta_rad += dth;
}
