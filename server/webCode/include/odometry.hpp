#pragma once

struct Pose {
    double x_mm = 0.0;
    double y_mm = 0.0;
    double theta_rad = 0.0;
};

// Differentialkørsel: position ud fra encoder-ticks for venstre og højre hjul.
class Odometry {
public:
    Odometry(double wheelDiameterMm, double wheelBaseMm, double ticksPerRev);
    void update(int deltaTicksLeft, int deltaTicksRight);
    const Pose& pose() const { return pose_; }
    void reset(const Pose& p = Pose{}) { pose_ = p; }

private:
    double mmPerTick_;
    double wheelBaseMm_;
    Pose pose_;
};
