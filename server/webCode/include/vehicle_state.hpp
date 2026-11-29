#pragma once
#include <cstdint>
#include <mutex>
#include <vector>
#include "messages.hpp"
#include "odometry.hpp"

// Det, alle moduler skal se ens: position, hastighed, status m.m.
struct Snapshot {
    Pose pose;                       // mm og radianer
    double speedMmS = 0.0;
    msg::State state = msg::State::Standby;
    uint8_t flags = 0;
    uint8_t colour = 0;
    uint16_t obstacleMm = 0xFFFF;
    uint8_t seq = 0;
    uint32_t lostMessages = 0;       // antal tabte telemetri-beskeder (huller i seq)
    double lastRxS = 0.0;            // tidspunkt for seneste besked (sekunder)
    bool hasData = false;

    // Forbindelsen regnes som tabt, hvis der ikke er kommet data i timeoutS sekunder
    bool connectedAt(double nowS, double timeoutS) const {
        return hasData && (nowS - lastRxS) <= timeoutS;
    }
};

// Delt tilstand. Seriel læsning, logning og webserver kører i hver sin tråd,
// så alt går gennem en mutex.
class VehicleState {
public:
    void update(const Snapshot& s);          // gemmer tilstanden og tilføjer et spor-punkt, hvis køretøjet har bevæget sig
    Snapshot get() const;
    std::vector<Pose> track() const;         // sporet af den aktuelle kørsel
    void clearTrack();

private:
    mutable std::mutex m_;
    Snapshot s_;
    std::vector<Pose> track_;
    static constexpr double kMinStepMm = 5.0;
    static constexpr size_t kMaxTrack = 5000;
};
