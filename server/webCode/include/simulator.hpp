#pragma once
#include <cstdint>
#include <vector>
#include "messages.hpp"

// Simulator: laver telemetri, som om køretøjet kørte den lige rute.
// Bruges til at prøve hele kæden uden køretøjet. Ticks regnes ud fra hjulenes geometri.
struct SimConfig {
    double wheelDiameterMm = 56.0;
    double wheelBaseMm = 120.0;
    double ticksPerRev = 360.0;
    double speedMmS = 200.0;
    double hz = 20.0;              // beskeder pr. sekund
    double pauseS = 1.0;           // tid ved opsamling og aflevering
    uint16_t startTicks = 65000;   // starter tæt på 65535, så tælleren løber rundt undervejs
    double lengthMm = 2000.0;      // lige rute: længden fra start til den gule ende
    double pickupMm = 1000.0;      // hvor affaldet samles op
    double pickupPauseS = 2.0;     // tid ved opsamling
};

struct SimFrame {
    double tS;
    msg::Telemetry t;
};

// Lige rute: kør til opsamling, saml op, kør til enden. Enden er markeret med gul (farvemarkering 2),
// så køretøjet ved, at det er nået til slut. Derefter aflevering og standby.
std::vector<SimFrame> simulateStraightRun(const SimConfig& cfg = SimConfig{});

// Pakker frames som bytes (som på UART). skipIndex: en frame, der springes over (simulerer en tabt besked).
std::vector<uint8_t> toBytes(const std::vector<SimFrame>& frames, long skipIndex = -1);
