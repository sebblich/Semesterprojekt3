#pragma once
#include <cstdint>
#include <optional>
#include <vector>
#include "frame_parser.hpp"

// Beskedtyper (feltet "type" i en frame). Se dokumentet "Beskedformat".
namespace msg {

// Mikrocontroller -> Pi
constexpr uint8_t kTelemetry = 0x01;
// Pi -> mikrocontroller
constexpr uint8_t kHeartbeat = 0x10;
constexpr uint8_t kCommand   = 0x11;

enum class State : uint8_t {
    Standby = 0, FollowToPickup = 1, Pickup = 2,
    FollowToDropoff = 3, Dropoff = 4, Obstacle = 5, Fault = 6
};
enum class Cmd : uint8_t { Stop = 1, Start = 2, Resume = 3 };   // Stop = pause, Resume = fortsæt hvor bilen stod

// Farvemarkeringer (Telemetry.colour)
// Værdierne er aftalt med firmwaren: den farve farvesensoren genkender (rød, grøn, blå), 0 = ingen/ukendt.
constexpr uint8_t kColourNone  = 0;
constexpr uint8_t kColourRed   = 1;
constexpr uint8_t kColourGreen = 2;
constexpr uint8_t kColourBlue  = 3;
// Hvilken farve betyder hvad på banen? Ændres kun her.
constexpr uint8_t kColourPickup = kColourGreen;   // markering ved opsamlingspunktet
constexpr uint8_t kColourEnd    = kColourRed;     // markering i enden af ruten

// Flag-bits i Telemetry.flags
constexpr uint8_t kFlagObstacle  = 0x01;
constexpr uint8_t kFlagEmergency = 0x02;
constexpr uint8_t kFlagPaused    = 0x04;   // ruten er sat på pause (Stop eller tabt heartbeat) og kan fortsættes
constexpr uint8_t kFlagContainerFull = 0x08;   // beholderen er fuld

struct Telemetry {
    uint8_t  seq = 0;          // tæller op for hver besked (til at opdage tabte)
    uint16_t ticksLeft = 0;    // samlet antal ticks, venstre hjul (løber rundt ved 65535)
    uint16_t ticksRight = 0;   // samlet antal ticks, højre hjul
    State    state = State::Standby;
    uint8_t  flags = 0;
    uint8_t  colour = 0;       // farvemarkering, 0 = ingen
    uint16_t obstacleMm = 0xFFFF;  // nærmeste forhindring, 0xFFFF = ingen
};

// Afkodning: giver nullopt, hvis længden eller en værdi er forkert
std::optional<Telemetry> decodeTelemetry(const Frame& f);

// Kodning (bruges af Pi'en og af simulatoren)
std::vector<uint8_t> encodeTelemetry(const Telemetry& t);
std::vector<uint8_t> encodeHeartbeat(uint8_t seq);
std::vector<uint8_t> encodeCommand(Cmd c);

}  // namespace msg
