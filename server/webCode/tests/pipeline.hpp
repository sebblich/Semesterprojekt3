#pragma once
#include <optional>
#include "event_log.hpp"
#include "messages.hpp"
#include "odometry.hpp"
#include "route_logger.hpp"
#include "vehicle_state.hpp"

// Binder modulerne sammen: telemetri ind -> tick-ændring -> position -> VehicleState.
// Tiden gives udefra (nowS), så testene kan styre den.
class Pipeline {
public:
    Pipeline(Odometry odo, VehicleState& state) : odo_(odo), state_(state) {}
    void onTelemetry(const msg::Telemetry& t, double nowS);
    void setEventLog(EventLog* log) { events_ = log; }           // valgfri: hændelser, som websiden kan hente
    void setRouteLogger(RouteLogger* log) { logger_ = log; }     // valgfri: målinger og hændelser skrives til logfilen
    const Odometry& odometry() const { return odo_; }

private:
    Odometry odo_;
    VehicleState& state_;
    std::optional<msg::Telemetry> prev_;
    double prevTimeS_ = 0.0;
    uint32_t lost_ = 0;
    void addEvent(const char* name, const Snapshot& s, double nowS);
    EventLog* events_ = nullptr;
    RouteLogger* logger_ = nullptr;
    msg::State prevState_ = msg::State::Standby;
    uint8_t prevColour_ = msg::kColourNone;
    uint8_t prevFlags_ = 0;
};
