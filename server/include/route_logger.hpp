#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include "vehicle_state.hpp"

// Skriver én JSON-linje pr. måling eller hændelse (JSON Lines), så filen er intakt,
// selv hvis strømmen forsvinder midt i en kørsel.
//   {"run":3,"t":12.40,"x":42.1,"y":7.3,"theta":0.12,"v":18.5,"status":"RUN"}
//   {"run":3,"t":13.10,"event":"PICKUP","x":55.0,"y":9.8}
// x og y er i mm, theta i radianer, v i mm/s.
class RouteLogger {
public:
    RouteLogger(const std::string& path, int runId, double minSampleIntervalS = 0.2);
    ~RouteLogger();
    RouteLogger(const RouteLogger&) = delete;
    RouteLogger& operator=(const RouteLogger&) = delete;

    bool ok() const { return f_ != nullptr; }
    size_t writeErrors() const { return errors_; }

    void logSample(const Snapshot& s, double tS);                           // højst én pr. minSampleIntervalS
    void logEvent(const std::string& name, const Snapshot& s, double tS);   // skrives altid

    static const char* stateName(msg::State s);

private:
    std::FILE* f_ = nullptr;
    int run_;
    double minInterval_;
    double lastSampleS_ = -1e9;
    size_t errors_ = 0;
};
