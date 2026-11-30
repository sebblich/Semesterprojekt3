// Starter webserveren og en simuleret skraldebil på en lige rute.
// Bilen står i Standby, til der trykkes "Start rute" på websiden. Så kører den til opsamling,
// samler op og kører til den gule ende. Derefter står den i Standby igen.
// Prøv:  ./build/sim_server   og åbn   http://localhost:8080   i en browser.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>
#include "api_router.hpp"
#include "frame_parser.hpp"
#include "http_server.hpp"
#include "pipeline.hpp"
#include "route_logger.hpp"
#include "simulator.hpp"

int main(int argc, char** argv) {
    const int port = argc > 1 ? std::atoi(argv[1]) : 8080;
    const std::string webRoot = argc > 2 ? argv[2] : "web";
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    auto nowS = [&] { return std::chrono::duration<double>(clock::now() - t0).count(); };

    const SimConfig cfg;
    VehicleState state;
    EventLog events;
    std::atomic<int> pending{0};                          // kommando fra websiden (0 = ingen)
    CommandSink sink = [&](msg::Cmd c) { pending = static_cast<int>(c); return true; };
    ApiRouter router(state, events, nowS, webRoot, 1.0, sink, RouteInfo{cfg.lengthMm, cfg.pickupMm});
    HttpServer server(router);
    if (!server.start(port)) { std::fprintf(stderr, "Kunne ikke åbne port %d\n", port); return 1; }
    std::printf("Åbn http://localhost:%d  (Ctrl+C stopper)\n", server.port());

    auto newPipeline = [&] {
        auto p = std::make_unique<Pipeline>(Odometry(cfg.wheelDiameterMm, cfg.wheelBaseMm, cfg.ticksPerRev), state);
        p->setEventLog(&events);
        return p;
    };
    const auto period = std::chrono::duration<double>(1.0 / cfg.hz);
    FrameParser parser;
    auto pipe = newPipeline();
    msg::Telemetry idle;                                   // sendes, mens bilen står stille
    idle.ticksLeft = idle.ticksRight = cfg.startTicks;
    auto feed = [&](const msg::Telemetry& t) {             // bytes -> FrameParser -> Pipeline, som på UART
        const auto bytes = msg::encodeTelemetry(t);
        for (const Frame& f : parser.feed(bytes.data(), bytes.size()))
            if (auto m = msg::decodeTelemetry(f)) pipe->onTelemetry(*m, nowS());
    };

    const auto frames = simulateStraightRun(cfg);
    uint8_t idleSeq = 0;
    for (;;) {
        // Standby: bilen sender telemetri og venter på Start
        const int cmd = pending.exchange(0);
        if (cmd != static_cast<int>(msg::Cmd::Start)) {
            idle.seq = idleSeq++;
            idle.state = msg::State::Standby;
            feed(idle);
            std::this_thread::sleep_for(period);
            continue;
        }
        // Start: ny rute fra begyndelsen
        events.clear();
        state.clearTrack();
        pipe = newPipeline();
        for (const auto& fr : frames) {
            if (pending.exchange(0) == static_cast<int>(msg::Cmd::Stop)) break;   // Stop afbryder ruten
            feed(fr.t);
            idle = fr.t;                                                           // husk hjulenes tællere
            idle.colour = 0;
            std::this_thread::sleep_for(period);
        }
        idleSeq = static_cast<uint8_t>(idle.seq + 1);
    }
}
