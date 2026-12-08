// Starter webserveren og en simuleret skraldebil på en lige rute.
// Bilen står i Standby, til der trykkes "Start rute" på websiden. Så kører den til opsamling,
// samler op og kører til den markerede ende. Derefter står den i Standby igen.
// Stop sætter ruten på pause, og Fortsæt genoptager den, hvor bilen stod.
// Vi kører:  ./build/sim_server   og åbn   http://localhost:8080   i en browser.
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
    uint8_t txSeq = 0;                                     // løbenummer, så pauser ikke ser ud som tabte beskeder
    auto feed = [&](msg::Telemetry t) {                    // bytes -> FrameParser -> Pipeline, som på UART
        t.seq = txSeq++;
        const auto bytes = msg::encodeTelemetry(t);
        for (const Frame& f : parser.feed(bytes.data(), bytes.size()))
            if (auto m = msg::decodeTelemetry(f)) pipe->onTelemetry(*m, nowS());
    };

    const auto frames = simulateStraightRun(cfg);
    msg::Telemetry last;                                   // seneste telemetri: hjulenes tællere huskes under pause og standby
    last.ticksLeft = last.ticksRight = cfg.startTicks;
    size_t next = 0;
    bool running = false, paused = false;
    for (;;) {
        const int cmd = pending.exchange(0);
        if (cmd == static_cast<int>(msg::Cmd::Start) && !running && !paused) {      // ny rute fra begyndelsen
            events.clear();
            state.clearTrack();
            pipe = newPipeline();
            next = 0;
            running = true;
        } else if (cmd == static_cast<int>(msg::Cmd::Stop) && running) {
            paused = true;                                                           // stop = pause
        } else if (cmd == static_cast<int>(msg::Cmd::Resume) && paused) {
            paused = false;                                                          // fortsæt hvor bilen stod
        }

        msg::Telemetry t = last;
        if (running && !paused) {
            t = frames[next++].t;
            last = t;
            if (next == frames.size()) running = false;                              // ruten er kørt færdig
        } else if (!running) {
            t.state = msg::State::Standby;                                           // venter på Start
            t.colour = 0;
            last = t;
        }
        t.flags = paused ? static_cast<uint8_t>(t.flags | msg::kFlagPaused) : static_cast<uint8_t>(t.flags & ~msg::kFlagPaused);
        feed(t);
        std::this_thread::sleep_for(period);
    }
}
