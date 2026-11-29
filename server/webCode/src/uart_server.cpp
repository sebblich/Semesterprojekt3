// uart_server.cpp - the real web server: telemetry comes from the UART instead of the simulator.
// (sim_server.cpp is the simulator version.)
//
// Data path:
//   /dev/serial0 -> SerialPort -> FrameParser -> decodeTelemetry -> Pipeline/Odometry
//   -> VehicleState -> ApiRouter/HttpServer -> web page
//
// Run from the webtest folder:   ./build/uart_server [port] [webRoot] [device]
//   defaults:                     8080   web       /dev/serial0
// Ctrl+C stops it cleanly.
//
// Based on sim_server.cpp (Thor). It was rewritten for UART, with the help of Claude

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include "api_router.hpp"
#include "frame_parser.hpp"
#include "http_server.hpp"
#include "messages.hpp"
#include "pipeline.hpp"
#include "serial_port.hpp"

constexpr int    BAUD              = 9600;   // agreed with the group (26 Nov); SerialPort also accepts 38400
constexpr double WHEEL_DIAMETER_MM = 56.0;   // CLAUDE.md 6.2: Odometry(56, 120, 360)
constexpr double WHEEL_BASE_MM     = 120.0;
constexpr double TICKS_PER_REV     = 360.0;
constexpr double STATUS_EVERY_S    = 5.0;    // how often a status line is printed in the terminal

// Ctrl+C sets this to false, and the main loop then stops.
static std::atomic<bool> g_running{true};
static void onCtrlC(int) { g_running = false; }

int main(int argc, char** argv) {
    const int port            = argc > 1 ? std::atoi(argv[1]) : 8080;
    const std::string webRoot = argc > 2 ? argv[2] : "web";
    const std::string device  = argc > 3 ? argv[3] : "/dev/serial0";

    // Clock: seconds since the program started
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    auto nowS = [&] { return std::chrono::duration<double>(clock::now() - t0).count(); };

    // 1. Open the UART first: without it, no data can ever arrive
    SerialPort serial;
    if (!serial.open(device.c_str(), BAUD)) {   // SerialPort prints the reason itself
        std::fprintf(stderr, "Could not open %s\n", device.c_str());
        return 1;
    }

    // 2. Web server (runs in its own thread inside HttpServer)
    VehicleState state;
    EventLog events;
    ApiRouter router(state, events, nowS, webRoot, 1.0,
                     nullptr,                     // no CommandSink: Start/Stop answer 503 in this test
                     RouteInfo{2000.0, 1000.0});  // the page draws a straight 2 m route
    HttpServer server(router);
    if (!server.start(port)) {
        std::fprintf(stderr, "Could not open web port %d\n", port);
        return 1;
    }

    // 3. Pipeline: telemetry -> tick difference -> odometry -> VehicleState
    Pipeline pipe(Odometry(WHEEL_DIAMETER_MM, WHEEL_BASE_MM, TICKS_PER_REV), state);
    pipe.setEventLog(&events);

    std::signal(SIGINT, onCtrlC);
    std::printf("Reading %s at %d baud. Web page on port %d. Ctrl+C stops.\n",
                device.c_str(), BAUD, server.port());

    // 4. Main loop = the reader: UART bytes -> frames -> telemetry -> pipeline
    FrameParser parser;
    unsigned long telemetryFrames = 0;   // valid telemetry frames handed to the pipeline
    unsigned long otherFrames     = 0;   // valid frames that were not telemetry
    double nextStatusS = STATUS_EVERY_S;
    int exitCode = 0;
    uint8_t buf[64];

    while (g_running) {
        const int n = serial.read(&buf[0], sizeof(buf));   // pass the address of buf; returns after max 100 ms (VTIME = 1)
        if (n < 0) { exitCode = 1; break; }                // read error, SerialPort already printed it

        if (n > 0) {
            for (const Frame& f : parser.feed(&buf[0], static_cast<size_t>(n))) {
                if (auto t = msg::decodeTelemetry(f)) {
                    pipe.onTelemetry(*t, nowS());
                    ++telemetryFrames;
                } else {
                    ++otherFrames;
                }
            }
        }

        if (nowS() >= nextStatusS) {   // short status line, useful while testing
            std::printf("[%6.1f s] telemetry frames: %lu, other frames: %lu, parser errors: %zu\n",
                        nowS(), telemetryFrames, otherFrames, parser.errorCount());
            nextStatusS += STATUS_EVERY_S;
        }
    }

    std::printf("Stopping.\n");
    server.stop();
    serial.close();
    return exitCode;
}
