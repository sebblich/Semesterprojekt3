#include "minitest.hpp"
#include <cstdio>
#include <filesystem>
#include <fstream>
#include "frame_parser.hpp"
#include "pipeline.hpp"
#include "route_logger.hpp"
#include "simulator.hpp"

namespace {
struct Run {
    Snapshot last;
    std::vector<EventRec> events;     // ældste først
    double maxSpeed = 0;
};

// Hele kæden: bytes -> FrameParser -> beskeder -> Pipeline -> VehicleState / hændelser / log
Run runChain(const std::vector<uint8_t>& bytes, RouteLogger* log = nullptr) {
    const SimConfig c;
    const auto frames = simulateStraightRun(c);
    VehicleState vs;
    EventLog events;
    Pipeline pipe(Odometry(c.wheelDiameterMm, c.wheelBaseMm, c.ticksPerRev), vs);
    pipe.setEventLog(&events);
    pipe.setRouteLogger(log);
    FrameParser parser;
    Run r;
    size_t idx = 0;
    for (size_t pos = 0; pos < bytes.size(); pos += 7) {              // bytes kommer i små stykker
        const size_t n = std::min<size_t>(7, bytes.size() - pos);
        for (const Frame& f : parser.feed(&bytes[pos], n)) {
            auto t = msg::decodeTelemetry(f);
            if (!t) continue;
            while (idx < frames.size() && frames[idx].t.seq != t->seq) ++idx;   // find tidspunktet
            pipe.onTelemetry(*t, frames[idx].tS);
            r.maxSpeed = std::max(r.maxSpeed, vs.get().speedMmS);
        }
    }
    r.last = vs.get();
    auto v = events.last(50);
    r.events.assign(v.rbegin(), v.rend());
    return r;
}
}  // namespace

// MT-16: hele den lige rute: hændelserne kommer i rækkefølge, og bilen ender ved den gule ende
TEST(Integration, LigeRuteGiverHaendelserIRaekkefoelgeOgEnderVedEnden) {
    auto r = runChain(toBytes(simulateStraightRun()));
    ASSERT_EQ(r.events.size(), 3u);
    EXPECT_EQ(r.events[0].name, "PICKUP");
    EXPECT_EQ(r.events[1].name, "END_REACHED");
    EXPECT_EQ(r.events[2].name, "DROPOFF");
    EXPECT_NEAR(r.events[0].xMm, 1000.0, 5.0);          // opsamling ved 1 m
    EXPECT_NEAR(r.events[1].xMm, 2000.0, 60.0);         // gul ses de sidste 5 cm før enden
    EXPECT_NEAR(r.last.pose.x_mm, 2000.0, 5.0);
    EXPECT_NEAR(r.last.pose.y_mm, 0.0, 1.0);
    EXPECT_EQ(r.last.lostMessages, 0u);
    EXPECT_NEAR(r.maxSpeed, 200.0, 10.0);               // simuleret til 200 mm/s
}

// MT-17: tællerne er samlede tal, så en tabt besked mister ingen strækning
TEST(Integration, TabtBeskedTaellesMenMisterIkkeStraekning) {
    auto r = runChain(toBytes(simulateStraightRun(), 30));    // besked nr. 30 tabes
    EXPECT_EQ(r.last.lostMessages, 1u);
    EXPECT_EQ(r.events.size(), 3u);
    EXPECT_NEAR(r.last.pose.x_mm, 2000.0, 5.0);
}

// MT-19: loggen indeholder opsamling og aflevering
TEST(Integration, LoggenIndeholderOpsamlingOgAflevering) {
    const auto path = (std::filesystem::temp_directory_path() / "mt19_log.jsonl").string();
    std::remove(path.c_str());
    {
        RouteLogger log(path, 1, 0.2);
        runChain(toBytes(simulateStraightRun()), &log);
    }
    std::ifstream in(path);
    int pickup = 0, dropoff = 0, lines = 0;
    for (std::string l; std::getline(in, l);) {
        ++lines;
        if (l.find("\"event\":\"PICKUP\"") != std::string::npos) ++pickup;
        if (l.find("\"event\":\"DROPOFF\"") != std::string::npos) ++dropoff;
    }
    EXPECT_EQ(pickup, 1);
    EXPECT_EQ(dropoff, 1);
    EXPECT_TRUE(lines > 20);
    std::remove(path.c_str());
}
