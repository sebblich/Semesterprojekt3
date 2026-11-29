#include "minitest.hpp"
#include <cmath>
#include "api_router.hpp"
#include "pipeline.hpp"

namespace {
struct CmdFixture {
    VehicleState state;
    EventLog events;
    double now = 10.0;
    int sent = 0;
    msg::Cmd last = msg::Cmd::Stop;
    bool sinkOk = true;
    ApiRouter router;
    CmdFixture()
        : router(state, events, [this] { return now; }, "web", 1.0,
                 [this](msg::Cmd c) { ++sent; last = c; return sinkOk; }, RouteInfo{2000, 1000}) {}
    void vehicle(msg::State st, bool fresh = true) {
        Snapshot s; s.hasData = true; s.lastRxS = fresh ? now : now - 5.0; s.state = st;
        state.update(s);
    }
};
}  // namespace

// MT-23: start accepteres, når køretøjet er forbundet og står i Standby
TEST(Kommandoer, StartSendesNaarKoeretoejetStaarStille) {
    CmdFixture f; f.vehicle(msg::State::Standby);
    auto r = f.router.handle("POST", "/api/start");
    EXPECT_EQ(r.status, 200);
    EXPECT_EQ(f.sent, 1);
    EXPECT_TRUE(f.last == msg::Cmd::Start);
}

// MT-24: start afvises, når køretøjet allerede kører
TEST(Kommandoer, StartAfvisesNaarKoeretoejetKoerer) {
    CmdFixture f; f.vehicle(msg::State::FollowToPickup);
    EXPECT_EQ(f.router.handle("POST", "/api/start").status, 409);
    EXPECT_EQ(f.sent, 0);
}

// MT-25: ingen forbindelse betyder ingen kommando
TEST(Kommandoer, IngenKommandoUdenForbindelse) {
    CmdFixture f;
    EXPECT_EQ(f.router.handle("POST", "/api/start").status, 503);       // aldrig modtaget data
    f.vehicle(msg::State::Standby, false);                              // data er 5 s gamle
    EXPECT_EQ(f.router.handle("POST", "/api/start").status, 503);
    EXPECT_EQ(f.router.handle("POST", "/api/stop").status, 503);
    EXPECT_EQ(f.sent, 0);
}

// MT-26: stop accepteres i alle tilstande, når køretøjet er forbundet
TEST(Kommandoer, StopAccepteresIAlleTilstande) {
    CmdFixture f;
    for (auto st : {msg::State::Standby, msg::State::FollowToPickup, msg::State::Pickup, msg::State::Obstacle}) {
        f.vehicle(st);
        EXPECT_EQ(f.router.handle("POST", "/api/stop").status, 200);
        EXPECT_TRUE(f.last == msg::Cmd::Stop);
    }
    EXPECT_EQ(f.sent, 4);
}

TEST(Kommandoer, KommandoerKraeverPostOgEnSink) {
    CmdFixture f; f.vehicle(msg::State::Standby);
    EXPECT_EQ(f.router.handle("GET", "/api/start").status, 405);         // et link må ikke kunne starte bilen
    EXPECT_EQ(f.sent, 0);
    VehicleState vs; EventLog ev;
    ApiRouter utenStyring(vs, ev, [] { return 0.0; });                   // ingen sink tilsluttet
    EXPECT_EQ(utenStyring.handle("POST", "/api/start").status, 503);
}

// Gul markering giver kun én hændelse, selv om den ses i mange beskeder i træk
TEST(Pipeline, GulMarkeringGiverKunEnHaendelse) {
    VehicleState vs; EventLog events;
    Pipeline pipe(Odometry(56, 120, 360), vs);
    pipe.setEventLog(&events);
    msg::Telemetry t;
    for (int i = 0; i < 10; ++i) { t.seq = i; t.colour = msg::kColourEnd; pipe.onTelemetry(t, i * 0.05); }
    EXPECT_EQ(events.last(10).size(), 1u);
}
