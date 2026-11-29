#include "minitest.hpp"
#include "messages.hpp"

static Frame parseOne(const std::vector<uint8_t>& bytes) {
    FrameParser p;
    auto frames = p.feed(bytes.data(), bytes.size());
    EXPECT_EQ(frames.size(), 1u);
    return frames.at(0);
}

// MT-17: telemetri kodes og afkodes uden at miste værdier
TEST(Messages, TelemetriRundtur) {
    msg::Telemetry t;
    t.seq = 7; t.ticksLeft = 65530; t.ticksRight = 1234;
    t.state = msg::State::FollowToPickup;
    t.flags = msg::kFlagObstacle; t.colour = 3; t.obstacleMm = 250;
    auto r = msg::decodeTelemetry(parseOne(msg::encodeTelemetry(t)));
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r->seq, 7);
    EXPECT_EQ(r->ticksLeft, 65530);
    EXPECT_EQ(r->ticksRight, 1234);
    EXPECT_EQ(r->state, msg::State::FollowToPickup);
    EXPECT_EQ(r->flags, msg::kFlagObstacle);
    EXPECT_EQ(r->colour, 3);
    EXPECT_EQ(r->obstacleMm, 250);
}

// MT-18: forkert længde afvises
TEST(Messages, TelemetriMedForkertLaengdeAfvises) {
    Frame f{msg::kTelemetry, {1, 2, 3}};
    EXPECT_FALSE(msg::decodeTelemetry(f).has_value());
}

// MT-20: byte-rækkefølgen er fastlagt (lav byte først), så firmware kan bygge mod den
TEST(Messages, TalSendesMedLavByteFoerst) {
    msg::Telemetry t;
    t.ticksLeft = 0x1234;
    auto f = parseOne(msg::encodeTelemetry(t));
    EXPECT_EQ(f.data[1], 0x34);
    EXPECT_EQ(f.data[2], 0x12);
}

// MT-22: kommandoer fra Pi til mikrocontroller har den aftalte opbygning
TEST(Messages, KommandoerHarAftaltOpbygning) {
    auto hb = parseOne(msg::encodeHeartbeat(5));
    EXPECT_EQ(hb.type, msg::kHeartbeat);
    EXPECT_EQ(hb.data, (std::vector<uint8_t>{5}));

    auto stop = parseOne(msg::encodeCommand(msg::Cmd::Stop));
    EXPECT_EQ(stop.type, msg::kCommand);
    EXPECT_EQ(stop.data, (std::vector<uint8_t>{1}));
}
