#include "messages.hpp"

namespace msg {

static void put16(std::vector<uint8_t>& v, uint16_t x) {   // lav byte først
    v.push_back(static_cast<uint8_t>(x & 0xFF));
    v.push_back(static_cast<uint8_t>(x >> 8));
}
static uint16_t get16(const std::vector<uint8_t>& v, size_t i) {
    return static_cast<uint16_t>(v[i] | (v[i + 1] << 8));
}

std::vector<uint8_t> encodeTelemetry(const Telemetry& t) {
    std::vector<uint8_t> d;
    d.push_back(t.seq);
    put16(d, t.ticksLeft);
    put16(d, t.ticksRight);
    d.push_back(static_cast<uint8_t>(t.state));
    d.push_back(t.flags);
    d.push_back(t.colour);
    put16(d, t.obstacleMm);
    return FrameParser::encode(kTelemetry, d);
}

std::optional<Telemetry> decodeTelemetry(const Frame& f) {
    if (f.type != kTelemetry || f.data.size() != 10) return std::nullopt;
    if (f.data[5] > static_cast<uint8_t>(State::Fault)) return std::nullopt;
    Telemetry t;
    t.seq = f.data[0];
    t.ticksLeft = get16(f.data, 1);
    t.ticksRight = get16(f.data, 3);
    t.state = static_cast<State>(f.data[5]);
    t.flags = f.data[6];
    t.colour = f.data[7];
    t.obstacleMm = get16(f.data, 8);
    return t;
}

std::vector<uint8_t> encodeHeartbeat(uint8_t seq) { return FrameParser::encode(kHeartbeat, {seq}); }
std::vector<uint8_t> encodeCommand(Cmd c) { return FrameParser::encode(kCommand, {static_cast<uint8_t>(c)}); }
}  // namespace msg
