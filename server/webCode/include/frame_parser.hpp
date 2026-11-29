#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

// Frame: [0xAA][type][len][data * len][checksum]
// checksum = XOR af type, len og alle databytes.
struct Frame {
    uint8_t type;
    std::vector<uint8_t> data;
};

class FrameParser {
public:
    static constexpr uint8_t kStart = 0xAA;
    static constexpr size_t kMaxData = 32;

    // Fodrer parseren med nye bytes (kan være en halv frame).
    // Returnerer de frames, der blev færdige i dette kald.
    std::vector<Frame> feed(const uint8_t* bytes, size_t n);

    size_t errorCount() const { return errors_; }

    // Bruges af testene og af simulatoren til at lave gyldige frames.
    static std::vector<uint8_t> encode(uint8_t type, const std::vector<uint8_t>& data);

private:
    std::vector<uint8_t> buf_;
    size_t errors_ = 0;
};
