#include "frame_parser.hpp"

static uint8_t checksum(uint8_t type, uint8_t len, const uint8_t* data) {
    uint8_t c = type ^ len;
    for (uint8_t i = 0; i < len; ++i) c ^= data[i];
    return c;
}

std::vector<uint8_t> FrameParser::encode(uint8_t type, const std::vector<uint8_t>& data) {
    std::vector<uint8_t> out{kStart, type, static_cast<uint8_t>(data.size())};
    out.insert(out.end(), data.begin(), data.end());
    out.push_back(checksum(type, static_cast<uint8_t>(data.size()), data.data()));
    return out;
}

std::vector<Frame> FrameParser::feed(const uint8_t* bytes, size_t n) {
    buf_.insert(buf_.end(), bytes, bytes + n);
    std::vector<Frame> frames;

    for (;;) {
        // Spring støj over, indtil vi finder en startbyte
        size_t s = 0;
        while (s < buf_.size() && buf_[s] != kStart) ++s;
        buf_.erase(buf_.begin(), buf_.begin() + s);

        if (buf_.size() < 3) break;                       // header mangler
        const uint8_t type = buf_[1];
        const uint8_t len = buf_[2];
        if (len > kMaxData) {                             // urimelig længde: forkast startbyten
            ++errors_;
            buf_.erase(buf_.begin());
            continue;
        }
        const size_t total = 3u + len + 1u;
        if (buf_.size() < total) break;                   // frame er ikke færdig endnu

        if (buf_[total - 1] == checksum(type, len, &buf_[3])) {
            frames.push_back({type, std::vector<uint8_t>(buf_.begin() + 3, buf_.begin() + 3 + len)});
            buf_.erase(buf_.begin(), buf_.begin() + total);
        } else {                                          // forkert checksum: forkast startbyten og søg videre
            ++errors_;
            buf_.erase(buf_.begin());
        }
    }
    return frames;
}
