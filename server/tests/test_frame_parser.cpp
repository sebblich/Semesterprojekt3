#include "minitest.hpp"
#include "frame_parser.hpp"

static std::vector<Frame> feedAll(FrameParser& p, const std::vector<uint8_t>& b) {
    return p.feed(b.data(), b.size());
}

// MT-01
TEST(FrameParser, GyldigFrameGiverRigtigeVaerdier) {
    FrameParser p;
    auto frames = feedAll(p, FrameParser::encode(0x01, {0x10, 0x20, 0x30}));
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].type, 0x01);
    EXPECT_EQ(frames[0].data, (std::vector<uint8_t>{0x10, 0x20, 0x30}));
    EXPECT_EQ(p.errorCount(), 0u);
}

// MT-02
TEST(FrameParser, ForkertChecksumAfvisesOgTaelles) {
    FrameParser p;
    auto bytes = FrameParser::encode(0x01, {0x10, 0x20});
    bytes.back() ^= 0xFF;                                   // ødelæg checksum
    EXPECT_TRUE(feedAll(p, bytes).empty());
    EXPECT_GE(p.errorCount(), 1u);
}

// MT-03
TEST(FrameParser, StoejFoerFrameOverspringes) {
    FrameParser p;
    std::vector<uint8_t> bytes{0x00, 0x13, 0x37};
    auto frame = FrameParser::encode(0x02, {0x05});
    bytes.insert(bytes.end(), frame.begin(), frame.end());
    auto frames = feedAll(p, bytes);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].type, 0x02);
}

// MT-03
TEST(FrameParser, FrameDeltOverToLaesningerFindes) {
    FrameParser p;
    auto bytes = FrameParser::encode(0x03, {1, 2, 3, 4});
    EXPECT_TRUE(p.feed(bytes.data(), 3).empty());           // første del
    auto frames = p.feed(bytes.data() + 3, bytes.size() - 3);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].data.size(), 4u);
}

// MT-04
TEST(FrameParser, UrimeligLaengdeAfvisesUdenAtCrashe) {
    FrameParser p;
    std::vector<uint8_t> bytes{FrameParser::kStart, 0x01, 0xFF, 0x00, 0x00};
    EXPECT_NO_THROW(feedAll(p, bytes));
    EXPECT_GE(p.errorCount(), 1u);
}

