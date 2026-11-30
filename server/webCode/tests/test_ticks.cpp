#include "minitest.hpp"
#include "ticks.hpp"

// MT-08
TEST(Ticks, TaellerLoeberRundtFremad){ EXPECT_EQ(tickDelta(65530, 4), 10); }
TEST(Ticks, TaellerLoeberRundtBagud) { EXPECT_EQ(tickDelta(4, 65530), -10); }
