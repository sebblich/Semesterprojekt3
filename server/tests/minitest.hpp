// Lille testheader uden afhængigheder. Samme makronavne som GoogleTest (TEST, EXPECT_EQ osv.),
// så testene kan flyttes til et andet testværktøj senere uden at skulle omskrives.
#pragma once
#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace minitest {
struct Case { std::string name; std::function<void()> body; };
inline std::vector<Case>& cases() { static std::vector<Case> c; return c; }
inline int& failuresInCurrentTest() { static int f = 0; return f; }
struct Register {
    Register(const char* suite, const char* name, std::function<void()> body) {
        cases().push_back({std::string(suite) + "." + name, std::move(body)});
    }
};
inline int runAll() {
    int bad = 0;
    for (auto& c : cases()) {
        failuresInCurrentTest() = 0;
        try { c.body(); } catch (...) { std::cout << "  FEJL: uventet exception\n"; ++failuresInCurrentTest(); }
        std::cout << (failuresInCurrentTest() ? "[ FEJL ] " : "[  OK  ] ") << c.name << "\n";
        if (failuresInCurrentTest()) ++bad;
    }
    std::cout << cases().size() - bad << "/" << cases().size() << " tests bestået\n";
    return bad ? 1 : 0;
}
}  // namespace minitest

#define TEST(S, N)                                                                   \
    static void S##_##N();                                                           \
    static minitest::Register reg_##S##_##N(#S, #N, S##_##N);                        \
    static void S##_##N()
#define MT_CHECK(cond, on_fail)                                                      \
    do { if (!(cond)) {                                                              \
        std::cout << "  FEJL " << __FILE__ << ":" << __LINE__ << ": " << #cond << "\n"; \
        ++minitest::failuresInCurrentTest(); on_fail; } } while (0)
#define EXPECT_TRUE(c)       MT_CHECK((c), )
#define ASSERT_TRUE(c)       MT_CHECK((c), return)
#define EXPECT_FALSE(c)      MT_CHECK(!(c), )
#define EXPECT_EQ(a, b)      MT_CHECK((a) == (b), )
#define ASSERT_EQ(a, b)      MT_CHECK((a) == (b), return)
#define EXPECT_GE(a, b)      MT_CHECK((a) >= (b), )
#define EXPECT_NEAR(a, b, t) MT_CHECK(std::fabs((double)(a) - (double)(b)) <= (t), )
#define EXPECT_NO_THROW(s)   do { try { s; } catch (...) { \
        std::cout << "  FEJL: exception\n"; ++minitest::failuresInCurrentTest(); } } while (0)
