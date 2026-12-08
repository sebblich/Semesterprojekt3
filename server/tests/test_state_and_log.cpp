#include "minitest.hpp"
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>
#include "route_logger.hpp"
#include "vehicle_state.hpp"

static std::string tempPath(const char* name) {
    return (std::filesystem::temp_directory_path() / name).string();
}
static std::vector<std::string> readLines(const std::string& path) {
    std::ifstream in(path);
    std::vector<std::string> v;
    for (std::string l; std::getline(in, l);) v.push_back(l);
    return v;
}

// MT-09: samtidig læsning og skrivning giver aldrig halvt opdaterede værdier
TEST(VehicleState, SamtidigLaesningOgSkrivningGiverIngenHalveVaerdier) {
    VehicleState vs;
    std::atomic<bool> stop{false};
    std::atomic<int> bad{0};
    std::thread writer([&] {
        for (int i = 1; i <= 20000; ++i) {
            Snapshot s;
            s.pose.x_mm = s.pose.y_mm = i;       // x og y er altid ens, hvis opdateringen er hel
            s.hasData = true;
            vs.update(s);
        }
        stop = true;
    });
    std::thread reader([&] {
        while (!stop) {
            Snapshot s = vs.get();
            if (s.pose.x_mm != s.pose.y_mm) ++bad;
        }
    });
    writer.join(); reader.join();
    EXPECT_EQ(bad.load(), 0);
}

// MT-15: forbindelsen regnes som tabt, når der ikke kommer data
TEST(VehicleState, ForbindelseTabtNaarDerIkkeKommerData) {
    Snapshot s;
    EXPECT_FALSE(s.connectedAt(0.0, 0.5));       // ingen data endnu
    s.hasData = true; s.lastRxS = 10.0;
    EXPECT_TRUE(s.connectedAt(10.3, 0.5));
    EXPECT_FALSE(s.connectedAt(10.6, 0.5));
}

// MT-10: en linje i loggen kan læses tilbage, og for hurtige målinger springes over
TEST(RouteLogger, LinjerSkrivesOgBegraenses) {
    const auto path = tempPath("mt10_log.jsonl");
    std::remove(path.c_str());
    {
        RouteLogger log(path, 3, 0.2);
        ASSERT_TRUE(log.ok());
        Snapshot s; s.pose.x_mm = 42.1; s.pose.y_mm = 7.3; s.state = msg::State::FollowToPickup;
        log.logSample(s, 1.00);
        log.logSample(s, 1.10);                  // for tæt på: springes over
        log.logSample(s, 1.30);
        log.logEvent("PICKUP", s, 1.35);
    }
    auto lines = readLines(path);
    ASSERT_EQ(lines.size(), 3u);
    EXPECT_EQ(lines[0], "{\"run\":3,\"t\":1.00,\"x\":42.1,\"y\":7.3,\"theta\":0.000,\"v\":0.0,\"status\":\"TO_PICKUP\"}");
    EXPECT_EQ(lines[2], "{\"run\":3,\"t\":1.35,\"event\":\"PICKUP\",\"x\":42.1,\"y\":7.3}");
    std::remove(path.c_str());
}

// MT-11: filen kan ikke skrives, programmet kører videre
TEST(RouteLogger, UgyldigStiGiverFejlUdenAtCrashe) {
    RouteLogger log("/findes/ikke/log.jsonl", 1);
    EXPECT_FALSE(log.ok());
    EXPECT_GE(log.writeErrors(), 1u);
    Snapshot s;
    EXPECT_NO_THROW(log.logSample(s, 1.0));
    EXPECT_NO_THROW(log.logEvent("PICKUP", s, 1.0));
}
