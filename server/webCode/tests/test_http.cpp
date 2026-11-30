#include "minitest.hpp"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <filesystem>
#include <fstream>
#include "api_router.hpp"
#include "http_server.hpp"

namespace {
struct Fixture {
    VehicleState state;
    EventLog events;
    double now = 10.0;
    std::string root;
    ApiRouter router;
    Fixture() : root((std::filesystem::temp_directory_path() / "mt_web").string()),
                router(state, events, [this] { return now; }, root, 1.0) {
        std::filesystem::create_directories(root);
        std::ofstream(root + "/index.html") << "<html>hej</html>";
    }
    void fresh() {
        Snapshot s; s.hasData = true; s.lastRxS = now; s.pose.x_mm = 120.5; s.pose.y_mm = -30.0;
        s.speedMmS = 200; s.state = msg::State::FollowToPickup;
        state.update(s);
    }
};
bool has(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }
}  // namespace

// MT-12
TEST(ApiRouter, StateGiver200OgJsonMedPositionHastighedOgStatus) {
    Fixture f; f.fresh();
    auto r = f.router.handle("GET", "/api/state");
    EXPECT_EQ(r.status, 200);
    EXPECT_EQ(r.contentType, "application/json");
    EXPECT_TRUE(has(r.body, "\"x_mm\":120.5"));
    EXPECT_TRUE(has(r.body, "\"y_mm\":-30.0"));
    EXPECT_TRUE(has(r.body, "\"speed_mm_s\":200.0"));
    EXPECT_TRUE(has(r.body, "\"status\":\"TO_PICKUP\""));
    EXPECT_TRUE(has(r.body, "\"connected\":true"));
    EXPECT_TRUE(has(r.body, "\"obstacle_mm\":null"));
}

// MT-13
TEST(ApiRouter, LogGiverHoejstNHaendelserNyesteFoerst) {
    Fixture f;
    for (int i = 1; i <= 8; ++i) f.events.add({double(i), "PICKUP", 0, 0});
    auto r = f.router.handle("GET", "/api/log?limit=5");
    EXPECT_EQ(r.status, 200);
    EXPECT_TRUE(has(r.body, "\"t\":8.00"));      // nyeste først
    EXPECT_TRUE(has(r.body, "\"t\":4.00"));      // femte nyeste
    EXPECT_FALSE(has(r.body, "\"t\":3.00"));     // ikke flere end fem
}

TEST(ApiRouter, AndreMetoderEndGetGiver405) {
    Fixture f;
    EXPECT_EQ(f.router.handle("POST", "/api/state").status, 405);
}

// Hele vejen: rigtig socket til serveren
static std::string httpGet(int port, const std::string& request) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(static_cast<uint16_t>(port));
    ::inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) { ::close(fd); return ""; }
    ::send(fd, request.data(), request.size(), 0);
    std::string out; char buf[1024];
    for (ssize_t n; (n = ::recv(fd, buf, sizeof buf, 0)) > 0;) out.append(buf, static_cast<size_t>(n));
    ::close(fd);
    return out;
}

TEST(HttpServer, SvarerPaaRigtigSocket) {
    Fixture f; f.fresh();
    HttpServer server(f.router);
    ASSERT_TRUE(server.start(0));
    auto ok = httpGet(server.port(), "GET /api/state HTTP/1.1\r\nHost: x\r\n\r\n");
    EXPECT_TRUE(has(ok, "HTTP/1.1 200 OK"));
    EXPECT_TRUE(has(ok, "\"x_mm\":120.5"));
    auto missing = httpGet(server.port(), "GET /nej HTTP/1.1\r\nHost: x\r\n\r\n");
    EXPECT_TRUE(has(missing, "HTTP/1.1 404 Not Found"));
    auto junk = httpGet(server.port(), "ø\r\n\r\n");
    EXPECT_TRUE(has(junk, "HTTP/1.1 400"));
    server.stop();
}

