#include "api_router.hpp"
#include <cstdio>
#include <fstream>
#include <sstream>
#include "route_logger.hpp"

namespace {
std::string fmt(const char* f, double a) { char b[64]; std::snprintf(b, sizeof b, f, a); return b; }

HttpResponse error(int status, const std::string& text) {
    return {status, "application/json", "{\"error\":\"" + text + "\"}"};
}

// Læser limit=N ud af en query-streng. Ingen limit giver standardværdien. Ugyldig giver -1.
long parseLimit(const std::string& query, long dflt, long maxAllowed) {
    const std::string key = "limit=";
    const auto p = query.find(key);
    if (p == std::string::npos) return dflt;
    const std::string v = query.substr(p + key.size(), query.find('&', p) - (p + key.size()));
    if (v.empty() || v.size() > 6) return -1;
    long n = 0;
    for (char c : v) {
        if (c < '0' || c > '9') return -1;
        n = n * 10 + (c - '0');
    }
    return n > maxAllowed ? maxAllowed : n;
}
}  // namespace

HttpResponse ApiRouter::handle(const std::string& method, const std::string& target) const {
    const auto q = target.find('?');
    const std::string path = target.substr(0, q);
    const std::string query = q == std::string::npos ? "" : target.substr(q + 1);

    const bool isCommand = path == "/api/start" || path == "/api/stop" || path == "/api/resume";
    const bool isRead = path == "/" || path == "/api/state" || path == "/api/track" || path == "/api/log" ||
                        path == "/api/route";
    if (!isCommand && !isRead) return error(404, "ukendt adresse");
    if (isCommand) return method == "POST" ? command(path) : error(405, "kun POST er tilladt");
    if (method != "GET") return error(405, "kun GET er tilladt");

    if (path == "/") return indexHtml();
    if (path == "/api/route") return routeJson();
    if (path == "/api/state") return stateJson();
    if (path == "/api/track") return trackJson();
    return logJson(query);
}

HttpResponse ApiRouter::stateJson() const {
    const Snapshot s = state_.get();
    const double now = now_();
    const bool connected = s.connectedAt(now, timeoutS_);
    std::string j = "{";
    j += "\"connected\":" + std::string(connected ? "true" : "false");
    j += ",\"age_s\":" + (s.hasData ? fmt("%.2f", now - s.lastRxS) : std::string("null"));
    j += ",\"x_mm\":" + fmt("%.1f", s.pose.x_mm);
    j += ",\"y_mm\":" + fmt("%.1f", s.pose.y_mm);
    j += ",\"theta_rad\":" + fmt("%.3f", s.pose.theta_rad);
    j += ",\"speed_mm_s\":" + fmt("%.1f", s.speedMmS);
    j += ",\"status\":\"" + std::string(RouteLogger::stateName(s.state)) + "\"";
    j += ",\"flags\":" + std::to_string(s.flags);
    j += ",\"colour\":" + std::to_string(s.colour);
    j += ",\"obstacle_mm\":" + (s.obstacleMm == 0xFFFF ? std::string("null") : std::to_string(s.obstacleMm));
    j += ",\"lost_messages\":" + std::to_string(s.lostMessages);
    j += "}";
    return {200, "application/json", j};
}

HttpResponse ApiRouter::trackJson() const {
    const auto track = state_.track();
    std::string j = "{\"points\":[";
    for (size_t i = 0; i < track.size(); ++i) {
        if (i) j += ",";
        j += "[" + fmt("%.1f", track[i].x_mm) + "," + fmt("%.1f", track[i].y_mm) + "]";
    }
    j += "]}";
    return {200, "application/json", j};
}

HttpResponse ApiRouter::logJson(const std::string& query) const {
    const long limit = parseLimit(query, 20, 200);
    if (limit < 0) return error(400, "limit skal være et helt tal");
    std::string j = "{\"events\":[";
    bool first = true;
    for (const auto& e : events_.last(static_cast<size_t>(limit))) {
        if (!first) j += ",";
        first = false;
        j += "{\"t\":" + fmt("%.2f", e.tS) + ",\"event\":\"" + e.name + "\",\"x_mm\":" + fmt("%.1f", e.xMm) +
             ",\"y_mm\":" + fmt("%.1f", e.yMm) + "}";
    }
    j += "]}";
    return {200, "application/json", j};
}

HttpResponse ApiRouter::routeJson() const {
    return {200, "application/json",
            "{\"length_mm\":" + fmt("%.0f", route_.lengthMm) + ",\"pickup_mm\":" + fmt("%.0f", route_.pickupMm) + "}"};
}

HttpResponse ApiRouter::command(const std::string& path) const {
    if (!sink_) return error(503, "styring er ikke tilsluttet");
    const Snapshot s = state_.get();
    if (!s.connectedAt(now_(), timeoutS_)) return error(503, "ingen forbindelse til køretøjet");
    const bool paused = (s.flags & msg::kFlagPaused) != 0;
    msg::Cmd cmd = msg::Cmd::Stop;
    if (path == "/api/start") {
        if (paused) return error(409, "ruten er sat på pause, brug Fortsæt");
        if (s.state != msg::State::Standby) return error(409, "køretøjet kører allerede");
        cmd = msg::Cmd::Start;
    } else if (path == "/api/resume") {
        if (!paused) return error(409, "ruten er ikke sat på pause");
        cmd = msg::Cmd::Resume;
    }
    if (!sink_(cmd)) return error(503, "kommandoen kunne ikke sendes");
    return {200, "application/json", "{\"ok\":true}"};
}

HttpResponse ApiRouter::indexHtml() const {
    std::ifstream in(webRoot_ + "/index.html", std::ios::binary);    // kun denne ene fil, aldrig en sti fra brugeren
    if (!in) return {500, "text/plain; charset=utf-8", "index.html mangler i " + webRoot_};
    std::ostringstream ss;
    ss << in.rdbuf();
    return {200, "text/html; charset=utf-8", ss.str()};
}
