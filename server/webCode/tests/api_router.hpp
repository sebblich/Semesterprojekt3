#pragma once
#include <functional>
#include <string>
#include "event_log.hpp"
#include "messages.hpp"
#include "vehicle_state.hpp"

// Rutens form er en lige streg fra 0 til lengthMm, med opsamling ved pickupMm og en markeret ende.
struct RouteInfo {
    double lengthMm = 2000.0;
    double pickupMm = 1000.0;
};

// Sender en kommando videre til køretøjet (i det rigtige system: som en besked over UART).
// Returnerer false, hvis kommandoen ikke kunne sendes.
using CommandSink = std::function<bool(msg::Cmd)>;

struct HttpResponse {
    int status = 200;
    std::string contentType = "application/json";
    std::string body;
};

// Al logik bag adresserne. Kender hverken sockets eller et webbibliotek,
// så den kan modultestes direkte og flyttes til fx cpp-httplib uden at ændre indholdet.
//   GET /                  websiden (index.html fra webRoot)
//   GET /api/state         aktuel tilstand (JSON)
//   GET /api/track         sporet af den aktuelle kørsel (JSON)
//   GET /api/log?limit=N   de seneste N hændelser, nyeste først (JSON)
//   GET /api/route         rutens længde og opsamlingspunkt (JSON)
//   POST /api/start        start ruten (kun når køretøjet er forbundet, står i Standby og ikke er sat på pause)
//   POST /api/stop         stop køretøjet, ruten sættes på pause (accepteres altid, når køretøjet er forbundet)
//   POST /api/resume       fortsæt ruten, hvor køretøjet stod (kun når ruten er sat på pause)
class ApiRouter {
public:
    ApiRouter(VehicleState& state, EventLog& events, std::function<double()> nowS,
              std::string webRoot = "web", double connectionTimeoutS = 1.0,
              CommandSink sink = nullptr, RouteInfo route = RouteInfo{})
        : state_(state), events_(events), now_(std::move(nowS)), webRoot_(std::move(webRoot)),
          timeoutS_(connectionTimeoutS), sink_(std::move(sink)), route_(route) {}

    HttpResponse handle(const std::string& method, const std::string& target) const;

private:
    HttpResponse stateJson() const;
    HttpResponse trackJson() const;
    HttpResponse logJson(const std::string& query) const;
    HttpResponse routeJson() const;
    HttpResponse command(const std::string& path) const;
    HttpResponse indexHtml() const;

    VehicleState& state_;
    EventLog& events_;
    std::function<double()> now_;
    std::string webRoot_;
    double timeoutS_;
    CommandSink sink_;
    RouteInfo route_;
};
