#pragma once
#include <atomic>
#include <memory>
#include <thread>
#include "api_router.hpp"

namespace httplib { class Server; }

// Tynd webserver bygget på cpp-httplib (third_party/httplib.h). Al logik ligger i ApiRouter,
// så denne klasse kun flytter bytes mellem netværket og ApiRouter.
class HttpServer {
public:
    explicit HttpServer(const ApiRouter& router);
    ~HttpServer();

    // port 0 vælger en ledig port. Returnerer false, hvis porten ikke kunne åbnes.
    bool start(int port);
    void stop();
    int port() const { return port_; }

private:
    const ApiRouter& router_;
    int port_ = 0;
    std::atomic<bool> running_{false};
    std::thread thread_;
    std::shared_ptr<httplib::Server> server_;
};
