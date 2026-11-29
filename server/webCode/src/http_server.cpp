// HttpServer bygget på cpp-httplib. Al logik ligger i ApiRouter.
#include "http_server.hpp"
#include <sys/socket.h>
#include "httplib.h"

HttpServer::HttpServer(const ApiRouter& router) : router_(router) {}
HttpServer::~HttpServer() { stop(); }

bool HttpServer::start(int port) {
    if (running_) return false;
    auto svr = std::make_shared<httplib::Server>();

    // Kun SO_REUSEADDR. Standarden i cpp-httplib tillader to servere på samme port (SO_REUSEPORT),
    // og så ville en glemt, gammel server stille og roligt dele porten med den nye.
    svr->set_socket_options([](auto sock) {
        const int one = 1;
        ::setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    });

    auto handler = [this](const httplib::Request& req, httplib::Response& res) {
        const HttpResponse r = router_.handle(req.method, req.target);   // target = sti + query
        res.status = r.status;
        res.set_header("Cache-Control", "no-store");
        res.set_content(r.body, r.contentType);
    };
    svr->Get(".*", handler);
    svr->Post(".*", handler);
    svr->Put(".*", handler);
    svr->Delete(".*", handler);
    svr->Patch(".*", handler);
    svr->Options(".*", handler);       // alle metoder går til ApiRouter, som svarer 405 på dem, der ikke er tilladt

    const int bound = port == 0 ? svr->bind_to_any_port("0.0.0.0")
                                : (svr->bind_to_port("0.0.0.0", port) ? port : -1);
    if (bound < 0) return false;
    port_ = bound;
    server_ = svr;
    running_ = true;
    thread_ = std::thread([svr] { svr->listen_after_bind(); });
    return true;
}

void HttpServer::stop() {
    if (!running_.exchange(false)) return;
    server_->stop();
    if (thread_.joinable()) thread_.join();
    server_.reset();
}
