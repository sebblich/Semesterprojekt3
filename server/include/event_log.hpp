#pragma once
#include <deque>
#include <mutex>
#include <string>
#include <vector>

// Seneste hændelser (opsamling, aflevering, forhindring, fejl), som websiden kan hente.
struct EventRec {
    double tS;
    std::string name;
    double xMm, yMm;
};

class EventLog {
public:
    explicit EventLog(size_t maxKept = 200) : max_(maxKept) {}
    void add(const EventRec& e) {
        std::lock_guard<std::mutex> lock(m_);
        events_.push_back(e);
        if (events_.size() > max_) events_.pop_front();
    }
    // De seneste n hændelser, nyeste først
    std::vector<EventRec> last(size_t n) const {
        std::lock_guard<std::mutex> lock(m_);
        std::vector<EventRec> out;
        for (auto it = events_.rbegin(); it != events_.rend() && out.size() < n; ++it) out.push_back(*it);
        return out;
    }
    void clear() { std::lock_guard<std::mutex> lock(m_); events_.clear(); }

private:
    mutable std::mutex m_;
    std::deque<EventRec> events_;
    size_t max_;
};
