#include "ticks.hpp"

int16_t tickDelta(uint16_t previous, uint16_t current) {
    return static_cast<int16_t>(static_cast<uint16_t>(current - previous));
}
