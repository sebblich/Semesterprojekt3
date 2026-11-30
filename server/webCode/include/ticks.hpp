#pragma once
#include <cstdint>

// Mikrocontrolleren sender en 16-bit tæller, som løber rundt (65535 -> 0).
// Returnerer ændringen siden sidst som fortegnsbehæftet tal.
int16_t tickDelta(uint16_t previous, uint16_t current);
