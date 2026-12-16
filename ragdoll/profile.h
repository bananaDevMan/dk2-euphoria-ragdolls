#pragma once
#include <cstdint>

namespace rd {
// Stable for the lifetime of a collision entity. No dependency on the order of random draws.
struct MotionProfile {
    float pace = 1, strength = 1;
    bool adaptive = false;
    float persistence = 0.5f;
    static MotionProfile For(uint32_t character)
    {
        const uint32_t hash = character * 2654435761u;
        const float persistence = ((hash ^ (hash >> 16)) & 255) / 255.0f;
        return {0.90f + 0.20f * (hash >> 24) / 255, 0.90f + 0.20f * ((hash >> 16) & 255) / 255,
                true, persistence};
    }
};
} // namespace rd
